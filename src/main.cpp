#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include <string.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_http_server.h"
#include "esp_timer.h"

// ===========================
// WiFi credentials
// ===========================
// Ganti dengan SSID dan password WiFi Anda
const char *WIFI_SSID = "Crzx";
const char *WIFI_PASS = "CrzxaExe3";

// ===========================
// Camera pin definition (ESP32-S3 CAM / Freenove ESP32-S3 WROOM style)
// Sesuaikan jika modul kamera Anda menggunakan pin mapping berbeda.
// ===========================
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5

#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

static httpd_handle_t stream_httpd = NULL;
static httpd_handle_t camera_httpd = NULL;

// ====== Tuning hitung pil (/count) ======
// Frame: QVGA 320x240. ROI dituning berdasarkan tuning_roi_parameter_dan_kamera.md
// (menghindari palang kiri dan pita gelap tepi kanan; pastikan semua pil ada di dalam ROI).
static const int ROI_X = 54;        // batas kiri tray (piksel), dari 0
static const int ROI_Y = 16;        // batas atas tray
static const int ROI_W = 236;       // lebar ROI (0 = sampai tepi frame)
static const int ROI_H = 216;       // tinggi ROI (0 = sampai tepi frame)
static const bool FG_LIGHT = false; // default arah: true = pil lebih terang dari latar, false = lebih gelap (bisa diubah per-request: ?fg=0/1)
// Parameter segmentasi (BG_WIN, DELTA, MIN_AREA, MAX_AREA, A_SINGLE) ada di blok "Inti penghitung" di bawah.
#define LOCK_CAMERA 0 // 1 = kunci exposure/gain/white-balance (lihat initCamera) agar kontras stabil antar-frame

// Ambil nilai grayscale (0-255) dari frame RGB565.
// shortcut: konversi per-piksel saat dibutuhkan (tanpa buffer grayscale terpisah), cukup untuk QQVGA.
static inline uint8_t pixel_gray(const camera_fb_t *fb, size_t x, size_t y)
{
  size_t i = (y * fb->width + x) * 2;
  uint16_t p = ((uint16_t)fb->buf[i] << 8) | fb->buf[i + 1];
  uint8_t r = ((p >> 11) & 0x1F) * 255 / 31;
  uint8_t g = ((p >> 5) & 0x3F) * 255 / 63;
  uint8_t b = (p & 0x1F) * 255 / 31;
  return (uint8_t)((r * 30 + g * 59 + b * 11) / 100);
}

static void draw_dot(camera_fb_t *fb, int x, int y)
{
  // Dot merah 5x5 di buffer RGB565.
  for (int dy = -2; dy <= 2; dy++)
  {
    for (int dx = -2; dx <= 2; dx++)
    {
      int px = x + dx;
      int py = y + dy;
      if (px < 0 || py < 0 || px >= (int)fb->width || py >= (int)fb->height)
        continue;
      size_t i = ((size_t)py * fb->width + px) * 2;
      fb->buf[i] = 0xF8; // RGB565 red (max)
      fb->buf[i + 1] = 0x00;
    }
  }
}

static bool get_fg_param(httpd_req_t *req)
{
  bool fg = FG_LIGHT;
  char buf[64];
  if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK)
  {
    char val[8];
    if (httpd_query_key_value(buf, "fg", val, sizeof(val)) == ESP_OK)
    {
      fg = atoi(val) != 0;
    }
  }
  return fg;
}

// ===== Inti penghitung (flatten latar lokal + opening + hitung per luas) =====
struct Pt
{
  uint16_t x;
  uint16_t y;
  uint16_t n;
  char color[24]; // label warna (mendukung 2 warna, mis. "pink+putih")
  char shape[16]; // pil / tablet / butiran / kapsul / bukan
}; // n = estimasi jumlah pil pada blob ini

enum ColorId : uint8_t
{
  C_HITAM = 0,
  C_PUTIH,
  C_ABU,
  C_MERAH,
  C_ORANYE,
  C_KUNING,
  C_HIJAU,
  C_BIRU,
  C_UNGU,
  C_PINK,
  C_COKLAT,
  C_UNKNOWN,
  C_COUNT
};

static const char *COLOR_NAMES[C_COUNT] = {
    "hitam", "putih", "abu", "merah", "oranye", "kuning",
    "hijau", "biru", "ungu", "pink", "coklat", "unknown"};

struct ColorCountEntry
{
  char name[24];
  uint16_t count;
};

struct ColorCountMap
{
  ColorCountEntry items[16];
  uint8_t n;
};

static void color_count_reset(ColorCountMap *m)
{
  if (!m)
    return;
  m->n = 0;
  for (int i = 0; i < 16; i++)
  {
    m->items[i].name[0] = '\0';
    m->items[i].count = 0;
  }
}

static void color_count_add(ColorCountMap *m, const char *name, uint16_t amount = 1)
{
  if (!m || !name || !name[0])
    return;
  for (int i = 0; i < m->n && i < 16; i++)
  {
    if (strncmp(m->items[i].name, name, sizeof(m->items[i].name)) == 0)
    {
      m->items[i].count = (uint16_t)(m->items[i].count + amount);
      return;
    }
  }
  if (m->n < 16)
  {
    strncpy(m->items[m->n].name, name, sizeof(m->items[m->n].name) - 1);
    m->items[m->n].name[sizeof(m->items[m->n].name) - 1] = '\0';
    m->items[m->n].count = amount;
    m->n++;
  }
}

struct Rgb
{
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

static inline Rgb rgb565_to_rgb(uint16_t p)
{
  Rgb c;
  c.r = ((p >> 11) & 0x1F) * 255 / 31;
  c.g = ((p >> 5) & 0x3F) * 255 / 63;
  c.b = (p & 0x1F) * 255 / 31;
  return c;
}

static inline Rgb frame_rgb_at(const camera_fb_t *fb, int x, int y)
{
  size_t i = ((size_t)y * fb->width + (size_t)x) * 2;
  uint16_t p = ((uint16_t)fb->buf[i] << 8) | fb->buf[i + 1];
  return rgb565_to_rgb(p);
}

// Mask warna: latar tray putih kehijauan punya saturasi rendah (~18),
// sedangkan tablet kuning / komponen berwarna punya saturasi jauh lebih tinggi.
// Kuning diberi toleransi ekstra karena kontras luminansnya kecil.
static inline bool pixel_is_pill_color(const camera_fb_t *fb, int x, int y, int satMin)
{
  Rgb c = frame_rgb_at(fb, x, y);
  int mx = c.r;
  if (c.g > mx)
    mx = c.g;
  if (c.b > mx)
    mx = c.b;
  int mn = c.r;
  if (c.g < mn)
    mn = c.g;
  if (c.b < mn)
    mn = c.b;
  if (mx < 70)
    return false;

  const int chroma = mx - mn;
  // Kuning: B jelas lebih rendah dari R/G, R dan G hampir setara.
  bool yellow = (c.b <= (int)c.r - 25) && (c.b <= (int)c.g - 20) && (c.r >= (int)c.g - 25);
  if (yellow && chroma >= satMin - 12)
    return true;
  // Warna lain (merah/hijau/biru/ungu) tetap masuk bila saturasinya cukup.
  return chroma >= satMin;
}

static ColorId classify_rgb(uint8_t r8, uint8_t g8, uint8_t b8)
{
  // Konversi sederhana ke HSV (H:0-360, S/V:0-100)
  float r = r8 / 255.0f;
  float g = g8 / 255.0f;
  float b = b8 / 255.0f;
  float maxv = r;
  if (g > maxv)
    maxv = g;
  if (b > maxv)
    maxv = b;
  float minv = r;
  if (g < minv)
    minv = g;
  if (b < minv)
    minv = b;
  float d = maxv - minv;

  float h = 0.0f;
  if (d > 0.0001f)
  {
    if (maxv == r)
      h = 60.0f * fmodf(((g - b) / d), 6.0f);
    else if (maxv == g)
      h = 60.0f * (((b - r) / d) + 2.0f);
    else
      h = 60.0f * (((r - g) / d) + 4.0f);
  }
  if (h < 0.0f)
    h += 360.0f;

  float s = (maxv <= 0.0001f) ? 0.0f : (d / maxv);
  float v = maxv;
  int S = (int)(s * 100.0f + 0.5f);
  int V = (int)(v * 100.0f + 0.5f);
  int H = (int)(h + 0.5f);

  // Aturan klasifikasi warna obat (heuristik, bisa dituning lewat pencahayaan/LOCK_CAMERA)
  if (V < 18)
    return C_HITAM;
  if (S < 12)
  {
    if (V > 78)
      return C_PUTIH;
    if (V > 28)
      return C_ABU;
    return C_HITAM;
  }
  // Coklat/oranye gelap
  if ((H >= 10 && H < 35) && S < 55 && V < 65)
    return C_COKLAT;

  if (H < 12 || H >= 345)
    return C_MERAH;
  if (H < 25)
    return C_ORANYE;
  if (H < 45)
    return C_KUNING;
  if (H < 85)
    return C_HIJAU;
  if (H < 170)
    return C_HIJAU; // cyan-hijau dikelompokkan hijau (umum pada pil)
  if (H < 255)
    return C_BIRU;
  if (H < 320)
    return C_UNGU;
  return C_PINK;
}

static void make_color_label(ColorId c1, ColorId c2, char *out, size_t outSize)
{
  if (!out || outSize == 0)
    return;
  if (c2 == C_UNKNOWN || c2 == c1)
  {
    snprintf(out, outSize, "%s", COLOR_NAMES[c1]);
  }
  else
  {
    snprintf(out, outSize, "%s+%s", COLOR_NAMES[c1], COLOR_NAMES[c2]);
  }
}

static const int BG_WIN = 31;     // jendela rata-rata latar lokal (piksel, ganjil). >= 3x diameter pil
static const int DELTA = 12;      // selisih minimal (0-255) antara piksel dan latar lokal agar dianggap pil
static const int MIN_AREA = 100;  // blob lebih kecil dari ini = noise (untuk pil/switch; turunkan untuk butir kecil)
static const int MAX_AREA = 2500; // blob lebih besar dari ini = bukan pil (tangan/tepi tray) -> diabaikan
static const int A_SINGLE = 330;  // luas 1 pil (piksel). 0 = otomatis (median luas blob). Sampel switch ~303-355px.
static const int OPEN_ITERS = 1;  // jumlah iterasi opening 3x3 untuk bersihkan noise / pisah sentuhan tipis
static const int CLOSE_ITERS = 2; // jumlah iterasi closing 3x3 untuk menutup celah pada mask warna
static const int SAT_MIN = 38;    // saturasi minimum (max(R,G,B)-min) agar piksel dianggap berwarna obat
static const int MAX_BLOBS = 256;

struct CountParams
{
  bool fgLight;
  int delta;
  int bgWin;
  int minArea;
  int maxArea;
  int aSingle;
  int openIters;
  int closeIters;
  int satMin;
};

static int get_query_int(httpd_req_t *req, const char *key, int def)
{
  char buf[128];
  if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK)
    return def;
  char val[16];
  if (httpd_query_key_value(buf, key, val, sizeof(val)) != ESP_OK)
    return def;
  return atoi(val);
}

static CountParams get_params(httpd_req_t *req)
{
  CountParams p;
  p.fgLight = get_fg_param(req);
  p.delta = get_query_int(req, "delta", DELTA);
  p.bgWin = get_query_int(req, "bg", BG_WIN);
  p.minArea = get_query_int(req, "min", MIN_AREA);
  p.maxArea = get_query_int(req, "max", MAX_AREA);
  p.aSingle = get_query_int(req, "as", A_SINGLE);
  p.openIters = get_query_int(req, "open", OPEN_ITERS);
  p.closeIters = get_query_int(req, "close", CLOSE_ITERS);
  p.satMin = get_query_int(req, "sat", SAT_MIN);
  if (p.bgWin < 3)
    p.bgWin = 3;
  if ((p.bgWin % 2) == 0)
    p.bgWin++; // harus ganjil
  if (p.delta < 0)
    p.delta = 0;
  if (p.minArea < 0)
    p.minArea = 0;
  if (p.maxArea < p.minArea)
    p.maxArea = p.minArea;
  if (p.aSingle < 0)
    p.aSingle = 0;
  if (p.openIters < 0)
    p.openIters = 0;
  if (p.openIters > 3)
    p.openIters = 3;
  if (p.closeIters < 0)
    p.closeIters = 0;
  if (p.closeIters > 4)
    p.closeIters = 4;
  if (p.satMin < 10)
    p.satMin = 10;
  if (p.satMin > 120)
    p.satMin = 120;
  return p;
}

struct Blob
{
  uint32_t area;
  uint16_t cx, cy;
  uint16_t minx, miny, maxx, maxy;
  uint32_t perimeter;
  float solidity; // area / luas convex hull
};

static void classify_shape(const Blob &b, int aRef, char *out, size_t outSize);

// Hanya bentuk obat yang dihitung. "bukan", "butiran", dan "unknown" dibuang.
static bool shape_is_counted(const char *shape)
{
  if (!shape)
    return false;
  return strcmp(shape, "pil") == 0 ||
         strcmp(shape, "tablet") == 0 ||
         strcmp(shape, "kapsul") == 0;
}

static void *buf_alloc(size_t n)
{
  if (psramFound())
  {
    void *p = ps_malloc(n);
    if (p)
      return p;
  }
  return malloc(n);
}

// ===== Morfologi 3x3 sederhana (cross) =====
static void morph_dilate3(const uint8_t *src, uint8_t *dst, int w, int h)
{
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      size_t i = (size_t)y * w + x;
      if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
      {
        dst[i] = 0;
        continue;
      }
      dst[i] = (src[i] || src[i - 1] || src[i + 1] || src[i - w] || src[i + w]) ? 1 : 0;
    }
  }
}

static void morph_erode3(const uint8_t *src, uint8_t *dst, int w, int h)
{
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      size_t i = (size_t)y * w + x;
      if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
      {
        dst[i] = 0;
        continue;
      }
      dst[i] = (src[i] && src[i - 1] && src[i + 1] && src[i - w] && src[i + w]) ? 1 : 0;
    }
  }
}

// Tutup lubang kecil di dalam foreground: flood-fill latar dari tepi ROI,
// lalu piksel latar yang tidak tersentuh dianggap lubang dan diisi.
static void fill_holes(uint8_t *mask, uint8_t *visited, uint32_t *stack, int w, int h)
{
  const size_t total = (size_t)w * h;
  memset(visited, 0, total);
  int sp = 0;
  for (int x = 0; x < w; x++)
  {
    if (mask[x] == 0 && !visited[x])
    {
      visited[x] = 1;
      stack[sp++] = (uint32_t)x;
    }
    size_t b = (size_t)(h - 1) * w + x;
    if (mask[b] == 0 && !visited[b])
    {
      visited[b] = 1;
      stack[sp++] = (uint32_t)b;
    }
  }
  for (int y = 0; y < h; y++)
  {
    size_t l = (size_t)y * w;
    size_t r = l + w - 1;
    if (mask[l] == 0 && !visited[l])
    {
      visited[l] = 1;
      stack[sp++] = (uint32_t)l;
    }
    if (mask[r] == 0 && !visited[r])
    {
      visited[r] = 1;
      stack[sp++] = (uint32_t)r;
    }
  }
  while (sp > 0)
  {
    uint32_t cur = stack[--sp];
    int cx = (int)(cur % (uint32_t)w);
    int cy = (int)(cur / (uint32_t)w);
    if (cx + 1 < w && mask[cur + 1] == 0 && !visited[cur + 1])
    {
      visited[cur + 1] = 1;
      stack[sp++] = cur + 1;
    }
    if (cx > 0 && mask[cur - 1] == 0 && !visited[cur - 1])
    {
      visited[cur - 1] = 1;
      stack[sp++] = cur - 1;
    }
    if (cy + 1 < h && mask[cur + w] == 0 && !visited[cur + w])
    {
      visited[cur + w] = 1;
      stack[sp++] = cur + w;
    }
    if (cy > 0 && mask[cur - w] == 0 && !visited[cur - w])
    {
      visited[cur - w] = 1;
      stack[sp++] = cur - w;
    }
  }
  for (size_t i = 0; i < total; i++)
  {
    if (mask[i] == 0 && !visited[i])
      mask[i] = 1;
  }
}

// ===== Convex hull area (monotone chain) untuk solidity =====
// ROI QVGA <= 255 px per sisi, jadi titik bisa dikemas dalam uint16_t: (x<<8)|y.
static inline uint16_t pack_pt(int x, int y)
{
  return (uint16_t)((x << 8) | y);
}

static inline int32_t hull_cross(uint16_t a, uint16_t b, uint16_t c)
{
  int ax = a >> 8, ay = a & 0xFF;
  int bx = b >> 8, by = b & 0xFF;
  int cx = c >> 8, cy = c & 0xFF;
  return (int32_t)(bx - ax) * (cy - ay) - (int32_t)(by - ay) * (cx - ax);
}

static inline int64_t hull_cross_origin(uint16_t a, uint16_t b)
{
  int ax = a >> 8, ay = a & 0xFF;
  int bx = b >> 8, by = b & 0xFF;
  return (int64_t)ax * by - (int64_t)ay * bx;
}

static void sort_u16(uint16_t *a, int n)
{
  for (int i = 1; i < n; i++)
  {
    uint16_t v = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > v)
    {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = v;
  }
}

// p = titik (akan diurutkan), buf = ruang 2*n untuk lower/upper hull.
static float convex_hull_area(uint16_t *p, int n, uint16_t *buf)
{
  if (n < 3)
    return 0.0f;
  sort_u16(p, n);

  int m = 0;
  for (int i = 0; i < n; i++)
  {
    while (m >= 2 && hull_cross(buf[m - 2], buf[m - 1], p[i]) <= 0)
      m--;
    buf[m++] = p[i];
  }
  const int lowerLen = m;

  uint16_t *up = buf + n;
  int t = 0;
  for (int i = n - 1; i >= 0; i--)
  {
    while (t >= 2 && hull_cross(up[t - 2], up[t - 1], p[i]) <= 0)
      t--;
    up[t++] = p[i];
  }

  int64_t area2 = 0;
  for (int i = 0; i + 1 < lowerLen; i++)
    area2 += hull_cross_origin(buf[i], buf[i + 1]);
  for (int i = 0; i + 1 < t; i++)
    area2 += hull_cross_origin(up[i], up[i + 1]);
  if (area2 < 0)
    area2 = -area2;
  return (float)area2 / 2.0f;
}

// gray: buffer grayscale ROI ukuran w*h. maskOut (opsional, w*h): 255 = foreground hasil segmentasi.

static int count_core(const uint8_t *gray, int w, int h, const CountParams &p,
                      const uint8_t *colorMask, Pt *pts, int maxPts,
                      uint8_t *maskOut, int *nBlobsOut)
{
  const size_t total = (size_t)w * h;
  uint32_t *integ = (uint32_t *)buf_alloc((size_t)(w + 1) * (h + 1) * sizeof(uint32_t));
  uint8_t *mask = (uint8_t *)buf_alloc(total);
  uint8_t *tmp = (uint8_t *)buf_alloc(total);
  uint32_t *stack = (uint32_t *)buf_alloc(total * sizeof(uint32_t));
  uint16_t *hull = (uint16_t *)buf_alloc(total * sizeof(uint16_t));
  if (!integ || !mask || !tmp || !stack || !hull)
  {
    free(integ);
    free(mask);
    free(tmp);
    free(stack);
    free(hull);
    return -1;
  }

  // 1) integral image untuk rata-rata latar lokal
  for (int x = 0; x <= w; x++)
    integ[x] = 0;
  for (int y = 0; y < h; y++)
  {
    uint32_t row = 0;
    integ[(size_t)(y + 1) * (w + 1)] = 0;
    for (int x = 0; x < w; x++)
    {
      row += gray[(size_t)y * w + x];
      integ[(size_t)(y + 1) * (w + 1) + x + 1] = integ[(size_t)y * (w + 1) + x + 1] + row;
    }
  }

  // 2) foreground = berbeda >= DELTA dari latar lokal (arah sesuai fgLight)
  const int r = p.bgWin / 2;
  for (int y = 0; y < h; y++)
  {
    int y1 = y - r < 0 ? 0 : y - r;
    int y2 = y + r >= h ? h - 1 : y + r;
    for (int x = 0; x < w; x++)
    {
      int x1 = x - r < 0 ? 0 : x - r;
      int x2 = x + r >= w ? w - 1 : x + r;
      uint32_t s = integ[(size_t)(y2 + 1) * (w + 1) + (x2 + 1)] - integ[(size_t)y1 * (w + 1) + (x2 + 1)] - integ[(size_t)(y2 + 1) * (w + 1) + x1] + integ[(size_t)y1 * (w + 1) + x1];
      int mean = (int)(s / (uint32_t)((x2 - x1 + 1) * (y2 - y1 + 1)));
      int g = gray[(size_t)y * w + x];
      int diff = p.fgLight ? (g - mean) : (mean - g);
      size_t i = (size_t)y * w + x;
      // Gabungkan mask kecerahan dengan mask warna (tablet kuning terang
      // punya kontras luminans kecil tapi saturasi jelas).
      mask[i] = (diff > p.delta || (colorMask && colorMask[i])) ? 1 : 0;
    }
  }

  // 3) Morfologi: closing menutup celah, opening membuang noise, lalu fill holes.
  // Tanpa ini tablet kuning hanya jadi lengkung tipis dan terbaca sebagai kapsul.
  for (int it = 0; it < p.closeIters; it++)
  {
    morph_dilate3(mask, tmp, w, h);
    morph_erode3(tmp, mask, w, h);
  }
  for (int it = 0; it < p.openIters; it++)
  {
    morph_erode3(mask, tmp, w, h);
    morph_dilate3(tmp, mask, w, h);
  }
  fill_holes(mask, tmp, stack, w, h);

  if (maskOut)
    for (size_t i = 0; i < total; i++)
      maskOut[i] = mask[i] ? 255 : 0;

  // 4) connected components (8-tetangga), kumpulkan luas + centroid + bentuk
  static Blob blobs[MAX_BLOBS];
  int nb = 0;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
    {
      size_t start = (size_t)y * w + x;
      if (mask[start] != 1)
        continue;
      uint32_t area = 0, sx = 0, sy = 0;
      uint16_t minx = (uint16_t)x, maxx = (uint16_t)x, miny = (uint16_t)y, maxy = (uint16_t)y;
      uint32_t perimeter = 0;
      int hullN = 0;
      int sp = 0;
      stack[sp++] = (uint32_t)start;
      mask[start] = 2; // visited
      while (sp > 0)
      {
        uint32_t cur = stack[--sp];
        int cx = (int)(cur % (uint32_t)w);
        int cy = (int)(cur / (uint32_t)w);
        area++;
        sx += (uint32_t)cx;
        sy += (uint32_t)cy;
        if (cx < minx)
          minx = (uint16_t)cx;
        if (cx > maxx)
          maxx = (uint16_t)cx;
        if (cy < miny)
          miny = (uint16_t)cy;
        if (cy > maxy)
          maxy = (uint16_t)cy;

        // Perimeter 4-neighborhood (edge count), robust walau flood fill 8-neighborhood.
        bool edge = false;
        if (cx == 0 || mask[cur - 1] == 0)
        {
          perimeter++;
          edge = true;
        }
        if (cx == w - 1 || mask[cur + 1] == 0)
        {
          perimeter++;
          edge = true;
        }
        if (cy == 0 || mask[cur - (uint32_t)w] == 0)
        {
          perimeter++;
          edge = true;
        }
        if (cy == h - 1 || mask[cur + (uint32_t)w] == 0)
        {
          perimeter++;
          edge = true;
        }

        // Kumpulkan titik tepi untuk convex hull -> solidity.
        if (edge && w < 256 && h < 256 && hullN < (int)total / 3)
          hull[hullN++] = pack_pt(cx, cy);

        if (cx + 1 < w && mask[cur + 1] == 1)
        {
          mask[cur + 1] = 2;
          stack[sp++] = cur + 1;
        }
        if (cx > 0 && mask[cur - 1] == 1)
        {
          mask[cur - 1] = 2;
          stack[sp++] = cur - 1;
        }
        if (cy + 1 < h && mask[cur + (uint32_t)w] == 1)
        {
          mask[cur + (uint32_t)w] = 2;
          stack[sp++] = cur + (uint32_t)w;
        }
        if (cy > 0 && mask[cur - (uint32_t)w] == 1)
        {
          mask[cur - (uint32_t)w] = 2;
          stack[sp++] = cur - (uint32_t)w;
        }
        // 8-connectivity: sambungkan diagonal agar blob pil tidak mudah pecah
        if (cx + 1 < w && cy + 1 < h && mask[cur + 1 + (uint32_t)w] == 1)
        {
          mask[cur + 1 + (uint32_t)w] = 2;
          stack[sp++] = cur + 1 + (uint32_t)w;
        }
        if (cx > 0 && cy + 1 < h && mask[cur - 1 + (uint32_t)w] == 1)
        {
          mask[cur - 1 + (uint32_t)w] = 2;
          stack[sp++] = cur - 1 + (uint32_t)w;
        }
        if (cx + 1 < w && cy > 0 && mask[cur + 1 - (uint32_t)w] == 1)
        {
          mask[cur + 1 - (uint32_t)w] = 2;
          stack[sp++] = cur + 1 - (uint32_t)w;
        }
        if (cx > 0 && cy > 0 && mask[cur - 1 - (uint32_t)w] == 1)
        {
          mask[cur - 1 - (uint32_t)w] = 2;
          stack[sp++] = cur - 1 - (uint32_t)w;
        }
      }
      if (area < (uint32_t)p.minArea || area > (uint32_t)p.maxArea)
        continue;

      float solidity = 0.0f;
      if (hullN >= 3 && w < 256 && h < 256 && hullN <= (int)total / 3)
      {
        float hullArea = convex_hull_area(hull, hullN, hull + hullN);
        if (hullArea < (float)area)
          hullArea = (float)area; // jaga pembagian
        solidity = hullArea > 0.0f ? (float)area / hullArea : 0.0f;
      }

      if (nb < MAX_BLOBS)
      {
        blobs[nb].area = area;
        blobs[nb].cx = (uint16_t)(sx / area);
        blobs[nb].cy = (uint16_t)(sy / area);
        blobs[nb].minx = minx;
        blobs[nb].miny = miny;
        blobs[nb].maxx = maxx;
        blobs[nb].maxy = maxy;
        blobs[nb].perimeter = perimeter;
        blobs[nb].solidity = solidity;
        nb++;
      }
    }

  // 5) luas acuan 1 pil
  // Mode otomatis (aSingle=0): pakai median blob "kecil" (sekitar 1 pil) agar blob nempel
  // tidak menggeser referensi ke atas. Jika tidak ada pemisahan jelas, fallback ke median semua.
  int aRef = p.aSingle;
  if (aRef <= 0 && nb > 0)
  {
    static uint32_t a[MAX_BLOBS]; // static: hemat stack task HTTP
    int nSmall = 0;
    uint32_t maxAreaSeen = 0;
    for (int i = 0; i < nb; i++)
    {
      a[i] = blobs[i].area;
      if (a[i] > maxAreaSeen)
        maxAreaSeen = a[i];
    }
    // sort semua area
    for (int i = 1; i < nb; i++)
    {
      uint32_t v = a[i];
      int j = i - 1;
      while (j >= 0 && a[j] > v)
      {
        a[j + 1] = a[j];
        j--;
      }
      a[j + 1] = v;
    }
    uint32_t medAll = a[nb / 2];
    // ambil kandidat "single pill": area tidak jauh lebih besar dari median, dan tidak outlier besar
    uint32_t limit = medAll + (medAll / 2); // 1.5x median
    if (maxAreaSeen > medAll * 2)
    {
      // ada indikasi blob gabungan; pakai median dari kelompok kecil saja
      for (int i = 0; i < nb; i++)
      {
        if (a[i] <= limit)
          nSmall++;
      }
    }
    else
    {
      nSmall = nb; // ukuran relatif seragam
    }
    if (nSmall <= 0)
      nSmall = nb;
    aRef = (int)a[nSmall / 2];
  }
  if (aRef < 1)
    aRef = 1;

  // 5b) Gabungkan blob pecah (satu tablet terdeteksi jadi 2 bagian kecil berdekatan).
  // Hanya aktif saat mode auto (as=0) untuk menghindari menggabung dua pil nyata saat as manual.
  if (p.aSingle <= 0 && nb > 1)
  {
    int mergeDist = (int)sqrtf((float)aRef) + 6; // kira-kira diameter pil
    if (mergeDist < 10)
      mergeDist = 10;
    if (mergeDist > 40)
      mergeDist = 40;
    for (int i = 0; i < nb; i++)
    {
      if (blobs[i].area == 0)
        continue;
      for (int j = i + 1; j < nb; j++)
      {
        if (blobs[j].area == 0)
          continue;
        int dx = (int)blobs[i].cx - (int)blobs[j].cx;
        int dy = (int)blobs[i].cy - (int)blobs[j].cy;
        int d2 = dx * dx + dy * dy;
        if (d2 > mergeDist * mergeDist)
          continue;
        uint32_t combined = blobs[i].area + blobs[j].area;
        // Gabung hanya jika gabungan masih menyerupai 1 pil (bukan 2 pil menempel).
        if (combined <= (uint32_t)(aRef + aRef / 3))
        {
          uint32_t a1 = blobs[i].area;
          uint32_t a2 = blobs[j].area;
          blobs[i].cx = (uint16_t)((blobs[i].cx * a1 + blobs[j].cx * a2) / combined);
          blobs[i].cy = (uint16_t)((blobs[i].cy * a1 + blobs[j].cy * a2) / combined);
          blobs[i].area = combined;
          blobs[j].area = 0; // tandai terhapus
        }
      }
    }
    // kompakkan array blobs
    int m = 0;
    for (int i = 0; i < nb; i++)
    {
      if (blobs[i].area == 0)
        continue;
      if (m != i)
        blobs[m] = blobs[i];
      m++;
    }
    nb = m;
  }

  Serial.printf("aRef=%d (as=%d)\n", aRef, p.aSingle);

  // 6) jumlah = sum round(area / aRef), minimal 1 per blob.
  // Blob yang terklasifikasi "bukan" / "butiran" / "unknown" tidak dihitung.
  // Gunakan ambang lebih konservatif (butuh ~1.7x untuk dihitung 2) agar tablet tunggal
  // tidak gampang terhitung ganda saat area sedikit membesar.
  int count = 0;
  for (int i = 0; i < nb; i++)
  {
    char shape[16];
    classify_shape(blobs[i], aRef, shape, sizeof(shape));
    bool counted = shape_is_counted(shape);

    int n = 0;
    if (counted)
    {
      n = (int)((blobs[i].area * 10 + (uint32_t)aRef * 3) / ((uint32_t)aRef * 10)); // floor(area/aRef + 0.3)
      if (n < 1)
        n = 1;
      count += n;
    }

    if (pts && i < maxPts)
    {
      pts[i].x = blobs[i].cx;
      pts[i].y = blobs[i].cy;
      pts[i].n = (uint16_t)n; // 0 = tidak dihitung
      strncpy(pts[i].shape, shape, sizeof(pts[i].shape) - 1);
      pts[i].shape[sizeof(pts[i].shape) - 1] = '\0';

      // Metrik bentuk untuk kalibrasi threshold (bisa dilihat di Serial Monitor).
      const float bw = (float)(blobs[i].maxx - blobs[i].minx + 1);
      const float bh = (float)(blobs[i].maxy - blobs[i].miny + 1);
      const float longSide = bw > bh ? bw : bh;
      const float shortSide = bw > bh ? bh : bw;
      const float aspect = shortSide > 0.0f ? longSide / shortSide : 99.0f;
      const float extent = (bw * bh > 0.0f) ? ((float)blobs[i].area / (bw * bh)) : 0.0f;
      const float perim = blobs[i].perimeter > 0 ? (float)blobs[i].perimeter : 1.0f;
      const float circ = (4.0f * 3.1415926f * (float)blobs[i].area) / (perim * perim);
      const float areaRatio = (aRef > 0) ? ((float)blobs[i].area / (float)aRef) : 1.0f;
      Serial.printf("  blob %d: area=%lu w=%.0f h=%.0f aspect=%.2f extent=%.2f circ=%.2f solid=%.2f ratio=%.2f -> %s (n=%d)\n",
                    i, (unsigned long)blobs[i].area, bw, bh, aspect, extent, circ, blobs[i].solidity, areaRatio, shape, n);
    }
  }
  if (nBlobsOut)
    *nBlobsOut = nb; // total blob terfilter (bukan hanya yang tersimpan ke pts)

  free(integ);
  free(mask);
  free(tmp);
  free(stack);
  free(hull);
  return count;
}

// Hitung ROI di dalam frame; return false jika ROI tidak valid.
static bool roi_rect(const camera_fb_t *fb, int *x0, int *y0, int *w, int *h)
{
  int X = ROI_X, Y = ROI_Y;
  int W = (ROI_W > 0) ? ROI_W : ((int)fb->width - X);
  int H = (ROI_H > 0) ? ROI_H : ((int)fb->height - Y);
  if (X < 0)
    X = 0;
  if (Y < 0)
    Y = 0;
  if (X + W > (int)fb->width)
    W = (int)fb->width - X;
  if (Y + H > (int)fb->height)
    H = (int)fb->height - Y;
  if (W <= 0 || H <= 0)
    return false;
  *x0 = X;
  *y0 = Y;
  *w = W;
  *h = H;
  return true;
}

static ColorId sample_patch_color(const camera_fb_t *fb, int cx, int cy, int r)
{
  uint32_t sr = 0, sg = 0, sb = 0;
  int n = 0;
  for (int dy = -r; dy <= r; dy++)
  {
    int y = cy + dy;
    if (y < 0 || y >= (int)fb->height)
      continue;
    for (int dx = -r; dx <= r; dx++)
    {
      int x = cx + dx;
      if (x < 0 || x >= (int)fb->width)
        continue;
      Rgb c = frame_rgb_at(fb, x, y);
      sr += c.r;
      sg += c.g;
      sb += c.b;
      n++;
    }
  }
  if (n <= 0)
    return C_UNKNOWN;
  return classify_rgb((uint8_t)(sr / n), (uint8_t)(sg / n), (uint8_t)(sb / n));
}

static void sample_blob_color_label(const camera_fb_t *fb, int cx, int cy, char *out, size_t outSize)
{
  // Untuk pil 2 warna (mis. atas pink, bawah putih / kiri-kanan), ambil 5 sampel:
  // tengah, atas, bawah, kiri, kanan. Jika ada 2 warna dominan berbeda, hasilkan "warna1+warna2".
  if (!out || outSize == 0)
    return;
  out[0] = '\0';

  const int r = 2;
  const int d = 4; // offset sampel dari centroid
  ColorId samples[5];
  samples[0] = sample_patch_color(fb, cx, cy, r);
  samples[1] = sample_patch_color(fb, cx, cy - d, r); // atas
  samples[2] = sample_patch_color(fb, cx, cy + d, r); // bawah
  samples[3] = sample_patch_color(fb, cx - d, cy, r); // kiri
  samples[4] = sample_patch_color(fb, cx + d, cy, r); // kanan

  // Hitung frekuensi warna (kecuali UNKNOWN)
  uint8_t freq[C_COUNT] = {0};
  int total = 0;
  for (int i = 0; i < 5; i++)
  {
    if (samples[i] < C_COUNT && samples[i] != C_UNKNOWN)
    {
      freq[samples[i]]++;
      total++;
    }
  }

  if (total == 0)
  {
    snprintf(out, outSize, "%s", COLOR_NAMES[C_UNKNOWN]);
    return;
  }

  // Cari warna dominan pertama dan kedua
  int first = -1;
  int second = -1;
  for (int i = 0; i < C_COUNT; i++)
  {
    if (freq[i] == 0)
      continue;
    if (first < 0 || freq[i] > freq[first])
    {
      second = first;
      first = i;
    }
    else if (second < 0 || freq[i] > freq[second])
    {
      second = i;
    }
  }

  if (first < 0)
  {
    snprintf(out, outSize, "%s", COLOR_NAMES[C_UNKNOWN]);
    return;
  }

  // Anggap dua warna hanya jika warna kedua cukup kuat (bukan noise sampling)
  if (second >= 0 && freq[second] >= 2)
  {
    ColorId a = (ColorId)first;
    ColorId b = (ColorId)second;
    if ((int)a > (int)b)
    {
      ColorId t = a;
      a = b;
      b = t;
    }
    make_color_label(a, b, out, outSize);
  }
  else
  {
    make_color_label((ColorId)first, C_UNKNOWN, out, outSize);
  }
}

static void classify_shape(const Blob &b, int aRef, char *out, size_t outSize)
{
  if (!out || outSize == 0)
    return;
  out[0] = '\0';

  const float w = (float)(b.maxx - b.minx + 1);
  const float h = (float)(b.maxy - b.miny + 1);
  const float longSide = w > h ? w : h;
  const float shortSide = w > h ? h : w;
  const float aspect = (shortSide > 0.0f) ? (longSide / shortSide) : 99.0f;
  const float bboxArea = w * h;
  const float extent = (bboxArea > 0.0f) ? ((float)b.area / bboxArea) : 0.0f;
  const float perim = b.perimeter > 0 ? (float)b.perimeter : 1.0f;
  // Circularity (4*pi*A/P^2). Dengan perimeter grid, bulatan kecil bisa >1.0.
  const float circ = (4.0f * 3.1415926f * (float)b.area) / (perim * perim);

  // Ukuran relatif HANYA dipakai untuk membedakan tablet vs pil, bukan untuk membuang objek.
  // Blob sudah melewati filter minArea di count_core, jadi pil kecil tetap sah dihitung.
  const float areaRatio = (aRef > 0) ? ((float)b.area / (float)aRef) : 1.0f;
  const float solidity = b.solidity; // area / luas convex hull

  // Solidity rendah menandakan blob tipis/lengkung (mask belum utuh) -> bukan obat utuh.
  // Ini mencegah lengkung "(" terbaca sebagai kapsul.
  if (solidity > 0.0f && solidity < 0.55f)
  {
    snprintf(out, outSize, "bukan");
    return;
  }

  // - kapsul: lonjong kuat DAN padat
  // - tablet: bulat/oval, utuh, ukuran mendekati acuan
  // - pil: bulat/lonjong sedang, boleh lebih kecil dari acuan
  // - butiran: sangat kecil DAN bentuknya tidak menyerupai obat
  // - bukan: bentuk menyimpang
  if (aspect >= 1.80f && solidity >= 0.65f && extent >= 0.45f && circ >= 0.25f && circ <= 0.95f)
  {
    snprintf(out, outSize, "kapsul");
    return;
  }

  if (aspect <= 1.35f)
  {
    if (circ >= 0.72f && extent >= 0.62f && solidity >= 0.75f && areaRatio >= 0.75f)
      snprintf(out, outSize, "tablet");
    else if (circ >= 0.45f && extent >= 0.45f && solidity >= 0.60f)
      snprintf(out, outSize, "pil");
    else if (areaRatio < 0.40f && (circ < 0.45f || extent < 0.45f))
      snprintf(out, outSize, "butiran");
    else
      snprintf(out, outSize, "bukan");
    return;
  }

  if (aspect <= 1.80f)
  {
    if (circ >= 0.45f && extent >= 0.50f && solidity >= 0.60f)
      snprintf(out, outSize, "pil");
    else if (areaRatio < 0.40f)
      snprintf(out, outSize, "butiran");
    else
      snprintf(out, outSize, "bukan");
    return;
  }

  snprintf(out, outSize, "bukan");
}

// pts: centroid blob dalam koordinat frame. nBlobs: jumlah blob terfilter. maskOut (opsional): buffer w*h hasil segmentasi.
static int count_pills(const camera_fb_t *fb, Pt *pts, int maxPts, const CountParams &p,
                       int *nBlobs = NULL, uint8_t *maskOut = NULL, ColorCountMap *colorCounts = NULL, ColorCountMap *shapeCounts = NULL)
{
  static Pt internalPts[MAX_BLOBS];
  int x0, y0, w, h;
  if (nBlobs)
    *nBlobs = 0;
  color_count_reset(colorCounts);
  color_count_reset(shapeCounts);
  if (!roi_rect(fb, &x0, &y0, &w, &h))
    return -1;

  const size_t roiTotal = (size_t)w * h;
  uint8_t *gray = (uint8_t *)buf_alloc(roiTotal);
  uint8_t *colorMask = (uint8_t *)buf_alloc(roiTotal);
  if (!gray || !colorMask)
  {
    free(gray);
    free(colorMask);
    Serial.println("count_pills: out of memory");
    return -1;
  }
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      size_t i = (size_t)y * w + x;
      gray[i] = pixel_gray(fb, x0 + x, y0 + y);
      colorMask[i] = pixel_is_pill_color(fb, x0 + x, y0 + y, p.satMin) ? 1 : 0;
    }
  }

  // Selalu kumpulkan centroid blob agar warna bisa dihitung meski caller tidak minta pts.
  Pt *outPts = pts ? pts : internalPts;
  int outMax = pts ? maxPts : MAX_BLOBS;

  int nb = 0;
  int count = count_core(gray, w, h, p, colorMask, outPts, outMax, maskOut, &nb);
  free(gray);
  free(colorMask);
  if (count < 0)
  {
    Serial.println("count_pills: out of memory");
    return -1;
  }

  int nStored = nb < outMax ? nb : outMax;
  for (int i = 0; i < nStored; i++)
  {
    outPts[i].x += x0;
    outPts[i].y += y0;
    if (outPts[i].shape[0] == '\0')
      strncpy(outPts[i].shape, "unknown", sizeof(outPts[i].shape) - 1);

    // Objek bukan obat tidak ikut dihitung, tidak masuk rekap warna/bentuk.
    if (outPts[i].n == 0 || !shape_is_counted(outPts[i].shape))
    {
      strncpy(outPts[i].color, "unknown", sizeof(outPts[i].color) - 1);
      outPts[i].color[sizeof(outPts[i].color) - 1] = '\0';
      continue;
    }

    sample_blob_color_label(fb, outPts[i].x, outPts[i].y, outPts[i].color, sizeof(outPts[i].color));
    if (colorCounts)
    {
      // Gunakan estimasi jumlah pil pada blob (n) agar blob nempel tetap terhitung per warna.
      color_count_add(colorCounts, outPts[i].color, outPts[i].n);
    }
    if (shapeCounts)
    {
      color_count_add(shapeCounts, outPts[i].shape, outPts[i].n);
    }
  }

  if (nBlobs)
    *nBlobs = nb;
  Serial.printf("count=%d (blob=%d, fg=%d, delta=%d, bg=%d, min=%d, max=%d, as=%d, open=%d)\n",
                count, nb, p.fgLight ? 1 : 0, p.delta, p.bgWin, p.minArea, p.maxArea, p.aSingle, p.openIters);
  if (colorCounts && colorCounts->n > 0)
  {
    Serial.print("colors:");
    for (int i = 0; i < colorCounts->n; i++)
    {
      Serial.printf(" %s=%u", colorCounts->items[i].name, (unsigned)colorCounts->items[i].count);
    }
    Serial.println();
  }
  if (shapeCounts && shapeCounts->n > 0)
  {
    Serial.print("shapes:");
    for (int i = 0; i < shapeCounts->n; i++)
    {
      Serial.printf(" %s=%u", shapeCounts->items[i].name, (unsigned)shapeCounts->items[i].count);
    }
    Serial.println();
  }
  return count;
}

// Halaman web sederhana untuk menampilkan stream
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Penghitung Pil</title>
  <style>
    :root {
      --bg: #111111;
      --surface: #191919;
      --surface-2: #1f1f1f;
      --border: rgba(255,255,255,0.08);
      --text: #f2f2f2;
      --text-2: #b5b5b5;
      --text-3: #7a7a7a;
      --accent: #6bbf7a;
      --accent-soft: rgba(107,191,122,0.14);
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 16px;
      background: var(--bg);
      color: var(--text);
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
      font-size: 14px;
      line-height: 1.4;
    }
    .wrap { max-width: 560px; margin: 0 auto; }
    .header { margin-bottom: 16px; }
    .eyebrow { margin: 0 0 4px; font-size: 12px; color: var(--text-3); letter-spacing: 0.02em; }
    h1 { margin: 0; font-size: 20px; font-weight: 500; color: var(--text); }
    .card {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 16px;
      padding: 16px;
    }
    .frame {
      position: relative;
      width: 100%;
      line-height: 0;
      border-radius: 10px;
      overflow: hidden;
      background: #000;
    }
    .frame img {
      display: block;
      width: 100%;
      height: auto;
      aspect-ratio: 4 / 3;
      object-fit: contain;
      background: #000;
    }
    /* ROI overlay: sesuaikan dengan ROI_X/Y/W/H di firmware (frame 320x240). */
    .roi {
      position: absolute;
      left: 5%; top: 6.6667%; width: 90%; height: 86.6667%;
      border: 1px solid rgba(107,191,122,0.85);
      box-sizing: border-box;
      pointer-events: none;
    }
    .roi-label {
      position: absolute;
      left: 6px; top: 4px;
      padding: 2px 6px;
      font-size: 11px;
      line-height: 1.2;
      color: #d7f0dc;
      background: rgba(17,17,17,0.55);
      border-radius: 4px;
    }
    .readout {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 16px;
      margin-top: 16px;
      padding: 12px 0;
      border-bottom: 1px solid var(--border);
    }
    .readout-label { margin: 0; font-size: 13px; color: var(--text-2); }
    .readout-value {
      margin: 4px 0 0;
      font-size: 36px;
      line-height: 1;
      font-weight: 500;
      color: var(--accent);
      font-variant-numeric: tabular-nums;
    }
    .readout-meta { margin: 4px 0 0; font-size: 12px; color: var(--text-3); }
    .btn {
      display: inline-flex;
      align-items: center;
      justify-content: center;
      min-height: 44px;
      padding: 10px 16px;
      border: 1px solid transparent;
      border-radius: 10px;
      font: inherit;
      font-size: 14px;
      font-weight: 500;
      text-decoration: none;
      cursor: pointer;
      transition: background-color 120ms ease, border-color 120ms ease, color 120ms ease;
    }
    .btn:focus-visible, .field input:focus-visible {
      outline: 2px solid rgba(107,191,122,0.7);
      outline-offset: 2px;
    }
    .btn-primary {
      min-width: 112px;
      background: #f2f2f2;
      color: #111111;
    }
    .btn-primary:hover { background: #e2e2e2; }
    .btn-secondary {
      background: transparent;
      color: var(--text-2);
      border-color: var(--border);
    }
    .btn-secondary:hover { background: var(--surface-2); color: var(--text); }
    .actions {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
      margin-top: 16px;
    }
    .actions .btn { flex: 1 1 120px; }
    .params { margin-top: 16px; padding-top: 16px; border-top: 1px solid var(--border); }
    .params-title { margin: 0 0 12px; font-size: 12px; color: var(--text-3); }
    .param-grid {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 12px;
    }
    .field { display: flex; flex-direction: column; gap: 4px; min-width: 0; }
    .field label { font-size: 12px; color: var(--text-2); }
    .hint { color: var(--text-3); font-weight: 400; }
    .field input[type="number"] {
      width: 100%;
      min-height: 40px;
      padding: 8px 12px;
      border: 1px solid var(--border);
      border-radius: 8px;
      background: #141414;
      color: var(--text);
      font: inherit;
      font-size: 14px;
    }
    .field-check {
      flex-direction: row;
      align-items: center;
      gap: 8px;
      min-height: 40px;
      padding: 8px 0;
      grid-column: 1 / -1;
    }
    .field-check input { width: 16px; height: 16px; margin: 0; accent-color: var(--accent); }
    .field-check label { font-size: 13px; color: var(--text); }
    .note { margin: 16px 0 0; font-size: 12px; color: var(--text-3); }
    @media (max-width: 420px) {
      body { padding: 12px; }
      .card { padding: 12px; }
      .readout { align-items: flex-start; }
      .readout-value { font-size: 32px; }
      .actions .btn { flex-basis: calc(50% - 4px); }
    }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="header">
      <p class="eyebrow">ESP32-S3 · Kamera tray</p>
      <h1>Penghitung pil</h1>
    </div>
    <div class="card">
      <div class="frame">
        <img id="stream" src="" alt="Tampilan kamera">
        <div class="roi"><span class="roi-label">ROI</span></div>
      </div>

      <div class="readout">
        <div>
          <p class="readout-label">Jumlah pil</p>
          <p class="readout-value" id="count">-</p>
          <p class="readout-meta">Auto-update tiap 2 detik · tombol Hitung tetap bisa dipakai</p>
          <p class="readout-meta" id="colorCounts">Warna: -</p>
          <p class="readout-meta" id="shapeCounts">Bentuk: -</p>
        </div>
        <button id="countBtn" class="btn btn-primary" type="button">Hitung</button>
      </div>

      <div class="actions">
        <button id="refreshBtn" class="btn btn-secondary" type="button">Muat ulang</button>
        <a class="btn btn-secondary" href="/jpg" target="_blank">Ambil foto</a>
        <a class="btn btn-secondary" id="debugLink" href="/debug?fg=0" target="_blank">Debug</a>
        <a class="btn btn-secondary" id="maskLink" href="/mask?fg=0" target="_blank">Mask</a>
        <button id="asAutoBtn" class="btn btn-secondary" type="button">AS Auto</button>
      </div>

      <div class="params">
        <p class="params-title">Parameter</p>
        <div class="param-grid">
          <div class="field field-check">
            <input type="checkbox" id="fg">
            <label for="fg">FG_LIGHT <span class="hint">objek lebih terang</span></label>
          </div>
          <div class="field">
            <label for="delta">DELTA <span class="hint">selisih ambang</span></label>
            <input id="delta" type="number" value="12">
          </div>
          <div class="field">
            <label for="as">A_SINGLE <span class="hint">luas 1 pil</span></label>
            <input id="as" type="number" value="330">
          </div>
          <div class="field">
            <label for="minA">MIN_AREA <span class="hint">abaikan blob kecil</span></label>
            <input id="minA" type="number" value="100">
          </div>
          <div class="field">
            <label for="maxA">MAX_AREA <span class="hint">abaikan blob besar</span></label>
            <input id="maxA" type="number" value="2500">
          </div>
          <div class="field">
            <label for="bg">BG_WIN <span class="hint">jendela latar</span></label>
            <input id="bg" type="number" value="31">
          </div>
          <div class="field">
            <label for="openN">OPEN_ITERS <span class="hint">iterasi opening</span></label>
            <input id="openN" type="number" value="1" min="0" max="3">
          </div>
          <div class="field">
            <label for="frames">frames <span class="hint">median N frame</span></label>
            <input id="frames" type="number" value="3" min="1" max="7">
          </div>
        </div>
      </div>

      <p class="note">Kotak hijau adalah ROI. Mask menggabungkan kecerahan dan warna; objek bukan pil/tablet/kapsul tidak dihitung. Debug warna: /mask?stage=color, mask mentah: /mask?close=0&amp;open=0. Jika gambar tidak muncul, periksa mapping pin kamera.</p>
    </div>
  </div>
  <script>
    // Stream dijalankan di port 81 agar halaman utama tetap responsif.
    const streamUrl = 'http://' + window.location.hostname + ':81/stream';
    const img = document.getElementById('stream');
    img.src = streamUrl;
    function q() {
      const p = new URLSearchParams();
      p.set('fg', document.getElementById('fg').checked ? '1' : '0');
      p.set('delta', document.getElementById('delta').value);
      p.set('as', document.getElementById('as').value);
      p.set('min', document.getElementById('minA').value);
      p.set('max', document.getElementById('maxA').value);
      p.set('bg', document.getElementById('bg').value);
      p.set('open', document.getElementById('openN').value);
      p.set('frames', document.getElementById('frames').value);
      return p.toString();
    }
    function syncLinks() {
      const qs = q();
      document.getElementById('debugLink').href = '/debug?' + qs;
      document.getElementById('maskLink').href = '/mask?' + qs;
    }
    document.getElementById('refreshBtn').addEventListener('click', function () { img.src = streamUrl + '?ts=' + Date.now(); });
    document.getElementById('asAutoBtn').addEventListener('click', function () {
      document.getElementById('as').value = '0';
      syncLinks();
    });
    ['fg','delta','as','minA','maxA','bg','openN','frames'].forEach(id => document.getElementById(id).addEventListener('change', syncLinks));
    syncLinks();
    let countingBusy = false;

    async function updateCount(showLoading) {
      if (countingBusy) return;
      countingBusy = true;
      const el = document.getElementById('count');
      const colorEl = document.getElementById('colorCounts');
      const shapeEl = document.getElementById('shapeCounts');
      if (showLoading) {
        el.textContent = '...';
        colorEl.textContent = 'Warna: ...';
        shapeEl.textContent = 'Bentuk: ...';
      }
      try {
        const r = await fetch('/count.json?' + q());
        const data = await r.json();
        el.textContent = (data && typeof data.total !== 'undefined') ? data.total : '?';
        const colors = (data && data.colors) ? data.colors : {};
        const colorParts = Object.keys(colors).map(k => k + ': ' + colors[k]);
        colorEl.textContent = 'Warna: ' + (colorParts.length ? colorParts.join(', ') : '-');
        const shapes = (data && data.shapes) ? data.shapes : {};
        const shapeParts = Object.keys(shapes).map(k => k + ': ' + shapes[k]);
        shapeEl.textContent = 'Bentuk: ' + (shapeParts.length ? shapeParts.join(', ') : '-');
      } catch (e) {
        try {
          el.textContent = await fetch('/count?' + q()).then(r => r.text());
          colorEl.textContent = 'Warna: -';
          shapeEl.textContent = 'Bentuk: -';
        } catch (_) {
          el.textContent = 'err';
          colorEl.textContent = 'Warna: err';
          shapeEl.textContent = 'Bentuk: err';
        }
      } finally {
        countingBusy = false;
      }
    }

    // Tombol tetap bisa dipakai kapan saja.
    document.getElementById('countBtn').addEventListener('click', function () {
      updateCount(true);
    });

    // Auto-update ringan: hitung tiap 2 detik, tidak menyentuh loop stream.
    // Jeda dipakai supaya ESP32 tidak kebanjiran request. Saat tab tidak aktif, skip.
    const AUTO_INTERVAL_MS = 2000;
    function scheduleAutoCount() {
      setTimeout(async function () {
        if (document.visibilityState === 'visible') {
          await updateCount(false);
        }
        scheduleAutoCount();
      }, AUTO_INTERVAL_MS);
    }
    scheduleAutoCount();
  </script>
</body>
</html>
)rawliteral";

static esp_err_t index_handler(httpd_req_t *req)
{
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t jpg_handler(httpd_req_t *req)
{
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;
  bool converted = frame2jpg(fb, 12, &jpg_buf, &jpg_len);
  esp_camera_fb_return(fb);
  if (!converted)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  esp_err_t res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);
  free(jpg_buf);
  return res;
}

static int median_int(int *v, int n)
{
  for (int i = 1; i < n; i++)
  {
    int x = v[i], j = i - 1;
    while (j >= 0 && v[j] > x)
    {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = x;
  }
  return v[n / 2];
}

static esp_err_t count_handler(httpd_req_t *req)
{
  // Endpoint lama (teks jumlah total) tetap dipertahankan agar kompatibel.
  CountParams p = get_params(req);
  int frames = get_query_int(req, "frames", 1);
  if (frames < 1)
    frames = 1;
  if (frames > 7)
    frames = 7;

  int vals[7];
  int got = 0;
  for (int i = 0; i < frames; i++)
  {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb)
    {
      vTaskDelay(pdMS_TO_TICKS(30));
      continue;
    }
    int n = count_pills(fb, NULL, 0, p);
    esp_camera_fb_return(fb);
    if (n >= 0)
      vals[got++] = n;
    if (frames > 1)
      vTaskDelay(pdMS_TO_TICKS(60)); // jeda kecil antar frame
  }

  int result = (got > 0) ? median_int(vals, got) : -1;
  Serial.printf("median=%d from %d/%d frames\n", result, got, frames);

  char buf[16];
  snprintf(buf, sizeof(buf), "%d", result);

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t count_json_handler(httpd_req_t *req)
{
  CountParams p = get_params(req);
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  ColorCountMap colorCounts;
  ColorCountMap shapeCounts;
  color_count_reset(&colorCounts);
  color_count_reset(&shapeCounts);
  int n = count_pills(fb, NULL, 0, p, NULL, NULL, &colorCounts, &shapeCounts);
  esp_camera_fb_return(fb);
  if (n < 0)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  char buf[896];
  int off = snprintf(buf, sizeof(buf), "{\"total\":%d,\"colors\":{", n);
  bool first = true;
  for (int i = 0; i < colorCounts.n; i++)
  {
    if (colorCounts.items[i].count == 0)
      continue;
    off += snprintf(buf + off, sizeof(buf) - off, "%s\"%s\":%u",
                    first ? "" : ",", colorCounts.items[i].name, (unsigned)colorCounts.items[i].count);
    if (off >= (int)sizeof(buf) - 48)
      break;
    first = false;
  }
  if (off < (int)sizeof(buf) - 2)
    off += snprintf(buf + off, sizeof(buf) - off, "},\"shapes\":{");
  first = true;
  for (int i = 0; i < shapeCounts.n; i++)
  {
    if (shapeCounts.items[i].count == 0)
      continue;
    off += snprintf(buf + off, sizeof(buf) - off, "%s\"%s\":%u",
                    first ? "" : ",", shapeCounts.items[i].name, (unsigned)shapeCounts.items[i].count);
    if (off >= (int)sizeof(buf) - 16)
      break;
    first = false;
  }
  if (off < (int)sizeof(buf) - 2)
  {
    snprintf(buf + off, sizeof(buf) - off, "}}");
  }
  else
  {
    // buffer hampir penuh; tutup JSON secara aman
    buf[sizeof(buf) - 3] = '}';
    buf[sizeof(buf) - 2] = '}';
    buf[sizeof(buf) - 1] = '\0';
  }

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t mask_handler(httpd_req_t *req)
{
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  int x0, y0, w, h;
  if (!roi_rect(fb, &x0, &y0, &w, &h))
  {
    esp_camera_fb_return(fb);
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  uint8_t *mask = (uint8_t *)buf_alloc((size_t)w * h);
  CountParams p = get_params(req);

  // ?stage=color menampilkan mask warna mentah (tanpa kecerahan/morfologi).
  bool colorStage = false;
  char qs[128];
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK)
  {
    char val[16];
    if (httpd_query_key_value(qs, "stage", val, sizeof(val)) == ESP_OK &&
        strcmp(val, "color") == 0)
      colorStage = true;
  }

  int n = 0;
  if (mask)
  {
    if (colorStage)
    {
      for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
          mask[(size_t)y * w + x] =
              pixel_is_pill_color(fb, x0 + x, y0 + y, p.satMin) ? 255 : 0;
    }
    else
    {
      n = count_pills(fb, NULL, 0, p, NULL, mask);
    }
  }
  else
  {
    n = -1;
  }
  esp_camera_fb_return(fb);
  if (!mask || n < 0)
  {
    free(mask);
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;
  bool converted = fmt2jpg(mask, (size_t)w * h, w, h, PIXFORMAT_GRAYSCALE, 80, &jpg_buf, &jpg_len);
  free(mask);
  if (!converted)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);
  free(jpg_buf);
  return res;
}

static esp_err_t debug_handler(httpd_req_t *req)
{
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  Pt pts[100];
  CountParams p = get_params(req);
  int nb = 0;
  int n = count_pills(fb, pts, 100, p, &nb);
  int drawN = nb < 100 ? nb : 100;
  for (int i = 0; i < drawN; i++)
  {
    if (pts[i].n == 0)
      continue; // objek bukan pil/tablet/kapsul
    draw_dot(fb, pts[i].x, pts[i].y);
  }

  uint8_t *jpg_buf = NULL;
  size_t jpg_len = 0;
  bool converted = frame2jpg(fb, 12, &jpg_buf, &jpg_len);
  esp_camera_fb_return(fb);
  if (!converted)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  char disp[48];
  snprintf(disp, sizeof(disp), "inline; filename=debug-%d.jpg", n);
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", disp);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  esp_err_t res = httpd_resp_send(req, (const char *)jpg_buf, jpg_len);
  free(jpg_buf);
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req)
{
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char part_buf[96];

  static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
  static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
  static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

  res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
  {
    return res;
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  while (true)
  {
    fb = esp_camera_fb_get();
    if (!fb)
    {
      Serial.println("Camera capture failed");
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    uint8_t *jpg_buf = NULL;
    size_t jpg_len = 0;
    bool converted = frame2jpg(fb, 12, &jpg_buf, &jpg_len);
    esp_camera_fb_return(fb);
    fb = NULL;
    if (!converted)
    {
      Serial.println("JPEG conversion failed");
      continue;
    }

    size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, jpg_len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK)
    {
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK)
    {
      res = httpd_resp_send_chunk(req, (const char *)jpg_buf, jpg_len);
    }

    free(jpg_buf);

    if (res != ESP_OK)
    {
      // Client disconnected atau error
      break;
    }

    // Beri sedikit jeda agar task WiFi/HTTP lebih stabil dan beban CPU/WiFi turun.
    // Naikkan (20-50 ms) untuk lebih ringan, turunkan (0-10 ms) untuk lebih responsif.
    vTaskDelay(pdMS_TO_TICKS(30));
  }

  return res;
}

static void startCameraServer()
{
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 8;
  config.stack_size = 8192; // count_pills dipanggil dari handler HTTP; default 4096 terlalu mepet

  httpd_uri_t index_uri = {
      .uri = "/",
      .method = HTTP_GET,
      .handler = index_handler,
      .user_ctx = NULL};

  httpd_uri_t jpg_uri = {
      .uri = "/jpg",
      .method = HTTP_GET,
      .handler = jpg_handler,
      .user_ctx = NULL};

  httpd_uri_t count_uri = {
      .uri = "/count",
      .method = HTTP_GET,
      .handler = count_handler,
      .user_ctx = NULL};

  httpd_uri_t count_json_uri = {
      .uri = "/count.json",
      .method = HTTP_GET,
      .handler = count_json_handler,
      .user_ctx = NULL};

  httpd_uri_t mask_uri = {
      .uri = "/mask",
      .method = HTTP_GET,
      .handler = mask_handler,
      .user_ctx = NULL};

  httpd_uri_t debug_uri = {
      .uri = "/debug",
      .method = HTTP_GET,
      .handler = debug_handler,
      .user_ctx = NULL};

  httpd_uri_t stream_uri = {
      .uri = "/stream",
      .method = HTTP_GET,
      .handler = stream_handler,
      .user_ctx = NULL};

  Serial.printf("Starting web server on port: %d\n", config.server_port);
  if (httpd_start(&camera_httpd, &config) == ESP_OK)
  {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &jpg_uri);
    httpd_register_uri_handler(camera_httpd, &count_uri);
    httpd_register_uri_handler(camera_httpd, &count_json_uri);
    httpd_register_uri_handler(camera_httpd, &debug_uri);
    httpd_register_uri_handler(camera_httpd, &mask_uri);
  }
  else
  {
    Serial.println("Failed to start camera HTTP server");
  }

  // Server terpisah untuk stream agar halaman utama tetap responsif
  httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
  stream_config.server_port = 81;
  stream_config.ctrl_port = 32769;
  stream_config.max_uri_handlers = 2;

  httpd_uri_t stream81_uri = {
      .uri = "/stream",
      .method = HTTP_GET,
      .handler = stream_handler,
      .user_ctx = NULL};

  Serial.printf("Starting stream server on port: %d\n", stream_config.server_port);
  if (httpd_start(&stream_httpd, &stream_config) == ESP_OK)
  {
    httpd_register_uri_handler(stream_httpd, &stream81_uri);
  }
  else
  {
    Serial.println("Failed to start stream HTTP server");
  }
}

static bool initCamera()
{
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  // RGB565: frame mentah (matriks piksel) supaya bisa diproses untuk /count.
  // Stream/JPG dikonversi ke JPEG saat dikirim.
  config.pixel_format = PIXFORMAT_RGB565;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound())
  {
    // Preset ringan: prioritas bandwidth/CPU rendah dan stream lebih lancar.
    // Urutan resolusi (ringan -> berat): QQVGA(160x120) < QVGA(320x240) < VGA(640x480)
    config.frame_size = FRAMESIZE_QVGA; // 320x240. Nilai asli: FRAMESIZE_QQVGA (160x120).
    config.jpeg_quality = 12;           // kualitas konversi JPEG (frame2jpg), 0-63 lebih kecil = lebih bagus
    config.fb_count = 1;                // 1 buffer = lebih hemat RAM; ubah ke 2 jika ingin lebih smooth
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;
  }
  else
  {
    config.frame_size = FRAMESIZE_QVGA; // 320x240. Nilai asli: FRAMESIZE_QQVGA (160x120).
    config.jpeg_quality = 20;           // kompresi lebih tinggi agar lebih ringan
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK)
  {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s)
  {
    // Penyesuaian awal yang umum; bisa diubah sesuai kebutuhan
    s->set_brightness(s, 0);     // -2 to 2
    s->set_contrast(s, 0);       // -2 to 2
    s->set_saturation(s, 1);     // naikkan sedikit agar klasifikasi warna pil lebih jelas
    s->set_special_effect(s, 0); // 0 = no effect
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_wb_mode(s, 0);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_ae_level(s, 0);
    s->set_gain_ctrl(s, 1);
    s->set_lenc(s, 1); // lens correction
    s->set_bpc(s, 0);  // black pixel correction (matikan untuk lebih ringan)
    s->set_wpc(s, 1);  // white pixel correction
    s->set_raw_gma(s, 1);
    s->set_dcw(s, 1); // downsize enable (berguna saat resolusi kecil)
#if LOCK_CAMERA
    // Kunci eksposur/gain/white-balance supaya kontras pil stabil antar-frame.
    // Penting: jangan pakai angka tebakan; setel sambil lihat /jpg atau /mask sampai latar stabil.
    // Kunci semua bersama-sama (exposure, aec2, gain, WB/AWB) agar kontras tidak berubah antar-frame.
    s->set_exposure_ctrl(s, 0);
    s->set_aec2(s, 0);
    s->set_aec_value(s, 300); // 0-1200 (contoh awal, harus dikalibrasi)
    s->set_gain_ctrl(s, 0);
    s->set_agc_gain(s, 5); // 0-30 (contoh awal, harus dikalibrasi)
    s->set_whitebal(s, 0);
    s->set_awb_gain(s, 0);
#endif
  }

  Serial.println("Camera initialized");
  return true;
}

void setup()
{
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(1000);

  Serial.println();
  Serial.println("Booting ESP32-S3 CAM...");

  if (!initCamera())
  {
    Serial.println("Camera init failed. Periksa mapping pin kamera dan power supply.");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to WiFi");
  unsigned long startAttempt = millis();
  const unsigned long timeoutMs = 20000;
  while (WiFi.status() != WL_CONNECTED && (millis() - startAttempt) < timeoutMs)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED)
  {
    Serial.println("WiFi connection failed.");
    Serial.println("Periksa SSID/password, lalu reset board.");
    return;
  }

  Serial.println("WiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  startCameraServer();

  Serial.println();
  Serial.println("Camera ready!");
  Serial.print("Buka halaman: http://");
  Serial.println(WiFi.localIP());
  Serial.print("Stream langsung: http://");
  Serial.print(WiFi.localIP());
  Serial.println(":81/stream");
  Serial.print("Snapshot JPG: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/jpg");
  Serial.print("Hitung pil: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/count");
  Serial.print("Hitung pil (JSON+warna): http://");
  Serial.print(WiFi.localIP());
  Serial.println("/count.json");
  Serial.print("Mask: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/mask");
  Serial.print("Debug (dot): http://");
  Serial.print(WiFi.localIP());
  Serial.println("/debug");
}

void loop()
{
  // Semua ditangani oleh web server (task internal). Loop dibiarkan idle.
  delay(10000);
}