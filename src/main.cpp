#include <Arduino.h>
#include <WiFi.h>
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
  char buf[128]; // samakan dengan get_query_int: query UI lengkap ~59 byte, sisa headroom kecil di 64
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
}; // n = estimasi jumlah pil pada blob ini

static const int BG_WIN = 31;     // jendela rata-rata latar lokal (piksel, ganjil). >= 3x diameter pil
static const int DELTA = 12;      // selisih minimal (0-255) antara piksel dan latar lokal agar dianggap pil
static const int MIN_AREA = 100;  // blob lebih kecil dari ini = noise (untuk pil/switch; turunkan untuk butir kecil)
static const int MAX_AREA = 2500; // blob lebih besar dari ini = bukan pil (tangan/tepi tray) -> diabaikan
static const int A_SINGLE = 330;  // luas 1 pil (piksel). 0 = otomatis (median luas blob). Sampel switch ~303-355px.
static const int OPEN_ITERS = 1;  // jumlah iterasi opening 3x3 untuk bersihkan noise / pisah sentuhan tipis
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
  return p;
}

struct Blob
{
  uint32_t area;
  uint16_t cx, cy;
};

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

// gray: buffer grayscale ROI ukuran w*h. maskOut (opsional, w*h): 255 = foreground hasil segmentasi.
static int count_core(const uint8_t *gray, int w, int h, const CountParams &p,
                      Pt *pts, int maxPts, uint8_t *maskOut, int *nBlobsOut)
{
  const size_t total = (size_t)w * h;
  uint32_t *integ = (uint32_t *)buf_alloc((size_t)(w + 1) * (h + 1) * sizeof(uint32_t));
  uint8_t *mask = (uint8_t *)buf_alloc(total);
  uint8_t *tmp = (uint8_t *)buf_alloc(total);
  uint32_t *stack = (uint32_t *)buf_alloc(total * sizeof(uint32_t));
  if (!integ || !mask || !tmp || !stack)
  {
    free(integ);
    free(mask);
    free(tmp);
    free(stack);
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
      mask[(size_t)y * w + x] = diff > p.delta ? 1 : 0;
    }
  }

  // 3) opening 3x3 silang (erosi lalu dilasi): hapus bintik & pisahkan butir yang menempel tipis
  // Bisa diulang (openIters) lewat UI untuk kondisi noise/menempel.
  for (int it = 0; it < p.openIters; it++)
  {
    // erosi
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++)
      {
        size_t i = (size_t)y * w + x;
        if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
        {
          tmp[i] = 0;
          continue;
        }
        bool v = mask[i] && mask[i - 1] && mask[i + 1] && mask[i - w] && mask[i + w];
        tmp[i] = v ? 1 : 0;
      }
    // dilasi
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++)
      {
        size_t i = (size_t)y * w + x;
        bool v = tmp[i] ||
                 (x > 0 && tmp[i - 1]) || (x < w - 1 && tmp[i + 1]) ||
                 (y > 0 && tmp[i - w]) || (y < h - 1 && tmp[i + w]);
        mask[i] = v ? 1 : 0;
      }
  }
  if (maskOut)
    for (size_t i = 0; i < total; i++)
      maskOut[i] = mask[i] ? 255 : 0;

  // 4) connected components (4-tetangga), kumpulkan luas + centroid
  static Blob blobs[MAX_BLOBS];
  int nb = 0;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
    {
      size_t start = (size_t)y * w + x;
      if (!mask[start])
        continue;
      uint32_t area = 0, sx = 0, sy = 0;
      int sp = 0;
      stack[sp++] = (uint32_t)start;
      mask[start] = 0;
      while (sp > 0)
      {
        uint32_t cur = stack[--sp];
        int cx = cur % w, cy = cur / w;
        area++;
        sx += cx;
        sy += cy;
        if (cx + 1 < w && mask[cur + 1])
        {
          mask[cur + 1] = 0;
          stack[sp++] = cur + 1;
        }
        if (cx > 0 && mask[cur - 1])
        {
          mask[cur - 1] = 0;
          stack[sp++] = cur - 1;
        }
        if (cy + 1 < h && mask[cur + w])
        {
          mask[cur + w] = 0;
          stack[sp++] = cur + w;
        }
        if (cy > 0 && mask[cur - w])
        {
          mask[cur - w] = 0;
          stack[sp++] = cur - w;
        }
      }
      if (area < (uint32_t)p.minArea || area > (uint32_t)p.maxArea)
        continue;
      if (nb < MAX_BLOBS)
      {
        blobs[nb].area = area;
        blobs[nb].cx = (uint16_t)(sx / area);
        blobs[nb].cy = (uint16_t)(sy / area);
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
  Serial.printf("aRef=%d (as=%d)\n", aRef, p.aSingle);

  // 6) jumlah = sum round(area / aRef), minimal 1 per blob
  int count = 0;
  for (int i = 0; i < nb; i++)
  {
    int n = (int)((blobs[i].area + (uint32_t)aRef / 2) / (uint32_t)aRef);
    if (n < 1)
      n = 1;
    count += n;
    if (pts && i < maxPts)
    {
      pts[i].x = blobs[i].cx;
      pts[i].y = blobs[i].cy;
      pts[i].n = (uint16_t)n;
    }
  }
  if (nBlobsOut)
    *nBlobsOut = nb; // total blob terfilter (bukan hanya yang tersimpan ke pts)

  free(integ);
  free(mask);
  free(tmp);
  free(stack);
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

// pts: centroid blob dalam koordinat frame. nBlobs: jumlah blob terfilter. maskOut (opsional): buffer w*h hasil segmentasi.
static int count_pills(const camera_fb_t *fb, Pt *pts, int maxPts, const CountParams &p,
                       int *nBlobs = NULL, uint8_t *maskOut = NULL)
{
  int x0, y0, w, h;
  if (nBlobs)
    *nBlobs = 0;
  if (!roi_rect(fb, &x0, &y0, &w, &h))
    return -1;

  uint8_t *gray = (uint8_t *)buf_alloc((size_t)w * h);
  if (!gray)
  {
    Serial.println("count_pills: out of memory");
    return -1;
  }
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      gray[(size_t)y * w + x] = pixel_gray(fb, x0 + x, y0 + y);

  int nb = 0;
  int count = count_core(gray, w, h, p, pts, maxPts, maskOut, &nb);
  free(gray);
  if (count < 0)
  {
    Serial.println("count_pills: out of memory");
    return -1;
  }
  int drawN = nb < maxPts ? nb : maxPts;
  for (int i = 0; i < drawN; i++)
  {
    pts[i].x += x0;
    pts[i].y += y0;
  }
  if (nBlobs)
    *nBlobs = nb;
  Serial.printf("count=%d (blob=%d, fg=%d, delta=%d, bg=%d, min=%d, max=%d, as=%d, open=%d)\n",
                count, nb, p.fgLight ? 1 : 0, p.delta, p.bgWin, p.minArea, p.maxArea, p.aSingle, p.openIters);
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
          <p class="readout-meta">Hasil median dari frame yang dipilih</p>
        </div>
        <button id="countBtn" class="btn btn-primary" type="button">Hitung</button>
      </div>

      <div class="actions">
        <button id="refreshBtn" class="btn btn-secondary" type="button">Muat ulang</button>
        <a class="btn btn-secondary" href="/jpg" target="_blank">Ambil foto</a>
        <a class="btn btn-secondary" id="debugLink" href="/debug?fg=0" target="_blank">Debug</a>
        <a class="btn btn-secondary" id="maskLink" href="/mask?fg=0" target="_blank">Mask</a>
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
            <label for="as">A_SINGLE <span class="hint">luas 1 pil · 0 = auto</span></label>
            <input id="as" type="number" value="330">
            <button id="asAutoBtn" class="btn btn-secondary" type="button">Auto</button>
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

      <p class="note">Kotak hijau adalah ROI. Jika gambar tidak muncul, periksa mapping pin kamera.</p>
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
    document.getElementById('countBtn').addEventListener('click', async function () {
      const el = document.getElementById('count');
      el.textContent = '...';
      try { el.textContent = await fetch('/count?' + q()).then(r => r.text()); }
      catch (e) { el.textContent = 'err'; }
    });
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
  int n = mask ? count_pills(fb, NULL, 0, p, NULL, mask) : -1;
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
    s->set_saturation(s, -1);    // sedikit turun agar ukuran JPEG cenderung lebih kecil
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
