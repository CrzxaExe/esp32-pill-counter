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
const char *WIFI_SSID = "TATA";
const char *WIFI_PASS = "Rahasia1234.";
// const char *WIFI_SSID = "Crzx";
// const char *WIFI_PASS = "CrzxaExe3";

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
// Frame: QVGA 320x240 (nilai asli QQVGA 160x120). Sesuaikan ROI/area setelah ganti resolusi.
static const int ROI_X = 16;      // batas kiri tray (piksel), dari 0
static const int ROI_Y = 16;      // batas atas tray
static const int ROI_W = 288;     // lebar ROI (0 = sampai tepi frame)
static const int ROI_H = 208;     // tinggi ROI (0 = sampai tepi frame)
static const uint8_t THRESH = 160; // ambang 0-255
static const bool FG_LIGHT = true;  // true: pil lebih terang dari tray. false: pil lebih gelap.
static const int MIN_AREA = 60;    // luas minimum blob (piksel) agar dihitung (awal QQVGA: 15)
static const int MAX_AREA = 16000; // luas maksimum blob (piksel) (awal QQVGA: 4000)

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

struct Pt { uint16_t x; uint16_t y; };

static void draw_dot(camera_fb_t *fb, int x, int y)
{
  // Dot merah 5x5 di buffer RGB565.
  for (int dy = -2; dy <= 2; dy++)
  {
    for (int dx = -2; dx <= 2; dx++)
    {
      int px = x + dx;
      int py = y + dy;
      if (px < 0 || py < 0 || px >= (int)fb->width || py >= (int)fb->height) continue;
      size_t i = ((size_t)py * fb->width + px) * 2;
      fb->buf[i] = 0xF8;     // RGB565 red (max)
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

static int count_pills(const camera_fb_t *fb, Pt *pts, int maxPts, bool fgLight)
{
  int x0 = ROI_X;
  int y0 = ROI_Y;
  int w = (ROI_W > 0) ? ROI_W : ((int)fb->width - x0);
  int h = (ROI_H > 0) ? ROI_H : ((int)fb->height - y0);
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x0 + w > (int)fb->width) w = (int)fb->width - x0;
  if (y0 + h > (int)fb->height) h = (int)fb->height - y0;
  if (w <= 0 || h <= 0) return -1;

  int total = w * h;
  uint8_t *vis = (uint8_t *)calloc((total + 7) / 8, 1);
  uint32_t *stack = (uint32_t *)malloc(total * sizeof(uint32_t)); // uint32_t agar aman untuk QVGA (76800 px)
  if (!vis || !stack)
  {
    free(vis);
    free(stack);
    Serial.println("count_pills: out of memory");
    return -1;
  }

  int count = 0;
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      int idx = y * w + x;
      if (vis[idx >> 3] & (1 << (idx & 7))) continue;

      uint8_t g = pixel_gray(fb, x0 + x, y0 + y);
      bool fg = fgLight ? (g >= THRESH) : (g <= THRESH);
      if (!fg) continue;

      // Flood-fill (4-neighborhood) untuk hitung luas blob.
      int area = 0;
      int sumX = 0;
      int sumY = 0;
      int sp = 0;
      stack[sp++] = idx;
      vis[idx >> 3] |= (1 << (idx & 7));
      while (sp > 0)
      {
        int cur = stack[--sp];
        area++;
        int cx = cur % w;
        int cy = cur / w;
        sumX += cx;
        sumY += cy;
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; k++)
        {
          int nx = cx + dx[k];
          int ny = cy + dy[k];
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          int nidx = ny * w + nx;
          if (vis[nidx >> 3] & (1 << (nidx & 7))) continue;
          uint8_t ng = pixel_gray(fb, x0 + nx, y0 + ny);
          bool nfg = fgLight ? (ng >= THRESH) : (ng <= THRESH);
          if (!nfg) continue;
          vis[nidx >> 3] |= (1 << (nidx & 7));
          stack[sp++] = nidx;
        }
      }

      if (area >= MIN_AREA && area <= MAX_AREA)
      {
        int cxp = x0 + (sumX / area);
        int cyp = y0 + (sumY / area);
        if (pts && count < maxPts)
        {
          pts[count].x = (uint16_t)cxp;
          pts[count].y = (uint16_t)cyp;
        }
        count++;
        Serial.printf("blob: area=%d start=(%d,%d)\n", area, x0 + x, y0 + y);
      }
      else
      {
        // skip blob = blob terdeteksi tapi tidak dihitung (area di luar MIN_AREA..MAX_AREA, biasanya noise/background).
        Serial.printf("skip blob: area=%d\n", area);
      }
    }
  }

  free(vis);
  free(stack);
  Serial.printf("count=%d\n", count);
  return count;
}

// Halaman web sederhana untuk menampilkan stream
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-S3 CAM</title>
  <style>
    body { font-family: Arial, sans-serif; background: #111; color: #eee; margin: 0; padding: 24px; text-align: center; }
    h1 { margin: 0 0 16px; font-size: 24px; }
    .card { display: inline-block; background: #1c1c1c; padding: 16px; border-radius: 10px; box-shadow: 0 2px 10px rgba(0,0,0,0.4); max-width: 100%; }
    .frame { position: relative; display: inline-block; line-height: 0; }
    img { max-width: 100%; height: auto; border-radius: 6px; background: #000; display: block; min-width: 320px; min-height: 240px; }
    /* ROI overlay: sesuaikan dengan ROI_X/Y/W/H di firmware (frame 160x120). */
    .roi { position: absolute; left: 5%; top: 6.6667%; width: 90%; height: 86.6667%; border: 2px solid #00ff5a; box-sizing: border-box; pointer-events: none; }
    .roi-label { position: absolute; left: 4px; top: 2px; color: #00ff5a; font-size: 12px; line-height: 1; }
    .actions { margin-top: 12px; }
    button, a.btn { display: inline-block; margin: 4px; padding: 10px 16px; border: 0; border-radius: 6px; background: #2d7dff; color: #fff; text-decoration: none; cursor: pointer; font-size: 14px; }
    button:hover, a.btn:hover { background: #1f66d1; }
    .result { margin-top: 12px; font-size: 18px; }
    .result strong { font-size: 28px; color: #00ff5a; }
    .note { margin-top: 12px; color: #aaa; font-size: 13px; }
  </style>
</head>
<body>
  <h1>ESP32-S3 Camera</h1>
  <div class="card">
    <div class="frame">
      <img id="stream" src="" alt="Camera stream">
      <div class="roi"><span class="roi-label">ROI</span></div>
    </div>
    <div class="actions">
      <button id="refreshBtn">Refresh Stream</button>
      <a class="btn" href="/jpg" target="_blank">Ambil Foto (JPG)</a>
      <button id="countBtn">Hitung</button>
      <a class="btn" id="debugLink" href="/debug?fg=1" target="_blank">Debug (dot)</a>
    </div>
    <div class="actions">
      <label><input type="checkbox" id="fg" checked> Objek lebih terang (fg=1)</label>
    </div>
    <div class="result">Jumlah pil: <strong id="count">-</strong></div>
    <div class="note">Garis hijau = area ROI hitung pil. Jika gambar tidak muncul, pastikan mapping pin kamera sesuai modul.</div>
  </div>
  <script>
    // Stream dijalankan di port 81 agar halaman utama tetap responsif.
    const streamUrl = 'http://' + window.location.hostname + ':81/stream';
    const img = document.getElementById('stream');
    img.src = streamUrl;
    function fgVal() { return document.getElementById('fg').checked ? '1' : '0'; }
    document.getElementById('refreshBtn').addEventListener('click', function () {
      img.src = streamUrl + '?ts=' + Date.now();
    });
    document.getElementById('fg').addEventListener('change', function () {
      document.getElementById('debugLink').href = '/debug?fg=' + fgVal();
    });
    document.getElementById('countBtn').addEventListener('click', async function () {
      const el = document.getElementById('count');
      el.textContent = '...';
      try {
        const n = await fetch('/count?fg=' + fgVal()).then(r => r.text());
        el.textContent = n;
      } catch (e) {
        el.textContent = 'err';
      }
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

static esp_err_t count_handler(httpd_req_t *req)
{
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  bool fg = get_fg_param(req);
  Serial.printf("fg=%d\n", fg ? 1 : 0);
  int n = count_pills(fb, NULL, 0, fg);
  esp_camera_fb_return(fb);

  char buf[16];
  snprintf(buf, sizeof(buf), "%d", n);

  httpd_resp_set_type(req, "text/plain");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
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
  bool fg = get_fg_param(req);
  Serial.printf("fg=%d\n", fg ? 1 : 0);
  int n = count_pills(fb, pts, 100, fg);
  int drawN = n < 100 ? n : 100;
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
    config.jpeg_quality = 12;            // kualitas konversi JPEG (frame2jpg), 0-63 lebih kecil = lebih bagus
    config.fb_count = 1;                 // 1 buffer = lebih hemat RAM; ubah ke 2 jika ingin lebih smooth
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;
  }
  else
  {
    config.frame_size = FRAMESIZE_QVGA; // 320x240. Nilai asli: FRAMESIZE_QQVGA (160x120).
    config.jpeg_quality = 20;            // kompresi lebih tinggi agar lebih ringan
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
    s->set_brightness(s, 0);  // -2 to 2
    s->set_contrast(s, 0);    // -2 to 2
    s->set_saturation(s, -1); // sedikit turun agar ukuran JPEG cenderung lebih kecil
    s->set_special_effect(s, 0); // 0 = no effect
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_wb_mode(s, 0);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_ae_level(s, 0);
    s->set_gain_ctrl(s, 1);
    s->set_lenc(s, 1);  // lens correction
    s->set_bpc(s, 0);   // black pixel correction (matikan untuk lebih ringan)
    s->set_wpc(s, 1);   // white pixel correction
    s->set_raw_gma(s, 1);
    s->set_dcw(s, 1);   // downsize enable (berguna saat resolusi kecil)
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
  Serial.print("Debug (dot): http://");
  Serial.print(WiFi.localIP());
  Serial.println("/debug");
}

void loop()
{
  // Semua ditangani oleh web server (task internal). Loop dibiarkan idle.
  delay(10000);
}
