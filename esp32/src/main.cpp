// ESP32-CAM line tracker, step 1: camera -> line detection -> web bench page. No motors, nothing else.
//
//   core 1 (loop):   grab a grey 320x240 frame -> trk::Tracker::find() -> keep result + a copy of the frame
//   core 0 (httpd):  GET /        bench page
//                    GET /frame   the latest frame as JPEG, the tracker's result as JSON appended after the JPEG
//                    GET /state   the same JSON without the picture
//                    GET /api/params, /api/set?NAME=value, /api/save, /api/reset
//
// Wi-Fi: any number of networks in src/wifi_config.h (copy wifi_config.example.h) plus up to 5 added on the page; the
// strongest one in reach is joined. With none in reach, the board is an access point (add networks there, then reboot).
#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiMulti.h>

#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "tracker.h"
#include "web_page.h"

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#include "wifi_config.example.h"
#endif

// AI-Thinker ESP32-CAM pins
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_LED_GPIO 4

static const int FRAME_W = 320, FRAME_H = 240;

// ---- shared state -------------------------------------------------------------------------------------------------
static trk::Tracker g_tracker;                 // p (the parameters) is read by find(); guarded by g_trk_lock
static SemaphoreHandle_t g_trk_lock;
static SemaphoreHandle_t g_state_lock;         // guards everything below
static uint8_t* g_gray = nullptr;              // copy of the frame the tracker last saw
static trk::Result g_res;
static uint32_t g_seq = 0;
static float g_fps = 0, g_ms = 0;
static uint8_t* g_enc_in = nullptr;            // the handler's private copy while it encodes

// ---- parameters (tracker + camera), editable from the page ----------------------------------------------------------
struct Cam {
  int auto_exp = 1, exposure = 300, gain = 4, vflip = 0, hflip = 0, jpeg_q = 60;
} g_cam;

struct Def {
  const char* name; const char* group; void* ptr; bool is_int; float lo, hi, step; void (*apply)();
  float dflt;
};
static void applyCam();
#define TP(field) (&g_tracker.p.field)
static Def g_defs[] = {
    {"LINE_MODE", "line", TP(line_mode), true, 0, 2, 2, nullptr, 0},
    {"LINE_MIN_Y", "line", TP(line_min_y), false, 1, 100, 1, nullptr, 15},
    {"TOPHAT_K", "line", TP(tophat_k), true, 9, 120, 1, nullptr, 48},
    {"MIN_CONTRAST", "line", TP(min_contrast), false, 5, 120, 1, nullptr, 40},
    {"MIN_AREA", "line", TP(min_area), true, 20, 600, 5, nullptr, 150},
    {"THRESH_FRAC", "line", TP(thresh_frac), false, 0.2f, 0.9f, 0.05f, nullptr, 0.5f},
    {"LOOKAHEAD", "line", TP(lookahead), false, 0.2f, 1.0f, 0.05f, nullptr, 0.7f},
    {"COAST_S", "line", TP(coast_s), false, 0, 1.5f, 0.05f, nullptr, 0.35f},
    {"BANDS", "line", TP(bands), true, 4, trk::MAX_BANDS, 1, nullptr, 12},
    {"SIDE_BANDS", "line", TP(side_bands), true, 1, 8, 1, nullptr, 4},
    {"EDGE_W", "line", TP(edge_w), false, 0.2f, 0.9f, 0.05f, nullptr, 0.4f},
    {"TRACK_GATE", "line", TP(track_gate), false, 0.05f, 0.5f, 0.01f, nullptr, 0.2f},
    {"EDGE_HOLD_S", "line", TP(edge_hold_s), false, 0, 1.5f, 0.05f, nullptr, 0.3f},
    {"ROI_TOP", "roi", TP(roi_top), true, 0, 220, 2, nullptr, 120},
    {"ROI_BOTTOM", "roi", TP(roi_bottom), true, 20, 240, 2, nullptr, 240},
    {"ROI_LEFT", "roi", TP(roi_left), true, 0, 260, 2, nullptr, 0},
    {"ROI_RIGHT", "roi", TP(roi_right), true, 0, 260, 2, nullptr, 0},
    {"AUTO_EXP", "cam", &g_cam.auto_exp, true, 0, 1, 1, applyCam, 1},
    {"EXPOSURE", "cam", &g_cam.exposure, true, 0, 1200, 10, applyCam, 300},
    {"GAIN", "cam", &g_cam.gain, true, 0, 30, 1, applyCam, 4},
    {"VFLIP", "cam", &g_cam.vflip, true, 0, 1, 1, applyCam, 0},
    {"HFLIP", "cam", &g_cam.hflip, true, 0, 1, 1, applyCam, 0},
    {"JPEG_Q", "cam", &g_cam.jpeg_q, true, 10, 100, 5, nullptr, 60},
};
static const int N_DEFS = sizeof(g_defs) / sizeof(g_defs[0]);

static float defGet(const Def& d) { return d.is_int ? (float)*(int*)d.ptr : *(float*)d.ptr; }
static void defSet(const Def& d, float v) {
  v = v < d.lo ? d.lo : (v > d.hi ? d.hi : v);
  if (d.is_int) *(int*)d.ptr = (int)lroundf(v); else *(float*)d.ptr = v;
}

static void applyCam() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_exposure_ctrl(s, g_cam.auto_exp);      // auto exposure on/off
  s->set_gain_ctrl(s, g_cam.auto_exp);          // auto gain on/off
  if (!g_cam.auto_exp) {
    s->set_aec_value(s, g_cam.exposure);
    s->set_agc_gain(s, g_cam.gain);
  }
  s->set_vflip(s, g_cam.vflip);
  s->set_hmirror(s, g_cam.hflip);
}

static Preferences prefs;
static void saveParams() {
  prefs.begin("tracer", false);
  for (int i = 0; i < N_DEFS; i++) prefs.putFloat(g_defs[i].name, defGet(g_defs[i]));
  prefs.end();
}
static void loadParams() {
  for (int i = 0; i < N_DEFS; i++) defSet(g_defs[i], g_defs[i].dflt);
  prefs.begin("tracer", true);
  for (int i = 0; i < N_DEFS; i++)
    if (prefs.isKey(g_defs[i].name)) defSet(g_defs[i], prefs.getFloat(g_defs[i].name, g_defs[i].dflt));
  prefs.end();
}

// ---- JSON ---------------------------------------------------------------------------------------------------------
static size_t buildState(char* o, size_t n, const trk::Result& R, uint32_t seq, float fps, float ms) {
  size_t k = 0;
  k += snprintf(o + k, n - k,
                "{\"seq\":%lu,\"fps\":%.1f,\"ms\":%.1f,\"w\":%d,\"h\":%d,\"roi\":[%d,%d,%d,%d],\"lost\":%s,\"coast\":%s,"
                "\"err\":%.4f,\"near\":%.4f,\"far\":%.4f,\"corner\":%.3f,\"edge\":%d,\"heading\":%.4f,\"curv\":%.4f,"
                "\"smax\":%.3f,\"peak\":%.0f,\"heap\":%u,\"psram\":%u,\"rssi\":%d",
                (unsigned long)seq, fps, ms, FRAME_W, FRAME_H, R.roi_x0, R.roi_y0, R.roi_x1, R.roi_y1,
                R.has_err ? "false" : "true", R.coast ? "true" : "false", R.err, R.near_err, R.far_err, R.corner, R.edge,
                R.heading, R.curv, R.s_max, R.peak, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
                WiFi.getMode() == WIFI_STA ? WiFi.RSSI() : 0);
  if (R.has_target) k += snprintf(o + k, n - k, ",\"target\":[%.1f,%.1f]", R.target_px, R.target_py);
  if (R.npts) {
    k += snprintf(o + k, n - k, ",\"pts\":[");
    for (int i = 0; i < R.npts && k + 24 < n; i++) k += snprintf(o + k, n - k, "%s[%.1f,%.1f]", i ? "," : "", R.pts_x[i], R.pts_y[i]);
    k += snprintf(o + k, n - k, "]");
  }
  if (R.has_path) {
    k += snprintf(o + k, n - k, ",\"path\":[");
    for (int i = 0; i < trk::PATH_N && k + 24 < n; i++) k += snprintf(o + k, n - k, "%s[%.1f,%.1f]", i ? "," : "", R.path_px[i], R.path_py[i]);
    k += snprintf(o + k, n - k, "]");
  }
  if (k + 2 < n) { o[k++] = '}'; o[k] = 0; }
  return k;
}

// ---- HTTP handlers ------------------------------------------------------------------------------------------------
static esp_err_t pageHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static char g_json[1800];

static esp_err_t sendFrame(httpd_req_t* req, bool with_jpeg) {
  trk::Result R;
  uint32_t seq; float fps, ms;
  xSemaphoreTake(g_state_lock, portMAX_DELAY);
  R = g_res; seq = g_seq; fps = g_fps; ms = g_ms;
  if (with_jpeg && g_gray) memcpy(g_enc_in, g_gray, FRAME_W * FRAME_H);
  xSemaphoreGive(g_state_lock);
  if (with_jpeg && seq == 0) with_jpeg = false;                      // nothing captured yet
  const size_t jl = buildState(g_json, sizeof g_json, R, seq, fps, ms);

  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  uint8_t* jpg = nullptr; size_t jlen = 0;
  if (with_jpeg && !fmt2jpg(g_enc_in, FRAME_W * FRAME_H, FRAME_W, FRAME_H, PIXFORMAT_GRAYSCALE, (uint8_t)g_cam.jpeg_q, &jpg, &jlen))
    jpg = nullptr;
  if (jpg) {
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_send_chunk(req, (const char*)jpg, jlen);
    free(jpg);
  } else {
    httpd_resp_set_type(req, "application/json");
  }
  httpd_resp_send_chunk(req, g_json, jl);
  return httpd_resp_send_chunk(req, nullptr, 0);
}
static esp_err_t frameHandler(httpd_req_t* req) { return sendFrame(req, true); }
static esp_err_t stateHandler(httpd_req_t* req) { return sendFrame(req, false); }

static esp_err_t paramsHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_send_chunk(req, "[", 1);
  char b[200];
  xSemaphoreTake(g_trk_lock, portMAX_DELAY);
  for (int i = 0; i < N_DEFS; i++) {
    const Def& d = g_defs[i];
    const int n = snprintf(b, sizeof b, "%s{\"n\":\"%s\",\"g\":\"%s\",\"v\":%g,\"lo\":%g,\"hi\":%g,\"s\":%g}", i ? "," : "", d.name,
                           d.group, defGet(d), d.lo, d.hi, d.step);
    httpd_resp_send_chunk(req, b, n);
  }
  xSemaphoreGive(g_trk_lock);
  httpd_resp_send_chunk(req, "]", 1);
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t setHandler(httpd_req_t* req) {
  char q[256], v[24];
  char out[320]; int o = 0;
  o += snprintf(out + o, sizeof out - o, "{\"ok\":true,\"v\":{");
  bool any = false, cam = false;
  if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK) {
    xSemaphoreTake(g_trk_lock, portMAX_DELAY);          // find() must not run while the parameters change
    for (int i = 0; i < N_DEFS; i++) {
      if (httpd_query_key_value(q, g_defs[i].name, v, sizeof v) != ESP_OK) continue;
      defSet(g_defs[i], (float)atof(v));
      if (g_defs[i].apply) cam = true;
      o += snprintf(out + o, sizeof out - o, "%s\"%s\":%g", any ? "," : "", g_defs[i].name, defGet(g_defs[i]));
      any = true;
    }
    xSemaphoreGive(g_trk_lock);
    if (cam) applyCam();
  }
  snprintf(out + o, sizeof out - o, "}}");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, out, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t saveHandler(httpd_req_t* req) {
  xSemaphoreTake(g_trk_lock, portMAX_DELAY);
  saveParams();
  xSemaphoreGive(g_trk_lock);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t resetHandler(httpd_req_t* req) {
  xSemaphoreTake(g_trk_lock, portMAX_DELAY);
  for (int i = 0; i < N_DEFS; i++) defSet(g_defs[i], g_defs[i].dflt);
  g_tracker.reset();
  xSemaphoreGive(g_trk_lock);
  applyCam();
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t wifiListHandler(httpd_req_t* req);   // defined with the Wi-Fi code below
static esp_err_t wifiAddHandler(httpd_req_t* req);
static esp_err_t wifiDelHandler(httpd_req_t* req);
static esp_err_t rebootHandler(httpd_req_t* req);

static void startServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.core_id = 0;                 // keep the tracker (core 1) undisturbed
  cfg.stack_size = 12288;          // JPEG encoding runs in the handler
  cfg.max_uri_handlers = 16;
  cfg.lru_purge_enable = true;
  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &cfg) != ESP_OK) { Serial.println("httpd_start failed"); return; }
  static const httpd_uri_t uris[] = {
      {"/", HTTP_GET, pageHandler, nullptr},       {"/frame", HTTP_GET, frameHandler, nullptr},
      {"/state", HTTP_GET, stateHandler, nullptr}, {"/api/params", HTTP_GET, paramsHandler, nullptr},
      {"/api/set", HTTP_GET, setHandler, nullptr}, {"/api/save", HTTP_GET, saveHandler, nullptr},
      {"/api/reset", HTTP_GET, resetHandler, nullptr},
      {"/api/wifi", HTTP_GET, wifiListHandler, nullptr},
      {"/api/wifi/add", HTTP_POST, wifiAddHandler, nullptr},
      {"/api/wifi/del", HTTP_POST, wifiDelHandler, nullptr},
      {"/api/reboot", HTTP_POST, rebootHandler, nullptr},
  };
  for (const auto& u : uris) httpd_register_uri_handler(h, &u);
}

// ---- camera / Wi-Fi -----------------------------------------------------------------------------------------------
static bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM; c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_GRAYSCALE;          // the tracker only needs brightness
  c.frame_size = FRAMESIZE_QVGA;                 // 320x240, same picture size as the Pi's lores stream
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;              // always the newest frame: control must not run on old pictures
  if (!psramFound()) { Serial.println("no PSRAM: this board cannot run the tracker"); return false; }
  const esp_err_t e = esp_camera_init(&c);
  if (e != ESP_OK) { Serial.printf("camera init failed: 0x%x\n", e); return false; }
  applyCam();
  return true;
}

// Networks to try, strongest first (WiFiMulti scans and picks): the ones in wifi_config.h plus up to MAX_SAVED
// that were added on the page and live in flash (namespace "wifi", keys s0..s4 = name, p0..p4 = password).
struct Net { const char* ssid; const char* pass; };
static const Net BUILTIN[] = WIFI_NETWORKS;
static const int N_BUILTIN = sizeof(BUILTIN) / sizeof(BUILTIN[0]);
constexpr int MAX_SAVED = 5;
static volatile bool g_reboot = false;

static String savedGet(Preferences& p, char kind, int i) {
  char k[3] = {kind, (char)('0' + i), 0};
  return p.getString(k, "");
}

static void urlDecode(const char* in, char* out, size_t n) {
  size_t o = 0;
  for (size_t i = 0; in[i] && o + 1 < n; i++) {
    if (in[i] == '+') out[o++] = ' ';
    else if (in[i] == '%' && isxdigit((unsigned char)in[i + 1]) && isxdigit((unsigned char)in[i + 2])) {
      char h[3] = {in[i + 1], in[i + 2], 0};
      out[o++] = (char)strtol(h, nullptr, 16);
      i += 2;
    } else out[o++] = in[i];
  }
  out[o] = 0;
}

static size_t jsonStr(char* o, size_t n, const char* s) {     // "..." with the characters JSON needs escaped
  size_t k = 0;
  if (k + 1 < n) o[k++] = '"';
  for (; *s && k + 3 < n; s++) {
    if (*s == '"' || *s == '\\') o[k++] = '\\';
    if ((unsigned char)*s >= 0x20) o[k++] = *s;
  }
  if (k + 1 < n) o[k++] = '"';
  o[k] = 0;
  return k;
}

static bool readBody(httpd_req_t* req, char* b, size_t n) {
  if (req->content_len == 0 || req->content_len >= n) return false;
  size_t got = 0;
  while (got < req->content_len) {
    const int r = httpd_req_recv(req, b + got, req->content_len - got);
    if (r <= 0) return false;
    got += r;
  }
  b[got] = 0;
  return true;
}

static esp_err_t wifiListHandler(httpd_req_t* req) {
  char out[700]; int o = 0; char e[100];
  const bool sta = WiFi.getMode() == WIFI_STA && WiFi.status() == WL_CONNECTED;
  jsonStr(e, sizeof e, sta ? WiFi.SSID().c_str() : AP_SSID);
  o += snprintf(out + o, sizeof out - o, "{\"mode\":\"%s\",\"ssid\":%s,\"builtin\":%d,\"max\":%d,\"saved\":[", sta ? "sta" : "ap", e,
                N_BUILTIN > 0 && strlen(BUILTIN[0].ssid) ? N_BUILTIN : 0, MAX_SAVED);
  Preferences p; p.begin("wifi", true);
  bool first = true;
  for (int i = 0; i < MAX_SAVED; i++) {
    const String s = savedGet(p, 's', i);
    if (!s.length()) continue;
    jsonStr(e, sizeof e, s.c_str());
    o += snprintf(out + o, sizeof out - o, "%s{\"i\":%d,\"ssid\":%s}", first ? "" : ",", i, e);
    first = false;
  }
  p.end();
  snprintf(out + o, sizeof out - o, "]}");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, out, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t wifiAddHandler(httpd_req_t* req) {         // POST body: ssid=...&pass=... (url-encoded)
  char body[300], raw[200], ssid[40], pass[70];
  httpd_resp_set_type(req, "application/json");
  if (!readBody(req, body, sizeof body)) return httpd_resp_send(req, "{\"ok\":false,\"error\":\"bad body\"}", HTTPD_RESP_USE_STRLEN);
  ssid[0] = pass[0] = 0;
  if (httpd_query_key_value(body, "ssid", raw, sizeof raw) == ESP_OK) urlDecode(raw, ssid, sizeof ssid);
  if (httpd_query_key_value(body, "pass", raw, sizeof raw) == ESP_OK) urlDecode(raw, pass, sizeof pass);
  if (!ssid[0] || strlen(ssid) > 32 || (pass[0] && (strlen(pass) < 8 || strlen(pass) > 63)))
    return httpd_resp_send(req, "{\"ok\":false,\"error\":\"이름 1~32자, 비밀번호는 없거나 8~63자\"}", HTTPD_RESP_USE_STRLEN);
  Preferences p; p.begin("wifi", false);
  int slot = -1;
  for (int i = 0; i < MAX_SAVED; i++) {                    // same name: replace its password; else the first free slot
    const String s = savedGet(p, 's', i);
    if (s == ssid) { slot = i; break; }
    if (slot < 0 && !s.length()) slot = i;
  }
  bool ok = false;
  if (slot >= 0) {
    char ks[3] = {'s', (char)('0' + slot), 0}, kp[3] = {'p', (char)('0' + slot), 0};
    p.putString(ks, ssid); p.putString(kp, pass); ok = true;
  }
  p.end();
  return httpd_resp_send(req, ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"저장 칸이 가득 참\"}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t wifiDelHandler(httpd_req_t* req) {         // POST body: i=N
  char body[40], v[8];
  httpd_resp_set_type(req, "application/json");
  if (!readBody(req, body, sizeof body) || httpd_query_key_value(body, "i", v, sizeof v) != ESP_OK)
    return httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
  const int i = atoi(v);
  if (i < 0 || i >= MAX_SAVED) return httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
  Preferences p; p.begin("wifi", false);
  char ks[3] = {'s', (char)('0' + i), 0}, kp[3] = {'p', (char)('0' + i), 0};
  p.remove(ks); p.remove(kp);
  p.end();
  return httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t rebootHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
  g_reboot = true;                                          // loop() restarts after the reply has gone out
  return ESP_OK;
}

static void startWifi() {
  WiFi.setHostname(HOSTNAME);
  static WiFiMulti multi;
  int n = 0;
  for (int i = 0; i < N_BUILTIN; i++)
    if (strlen(BUILTIN[i].ssid)) { multi.addAP(BUILTIN[i].ssid, BUILTIN[i].pass); n++; }
  {
    Preferences p; p.begin("wifi", true);
    for (int i = 0; i < MAX_SAVED; i++) {
      const String s = savedGet(p, 's', i), w = savedGet(p, 'p', i);
      if (s.length()) { multi.addAP(s.c_str(), w.c_str()); n++; }
    }
    p.end();
  }
  if (n) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);                        // power saving adds tens of ms of latency
    Serial.printf("looking for %d known network(s)...\n", n);
    if (multi.run(12000) == WL_CONNECTED) {
      Serial.printf("joined \"%s\", open http://%s/\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
      if (MDNS.begin(HOSTNAME)) Serial.printf("or http://%s.local/\n", HOSTNAME);
      return;
    }
    Serial.println("no known network in reach, starting the access point");
  }
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("join Wi-Fi \"%s\", then open http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_LED_GPIO, OUTPUT);
  digitalWrite(FLASH_LED_GPIO, LOW);             // the white flash LED shares GPIO4; keep it off
  g_trk_lock = xSemaphoreCreateMutex();
  g_state_lock = xSemaphoreCreateMutex();
  g_gray = (uint8_t*)ps_malloc(FRAME_W * FRAME_H);
  g_enc_in = (uint8_t*)ps_malloc(FRAME_W * FRAME_H);
  loadParams();
  if (!g_gray || !g_enc_in || !startCamera()) {
    Serial.println("startup failed; restarting in 5 s");
    delay(5000);
    ESP.restart();
  }
  startWifi();
  startServer();
}

void loop() {
  if (g_reboot) { delay(600); ESP.restart(); }
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { delay(5); return; }
  static trk::Result res;
  const uint32_t t0 = micros();
  xSemaphoreTake(g_trk_lock, portMAX_DELAY);
  g_tracker.find(fb->buf, fb->width, fb->height, millis() / 1000.0f, res);
  xSemaphoreGive(g_trk_lock);
  const float ms = (micros() - t0) / 1000.0f;

  static uint32_t last = 0, frames = 0, report = 0;
  const uint32_t now = millis();
  frames++;
  float fps = g_fps;
  if (now - last >= 1000) { fps = frames * 1000.0f / (now - last); frames = 0; last = now; }

  xSemaphoreTake(g_state_lock, portMAX_DELAY);
  memcpy(g_gray, fb->buf, (size_t)fb->width * fb->height);
  g_res = res; g_seq++; g_fps = fps;
  g_ms = g_ms == 0 ? ms : 0.9f * g_ms + 0.1f * ms;
  xSemaphoreGive(g_state_lock);
  esp_camera_fb_return(fb);

  if (now - report >= 1000) {
    report = now;
    if (res.has_err) Serial.printf("err %+.3f head %+.2f curv %+.2f corner %.2f | %.1f fps, tracker %.1f ms\n", res.err, res.heading, res.curv, res.corner, fps, g_ms);
    else Serial.printf("line lost | %.1f fps, tracker %.1f ms\n", fps, g_ms);
  }
}
