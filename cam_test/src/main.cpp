#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <img_converters.h>

#include "../../wifi_local.h"
static constexpr const char *AP_SSID = "ESP32-CAM-WIFI";
static constexpr const char *AP_PASS = CAM_TEST_PASSWORD;

struct CameraPins {
  const char *name;
  int pwdn, reset, xclk, siod, sioc;
  int y9, y8, y7, y6, y5, y4, y3, y2;
  int vsync, href, pclk;
};

static const CameraPins PIN_PRESETS[] = {
  // ESP32S3_EYE / Freenove / Goouuu ESP32-S3-WROOM-1 N16R8 CAM
  { "ESP32S3_EYE", -1, -1, 15, 4, 5, 16, 17, 18, 12, 10, 8, 9, 11, 6, 7, 13 },
  // ESP32S3_CAM_LCD
  { "ESP32S3_CAM_LCD", -1, -1, 40, 17, 18, 39, 41, 42, 12, 3, 14, 47, 13, 21, 38, 11 },
  // XIAO_ESP32S3
  { "XIAO_ESP32S3", -1, -1, 10, 40, 39, 48, 11, 12, 14, 16, 18, 17, 15, 38, 47, 13 },
  // DFRobot FireBeetle2 ESP32-S3
  { "DFRobot_S3", -1, -1, 45, 1, 2, 48, 46, 8, 7, 4, 41, 40, 39, 6, 42, 5 },
};

static const char *matchedPreset = "NONE";
static uint16_t sensorPid = 0;
static bool cameraReady = false;

static httpd_handle_t camera_httpd = nullptr;
static httpd_handle_t stream_httpd = nullptr;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %lu.%06lu\r\n\r\n";

static const char *sensorName(uint16_t pid) {
  switch (pid) {
    case OV2640_PID: return "OV2640";
    case OV3660_PID: return "OV3660";
    case OV5640_PID: return "OV5640";
    case OV7725_PID: return "OV7725";
    case OV7670_PID: return "OV7670";
    case GC0308_PID: return "GC0308";
    case GC2145_PID: return "GC2145";
    default: return "UNKNOWN";
  }
}

static bool initCameraWithPreset(const CameraPins &p) {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = p.y2;
  config.pin_d1 = p.y3;
  config.pin_d2 = p.y4;
  config.pin_d3 = p.y5;
  config.pin_d4 = p.y6;
  config.pin_d5 = p.y7;
  config.pin_d6 = p.y8;
  config.pin_d7 = p.y9;
  config.pin_xclk = p.xclk;
  config.pin_pclk = p.pclk;
  config.pin_vsync = p.vsync;
  config.pin_href = p.href;
  config.pin_sccb_sda = p.siod;
  config.pin_sccb_scl = p.sioc;
  config.pin_pwdn = p.pwdn;
  config.pin_reset = p.reset;
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = psramFound() ? FRAMESIZE_QXGA : FRAMESIZE_SVGA;
  config.jpeg_quality = 15;
  config.fb_count = 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Preset %s failed: 0x%x\n", p.name, err);
    esp_camera_deinit();
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    esp_camera_deinit();
    return false;
  }
  sensorPid = s->id.PID;
  matchedPreset = p.name;
  if (sensorPid == OV3660_PID) {
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }
  s->set_quality(s, 12);
  return true;
}

static bool initCameraAuto() {
  for (const auto &preset : PIN_PRESETS) {
    if (initCameraWithPreset(preset)) {
      cameraReady = true;
      Serial.printf("[CAM] Init OK! Preset=%s, Sensor=%s (0x%04X)\n",
                    matchedPreset, sensorName(sensorPid), sensorPid);
      sensor_t *s = esp_camera_sensor_get();
      if (s && psramFound()) {
        framesize_t tests[] = { FRAMESIZE_UXGA, FRAMESIZE_FHD, FRAMESIZE_QXGA };
        const char *names[] = { "UXGA(1600x1200)", "FHD(1920x1080)", "QXGA(2048x1536)" };
        for (int k = 0; k < 3; k++) {
          int sr = s->set_framesize(s, tests[k]);
          delay(150);
          camera_fb_t *hi = esp_camera_fb_get();
          if (hi) {
            Serial.printf("[CAM] Test %s (set=%d): %ux%u JPEG, %u bytes\n",
                          names[k], sr, hi->width, hi->height, (unsigned)hi->len);
            esp_camera_fb_return(hi);
          } else {
            Serial.printf("[CAM] Test %s (set=%d): FAILED\n", names[k], sr);
          }
        }
        s->set_framesize(s, FRAMESIZE_VGA);
        delay(80);
      }
      for (int i = 1; i <= 2; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
          Serial.printf("[CAM] Test VGA frame #%d: %ux%u JPEG, %u bytes\n",
                        i, fb->width, fb->height, (unsigned)fb->len);
          esp_camera_fb_return(fb);
        } else {
          Serial.printf("[CAM] Test VGA frame #%d FAILED\n", i);
        }
        delay(80);
      }
      return true;
    }
  }
  Serial.println("[CAM] ERROR: All pin presets failed. Check camera ribbon cable!");
  return false;
}

static void addCors(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t index_handler(httpd_req_t *req) {
  addCors(req);
  String html = "<!doctype html><html><head><meta charset='utf-8'><title>ESP32-S3-CAM</title></head>"
         "<body style='font-family:sans-serif;background:#111;color:#eee;padding:24px'>"
         "<h2>ESP32-S3-CAM Online</h2>"
         "<p>Preset: " + String(matchedPreset) + " | Sensor: " + String(sensorName(sensorPid)) + "</p>"
         "<p>AP IP: " + WiFi.softAPIP().toString() + " | STA IP: " +
         (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("Not connected")) + "</p>"
         "<img id='s' style='max-width:100%;border-radius:8px;border:1px solid #333'/>"
         "<script>document.getElementById('s').src=location.protocol+'//'+location.hostname+':81/stream';</script>"
         "</body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html.c_str(), html.length());
}

static esp_err_t status_handler(httpd_req_t *req) {
  addCors(req);
  sensor_t *s = esp_camera_sensor_get();
  int fs = s ? s->status.framesize : -1;
  int q = s ? s->status.quality : -1;
  int hm = s ? s->status.hmirror : 0;
  int vf = s ? s->status.vflip : 0;

  char json[512];
  snprintf(json, sizeof(json),
           "{\"ok\":%s,\"chip\":\"%s\",\"psram\":%u,\"preset\":\"%s\","
           "\"sensor\":\"%s\",\"pid\":\"0x%04X\",\"framesize\":%d,"
           "\"quality\":%d,\"hmirror\":%d,\"vflip\":%d,"
           "\"ap_ssid\":\"%s\",\"ap_ip\":\"%s\","
           "\"sta_connected\":%s,\"sta_ssid\":\"%s\",\"sta_ip\":\"%s\",\"rssi\":%d}",
           cameraReady ? "true" : "false",
           ESP.getChipModel(),
           (unsigned)ESP.getPsramSize(),
           matchedPreset,
           sensorName(sensorPid),
           sensorPid,
           fs, q, hm, vf,
           AP_SSID,
           WiFi.softAPIP().toString().c_str(),
           WiFi.status() == WL_CONNECTED ? "true" : "false",
           WiFi.status() == WL_CONNECTED ? WiFi.SSID().c_str() : "",
           WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "",
           WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, strlen(json));
}

static esp_err_t capture_handler(httpd_req_t *req) {
  addCors(req);
  if (!cameraReady) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t control_handler(httpd_req_t *req) {
  addCors(req);
  char buf[128] = {0};
  if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  char var[32] = {0}, val[32] = {0};
  if (httpd_query_key_value(buf, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(buf, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  int v = atoi(val);
  int res = 0;
  if (strcmp(var, "framesize") == 0) {
    res = s->set_framesize(s, (framesize_t)v);
  } else if (strcmp(var, "quality") == 0) {
    res = s->set_quality(s, v);
  } else if (strcmp(var, "hmirror") == 0) {
    res = s->set_hmirror(s, v);
  } else if (strcmp(var, "vflip") == 0) {
    res = s->set_vflip(s, v);
  } else {
    res = -1;
  }
  if (res != 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":true}", 11);
}

static void urlDecode(char *dst, const char *src, size_t maxLen) {
  size_t i = 0;
  while (*src && i + 1 < maxLen) {
    if (*src == '%' && isxdigit((unsigned char)src[1]) && isxdigit((unsigned char)src[2])) {
      char hex[3] = { src[1], src[2], 0 };
      dst[i++] = (char)strtol(hex, nullptr, 16);
      src += 3;
    } else if (*src == '+') {
      dst[i++] = ' ';
      src++;
    } else {
      dst[i++] = *src++;
    }
  }
  dst[i] = '\0';
}

static esp_err_t wifi_handler(httpd_req_t *req) {
  addCors(req);
  char buf[256] = {0};
  if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  char rawSsid[64] = {0}, rawPass[64] = {0};
  char ssid[64] = {0}, pass[64] = {0};
  if (httpd_query_key_value(buf, "ssid", rawSsid, sizeof(rawSsid)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing ssid");
    return ESP_FAIL;
  }
  httpd_query_key_value(buf, "pass", rawPass, sizeof(rawPass));
  urlDecode(ssid, rawSsid, sizeof(ssid));
  urlDecode(pass, rawPass, sizeof(pass));

  Preferences prefs;
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();

  Serial.printf("[WIFI] Connecting to STA SSID='%s'...\n", ssid);
  WiFi.mode(WIFI_AP_STA);
  WiFi.begin(ssid, pass);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
  }

  char json[192];
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WIFI] STA Connected! IP=%s\n", WiFi.localIP().toString().c_str());
    snprintf(json, sizeof(json), "{\"ok\":true,\"sta_connected\":true,\"sta_ip\":\"%s\"}",
             WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[WIFI] STA Connect timeout/failed (2.4GHz only)");
    snprintf(json, sizeof(json), "{\"ok\":false,\"sta_connected\":false,\"error\":\"timeout\"}");
  }
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, strlen(json));
}

static esp_err_t stream_handler(httpd_req_t *req) {
  addCors(req);
  if (!cameraReady) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  char part_buf[128];
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
      break;
    }
    size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART,
                           (unsigned)fb->len,
                           (unsigned long)fb->timestamp.tv_sec,
                           (unsigned long)fb->timestamp.tv_usec);
    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    }
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    vTaskDelay(pdMS_TO_TICKS(60));
  }
  return res;
}

static void startWebServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers = 8;

  httpd_uri_t index_uri = { "/", HTTP_GET, index_handler, nullptr };
  httpd_uri_t status_uri = { "/status", HTTP_GET, status_handler, nullptr };
  httpd_uri_t capture_uri = { "/capture", HTTP_GET, capture_handler, nullptr };
  httpd_uri_t control_uri = { "/control", HTTP_GET, control_handler, nullptr };
  httpd_uri_t wifi_uri = { "/wifi", HTTP_GET, wifi_handler, nullptr };
  httpd_uri_t stream_uri = { "/stream", HTTP_GET, stream_handler, nullptr };

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &control_uri);
    httpd_register_uri_handler(camera_httpd, &wifi_uri);
    Serial.println("[HTTP] Control server started on port 80");
  }

  config.server_port += 1;
  config.ctrl_port += 1;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("[HTTP] MJPEG stream server started on port 81 (/stream)");
  }
}

void setup() {
  setCpuFrequencyMhz(160);
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32-S3-CAM WiFi Test ===");
  Serial.printf("[SYS] Chip: %s Rev %d | CPU: %u MHz | Flash: %u MB | PSRAM: %s (%u bytes)\n",
                ESP.getChipModel(),
                ESP.getChipRevision(),
                (unsigned)getCpuFrequencyMhz(),
                (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                psramFound() ? "OK" : "NO",
                (unsigned)ESP.getPsramSize());

  initCameraAuto();

  Preferences prefs;
  prefs.begin("wifi", true);
  String savedSsid = prefs.getString("ssid", "");
  String savedPass = prefs.getString("pass", "");
  prefs.end();

  WiFi.mode(savedSsid.length() > 0 ? WIFI_AP_STA : WIFI_AP);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  WiFi.setTxPower(WIFI_POWER_11dBm);
  Serial.printf("[WIFI] SoftAP %s | SSID=%s | IP=%s | TX=%d (quarter-dBm)\n",
                apOk ? "STARTED" : "FAILED",
                AP_SSID, WiFi.softAPIP().toString().c_str(), (int)WiFi.getTxPower());

  if (savedSsid.length() > 0) {
    Serial.printf("[WIFI] Connecting to saved STA '%s'...\n", savedSsid.c_str());
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
      delay(250);
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WIFI] STA Connected! IP=%s\n", WiFi.localIP().toString().c_str());
    } else {
      Serial.println("[WIFI] STA not connected (use AP 192.168.4.1 or send WIFI:ssid,pass)");
    }
  }

  startWebServer();
  Serial.println("[READY] Send 'WIFI:ssid,password' over serial anytime to join 2.4GHz WiFi.");
}

static String serialLine;

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      serialLine.trim();
      if (serialLine.startsWith("WIFI:")) {
        int comma = serialLine.indexOf(',', 5);
        if (comma > 5) {
          String ssid = serialLine.substring(5, comma);
          String pass = serialLine.substring(comma + 1);
          Preferences prefs;
          prefs.begin("wifi", false);
          prefs.putString("ssid", ssid);
          prefs.putString("pass", pass);
          prefs.end();
          Serial.printf("[WIFI] Connecting to '%s'...\n", ssid.c_str());
          WiFi.mode(WIFI_AP_STA);
          WiFi.begin(ssid.c_str(), pass.c_str());
          uint32_t t0 = millis();
          while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
            delay(250);
          }
          if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("[WIFI] STA Connected! IP=%s\n", WiFi.localIP().toString().c_str());
          } else {
            Serial.println("[WIFI] STA Failed (check 2.4GHz SSID/password)");
          }
        }
      } else if (serialLine == "STATUS") {
        Serial.printf("[STATUS] Cam=%s (%s) | AP=%s | STA=%s\n",
                      cameraReady ? "OK" : "ERR",
                      sensorName(sensorPid),
                      WiFi.softAPIP().toString().c_str(),
                      WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "none");
      }
      serialLine = "";
    } else {
      serialLine += c;
    }
  }
  delay(50);
}
