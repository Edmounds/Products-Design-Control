#pragma once
#include <Arduino.h>


struct CameraPins {
  const char *name;
  int pwdn, reset, xclk, siod, sioc;
  int y9, y8, y7, y6, y5, y4, y3, y2;
  int vsync, href, pclk;
};

constexpr CameraPins CAMERA_PINS={
  "Freenove ESP32-S3-WROOM CAM", -1,-1,15,4,5,16,17,18,12,10,8,9,11,6,7,13
};
constexpr int SD_CLK=39, SD_CMD=38, SD_D0=40;
constexpr bool camPinAvailableForSd(int pin,const CameraPins &p=CAMERA_PINS) {
  return pin!=p.pwdn && pin!=p.reset && pin!=p.xclk && pin!=p.siod && pin!=p.sioc &&
    pin!=p.y9 && pin!=p.y8 && pin!=p.y7 && pin!=p.y6 && pin!=p.y5 && pin!=p.y4 &&
    pin!=p.y3 && pin!=p.y2 && pin!=p.vsync && pin!=p.href && pin!=p.pclk;
}
static_assert(camPinAvailableForSd(SD_CLK) && camPinAvailableForSd(SD_CMD) &&
              camPinAvailableForSd(SD_D0), "Freenove camera and SD pins overlap");
static const char *matchedPreset="NONE";
static uint16_t sensorPid = 0;
static bool cameraReady = false;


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

static bool initBoardCamera() {
  return cameraReady=initCameraWithPreset(CAMERA_PINS);
}
// The driver can label a queued frame with the new sensor size. Check the
// JPEG start-of-frame marker before accepting it as a still or preview.
static bool matchesJpeg(const camera_fb_t *fb,framesize_t size,size_t capacity) {
  if (!fb || fb->format!=PIXFORMAT_JPEG || fb->len<12 || fb->len>capacity) return false;
  const auto *p=fb->buf;
  if (p[0]!=0xff || p[1]!=0xd8 || p[fb->len-2]!=0xff || p[fb->len-1]!=0xd9) return false;
  for (size_t i=2;i+8<fb->len && p[i]==0xff;) {
    const auto marker=p[i+1];
    const size_t n=(p[i+2]<<8)|p[i+3];
    if (n<2 || i+2+n>fb->len || marker==0xda) return false;
    if (marker==0xc0 || marker==0xc2)
      return n>=8 && ((p[i+5]<<8)|p[i+6])==resolution[size].height &&
             ((p[i+7]<<8)|p[i+8])==resolution[size].width;
    i+=2+n;
  }
  return false;
}
struct MutexGuard {
  SemaphoreHandle_t mutex;
  explicit MutexGuard(SemaphoreHandle_t m):mutex(m) { if (mutex) xSemaphoreTake(mutex,portMAX_DELAY); }
  ~MutexGuard() { if (mutex) xSemaphoreGive(mutex); }
  MutexGuard(const MutexGuard &)=delete;
};
SemaphoreHandle_t cameraMutex, sdMutex;
