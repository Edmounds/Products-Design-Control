#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <esp_camera.h>
#include "cam_hw.h"
#include "sd_store.h"
#include "capture.h"
#include "mjpeg.h"
#include "cam_server.h"

#include "../../wifi_local.h"
constexpr char SSID[]="MicroDominion", PASSWORD[]=MD_WIFI_PASSWORD;
std::atomic<int> heartbeatCode{0};

// Keep board and storage diagnostics available even when the controller is offline.
void printStatus() {
  JsonDocument state;
  camSnapshot(state);
  state["wifi_status"]=int(WiFi.status());
  state["heartbeat_http"]=heartbeatCode.load();
  if (WiFi.status()==WL_CONNECTED) state["rssi_dbm"]=WiFi.RSSI();
  serializeJson(state,Serial);
  Serial.println();
}

void pollSerial() {
  static char line[16];
  static size_t used=0;
  for (int i=0;i<32 && Serial.available();++i) {
    const int c=Serial.read();
    if (c=='\r' || c=='\n') {
      if (used==6 && !strncasecmp(line,"status",6)) printStatus();
      used=0;
    } else if (used<sizeof line) line[used++]=char(c);
  }
}

void heartbeatTask(void *) {
  for (;;) {
    if (WiFi.status()==WL_CONNECTED) {
      reportChanged=false;
      if (diskChanged.exchange(false)) diskUsage();
      JsonDocument state;
      camSnapshot(state);
      String body; serializeJson(state,body);
      HTTPClient http;
      http.setConnectTimeout(1200); http.setTimeout(2000);
      bool accepted=false;
      if (http.begin("http://192.168.4.1/api/cam/heartbeat")) {
        http.addHeader("Content-Type","application/json");
        const int code=http.POST(body);
        accepted=code==202 && state["photo_count"].is<uint32_t>();
        if (heartbeatCode.exchange(code)!=code) {
          Serial.printf("[CAM] heartbeat HTTP %d\n",code);
          if (code>=400 && http.getSize()>0 && http.getSize()<=256)
            Serial.println(http.getString());
        }
        http.end();
      }
      // Report finished captures promptly, with a floor on the update interval.
      for (int n=0;n<(accepted?50:10) && WiFi.status()==WL_CONNECTED;++n) {
        if (n>=3 && reportChanged.load()) break;
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    } else vTaskDelay(pdMS_TO_TICKS(250));
  }
}
void setup() {
  Serial.begin(115200);
  cameraMutex=xSemaphoreCreateMutex();
  sdMutex=xSemaphoreCreateMutex();
  lapseMutex=xSemaphoreCreateMutex();
  if (!cameraMutex || !sdMutex || !lapseMutex) startupFault="mutex_init_failed";
  else {
    if (initBoardCamera()) {
      auto *sensor=esp_camera_sensor_get();
      previewReady=sensor && sensor->set_framesize(sensor,FRAMESIZE_VGA)==0;
      if (!previewReady) startupFault="preview_init_failed";
    } else startupFault="camera_init_failed";
    initSd();
    captureJpeg=static_cast<uint8_t *>(psramFound()?ps_malloc(JPEG_CAP):malloc(192*1024));
    captureThumb=static_cast<uint8_t *>(psramFound()?ps_malloc(PREVIEW_CAP):malloc(PREVIEW_CAP));
    if (!sdReady || !photoSequence.begin("photo_seq_v1",false)) startupFault="sd_or_sequence_init_failed";
    else if (!captureJpeg || !captureThumb || !(captureJobs=xQueueCreate(3,sizeof(CaptureJob))) ||
             xTaskCreatePinnedToCore(captureWorker,"camera-capture",8192,nullptr,2,nullptr,1)!=pdPASS) {
      captureJobs=nullptr;
      startupFault="capture_worker_init_failed";
    }
  }
  WiFi.mode(WIFI_STA);
  // This externally powered camera prioritizes command latency over modem sleep.
  if (!WiFi.setSleep(false)) Serial.println("[CAM] modem sleep change failed");
  WiFi.setAutoReconnect(false);
  if (!WiFi.config(IPAddress(192,168,4,10),IPAddress(192,168,4,1),IPAddress(255,255,255,0)))
    startupFault="wifi_ip_config_failed";
  WiFi.begin(SSID,PASSWORD);
  if (cameraReady && !initStream()) startupFault="stream_worker_init_failed";
  if (!initServer()) startupFault="http_routes_init_failed";
  if (xTaskCreatePinnedToCore(heartbeatTask,"heartbeat",6144,nullptr,1,nullptr,0)!=pdPASS)
    startupFault="heartbeat_task_init_failed";
  if (startupFault[0]) Serial.println(startupFault);
  printStatus();
}
void loop() {
  static uint32_t retried=millis();
  pollSerial();
  if (WiFi.status()==WL_CONNECTED) acceptStream();
  else if (millis()-retried>=5000) { retried=millis(); WiFi.reconnect(); }
  delay(10);
}
