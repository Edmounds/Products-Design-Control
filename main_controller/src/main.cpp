#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include "pins.h"
#include "config_store.h"
#include "arbiter.h"
#include "sensors.h"
#include "actuators.h"
#include "motion.h"
#include "cam_client.h"
#include "climate.h"
#include "timelapse.h"
#include "web_server.h"
#include "serial_cli.h"
#include "control.h"
#include "../../wifi_local.h"
constexpr char AP_NAME[] = "MicroDominion", AP_PASSWORD[] = MD_WIFI_PASSWORD;

void controlTask(void *) {
  if (bootFault[0]) requestEmergency();
  for (;;) {
    tickControl();
    ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(2));
  }
}
void setup() {
  Serial.begin(115200);
  loadConfig();
  humidityBootAt=millis();
  camBootId=esp_random();
  snprintf(deviceId,sizeof deviceId,"md-%012llx",(unsigned long long)ESP.getEfuseMac());
  if (!initActuators()) bootFault="pwm_init_failed";
  if (!vibration.begin()) Serial.println("vibration_i2s_init_failed");
  initMotion();
  if (!motionReady) bootFault="motion_init_failed";
  configWrites=xQueueCreate(1,sizeof(ConfigWrite));
  configResults=xQueueCreate(1,sizeof(ConfigResult));
  camJobs=xQueueCreate(4,sizeof(CamJob));
  camControl=xQueueCreate(1,sizeof(CamJob));
  camResults=xQueueCreate(8,sizeof(CamResult));
  if (!configWrites || !configResults || !camJobs || !camControl || !camResults)
    bootFault="queue_init_failed";
  if (xTaskCreatePinnedToCore(sensorTask,"aht20",4096,nullptr,1,nullptr,0)!=pdPASS ||
      xTaskCreatePinnedToCore(sensorTask,"aht20-desert",4096,reinterpret_cast<void *>(1),1,nullptr,0)!=pdPASS)
    bootFault="sensor_task_init_failed";
  if (camJobs && camControl && camResults &&
      xTaskCreatePinnedToCore(camTask,"camera-http",7168,nullptr,1,nullptr,0)!=pdPASS)
    bootFault="camera_task_init_failed";
  WiFi.mode(WIFI_AP);
  const IPAddress address(192,168,4,1);
  if (!WiFi.softAPConfig(address,address,IPAddress(255,255,255,0),IPAddress(192,168,4,100)) ||
      !WiFi.softAP(AP_NAME,AP_PASSWORD)) bootFault="wifi_ap_init_failed";
  if (xTaskCreatePinnedToCore(controlTask,"safety-control",12288,nullptr,4,&controlTaskHandle,1)!=pdPASS) {
    bootFault="control_task_init_failed";
    owner=ESTOP;
    safeOutputs();
    publish();
  }
  if (!initWeb()) {
    webFault=true;
    requestEmergency();
    Serial.println("http_routes_init_failed");
  }
  if (bootFault[0]) Serial.println(bootFault);
  Serial.println("help");
}
void loop() {
  tickSerial();
  persistConfig();
  delay(2);
}
