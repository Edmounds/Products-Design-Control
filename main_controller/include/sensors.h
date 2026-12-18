#pragma once
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_I2CDevice.h>

struct Reading {
  bool ok = false, tripped = true;
  float t = NAN, rh = NAN;
  uint32_t good = 0;
};
Reading readings[2];
portMUX_TYPE readingMux = portMUX_INITIALIZER_UNLOCKED;
Reading reading(int i) {
  portENTER_CRITICAL(&readingMux);
  const auto result = readings[i];
  portEXIT_CRITICAL(&readingMux);
  return result;
}

bool sensorExpired(const Reading &r) { return !r.good || millis()-r.good>=5000; }

// The AHTX0 library polls busy indefinitely when the sensor is unplugged mid-read.
bool waitAht(Adafruit_I2CDevice &device, uint8_t &status) {
  const auto start=millis();
  do {
    if (!device.read(&status,1)) return false;
    if (!(status & AHTX0_STATUS_BUSY)) return true;
    vTaskDelay(pdMS_TO_TICKS(10));
  } while (millis()-start < 120);
  return false;
}
bool initAht(Adafruit_I2CDevice &device) {
  const uint8_t reset=AHTX0_CMD_SOFTRESET;
  if (!device.begin() || !device.write(&reset,1)) return false;
  vTaskDelay(pdMS_TO_TICKS(25));
  uint8_t status;
  if (!waitAht(device,status)) return false;
  if (status & AHTX0_STATUS_CALIBRATED) return true;
  const uint8_t calibrate[]={AHTX0_CMD_CALIBRATE,0x08,0x00};
  device.write(calibrate,sizeof calibrate);
  vTaskDelay(pdMS_TO_TICKS(15));
  return waitAht(device,status) && (status & AHTX0_STATUS_CALIBRATED);
}
bool measureAht(Adafruit_I2CDevice &device, float &temp, float &humidity) {
  const uint8_t trigger[]={AHTX0_CMD_TRIGGER,0x33,0x00};
  if (!device.write(trigger,sizeof trigger)) return false;
  vTaskDelay(pdMS_TO_TICKS(80));
  uint8_t status, data[7];
  if (!waitAht(device,status) || !device.read(data,sizeof data) ||
      !(data[0] & AHTX0_STATUS_CALIBRATED) || (data[0] & AHTX0_STATUS_BUSY)) return false;
  uint8_t crc=0xff;
  for (int i=0;i<6;++i) {
    crc^=data[i];
    for (int bit=0;bit<8;++bit) crc=(crc & 0x80) ? (crc<<1)^0x31 : crc<<1;
  }
  if (crc!=data[6]) return false;
  const uint32_t rawRh=(uint32_t(data[1])<<12)|(uint32_t(data[2])<<4)|(data[3]>>4);
  const uint32_t rawT=(uint32_t(data[3]&0xf)<<16)|(uint32_t(data[4])<<8)|data[5];
  humidity=rawRh*(100.f/1048576);
  temp=rawT*(200.f/1048576)-50;
  return true;
}
void sensorTask(void *arg) {
  const int i=arg?1:0;
  auto &bus=i?Wire1:Wire;
  bus.begin(SDA_PIN[i],SCL_PIN[i],100000);
  bus.setTimeOut(50);
  Adafruit_I2CDevice device(0x38,&bus);
  bool ready=false;
  for (;;) {
    if (!ready) ready=initAht(device);
    float t,rh;
    ready=ready && measureAht(device,t,rh);
    const auto now=millis();
    portENTER_CRITICAL(&readingMux);
    auto &r=readings[i];
    r.ok=ready;
    if (ready) {
      if (!r.good || now-r.good>=5000) r.tripped=true;
      r.good=now;
      r.t=t; r.rh=rh;
      if (r.t>=35) r.tripped=true;
      if (r.t<=33.5f) r.tripped=false;
    }
    portEXIT_CRITICAL(&readingMux);
    vTaskDelay(pdMS_TO_TICKS(ready?170:1000));
  }
}
