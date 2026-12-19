#pragma once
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
