#pragma once
#include <Arduino.h>
constexpr int LAMP[] = {4, 5}, FAN = 6, SERVO = 7;
constexpr int PUMP = 15, AIN1 = 16, AIN2 = 17, STBY = 18;
constexpr int STEP[] = {9, 12}, DIR[] = {10, 13}, ENA[] = {11, 14};
constexpr int SDA_PIN[] = {1, 42}, SCL_PIN[] = {2, 41}, LIMIT[] = {47, 21};
constexpr int I2S_DIN = 40, I2S_BCLK = 39, I2S_LRC = 38;
constexpr float PUMP_MAX_DUTY_PCT = 65;
#include "../../wifi_local.h"
constexpr char AP_NAME[] = "MicroDominion", AP_PASSWORD[] = MD_WIFI_PASSWORD;
inline bool due(uint32_t now, uint32_t at) { return int32_t(now - at) >= 0; }
inline float clampPct(float p) { return constrain(p, 0.f, 100.f); }
