#pragma once
constexpr int FAN_CHANNEL=2, SERVO_CHANNEL=4, PUMP_CHANNEL=6;
constexpr int SERVO_BITS=14;
float lamp[2], requestedLamp[2], fan, pump, servo;
uint32_t pumpEnd, standbyAt, servoEnd, testLampEnd[2], fanEnd;
constexpr uint32_t PUMP_DRAIN_MS=1000;
uint32_t pumpReadyAt;
bool pumping, dispensing, standby, fanTest, pumpStopped;
bool canStartPump(uint32_t now) {
  if (pumpStopped && due(now,pumpReadyAt)) pumpStopped=false;
  return !pumping && !pumpStopped;
}
void setServo(float angle) {
  servo = constrain(angle, 0.f, 180.f);
  ledcWrite(SERVO_CHANNEL, lroundf((500 + servo * 2000 / 180) * (1UL << SERVO_BITS) / 20000));
}
void setFan(float pct) {
  fan = clampPct(pct);
  ledcWrite(FAN_CHANNEL, lroundf(fan * 255 / 100));
}
void stopPump(bool immediate = false) {
  if (pumping) {
    pumpReadyAt=standbyAt=millis()+PUMP_DRAIN_MS;
    pumpStopped=true;
  }
  pumping = false;
  pump = 0;
  ledcWrite(PUMP_CHANNEL, 0);
  if (immediate) {
    digitalWrite(STBY, LOW);
    standby = false;
  }
}
uint32_t pumpDuty(float pct) {
  return uint32_t(floorf(clampPct(pct) * min(cfg.pumpMax, PUMP_MAX_DUTY_PCT) * 1023 / 10000));
}
bool startPump(float pct, float seconds) {
  if (pct<=0 || seconds<=0) { stopPump(); return true; }
  if (!canStartPump(millis())) return false;
  if (standby) return false;
  const auto duty=pumpDuty(pct);
  if (!duty) return false;
  pump = duty * 100.f / 1023;
  pumpEnd = millis() + uint32_t(min(seconds, float(cfg.manualSeconds)) * 1000);
  pumping = standby = true;
  digitalWrite(STBY, HIGH);
  ledcWrite(PUMP_CHANNEL, duty);
  return true;
}
void dispense() {
  setServo(cfg.servoOpen);
  servoEnd = millis() + cfg.servoMs;
  dispensing = true;
}
void setLamp(int i, float pct) {
  lamp[i] = clampPct(pct);
  ledcWrite(i, lroundf(lamp[i] * 1023 / 100));
}
void safeOutputs() {
  for (int i=0; i<2; ++i) {
    requestedLamp[i] = 0;
    testLampEnd[i] = 0;
    setLamp(i, 0);
  }
  stopPump(true);
  fanTest = dispensing = false;
  setFan(0);
  setServo(cfg.servoClose);
}
bool initActuators() {
  for (int p : {STBY, AIN1, AIN2}) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
  digitalWrite(AIN1, HIGH);
  const int pins[] = {LAMP[0], LAMP[1], FAN, SERVO, PUMP};
  const int freq[] = {1000, 1000, cfg.fanHz, 50, 20000};
  const int bits[] = {10, 10, 8, SERVO_BITS, 10};
  const int channels[] = {0, 1, FAN_CHANNEL, SERVO_CHANNEL, PUMP_CHANNEL};
  bool ready=true;
  for (int i=0;i<5;++i) {
    digitalWrite(pins[i],LOW);
    pinMode(pins[i],OUTPUT);
    if (ledcSetup(channels[i],freq[i],bits[i])>0) {
      ledcWrite(channels[i],0);
      ledcAttachPin(pins[i],channels[i]);
    } else ready=false;
  }
  safeOutputs();
  return ready;
}
void tickActuators(uint32_t now) {
  if (pumping && due(now, pumpEnd)) stopPump();
  if (standby && !pumping && due(now, standbyAt)) {
    digitalWrite(STBY, LOW);
    standby = false;
  }
  if (dispensing && due(now, servoEnd)) { dispensing = false; setServo(cfg.servoClose); }
  if (fanTest && due(now, fanEnd)) { fanTest = false; setFan(0); }
}
