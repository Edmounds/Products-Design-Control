#pragma once
#include <FastAccelStepper.h>

#ifndef X_ENA_ACTIVE_LOW
#define X_ENA_ACTIVE_LOW 0
#endif
#ifndef Y_ENA_ACTIVE_LOW
#define Y_ENA_ACTIVE_LOW 0
#endif

constexpr uint16_t DIR_SETUP_US=200;
constexpr uint32_t ENA_SETUP_US=10000;
constexpr int CALIBRATION_STEP_MAX=1000, CALIBRATION_TRAVEL_MAX=5000;
FastAccelStepperEngine engine;
FastAccelStepper *axis[2];
bool homed, enabled, motionReady, recoveringLimit;
uint32_t enabledAt, calibrationUntil;
int calibrationBudget, lastCalibrationAxis=-1, lastCalibrationSteps;
bool calibrationActive;

bool moving() { return motionReady && (axis[0]->isRunning() || axis[1]->isRunning()); }
float pos(int i) { return motionReady ? axis[i]->getCurrentPosition()/cfg.scale[i] : 0; }
const char *zone() {
  if (!homed) return "UNKNOWN";
  if (pos(0)<=cfg.rainEdge) return "RAINFOREST";
  if (pos(0)>=cfg.desertEdge) return "DESERT";
  return "RIVER";
}
bool enaLow(int i) {
  constexpr bool boardPolarity[]={X_ENA_ACTIVE_LOW,Y_ENA_ACTIVE_LOW};
  return boardPolarity[i]!=cfg.enaLow;
}
void motorEnable(bool state) {
  const bool next=state && motionReady;
  if (next && !enabled) enabledAt=micros();
  enabled=next;
  for (int i=0;i<2;++i) digitalWrite(ENA[i],enabled!=enaLow(i));
  if (!enabled) { homed=false; calibrationActive=false; calibrationBudget=0; }
}
void stopMotion() {
  if (!moving()) return;
  for (auto *a:axis) a->forceStopAndNewPosition(a->getCurrentPosition());
  homed=false;
}
void applyDirections() {
  for (int i=0;i<2;++i)
    if (axis[i]) axis[i]->setDirectionPin(DIR[i],!cfg.invert[i],DIR_SETUP_US);
}
void initMotion() {
  for (int i=0;i<2;++i) {
    digitalWrite(ENA[i],enaLow(i));
    pinMode(ENA[i],OUTPUT);
    pinMode(LIMIT[i],INPUT_PULLUP);
  }
  engine.init();
  for (int i=0;i<2;++i) axis[i]=engine.stepperConnectToPin(STEP[i]);
  applyDirections();
  motionReady=axis[0] && axis[1];
  motorEnable(false);
}
bool limitAxis(int i) { return cfg.limits && !digitalRead(LIMIT[i]); }
bool limitHit() { return limitAxis(0) || limitAxis(1); }
bool inBounds(Point p) { return withinTravel(cfg,p); }
int64_t maxSteps(int i) { return int64_t(floor(double(cfg.max[i])*cfg.scale[i])); }
bool stepInBounds(int i,int64_t steps) { return steps>=0 && steps<=maxSteps(i); }
bool readyToStep() { return enabled && !moving() && micros()-enabledAt>=ENA_SETUP_US; }
bool motionSubmitFailed;
bool submitStep(int i,int32_t steps) {
  if (axis[i]->moveTo(steps)==0) return true;
  motionSubmitFailed=true;
  motorEnable(false);
  stopMotion();
  return false;
}
bool moveTo(Point p) {
  motionSubmitFailed=false;
  if (!homed || !readyToStep() || limitHit() || !inBounds(p)) return false;
  const float target[]={p.x,p.y};
  int32_t steps[2];
  float distance[2];
  for (int i=0;i<2;++i) {
    const int64_t n=std::min<int64_t>(maxSteps(i),llround(double(target[i])*cfg.scale[i]));
    if (n>INT32_MAX || !stepInBounds(i,n)) return false;
    steps[i]=n;
    distance[i]=fabs(double(n-axis[i]->getCurrentPosition())/cfg.scale[i]);
  }
  const float total=hypotf(distance[0],distance[1]);
  if (!total) return true;
  for (int i=0;i<2;++i) {
    if (!distance[i]) continue;
    const float ratio=distance[i]/total;
    if (axis[i]->setSpeedInHz(max(1UL,static_cast<unsigned long>(lroundf(cfg.speed*cfg.scale[i]*ratio))))!=0 ||
        axis[i]->setAcceleration(max(1L,lroundf(cfg.accel*cfg.scale[i]*ratio)))!=0)
      return false;
  }
  for (int i=0;i<2;++i)
    if (distance[i] && !submitStep(i,steps[i])) return false;
  return true;
}
bool stepAxis(int i,int steps,bool calibration=false,bool recovery=false) {
  motionSubmitFailed=false;
  if (!readyToStep() || (!recovery && limitHit()) || !steps ||
      steps < -CALIBRATION_STEP_MAX || steps > CALIBRATION_STEP_MAX) return false;
  const bool session=calibration && calibrationActive && calibrationBudget>=abs(steps) && !due(millis(),calibrationUntil);
  const int64_t target=int64_t(axis[i]->getCurrentPosition())+steps;
  const bool trusted=homed && stepInBounds(i,target);
  if ((!trusted && !session && !recovery) || target<INT32_MIN || target>INT32_MAX) return false;
  if (calibration && !session) return false;
  if (axis[i]->setSpeedInHz(recovery?100:400)!=0 || axis[i]->setAcceleration(800)!=0)
    return false;
  if (!submitStep(i,target)) return false;
  if (session) {
    calibrationBudget-=abs(steps);
    lastCalibrationAxis=i; lastCalibrationSteps=steps;
  }
  if (!trusted) homed=false;
  return true;
}
