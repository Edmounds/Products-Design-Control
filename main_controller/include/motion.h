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
bool calibrating(uint32_t now) { return calibrationActive && !due(now,calibrationUntil); }
void endCalibration() {
  calibrationActive=false;
  calibrationBudget=0;
  lastCalibrationAxis=-1;
}
int32_t moveStart[2], moveGoal[2];
const char *motionError=nullptr;
int rejectedAxis=-1;
float rejectedTarget;
bool rejectMove(const char *reason) { motionError=reason; return false; }
bool rejectTravel(int i,float target) {
  rejectedAxis=i;
  rejectedTarget=target;
  return rejectMove(target<0?"soft_limit_min":"soft_limit_max");
}
bool reachedGoal() {
  return motionReady && axis[0]->getCurrentPosition()==moveGoal[0] &&
    axis[1]->getCurrentPosition()==moveGoal[1];
}
float motionProgress() {
  float total=0, left=0;
  for (int i=0;i<2;++i) {
    total+=fabs(double(moveGoal[i])-moveStart[i]);
    left+=fabs(double(moveGoal[i])-axis[i]->getCurrentPosition());
  }
  return total?clampPct(100*(1-left/total)):100;
}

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
  if (!enabled) { homed=false; endCalibration(); }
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
bool prepareMotion(bool requireHome,bool recovery=false) {
  motionError=nullptr;
  rejectedAxis=-1;
  if (!motionReady) return rejectMove("motion_unavailable");
  if (!enabled) return rejectMove("motor_disabled");
  if (moving()) return rejectMove("motion_busy");
  if (!recovery && limitHit()) return rejectMove("hardware_limit");
  if (requireHome && !homed) return rejectMove("not_homed");
  if (!readyToStep()) return rejectMove("enable_settling");
  for (int i=0;i<2;++i) moveStart[i]=moveGoal[i]=axis[i]->getCurrentPosition();
  return true;
}
bool submitStep(int i,int32_t steps) {
  if (axis[i]->moveTo(steps)==0) { moveGoal[i]=steps; return true; }
  motorEnable(false);
  stopMotion();
  return rejectMove("motion_submit_failed_position_invalid");
}
bool moveTo(Point p) {
  if (!prepareMotion(true)) return false;
  const float target[]={p.x,p.y};
  int32_t steps[2];
  float distance[2];
  for (int i=0;i<2;++i) {
    if (!within(target[i],0,cfg.max[i])) return rejectTravel(i,target[i]);
    const int64_t n=std::min<int64_t>(maxSteps(i),llround(double(target[i])*cfg.scale[i]));
    if (n>INT32_MAX || !stepInBounds(i,n)) return rejectTravel(i,target[i]);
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
      return rejectMove("motion_profile_invalid");
  }
  for (int i=0;i<2;++i)
    if (distance[i] && !submitStep(i,steps[i])) return false;
  return true;
}
bool stepAxis(int i,int steps,bool calibration=false,bool recovery=false) {
  if (!prepareMotion(!calibration && !recovery,recovery)) return false;
  if (!steps || steps < -CALIBRATION_STEP_MAX || steps > CALIBRATION_STEP_MAX)
    return rejectMove("invalid_step_count");
  if (calibration && !calibrating(millis())) return rejectMove("calibration_required");
  if (calibration && calibrationBudget<abs(steps)) return rejectMove("calibration_budget_exceeded");
  const int64_t target=int64_t(axis[i]->getCurrentPosition())+steps;
  const bool trusted=homed && stepInBounds(i,target);
  if ((!trusted && !calibration && !recovery) || target<INT32_MIN || target>INT32_MAX)
    return rejectTravel(i,target/cfg.scale[i]);
  if (axis[i]->setSpeedInHz(recovery?100:400)!=0 || axis[i]->setAcceleration(800)!=0)
    return rejectMove("motion_profile_invalid");
  if (!submitStep(i,target)) return false;
  if (calibration) {
    calibrationBudget-=abs(steps);
    lastCalibrationAxis=i; lastCalibrationSteps=steps;
  }
  if (!trusted) homed=false;
  return true;
}
