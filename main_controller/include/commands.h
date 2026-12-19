#pragma once
#include <algorithm>
#include <atomic>
#include <deque>
#include <mutex>
#include "vibration.h"

std::atomic<bool> webFault{false};
std::mutex requestsLock, snapshotLock;
String snapshot = "{}";
struct Request { uint32_t id, generation; bool pumpStop; String path, body; };
std::deque<Request> pending;
Request takeover{};
TaskHandle_t controlTaskHandle;
std::atomic<uint32_t> stopGeneration{0};
Vibration vibration(stopGeneration);
uint32_t handledStop, commandId, emergencyId;
bool waitingForTakeover, recoveryStarted, pendingPumpStart;
uint32_t takeoverUntil;
int recoveryAxis, recoveryDirection;
const char *bootFault="";
char deviceId[24]="sim";
#include "command_results.h"

void requestEmergency() {
  vibration.emergencyStop();
  if (controlTaskHandle) xTaskNotifyGive(controlTaskHandle);
}
void processEmergency() {
  const auto generation=stopGeneration.load();
  if (generation==handledStop) return;
  handledStop=generation;
  recoveringLimit=false;
  cancelSpray();
  motorEnable(false);
  safeOutputs();
  stopMotion();
  owner=ESTOP;
  snapshotDirty=true;
  autoTemp=autoRh=false;
  stopTimelapse();
  for (int i=0;i<ACTIONS;++i) completeAction(Action(i),"cancelled_by_estop");
  commandDetail[0]=0;
  uint32_t id;
  {
    std::lock_guard<std::mutex> lock(requestsLock);
    id=0;
    if (generation==stopGeneration.load()) { id=emergencyId; emergencyId=0; }
  }
  while (true) {
    Request old{};
    {
      std::lock_guard<std::mutex> lock(requestsLock);
      if (pending.empty() || pending.front().generation==stopGeneration.load()) break;
      old=std::move(pending.front());
      pending.pop_front();
    }
    recordResult(old.id,"cancelled_by_estop");
  }
  recordResult(takeover.id,"cancelled_by_estop");
  takeover={};
  pendingPumpStart=false;
  recordResult(id,nullptr);
}
uint32_t manualUntil;
bool manual(Owner mode,bool needStopped=true) {
  if (owner==ESTOP) return false;
  if (owner==AUTO_SPRAY || owner==TIMELAPSE_PATROL) {
    if (owner==AUTO_SPRAY) cancelSpray();
    else suspendPatrol();
    if (moving()) {
      for (auto *a:axis) a->stopMove();
      waitingForTakeover=true;
      owner=MANUAL;
      manualUntil=millis()+1500;
      return false;
    }
  }
  if (needStopped && moving()) return false;
  owner=mode;
  manualUntil=millis()+1500;
  return true;
}
void status(JsonDocument &d) {
  d["device_id"]=deviceId;
  d["firmware_version"]="2.0.0";
  d["api_version"]=2;
  d["boot_id"]=camBootId;
  d["snapshot_seq"]=snapshotSequence;
  d["config_revision"]=configRevision;
  d["config_pending"]=writingConfig;
  d["config_fault"]=configFault;
  d["capabilities"]["idempotency_key"]=true;
  d["capabilities"]["explicit_travel"]=true;
  d["capabilities"]["position_feedback"]=false;
  d["mode"]=ownerName[owner]; d["estop"]=owner==ESTOP;
  d["estop_generation"]=handledStop;
  d["startup_fault"]=bootFault[0]?bootFault:webFault.load()?"http_routes_init_failed":configFault;
  d["motion"]["limit_x"]=limitAxis(0); d["motion"]["limit_y"]=limitAxis(1);
  const auto now=millis();
  auto m=d["motion"];
  m["calibration_active"]=calibrating(now);
  m["calibration_remaining"]=calibrating(now)?calibrationBudget:0;
  m["calibration_remaining_ms"]=calibrating(now)?calibrationUntil-now:0;
  m["limits_enabled"]=cfg.limits;
  m["ena_active_low"]=cfg.enaLow;
  m["max_speed_mm_s"]=cfg.speed;
  m["accel_mm_s2"]=cfg.accel;
  m["ready"]=motionReady && homed && readyToStep() && !limitHit() && owner!=ESTOP;
  m["command_id"]=runningIds[AXES];
  if (moving() || runningIds[AXES]) {
    m["target_x"]=moveGoal[0]/cfg.scale[0]; m["target_y"]=moveGoal[1]/cfg.scale[1];
    m["progress_pct"]=motionProgress();
  }
  sprayStatus(d,now);
  const char *names[]={"rain","desert"};
  for (int i=0;i<2;++i) {
    const auto r=reading(i);
    d["sensors"][names[i]]["ok"]=r.ok && !sensorExpired(r);
    d["sensors"][names[i]]["temp"]=r.t; d["sensors"][names[i]]["rh"]=r.rh;
    d["sensors"][names[i]]["fault"]=sensorExpired(r)
      ? "AHT20_OFFLINE" : (r.tripped ? "HEATER_LOCKOUT" : "");
  }
  d["motion"]["homed"]=homed; d["motion"]["enabled"]=enabled; d["motion"]["moving"]=moving();
  d["motion"]["x_ena_active_low"]=enaLow(0); d["motion"]["y_ena_active_low"]=enaLow(1);
  d["motion"]["x"]=pos(0); d["motion"]["y"]=pos(1); d["motion"]["zone"]=zone();
  d["motion"]["x_max"]=cfg.max[0]; d["motion"]["y_max"]=cfg.max[1];
  d["motion"]["x_steps_per_mm"]=cfg.scale[0]; d["motion"]["y_steps_per_mm"]=cfg.scale[1];
  d["motion"]["x_invert_dir"]=cfg.invert[0]; d["motion"]["y_invert_dir"]=cfg.invert[1];
  d["zones"]["rain_x_max"]=cfg.rainEdge; d["zones"]["desert_x_min"]=cfg.desertEdge;
  d["actuators"]["lamp_rain"]=lamp[0]; d["actuators"]["lamp_desert"]=lamp[1];
  d["actuators"]["fan"]=fan; d["actuators"]["pump"]=pump; d["actuators"]["servo_deg"]=servo;
  d["actuators"]["pump_max_pct"]=cfg.pumpMax;
  d["actuators"]["manual_pump_sec"]=cfg.manualSeconds;
  d["actuators"]["pump_remaining_ms"]=pumping?timeLeft(now,pumpEnd):0;
  d["feeder"]["dispensing"]=dispensing;
  d["actuators"]["fan_hz"]=cfg.fanHz;
  const auto vib=vibration.status();
  d["vibration"]["ready"]=vib.ready;
  d["vibration"]["active"]=vib.settings.mode!=VibrationMode::Off;
  d["vibration"]["mode"]=vibrationModeName(vib.settings.mode);
  d["vibration"]["frequency_hz"]=vib.settings.frequency;
  d["vibration"]["amplitude_pct"]=vib.settings.amplitude;
  d["vibration"]["duration_s"]=vib.settings.duration;
  d["vibration"]["remaining_ms"]=vib.remainingMs;
  d["feeder"]["servo_close_deg"]=cfg.servoClose; d["feeder"]["servo_open_deg"]=cfg.servoOpen;
  d["feeder"]["servo_open_ms"]=cfg.servoMs;
  d["climate"]["auto_temp"]=autoTemp; d["climate"]["auto_rh"]=autoRh;
  d["climate"]["rain_t"]=cfg.targetT[0]; d["climate"]["desert_t"]=cfg.targetT[1];
  d["climate"]["rain_rh"]=cfg.targetRh[0]; d["climate"]["desert_rh"]=cfg.targetRh[1];
  d["climate"]["rain_auto_rh"]=cfg.humidify[0]; d["climate"]["desert_auto_rh"]=cfg.humidify[1];
  d["climate"]["hyst"]=cfg.hyst; d["climate"]["pulse_sec"]=cfg.pulse;
  d["climate"]["cooldown_s"]=cfg.cooldown; d["climate"]["per_hour"]=cfg.perHour;
  d["climate"]["per_day"]=cfg.perDay;
  for (int i=0;i<2;++i) {
    auto points=d["climate"][i ? "desert_points" : "spray_points"].to<JsonArray>();
    for (int j=0;j<cfg.sprayCount[i];++j) {
      auto p=points.add<JsonObject>();
      p["x"]=cfg.spray[i][j].x; p["y"]=cfg.spray[i][j].y;
    }
  }
  d["timelapse"]["active"]=lapseActive; d["timelapse"]["mode"]=cfg.patrol?"patrol":"stationary";
  d["timelapse"]["interval_s"]=cfg.interval; d["timelapse"]["settle_ms"]=cfg.settle;
  d["timelapse"]["framesize"]=cfg.frameSize; d["timelapse"]["shots"]=cfg.patrol?shots:(camStatus["timelapse_shots"] | 0U);
  d["timelapse"]["http_code"]=lapseCode;
  d["timelapse"]["remote_state"]=lapseState();
  d["timelapse"]["remote_active"]=remoteLapseActive;
  auto views=d["timelapse"]["points"].to<JsonArray>();
  for (int i=0;i<cfg.viewCount;++i) {
    auto p=views.add<JsonObject>(); p["x"]=cfg.views[i].x; p["y"]=cfg.views[i].y;
  }
  d["cam"].set(camStatus.as<JsonObjectConst>());
  d["cam"]["online"]=cameraOnline(); d["cam"]["ip"]=CAM_IP;
  if (camSeen) d["cam"]["heartbeat_age_ms"]=millis()-heartbeatAt;
  d["test"]["camera_ms"]=cameraTestMs;
  d["test"]["camera_http_code"]=cameraTestCode;
  d["test"]["camera_pending"]=testJob!=0;
  d["last_error"]=errorText;
  d["snapshot_at"]=millis();
}
bool number(JsonVariantConst v,float lo,float hi) {
  return v.is<float>() && isfinite(v.as<float>()) && v.as<float>()>=lo && v.as<float>()<=hi;
}
template<class T> bool field(JsonObjectConst o,const char *key,T &dst,float lo,float hi) {
  if (o[key].isUnbound()) return true;
  if (!number(o[key],lo,hi)) return false;
  if (std::is_integral<T>::value && !o[key].is<T>()) return false;
  dst=o[key].as<T>();
  return true;
}
bool flag(JsonObjectConst o,const char *key,bool &dst) {
  if (o[key].isUnbound()) return true;
  if (!o[key].is<bool>()) return false;
  dst=o[key].as<bool>(); return true;
}
int axisIndex(const char *s) { return strcmp(s,"x")==0?0:strcmp(s,"y")==0?1:-1; }
Point point(JsonVariantConst o) { return {o["x"] | NAN,o["y"] | NAN}; }
bool pointList(JsonObjectConst o,const char *key,Point *p,uint8_t &count,size_t capacity,int i=-1) {
  if (o[key].isUnbound()) return true;
  auto list=o[key].as<JsonArrayConst>();
  if (!list.size() || list.size()>capacity) return false;
  count=0;
  for (auto item:list) {
    auto v=point(item);
    if (i<0 ? !inBounds(v) : !zoneMatches(i,v)) return false;
    p[count++]=v;
  }
  return true;
}

#include "config_effects.h"
#include "actuator_command.h"

const char *motionResult(bool ok) {
  JsonDocument detail;
  if (!ok) {
    if (rejectedAxis>=0) {
      detail["axis"]=rejectedAxis?"y":"x";
      detail["target_mm"]=rejectedTarget; detail["min_mm"]=0; detail["max_mm"]=cfg.max[rejectedAxis];
      serializeJson(detail,commandDetail,sizeof commandDetail);
    }
    return motionError;
  }
  detail["target_x"]=moveGoal[0]/cfg.scale[0];
  detail["target_y"]=moveGoal[1]/cfg.scale[1];
  serializeJson(detail,commandDetail,sizeof commandDetail);
  if (moving()) watchAction(AXES);
  else if (!reachedGoal()) return "motion_interrupted";
  return nullptr;
}

const char *command(const String &path, JsonObjectConst o) {
  constexpr auto INVALID="invalid_parameters", BUSY="motion_busy";
  if (path=="/api/cam/heartbeat") {
    if (strcmp(o["ip"] | "",CAM_IP)) return INVALID;
    const bool known=cameraOnline();
    camStatus.set(o); heartbeatAt=millis(); camSeen=true;
    reconcileRemote(o,known);
    return nullptr;
  }
  if (path=="/api/estop") {
    if (o["active"]==true) { requestEmergency(); return nullptr; }
    if (o["active"]!=false || o["confirmed"]!=true || !o["generation"].is<uint32_t>()) return INVALID;
    if (owner!=ESTOP || o["generation"].as<uint32_t>()!=handledStop ||
        handledStop!=stopGeneration.load()) return "stale_estop_generation";
    if (bootFault[0]) return bootFault;
    if (webFault.load()) return "http_routes_init_failed";
    if (limitHit() || recoveringLimit || enabled || moving()) return "reset_interlock";
    owner=IDLE;
    return nullptr;
  }
  if (path=="/api/timelapse/config" && o.size()==1 && o["active"]==false) {
    stopTimelapse(); return nullptr;
  }
  if (path=="/api/motion/exit_limit") {
    const int i=axisIndex(o["axis"] | "");
    const int direction=o["direction"] | 0;
    if (i<0 || (direction!=-1 && direction!=1) || !o["direction"].is<int>() || o["confirmed"]!=true) return INVALID;
    if (bootFault[0] || webFault.load() || owner!=ESTOP || o["generation"]!=handledStop ||
        handledStop!=stopGeneration.load() || !motionReady || recoveringLimit || moving() ||
        !limitAxis(i) || limitAxis(1-i)) return "recovery_interlock";
    motorEnable(true);
    recoveringLimit=true;
    recoveryAxis=i; recoveryDirection=direction; recoveryStarted=false;
    watchAction(RECOVERY);
    return nullptr;
  }
  if (bootFault[0]) return bootFault;
  if (webFault.load()) return "http_routes_init_failed";
  if (owner==ESTOP) return "estop_active";
  if (path=="/api/vibration") {
    auto next=vibration.status().settings;
    const bool hasMode=!o["mode"].isUnbound(), hasActive=!o["active"].isUnbound();
    bool active=next.mode!=VibrationMode::Off;
    if ((hasMode && !parseVibrationMode(o["mode"].as<const char *>(),next.mode)) ||
        !field(o,"frequency_hz",next.frequency,30,500) ||
        !field(o,"amplitude_pct",next.amplitude,5,90) ||
        !field(o,"duration_s",next.duration,0,30) || !flag(o,"active",active)) return INVALID;
    if (hasActive) {
      if (hasMode && active!=(next.mode!=VibrationMode::Off)) return INVALID;
      if (!active) next.mode=VibrationMode::Off;
      else if (next.mode==VibrationMode::Off) next.mode=VibrationMode::Continuous;
    }
    const char *fault=vibration.apply(next,hasMode || hasActive,
                           (hasActive && active) || !o["duration_s"].isUnbound(),handledStop);
    if (!fault && (hasMode || hasActive)) {
      if (next.mode==VibrationMode::Off) completeAction(VIB_TEST,"vibration_stopped");
      else watchAction(VIB_TEST);
    }
    return fault;
  }
  if (path=="/api/motion/calibration_session") {
    if (o["active"].is<bool>() && o["active"]==false) {
      if (moving()) return BUSY;
      endCalibration();
      return nullptr;
    }
    if (o["confirmed"]!=true || (!o["active"].isUnbound() && !o["active"].is<bool>())) return INVALID;
    if (!motionReady) return "motion_unavailable";
    if (!enabled) return "motor_disabled";
    if (!homed) return "not_homed";
    if (limitHit()) return "hardware_limit";
    if (!manual(CALIBRATION)) return BUSY;
    if (calibrationActive && !due(millis(),calibrationUntil)) return "calibration_already_active";
    calibrationUntil=millis()+60000;
    calibrationBudget=CALIBRATION_TRAVEL_MAX;
    calibrationActive=true; lastCalibrationAxis=-1;
    return nullptr;
  }
  if (path=="/api/motion/enable" || path=="/api/motion/set_origin") {
    if (path.endsWith("/enable") && !o["enabled"].is<bool>()) return INVALID;
    if (!manual(CALIBRATION)) return BUSY;
    if (!motionReady) return "motion_unavailable";
    if (limitHit() && (path.endsWith("/set_origin") || o["enabled"]==true)) return "hardware_limit";
    if (path.endsWith("/enable")) motorEnable(o["enabled"]);
    else {
      if (calibrationActive && !due(millis(),calibrationUntil)) return "calibration_session_active";
      motorEnable(true);
      for (auto *a:axis) a->setCurrentPosition(0);
      homed=true;
    }
    return nullptr;
  }
  if (path=="/api/motion/move") {
    auto p=point(o);
    bool relative=false;
    if (!isfinite(p.x) || !isfinite(p.y) || !flag(o,"relative",relative)) return INVALID;
    if (!manual(MANUAL)) return BUSY;
    if (relative) { p.x+=pos(0); p.y+=pos(1); }
    return motionResult(moveTo(p));
  }
  if (path=="/api/motion/step") {
    const int i=axisIndex(o["axis"] | "");
    if (i<0 || !o["steps"].is<int>()) return INVALID;
    if (!calibrating(millis())) return "calibration_required";
    if (!manual(CALIBRATION)) return BUSY;
    return motionResult(stepAxis(i,o["steps"],true));
  }
  const bool changesConfig=path=="/api/motion/calibrate" || path=="/api/zones/config" ||
    path=="/api/climate/config" || path=="/api/feeder/config" || path=="/api/timelapse/config";
  if (changesConfig && writingConfig) return "config_save_pending";
  Config next=cfg;
  if (path=="/api/motion/calibrate") {
    const bool editTravel=!o["x_max"].isUnbound() || !o["y_max"].isUnbound();
    if (editTravel && (enabled || moving())) return "release_before_travel_edit";
    if (!manual(CALIBRATION)) return BUSY;
    const int i=axisIndex(o["axis"] | ""), j=axisIndex(o["set_max"] | "");
    bool rehome=false;
    if (editTravel) {
      if (o["confirmed"]!=true || !o["axis"].isUnbound() || !o["set_max"].isUnbound() ||
          !field(o,"x_max",next.max[0],1,10000) || !field(o,"y_max",next.max[1],1,10000))
        return INVALID;
    } else if (!o["axis"].isUnbound()) {
      if (i<0 || !o["steps"].is<int>() || !number(o["steps"],-CALIBRATION_STEP_MAX,CALIBRATION_STEP_MAX) ||
          !number(o["measured_mm"],0.01,10000) || !calibrationActive ||
          due(millis(),calibrationUntil) || lastCalibrationAxis!=i ||
          o["steps"].as<int>()!=lastCalibrationSteps) return INVALID;
      next.scale[i]=fabsf(o["steps"].as<float>())/o["measured_mm"].as<float>();
      if (next.scale[i]<1 || next.scale[i]>500) return INVALID;
      rehome=true;
    } else if (!o["set_max"].isUnbound()) {
      if (j<0) return INVALID;
      if (!homed || !enabled) return "not_homed";
      if (!inBounds({pos(0),pos(1)}) || pos(j)<1) return "invalid_travel";
      next.max[j]=pos(j);
    } else {
      auto inv=o["invert_dir"].as<JsonObjectConst>();
      if ((!o["invert_dir"].isUnbound() && inv["x"].isUnbound() && inv["y"].isUnbound()) ||
          (o["invert_dir"].isUnbound() && o["ena_active_low"].isUnbound() && o["limits_enabled"].isUnbound() &&
           o["max_speed_mm_s"].isUnbound() && o["accel_mm_s2"].isUnbound())) return INVALID;
      if (!flag(inv,"x",next.invert[0]) || !flag(inv,"y",next.invert[1]) ||
          !flag(o,"ena_active_low",next.enaLow) || !flag(o,"limits_enabled",next.limits) ||
          !field(o,"max_speed_mm_s",next.speed,1,100) || !field(o,"accel_mm_s2",next.accel,1,500))
        return INVALID;
      rehome=next.invert[0]!=cfg.invert[0] || next.invert[1]!=cfg.invert[1] || next.enaLow!=cfg.enaLow;
    }
    if (const char *fault=invalidGeometry(next)) return fault;
    return stageConfig(next,rehome?REHOME:SETTINGS);
  }
  if (path=="/api/zones/config") {
    if (!manual(CALIBRATION)) return BUSY;
    if (o["set_from_current"].is<const char *>()) {
      if (!homed || !enabled || !inBounds({pos(0),pos(1)})) return "not_homed";
      String edge=o["set_from_current"].as<const char *>();
      if (edge=="rain_x_max") next.rainEdge=pos(0);
      else if (edge=="desert_x_min") next.desertEdge=pos(0);
      else return INVALID;
    } else if (!field(o,"rain_x_max",next.rainEdge,0,cfg.max[0]) ||
               !field(o,"desert_x_min",next.desertEdge,0,cfg.max[0])) return INVALID;
    if (o["set_from_current"].isUnbound() && o["rain_x_max"].isUnbound() && o["desert_x_min"].isUnbound())
      return INVALID;
    if (const char *fault=invalidGeometry(next)) return fault;
    return stageConfig(next);
  }
  if (path=="/api/actuators") return actuatorCommand(o);
  if (path=="/api/feeder/config") {
    if (!field(o,"servo_close_deg",next.servoClose,0,180) || !field(o,"servo_open_deg",next.servoOpen,0,180) ||
        !field(o,"servo_open_ms",next.servoMs,50,10000)) return INVALID;
    return stageConfig(next);
  }
  if (path=="/api/feeder/dispense") {
    if (!manual(MANUAL,false)) return BUSY;
    if (dispensing) return "feeder_busy";
    dispense(); watchAction(FEED); return nullptr;
  }
  if (path=="/api/climate/config") {
    // The runtime switch is not an NVS setting. Stopping does not require
    // a working flash chip and must not reset a latched pump fault.
    if (o.size()==1 && o["auto_rh"].is<bool>() && !o["auto_rh"].as<bool>()) {
      autoRh=false;
      return nullptr;
    }
    bool temp=autoTemp, rh=autoRh;
    if (!flag(o,"auto_temp",temp) || !flag(o,"auto_rh",rh) ||
        !flag(o,"rain_auto_rh",next.humidify[0]) || !flag(o,"desert_auto_rh",next.humidify[1]) ||
        !field(o,"rain_t",next.targetT[0],0,34) || !field(o,"desert_t",next.targetT[1],0,34) ||
        !field(o,"rain_rh",next.targetRh[0],1,100) || !field(o,"desert_rh",next.targetRh[1],1,100) ||
        !field(o,"hyst",next.hyst,0,20) || !field(o,"pulse_sec",next.pulse,1,15) ||
        !field(o,"cooldown_s",next.cooldown,1,65535) || !field(o,"per_hour",next.perHour,1,100) ||
        !field(o,"per_day",next.perDay,1,100) || !field(o,"pump_max_pct",next.pumpMax,0,65) ||
        !field(o,"manual_pump_sec",next.manualSeconds,1,15) ||
        !pointList(o,"spray_points",next.spray[0],next.sprayCount[0],3,0) ||
        !pointList(o,"desert_points",next.spray[1],next.sprayCount[1],3,1)) return INVALID;
    if (!o["fan_hz"].isUnbound()) {
      if (!o["fan_hz"].is<int>()) return INVALID;
      const int hz=o["fan_hz"];
      if (hz!=1000 && hz!=25000) return INVALID;
      next.fanHz=hz;
    }
    return stageConfig(next,CLIMATE,temp,rh);
  }
  if (path=="/api/timelapse/config") {
    bool active=lapseActive;
    String mode=o["mode"] | (cfg.patrol?"patrol":"stationary");
    next.patrol=mode=="patrol";
    if ((mode!="patrol" && mode!="stationary") || !flag(o,"active",active) ||
        !field(o,"interval_s",next.interval,1,65535) || !field(o,"settle_ms",next.settle,100,10000) ||
        !field(o,"framesize",next.frameSize,13,14) ||
        !pointList(o,"points",next.views,next.viewCount,4)) return INVALID;
    if (const char *fault=invalidGeometry(next)) return fault;
    if (active && next.patrol && (!homed || !enabled)) return "not_homed";
    if (active && !cameraOnline()) return "camera_offline";
    if (!active && o["active"].isUnbound()) return stageConfig(next);
    return stageConfig(next,LAPSE,false,false,active);
  }
  if (path=="/api/test/run") {
    String device=o["device"] | "";
    if (device=="vibration") {
      VibrationSettings test;
      test.mode=VibrationMode::Pulse;
      test.duration=3;
      const auto error=vibration.apply(test,true,true,handledStop);
      if (!error) watchAction(VIB_TEST);
      return error;
    }
    if (device=="rain_aht" || device=="desert_aht")
      return reading(device=="rain_aht"?0:1).ok?nullptr:"sensor_offline";
    if (device=="camera") {
      if (testJob) return "camera_test_busy";
      cameraTestCode=0; cameraTestMs=0;
      if (!cameraOnline() || !(camStatus["sd_ok"] | false)) return "camera_or_sd_offline";
      cameraTestStarted=millis();
      testJob=cameraPost("/api/capture?session=tests&tag=test");
      if (!testJob) return "camera_queue_full";
      watchAction(CAMERA_TEST);
      return nullptr;
    }
    bool negative=false;
    if (!flag(o,"negative",negative)) return INVALID;
    if (!manual(MANUAL)) return BUSY;
    if (device=="pump" && !pumping && !canStartPump(millis())) {
      waitingForTakeover=pendingPumpStart=true;
      takeoverUntil=pumpReadyAt;
      return "pump_draining";
    }
    if (device=="lamp_rain" || device=="lamp_desert") {
      const int i=device=="lamp_desert";
      auto r=reading(i);
      if (r.tripped || sensorExpired(r)) return "heater_lockout";
      requestedLamp[i]=30; testLampEnd[i]=millis()+3000;
      watchAction(i?DESERT_TEST:RAIN_TEST);
    } else if (device=="pump") {
      if (!startPump(50,2)) return "pump_draining_or_active";
      watchAction(PUMP_RUN);
    } else if (device=="fan") {
      setFan(50); fanTest=true; fanEnd=millis()+3000;
      watchAction(FAN_TEST);
    } else if (device=="servo") {
      if (dispensing) return "feeder_busy";
      dispense(); watchAction(FEED);
    } else if (device=="x" || device=="y") return motionResult(stepAxis(device=="y",negative?-200:200));
    else return INVALID;
    return nullptr;
  }
  return "unknown_endpoint";
}

void publish() {
  ++snapshotSequence;
  JsonDocument d;
  status(d);
  String result;
  serializeJson(d,result);
  std::lock_guard<std::mutex> lock(snapshotLock);
  snapshot=std::move(result);
  publishedSequence.store(snapshotSequence);
  snapshotDirty=false;
}
constexpr uint32_t RESULT_RETAIN_MS=30000;
// Compact comparison for accidental request-id reuse, never for authentication.
uint64_t signature(const String &path,const String &body) {
  uint64_t value=14695981039346656037ULL;
  for (const char *part:{path.c_str(),body.c_str()}) {
    do { value=(value ^ uint8_t(*part))*1099511628211ULL; } while (*part++);
  }
  return value;
}
bool enqueue(String path,String body,bool stop,bool pumpStop,uint32_t &id,
             const char *key="",bool *conflict=nullptr) {
  if (stop || pumpStop || path=="/api/cam/heartbeat") key="";
  const auto sig=*key?signature(path,body):0;
  if (conflict) *conflict=false;
  std::lock_guard<std::mutex> lock(requestsLock);
  id=0;
  if (!controlTaskHandle) return false;
  if (stop && emergencyId) {
    id=emergencyId;
    requestEmergency();
    return true;
  }
  if (*key) {
    for (const auto &r:commandResults) {
      if (!r.id || (r.done && millis()-r.at>=RESULT_RETAIN_MS) || strcmp(r.key,key)) continue;
      if (sig!=r.requestSignature) { if (conflict) *conflict=true; return false; }
      id=r.id;
      return true;
    }
  }
  if (!stop && pending.size()>=12) return false;
  if (path!="/api/cam/heartbeat") {
    auto next=commandId;
    for (size_t n=0;n<RESULT_SLOTS;++n) {
      if (!++next) ++next;
      auto &slot=commandResults[next%RESULT_SLOTS];
      if (!slot.id || (slot.done && millis()-slot.at>=RESULT_RETAIN_MS) ||
          (stop && n+1==RESULT_SLOTS)) {
        id=commandId=next;
        slot={}; slot.id=id; slot.at=millis(); slot.requestSignature=sig;
        strlcpy(slot.key,key,sizeof slot.key);
        break;
      }
    }
    if (!id) return false;
  }
  if (stop) {
    emergencyId=id;
    requestEmergency();
  } else {
    pending.push_back({id,stopGeneration.load(),pumpStop,std::move(path),std::move(body)});
  }
  return true;
}
void tickWeb() {
  ConfigResult saved;
  if (configResults && xQueueReceive(configResults,&saved,0)==pdTRUE) {
    const char *fault=applyConfig(saved.ok);
    recordResult(saved.command,fault);
  }
  Request request{};
  if ((takeover.id && pendingPumpStart) || writingConfig) {
    {
      std::lock_guard<std::mutex> lock(requestsLock);
      const auto stop=std::find_if(pending.begin(),pending.end(),[](const Request &r) { return r.pumpStop; });
      if (stop!=pending.end()) { request=std::move(*stop); pending.erase(stop); }
    }
    if (request.id && request.generation==stopGeneration.load()) {
      commandDetail[0]=0;
      recordResult(takeover.id,"cancelled_by_pump_stop");
      takeover={};
    }
  }
  if (request.path.isEmpty() && writingConfig) return;
  if (request.path.isEmpty() && takeover.id && !moving() && due(millis(),takeoverUntil)) {
    request=std::move(takeover);
    takeover={};
  } else if (request.path.isEmpty() && !takeover.id) {
    std::lock_guard<std::mutex> lock(requestsLock);
    if (!pending.empty()) { request=std::move(pending.front()); pending.pop_front(); }
  }
  if (!request.path.isEmpty()) {
    commandDetail[0]=0;
    waitingForTakeover=false;
    pendingPumpStart=false;
    takeoverUntil=millis();
    trackingAction=false;
    const bool wasWriting=writingConfig;
    executingCommand=request.id;
    JsonDocument d;
    const char *e=request.generation!=stopGeneration.load()?"cancelled_by_estop":
      (deserializeJson(d,request.body) || !d.is<JsonObject>()?
        "invalid_json":command(request.path,d.as<JsonObjectConst>()));
    executingCommand=0;
    if (waitingForTakeover && request.id) takeover=std::move(request);
    else if (request.id) {
      if (!trackingAction && (e || wasWriting || !writingConfig))
        recordResult(request.id,e,commandDetail);
    }
  }
}
