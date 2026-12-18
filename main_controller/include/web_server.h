#pragma once
#include <esp_http_server.h>
#include <lwip/sockets.h>
#include <atomic>
#include <deque>
#include <mutex>
#include "vibration.h"
#include "web_ui_gz.h"

httpd_handle_t server;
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
constexpr size_t RESULT_SLOTS=128;
struct CommandResult { uint32_t id, at; bool done; const char *error; char detail[256]; };
CommandResult commandResults[RESULT_SLOTS];
char commandDetail[256];
void recordResult(uint32_t id,const char *error) {
  if (!id) return;
  std::lock_guard<std::mutex> lock(requestsLock);
  auto &r=commandResults[id%RESULT_SLOTS];
  if (r.id!=id) return;
  r.done=true; r.error=error; r.at=millis();
  strlcpy(r.detail,commandDetail,sizeof r.detail);
}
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
  autoTemp=autoRh=false;
  stopTimelapse();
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
String errorText;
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
  d["mode"]=ownerName[owner]; d["estop"]=owner==ESTOP;
  d["estop_generation"]=handledStop;
  d["startup_fault"]=bootFault[0]?bootFault:webFault.load()?"http_routes_init_failed":configFault;
  d["motion"]["limit_x"]=limitAxis(0); d["motion"]["limit_y"]=limitAxis(1);
  d["motion"]["calibration_remaining"]=(!calibrationActive || due(millis(),calibrationUntil))?0:calibrationBudget;
  d["climate"]["budget_ready"]=humidityBudgetReady;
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
bool pointList(JsonObjectConst o,const char *key,Point *p,uint8_t &count,int capacity,int i=-1) {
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

const char *command(const String &path, JsonObjectConst o) {
  constexpr auto INVALID="invalid_parameters", BUSY="motion_busy_or_not_homed", NVS="nvs_write_failed";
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
    return vibration.apply(next,hasMode || hasActive,
                           (hasActive && active) || !o["duration_s"].isUnbound(),handledStop);
  }
  if (path=="/api/motion/calibration_session") {
    if (o["confirmed"]!=true || !motionReady || !enabled || !homed || limitHit()) return BUSY;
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
    if (!motionReady || (limitHit() && (path.endsWith("/set_origin") || o["enabled"]==true))) return BUSY;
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
    if (!isfinite(p.x) || !isfinite(p.y)) return INVALID;
    if (!manual(MANUAL)) return BUSY;
    if (o["relative"] | false) { p.x+=pos(0); p.y+=pos(1); }
    return moveTo(p)?nullptr:(motionSubmitFailed?"motion_submit_failed_position_invalid":"soft_limit_or_motion_unavailable");
  }
  if (path=="/api/motion/step") {
    const int i=axisIndex(o["axis"] | "");
    if (i<0 || !o["steps"].is<int>()) return INVALID;
    if (!manual(CALIBRATION)) return BUSY;
    return stepAxis(i,o["steps"],true)?nullptr:(motionSubmitFailed?"motion_submit_failed_position_invalid":"calibration_session_or_step_limit");
  }
  const bool changesConfig=path=="/api/motion/calibrate" || path=="/api/zones/config" ||
    path=="/api/climate/config" || path=="/api/feeder/config" || path=="/api/timelapse/config";
  if (changesConfig && writingConfig) return "config_save_pending";
  Config next=cfg;
  if (path=="/api/motion/calibrate") {
    if (!manual(CALIBRATION)) return BUSY;
    const int i=axisIndex(o["axis"] | ""), j=axisIndex(o["set_max"] | "");
    bool rehome=false;
    if (!o["axis"].isUnbound()) {
      if (i<0 || !o["steps"].is<int>() || !number(o["steps"],-CALIBRATION_STEP_MAX,CALIBRATION_STEP_MAX) ||
          !number(o["measured_mm"],0.01,10000) || !calibrationActive ||
          due(millis(),calibrationUntil) || lastCalibrationAxis!=i ||
          o["steps"].as<int>()!=lastCalibrationSteps) return INVALID;
      next.scale[i]=fabsf(o["steps"].as<float>())/o["measured_mm"].as<float>();
      if (next.scale[i]<1 || next.scale[i]>500) return INVALID;
      rehome=true;
    } else if (!o["set_max"].isUnbound()) {
      if (j<0) return INVALID;
      if (!homed || !enabled || !inBounds({pos(0),pos(1)}) || pos(j)<1) return BUSY;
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
    if (rehome) motorEnable(false);
    if (!saveConfig(next)) return NVS;
    if (rehome) { motorEnable(false); applyDirections(); }
    return nullptr;
  }
  if (path=="/api/zones/config") {
    if (!manual(CALIBRATION)) return BUSY;
    if (o["set_from_current"].is<const char *>()) {
      if (!homed || !enabled || !inBounds({pos(0),pos(1)})) return BUSY;
      String edge=o["set_from_current"].as<const char *>();
      if (edge=="rain_x_max") next.rainEdge=pos(0);
      else if (edge=="desert_x_min") next.desertEdge=pos(0);
      else return INVALID;
    } else if (!field(o,"rain_x_max",next.rainEdge,0,cfg.max[0]) ||
               !field(o,"desert_x_min",next.desertEdge,0,cfg.max[0])) return INVALID;
    if (o["set_from_current"].isUnbound() && o["rain_x_max"].isUnbound() && o["desert_x_min"].isUnbound())
      return INVALID;
    if (const char *fault=invalidGeometry(next)) return fault;
    return saveConfig(next)?nullptr:NVS;
  }
  if (path=="/api/actuators") {
    float heat[2]={requestedLamp[0],requestedLamp[1]}, f=fan, p=0, seconds=cfg.manualSeconds, a=servo;
    if (!field(o,"lamp_rain",heat[0],0,100) || !field(o,"lamp_desert",heat[1],0,100) ||
        !field(o,"fan",f,0,100) || !field(o,"pump_pct",p,0,100) || !field(o,"pump_sec",seconds,0,3600) ||
        !field(o,"servo_deg",a,0,180)) return INVALID;
    if (p>0 && seconds>0 && cfg.pumpMax==0) return "pump_disabled";
    if (!manual(MANUAL,false)) return BUSY;
    if (p>0 && seconds>0 && !pumping && !canStartPump(millis())) {
      waitingForTakeover=pendingPumpStart=true;
      takeoverUntil=pumpReadyAt;
      return "pump_draining";
    }
    bool locked=false, pumpRejected=false;
    JsonDocument lamps;
    for (int i=0;i<2;++i) {
      const char *key=i?"lamp_desert":"lamp_rain";
      if (o[key].isUnbound()) continue;
      const auto r=reading(i);
      const bool blocked=r.tripped || sensorExpired(r);
      requestedLamp[i]=blocked?0:heat[i];
      testLampEnd[i]=0;
      autoTemp=false;
      lamps[key]["requested"]=heat[i];
      if (blocked) setLamp(i,0);
      lamps[key]["applied"]=lamp[i];
      lamps[key]["target"]=requestedLamp[i];
      lamps[key]["reason"]=blocked?(sensorExpired(r)?"sensor_stale":"heater_lockout"):"";
      locked|=blocked && heat[i]>0;
    }
    if (!lamps.isNull()) serializeJson(lamps,commandDetail,sizeof commandDetail);
    if (!o["fan"].isUnbound()) { fanTest=false; setFan(f); }
    if (!o["pump_pct"].isUnbound()) pumpRejected=!startPump(p,seconds);
    if (!o["servo_deg"].isUnbound()) { dispensing=false; setServo(a); }
    return locked?"heater_lockout":pumpRejected?"pump_draining_or_active":nullptr;
  }
  if (path=="/api/feeder/config") {
    if (!field(o,"servo_close_deg",next.servoClose,0,180) || !field(o,"servo_open_deg",next.servoOpen,0,180) ||
        !field(o,"servo_open_ms",next.servoMs,50,10000)) return INVALID;
    return saveConfig(next)?nullptr:NVS;
  }
  if (path=="/api/feeder/dispense") {
    if (!manual(MANUAL,false)) return BUSY;
    dispense(); return nullptr;
  }
  if (path=="/api/climate/config") {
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
    const bool changedFan=next.fanHz!=cfg.fanHz;
    const bool changedPump=next.pumpMax!=cfg.pumpMax;
    if (!saveConfig(next)) return NVS;
    if (changedFan) {
      if (ledcSetup(FAN_CHANNEL,cfg.fanHz,8)<=0) { setFan(0); return "fan_pwm_init_failed"; }
      setFan(fan);
    }
    if (changedPump) stopPump(true);
    if (autoTemp!=temp) for (float &p:requestedLamp) p=0;
    autoTemp=temp; autoRh=rh;
    return nullptr;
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
    if (active && next.patrol && (!homed || !enabled)) return BUSY;
    if (active && !cameraOnline()) return "camera_offline";
    if (!saveConfig(next)) return NVS;
    configureTimelapse(active);
    return nullptr;
  }
  if (path=="/api/test/run") {
    String device=o["device"] | "";
    if (device=="vibration") {
      VibrationSettings test;
      test.mode=VibrationMode::Pulse;
      test.duration=3;
      return vibration.apply(test,true,true,handledStop);
    }
    if (device=="rain_aht" || device=="desert_aht")
      return reading(device=="rain_aht"?0:1).ok?nullptr:"sensor_offline";
    if (device=="camera") {
      if (testJob) return "camera_test_busy";
      cameraTestCode=0; cameraTestMs=0;
      if (!cameraOnline() || !(camStatus["sd_ok"] | false)) return "camera_or_sd_offline";
      cameraTestStarted=millis();
      testJob=cameraPost("/api/capture?session=tests&tag=test");
      return testJob?nullptr:"camera_queue_full";
    }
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
    } else if (device=="pump") return startPump(50,2)?nullptr:"pump_draining_or_active";
    else if (device=="fan") { setFan(50); fanTest=true; fanEnd=millis()+3000; }
    else if (device=="servo") dispense();
    else if (device=="x" || device=="y") return stepAxis(device=="y",(o["negative"] | false)?-200:200)?nullptr:(motionSubmitFailed?"motion_submit_failed_position_invalid":"soft_limit_or_motion_unavailable");
    else return INVALID;
    return nullptr;
  }
  return "unknown_endpoint";
}

void publish() {
  JsonDocument d;
  status(d);
  String result;
  serializeJson(d,result);
  std::lock_guard<std::mutex> lock(snapshotLock);
  snapshot=std::move(result);
}
bool enqueue(String path,String body,bool stop,bool pumpStop,uint32_t &id) {
  std::lock_guard<std::mutex> lock(requestsLock);
  if (!controlTaskHandle) return false;
  if (stop && emergencyId) {
    id=emergencyId;
    requestEmergency();
    return true;
  }
  if (!stop && pending.size()>=12) return false;
  if (path!="/api/cam/heartbeat") {
    const auto next=commandId+1;
    auto &slot=commandResults[next%RESULT_SLOTS];
    if (!stop && slot.id && (!slot.done || millis()-slot.at<30000)) return false;
    id=commandId=next;
    slot={id,millis(),false,nullptr,{}};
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
  static uint32_t sent;
  ConfigResult saved;
  if (configResults && xQueueReceive(configResults,&saved,0)==pdTRUE) {
    writingConfig=false;
    commandDetail[0]=0;
    configFault=saved.ok?"":"nvs_write_failed_live_config_only";
    recordResult(saved.command,saved.ok?nullptr:configFault);
  }
  Request request{};
  if (takeover.id && pendingPumpStart) {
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
    const bool wasWriting=writingConfig;
    executingCommand=request.id;
    JsonDocument d;
    const char *e=request.generation!=stopGeneration.load()?"cancelled_by_estop":
      (deserializeJson(d,request.body) || !d.is<JsonObject>()?
        "invalid_json":command(request.path,d.as<JsonObjectConst>()));
    executingCommand=0;
    if (waitingForTakeover && request.id) takeover=std::move(request);
    else if (request.id) {
      if (e || wasWriting || !writingConfig) recordResult(request.id,e);
      errorText=e?e:"";
    }
  }
  if (millis()-sent>=100) { sent=millis(); publish(); }
}
void addCors(httpd_req_t *r) {
  httpd_resp_set_hdr(r,"Access-Control-Allow-Origin","*");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Headers","Content-Type");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Methods","GET, POST, OPTIONS");
}
esp_err_t webJson(httpd_req_t *r,const String &body,const char *status="200 OK") {
  addCors(r);
  httpd_resp_set_status(r,status);
  httpd_resp_set_type(r,"application/json");
  httpd_resp_set_hdr(r,"Cache-Control","no-store");
  return httpd_resp_send(r,body.c_str(),body.length());
}
esp_err_t webError(httpd_req_t *r,const char *reason,const char *status="400 Bad Request") {
  return webJson(r,String("{\"ok\":false,\"error\":\"")+reason+"\"}",status);
}
esp_err_t serveConsole(httpd_req_t *r) {
  addCors(r);
  httpd_resp_set_type(r,"text/html; charset=utf-8");
  httpd_resp_set_hdr(r,"Content-Encoding","gzip");
  return httpd_resp_send(r,reinterpret_cast<const char *>(webUiGz),sizeof webUiGz);
}
esp_err_t serveStatus(httpd_req_t *r) {
  String copy;
  { std::lock_guard<std::mutex> lock(snapshotLock); copy=snapshot; }
  return webJson(r,copy);
}
esp_err_t serveCommand(httpd_req_t *r) {
  char query[48], raw[16], *end;
  if (httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK ||
      httpd_query_key_value(query,"id",raw,sizeof raw)!=ESP_OK)
    return webError(r,"invalid_command_id");
  const auto id=strtoul(raw,&end,10);
  if (!id || *end) return webError(r,"invalid_command_id");
  CommandResult result{};
  { std::lock_guard<std::mutex> lock(requestsLock); result=commandResults[id%RESULT_SLOTS]; }
  if (result.id!=id) return webError(r,"unknown_command","404 Not Found");
  JsonDocument doc;
  doc["state"]=!result.done?"queued":result.error?"failed":"completed";
  if (result.error) doc["error"]=result.error;
  if (result.detail[0]) doc["detail"]=serialized(result.detail);
  String data;
  serializeJson(doc,data);
  return webJson(r,data);
}
bool isCameraPeer(int fd) {
  sockaddr_storage peer{};
  socklen_t len=sizeof peer;
  in_addr expected{};
  if (inet_pton(AF_INET,CAM_IP,&expected)!=1 ||
      getpeername(fd,reinterpret_cast<sockaddr *>(&peer),&len)!=0) return false;
  if (peer.ss_family==AF_INET && len>=sizeof(sockaddr_in)) {
    sockaddr_in v4{};
    memcpy(&v4,&peer,sizeof v4);
    return v4.sin_addr.s_addr==expected.s_addr;
  }
#if LWIP_IPV6
  // A dual-stack HTTP listener reports IPv4 clients as ::ffff:a.b.c.d.
  if (peer.ss_family==AF_INET6 && len>=sizeof(sockaddr_in6)) {
    sockaddr_in6 v6{};
    memcpy(&v6,&peer,sizeof v6);
    static constexpr uint8_t mapped[]={0,0,0,0,0,0,0,0,0,0,0xff,0xff};
    const auto *bytes=v6.sin6_addr.s6_addr;
    return memcmp(bytes,mapped,sizeof mapped)==0 &&
           memcmp(bytes+sizeof mapped,&expected.s_addr,sizeof expected.s_addr)==0;
  }
#endif
  return false;
}
esp_err_t serveOperation(httpd_req_t *r) {
  const String path(r->uri);
  if (path=="/api/cam/heartbeat" && !isCameraPeer(httpd_req_to_sockfd(r)))
    return webError(r,"invalid_heartbeat_source","403 Forbidden");
  if (r->content_len>4096) return webError(r,"payload_too_large","413 Payload Too Large");
  char body[4097];
  size_t received=0;
  const auto started=millis();
  while (received<r->content_len && millis()-started<1000) {
    const int n=httpd_req_recv(r,body+received,r->content_len-received);
    if (n<=0) break;
    received+=n;
  }
  if (received!=r->content_len) return webError(r,"incomplete_body");
  body[received]=0;
  const char *data=received?body:"{}";
  JsonDocument doc;
  if (deserializeJson(doc,data) || !doc.is<JsonObject>()) return webError(r,"invalid_json");
  const bool stop=path=="/api/estop" && doc["active"]==true;
  uint32_t id=0;
  const bool pumpStop=path=="/api/actuators" && doc["pump_pct"].is<float>() &&
    doc["pump_pct"].as<float>()==0 && doc.size()==1;
  if (!enqueue(path,data,stop,pumpStop,id))
    return webError(r,"queue_or_control_unavailable","503 Service Unavailable");
  return webJson(r,String("{\"ok\":true,\"queued\":true,\"command_id\":")+id+"}","202 Accepted");
}
esp_err_t servePreflight(httpd_req_t *r) { return webJson(r,"{}"); }
bool webRoute(const char *path,httpd_method_t method,esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t uri{};
  uri.uri=path; uri.method=method; uri.handler=handler;
  return httpd_register_uri_handler(server,&uri)==ESP_OK;
}
bool initWeb() {
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  config.stack_size=11264; config.max_uri_handlers=24;
  config.send_wait_timeout=1; config.recv_wait_timeout=1;
  config.max_open_sockets=6; config.lru_purge_enable=true;
  config.uri_match_fn=httpd_uri_match_wildcard;
  if (httpd_start(&server,&config)!=ESP_OK) return false;
  bool ok=webRoute("/",HTTP_GET,serveConsole) && webRoute("/api/status",HTTP_GET,serveStatus) &&
    webRoute("/api/command",HTTP_GET,serveCommand) && webRoute("/api/*",HTTP_OPTIONS,servePreflight);
  const char *paths[]={"/api/estop","/api/motion/move","/api/motion/step","/api/motion/enable",
    "/api/motion/set_origin","/api/motion/calibrate","/api/motion/calibration_session","/api/motion/exit_limit",
    "/api/zones/config","/api/actuators","/api/vibration","/api/feeder/dispense","/api/feeder/config","/api/climate/config",
    "/api/timelapse/config","/api/cam/heartbeat","/api/test/run"};
  for (const char *path:paths) ok=webRoute(path,HTTP_POST,serveOperation) && ok;
  return ok;
}
