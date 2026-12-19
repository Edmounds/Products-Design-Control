#pragma once

const char *actuatorCommand(JsonObjectConst o) {
  float heat[2]={0,0},f=0,p=0,seconds=cfg.manualSeconds,a=0;
  const bool hasPump=!o["pump_pct"].isUnbound();
  const bool hasServo=!o["servo_deg"].isUnbound();
  const bool hasFan=!o["fan"].isUnbound();
  const char *keys[]={"lamp_rain","lamp_desert"};
  if (!field(o,keys[0],heat[0],0,100) || !field(o,keys[1],heat[1],0,100) ||
      !field(o,"fan",f,0,100) || !field(o,"pump_pct",p,0,100) ||
      !field(o,"pump_sec",seconds,0,3600) || !field(o,"servo_deg",a,0,180) ||
      (!hasPump && !o["pump_sec"].isUnbound()) ||
      (!hasPump && !hasServo && !hasFan && o[keys[0]].isUnbound() && o[keys[1]].isUnbound()))
    return "invalid_parameters";
  // Preflight the entire batch before changing owners, modes or any output.
  const bool starting=p>0 && seconds>0;
  if (starting && !pumpDuty(p)) return "pump_disabled";
  if (starting && pumping && owner!=AUTO_SPRAY) return "pump_active";
  JsonDocument lamps;
  bool locked=false;
  for (int i=0;i<2;++i) {
    const auto key=keys[i];
    if (o[key].isUnbound()) continue;
    const auto r=reading(i);
    const bool stale=!r.ok || sensorExpired(r);
    const bool blocked=stale || r.tripped;
    lamps[key]["requested"]=heat[i];
    lamps[key]["applied"]=lamp[i];
    lamps[key]["reason"]=blocked?(stale?"sensor_stale":"heater_lockout"):"";
    locked|=blocked && heat[i]>0;
  }
  if (!lamps.isNull()) {
    for (int i=0;i<2;++i)
      if (!o[keys[i]].isUnbound()) lamps[keys[i]]["target"]=locked?requestedLamp[i]:heat[i];
    if (measureJson(lamps)<sizeof commandDetail) serializeJson(lamps,commandDetail,sizeof commandDetail);
  }
  if (locked) return "heater_lockout";
  if (!manual(MANUAL,false)) return "motion_busy";
  if (starting && !canStartPump(millis())) {
    waitingForTakeover=pendingPumpStart=true;
    takeoverUntil=pumpReadyAt;
    return "pump_draining";
  }
  // Pump start is the last fallible operation.
  if (hasPump && !startPump(p,seconds)) return "pump_draining_or_active";
  if (hasPump) {
    if (starting) watchAction(PUMP_RUN);
    else completeAction(PUMP_RUN,"cancelled_by_pump_stop");
  }
  for (int i=0;i<2;++i) {
    if (o[keys[i]].isUnbound()) continue;
    completeAction(i?DESERT_TEST:RAIN_TEST,"superseded");
    requestedLamp[i]=heat[i]; testLampEnd[i]=0; autoTemp=false;
    if (!heat[i]) setLamp(i,0);
  }
  if (hasFan) { completeAction(FAN_TEST,"superseded"); fanTest=false; setFan(f); }
  if (hasServo) { completeAction(FEED,"superseded"); dispensing=false; setServo(a); }
  return nullptr;
}
