#pragma once
bool autoTemp, autoRh;
enum SprayStage { SPRAY_MOVE, SPRAY_SETTLE, SPRAY_PUMP, SPRAY_DRAIN };
SprayStage sprayStage;
uint32_t sprayAt, lastSpray, sprayTimes[100];
int sprayZone, sprayUsed, sprayCursor;
uint32_t sprayNext[2];
uint32_t humidityBootAt;
bool humidityBudgetReady;
bool sprayed;
constexpr uint32_t HUMIDITY_STARTUP_MS=10000, SPRAY_SETTLE_MS=500;
const char *sprayFault=nullptr;
Point sprayTarget;
uint32_t timeLeft(uint32_t now,uint32_t end) { return due(now,end)?0:end-now; }
uint32_t sprayCooldown(uint32_t now) {
  return sprayed?timeLeft(now,lastSpray+uint32_t(cfg.cooldown)*1000):0;
}
bool needsWater(int zoneIndex,const Reading &r) {
  return cfg.humidify[zoneIndex] && r.ok && !sensorExpired(r) && r.rh<cfg.targetRh[zoneIndex]-cfg.hyst;
}
void finishSpray() {
  lastSpray=pumpReadyAt;
  sprayed=true;
}
void cancelSpray() {
  if (owner!=AUTO_SPRAY) return;
  if (sprayStage==SPRAY_PUMP || sprayStage==SPRAY_DRAIN) {
    stopPump(true);
    finishSpray();
  }
}
bool zoneMatches(int i, Point p) {
  return inBounds(p) && (i == 0 ? p.x <= cfg.rainEdge : p.x >= cfg.desertEdge);
}
int spraysSince(uint32_t now,uint32_t window) {
  int count=0;
  for (int i=0;i<sprayUsed;++i)
    count+=now-sprayTimes[(sprayCursor+100-sprayUsed+i)%100]<window;
  return count;
}
// The status endpoint and scheduler use the same interlocks.
const char *sprayBlock(uint32_t now) {
  if (!autoRh) return "off";
  if (sprayFault) return sprayFault;
  if (!cfg.humidify[0] && !cfg.humidify[1]) return "zones_disabled";
  if (!pumpDuty(100)) return "pump_disabled";
  if (calibrating(now)) return "calibrating";
  if (!enabled || !homed) return "not_homed";
  if (limitHit() || !inBounds({pos(0),pos(1)})) return "position_invalid";
  if (!humidityBudgetReady) return "starting";
  if (sprayCooldown(now)) return "cooldown";
  if (owner!=IDLE || moving() || writingConfig || !readyToStep()) return "busy";
  if (pumping || standby || (pumpStopped && !due(now,pumpReadyAt))) return "pump_busy";
  if (spraysSince(now,3600000)>=cfg.perHour || spraysSince(now,86400000)>=cfg.perDay)
    return "quota";
  bool offline=false;
  for (int i=0;i<2;++i) {
    if (!cfg.humidify[i]) continue;
    const auto r=reading(i);
    if (needsWater(i,r)) return nullptr;
    if (!r.ok || sensorExpired(r)) offline=true;
  }
  return offline?"sensor_offline":"satisfied";
}
void sprayStatus(JsonDocument &d,uint32_t now) {
  auto c=d["climate"];
  c["budget_ready"]=humidityBudgetReady;
  c["startup_remaining_ms"]=humidityBudgetReady?0:timeLeft(now,humidityBootAt+HUMIDITY_STARTUP_MS);
  c["cooldown_remaining_ms"]=sprayCooldown(now);
  c["hour_count"]=spraysSince(now,3600000);
  c["day_count"]=spraysSince(now,86400000);
  c["rain_trigger_rh"]=cfg.targetRh[0]-cfg.hyst;
  c["desert_trigger_rh"]=cfg.targetRh[1]-cfg.hyst;
  if (owner==AUTO_SPRAY) {
    const char *const stages[]={"moving","settling","spraying","draining"};
    c["spray_state"]=stages[sprayStage];
    c["spray_zone"]=sprayZone?"desert":"rain";
    c["target_x"]=sprayTarget.x; c["target_y"]=sprayTarget.y;
    if (sprayStage!=SPRAY_MOVE)
      c["remaining_ms"]=timeLeft(now,sprayStage==SPRAY_PUMP?pumpEnd:sprayAt);
  } else {
    const auto reason=sprayBlock(now);
    c["spray_state"]=reason?reason:"ready";
  }
}
void tickHeat(uint32_t now) {
  static uint32_t previous;
  const float up = std::min<uint32_t>(now - previous, 500) * .2f;
  previous = now;
  for (int i=0;i<2;++i) {
    const auto r = reading(i);
    if (owner == ESTOP || r.tripped || sensorExpired(r)) {
      requestedLamp[i] = 0;
      testLampEnd[i] = 0;
      setLamp(i,0);
      continue;
    }
    if (testLampEnd[i] && due(now,testLampEnd[i])) {
      testLampEnd[i]=0;
      requestedLamp[i]=0;
    }
    const float want = autoTemp && !testLampEnd[i]
      ? (r.ok ? constrain((cfg.targetT[i]-r.t)*80/3,0.f,80.f) : 0)
      : requestedLamp[i];
    setLamp(i,min(want,lamp[i]+up));
  }
}
void tickHumidity(uint32_t now) {
  if (!humidityBudgetReady) humidityBudgetReady=now-humidityBootAt>=HUMIDITY_STARTUP_MS;
  if (sprayed && due(now,lastSpray+65535000UL)) sprayed=false;
  while (sprayUsed && now-sprayTimes[(sprayCursor+100-sprayUsed)%100]>=86400000UL) --sprayUsed;

  if (owner==AUTO_SPRAY) {
    const auto r=reading(sprayZone);
    if (!autoRh || !cfg.humidify[sprayZone] || !r.ok || sensorExpired(r) ||
        !homed || !enabled || limitHit() || !pumpDuty(100)) {
      cancelSpray();
      stopMotion();
      owner=IDLE;
      return;
    }
    switch (sprayStage) {
      case SPRAY_MOVE:
        if (!moving()) { sprayAt=now+SPRAY_SETTLE_MS; sprayStage=SPRAY_SETTLE; }
        break;
      case SPRAY_SETTLE:
        if (!due(now,sprayAt) || writingConfig) break;
        // Recheck after travel. A new target or reading can invalidate the trip.
        if (!needsWater(sprayZone,r)) { owner=IDLE; break; }
        if (!reachedGoal() || !zoneMatches(sprayZone,{pos(0),pos(1)})) {
          sprayFault="position_invalid"; owner=IDLE; break;
        }
        if (!startPump(100,cfg.pulse)) {
          sprayFault="pump_start_failed"; owner=IDLE; break;
        }
        sprayTimes[sprayCursor++]=now;
        sprayCursor %= 100;
        if (sprayUsed<100) ++sprayUsed;
        sprayStage=SPRAY_PUMP;
        break;
      case SPRAY_PUMP:
        if (r.rh>=cfg.targetRh[sprayZone]) stopPump();
        if (!pumping) { finishSpray(); sprayAt=pumpReadyAt; sprayStage=SPRAY_DRAIN; }
        break;
      case SPRAY_DRAIN:
        if (due(now,sprayAt)) owner=IDLE;
        break;
    }
    return;
  }
  if (sprayBlock(now) || !canStartPump(now)) return;
  for (int i=0;i<2;++i) {
    if (!needsWater(i,reading(i))) continue;
    const auto p=cfg.spray[i][sprayNext[i] % cfg.sprayCount[i]];
    if (!zoneMatches(i,p) || !moveTo(p)) {
      sprayFault="spray_motion_failed";
      return;
    }
    ++sprayNext[i];
    owner=AUTO_SPRAY;
    sprayStage=SPRAY_MOVE;
    sprayZone=i;
    sprayTarget=p;
    return;
  }
}
