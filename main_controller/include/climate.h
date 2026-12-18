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
bool maySpray(uint32_t now) {
  if (!humidityBudgetReady || (sprayed && !due(now,lastSpray+cfg.cooldown*1000UL))) return false;
  int hour=0, day=0;
  for (int i=0;i<sprayUsed;++i) {
    const auto age = now - sprayTimes[(sprayCursor+100-sprayUsed+i)%100];
    hour += age < 3600000UL;
    day += age < 86400000UL;
  }
  return hour < cfg.perHour && day < cfg.perDay;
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
  if (owner == AUTO_SPRAY) {
    const auto r = reading(sprayZone);
    if (!autoRh || !cfg.humidify[sprayZone] || !r.ok || sensorExpired(r) || !homed || limitHit()) {
      cancelSpray();
      stopMotion();
      owner=IDLE;
      return;
    }
    switch (sprayStage) {
      case SPRAY_MOVE:
        if (!moving()) { sprayAt=now+500; sprayStage=SPRAY_SETTLE; }
        break;
      case SPRAY_SETTLE:
        if (due(now,sprayAt)) {
          if (!zoneMatches(sprayZone,{pos(0),pos(1)})) { owner=IDLE; break; }
          if (!startPump(100,cfg.pulse)) { owner=IDLE; break; }
          sprayTimes[sprayCursor++]=now;
          sprayCursor %= 100;
          if (sprayUsed < 100) ++sprayUsed;
          sprayStage=SPRAY_PUMP;
        }
        break;
      case SPRAY_PUMP:
        if (!pumping) { finishSpray(); sprayAt=pumpReadyAt; sprayStage=SPRAY_DRAIN; }
        break;
      case SPRAY_DRAIN:
        if (due(now,sprayAt)) owner=IDLE;
        break;
    }
    return;
  }
  if (!humidityBudgetReady) humidityBudgetReady=now-humidityBootAt>=10000UL;
  if (sprayed && due(now,lastSpray+65535000UL)) sprayed=false;
  while (sprayUsed && now-sprayTimes[(sprayCursor+100-sprayUsed)%100]>=86400000UL) --sprayUsed;
  if (!autoRh || owner != IDLE || !homed || !inBounds({pos(0),pos(1)}) || !canStartPump(now) || !maySpray(now)) return;
  for (int i=0;i<2;++i) {
    const auto r=reading(i);
    if (!cfg.humidify[i] || !r.ok || sensorExpired(r) || r.rh >= cfg.targetRh[i]-cfg.hyst) continue;
    for (int j=0;j<cfg.sprayCount[i];++j) {
      const auto p=cfg.spray[i][sprayNext[i]++ % cfg.sprayCount[i]];
      if (zoneMatches(i,p) && moveTo(p)) {
        owner=AUTO_SPRAY;
        sprayStage=SPRAY_MOVE;
        sprayZone=i;
        return;
      }
    }
  }
}
