#pragma once

void tickControl() {
  if (recoveringLimit) {
    if (!limitAxis(recoveryAxis) || limitAxis(1-recoveryAxis) || (recoveryStarted && !moving())) {
      motorEnable(false);
      stopMotion();
      recoveringLimit=false;
    } else if (!recoveryStarted && readyToStep()) {
      recoveryStarted=stepAxis(recoveryAxis,recoveryDirection*100,false,true);
      if (!recoveryStarted) { motorEnable(false); recoveringLimit=false; }
    }
  } else if (enabled && limitHit()) requestEmergency();
  processEmergency();
  const auto now=millis();
  tickActuators(now);
  tickHeat(now);
  readCamResults();
  finishActions();
  if (calibrationActive && !calibrating(now)) endCalibration();
  tickWeb();
  processEmergency();
  if (!calibrating(now) && (owner==MANUAL || owner==CALIBRATION) && !moving() && !pumping && !dispensing &&
      !fanTest && !testLampEnd[0] && !testLampEnd[1] && due(now,manualUntil)) owner=IDLE;
  if (!takeover.id) {
    tickHumidity(now);
    if (!calibrating(now) && !writingConfig) tickTimelapse(now);
  }
  static uint32_t sent;
  if (snapshotDirty || now-sent>=100) { sent=now; publish(); }
}
