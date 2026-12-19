#pragma once

// Written only by the control task. A response refers to the first snapshot
// published after the transition, so clients never have to guess the delay.
uint32_t snapshotSequence;
bool snapshotDirty;
std::atomic<uint32_t> publishedSequence{0};
String errorText;
constexpr size_t RESULT_SLOTS=128;
struct CommandResult {
  uint32_t id, at, sequence;
  bool running, done;
  const char *error;
  char detail[256], key[49];
  uint64_t requestSignature;
};
CommandResult commandResults[RESULT_SLOTS];
char commandDetail[256];

void recordResult(uint32_t id,const char *error,const char *detail=nullptr) {
  if (!id) return;
  std::lock_guard<std::mutex> lock(requestsLock);
  auto &r=commandResults[id%RESULT_SLOTS];
  if (r.id!=id || r.done) return;
  r.done=true; r.error=error; r.at=millis();
  r.sequence=snapshotSequence+1;
  if (detail) strlcpy(r.detail,detail,sizeof r.detail);
  errorText=error?error:"";
  snapshotDirty=true;
}
enum Action { AXES, PUMP_RUN, FEED, CAMERA_TEST, RAIN_TEST, DESERT_TEST, FAN_TEST, VIB_TEST, RECOVERY, ACTIONS };
uint32_t runningIds[ACTIONS];
bool trackingAction;
void completeAction(Action action,const char *error=nullptr) {
  if (!runningIds[action]) return;
  recordResult(runningIds[action],error);
  runningIds[action]=0;
}
void watchAction(Action action) {
  if (!executingCommand) return;
  completeAction(action,"superseded");
  trackingAction=true;
  runningIds[action]=executingCommand;
  std::lock_guard<std::mutex> lock(requestsLock);
  auto &r=commandResults[executingCommand%RESULT_SLOTS];
  r.running=true;
  strlcpy(r.detail,commandDetail,sizeof r.detail);
  snapshotDirty=true;
}
void finishActions() {
  if (runningIds[AXES] && !moving())
    completeAction(AXES,enabled && reachedGoal()?nullptr:"motion_interrupted");
  if (!pumping) completeAction(PUMP_RUN);
  if (!dispensing) completeAction(FEED);
  if (!testJob) completeAction(CAMERA_TEST,cameraTestCode==200?nullptr:
    cameraTestCode?"camera_capture_failed":"camera_test_cancelled");
  for (int i=0;i<2;++i) {
    const auto action=i?DESERT_TEST:RAIN_TEST;
    if (runningIds[action] && !testLampEnd[i]) {
      const auto r=reading(i);
      completeAction(action,r.tripped || sensorExpired(r)?"heater_lockout":nullptr);
    }
  }
  if (!fanTest) completeAction(FAN_TEST);
  if (runningIds[VIB_TEST]) {
    const auto v=vibration.status();
    if (!v.ready || v.settings.mode==VibrationMode::Off)
      completeAction(VIB_TEST,v.ready?nullptr:"vibration_i2s_unavailable");
  }
  if (runningIds[RECOVERY] && !recoveringLimit)
    completeAction(RECOVERY,limitHit()?"recovery_interlock":nullptr);
}
void commandResponse(const CommandResult &r,JsonDocument &doc) {
  const bool visible=r.done && int32_t(publishedSequence.load()-r.sequence)>=0;
  doc["state"]=visible?(r.error?"failed":"completed"):(r.running || r.done?"running":"queued");
  doc["boot_id"]=camBootId;
  doc["command_id"]=r.id;
  if (visible) {
    doc["snapshot_seq"]=r.sequence;
    if (r.error) doc["error"]=r.error;
  }
  if (r.detail[0]) doc["detail"]=serialized(r.detail);
}
