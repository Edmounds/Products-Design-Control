#pragma once
bool lapseActive, settleStarted, remotePending, remoteLapseActive, remoteFailed, remoteKnown;
uint32_t lapseAt, settleAt, patrolJob, stationaryJob, testJob, shots, retryAt, patrolRequest;
int viewIndex, cameraTestCode, lapseCode;
uint32_t cameraTestStarted, cameraTestMs;
char remoteToken[24];
uint32_t remoteSequence;
void newRemoteSession() {
  snprintf(remoteToken,sizeof remoteToken,"%08lx%08lx",(unsigned long)camBootId,(unsigned long)++remoteSequence);
}
const char *lapseState() {
  if (remoteFailed) return lapseActive?"start_failed":"stop_failed";
  if (remotePending) return lapseActive?"starting":"stopping";
  return !remoteKnown?"unknown":lapseActive?"running":"stopped";
}
void cancelPatrolCapture() {
  ++camEpoch;
  if (camJobs) xQueueReset(camJobs);
  patrolJob=patrolRequest=testJob=0;
  stationaryJob=0;
}
void syncRemote() {
  char body[192];
  snprintf(body,sizeof body,
    "{\"active\":%s,\"patrol\":%s,\"interval_s\":%u,\"framesize\":%d,\"generation\":\"%s\"}",
    lapseActive?"true":"false",cfg.patrol?"true":"false",cfg.interval,cfg.frameSize,remoteToken);
  stationaryJob=cameraPost("/api/timelapse",body,true);
  retryAt=millis()+3000;
  if (!stationaryJob) { remotePending=true; remoteFailed=true; lapseCode=-1; }
}
void configureTimelapse(bool active) {
  if (owner==TIMELAPSE_PATROL) {
    for (auto *a:axis) a->stopMove();
    owner=IDLE;
  }
  cancelPatrolCapture();
  lapseActive=active;
  remotePending=true;
  remoteFailed=false;
  lapseAt=millis(); settleStarted=false; viewIndex=0; shots=0;
  newRemoteSession();
  syncRemote();
}
void stopTimelapse() { configureTimelapse(false); }
void suspendPatrol() {
  if (!lapseActive || !cfg.patrol) return;
  cancelPatrolCapture();
  remotePending=true;
  remoteFailed=false;
  newRemoteSession();
  syncRemote();
  lapseAt=millis()+1500;
}
void reconcileRemote(JsonObjectConst state,bool previouslyOnline) {
  const bool actual=state["timelapse_active"] | false;
  const String generation=state["timelapse_generation"] | "";
  const char *expected=remoteToken;
  if (stationaryJob || remotePending) return;
  remoteKnown=true;
  if (actual && !lapseActive) { stopTimelapse(); return; }
  if (lapseActive && generation==expected && !actual) {
    cancelPatrolCapture();
    lapseActive=remoteLapseActive=false;
    if (owner==TIMELAPSE_PATROL) {
      for (auto *a:axis) a->stopMove();
      owner=IDLE;
    }
  } else if (lapseActive && generation!=expected && (!previouslyOnline || !actual)) {
    configureTimelapse(true);
  }
}
void tickTimelapse(uint32_t now) {
  if (remotePending && !stationaryJob && due(now,retryAt)) syncRemote();
  if (!lapseActive || !cfg.patrol || remotePending || !cameraOnline()) return;
  if (viewIndex>=cfg.viewCount) viewIndex=0;
  if (owner==IDLE && !patrolJob && due(now,lapseAt) && inBounds({pos(0),pos(1)})) {
    if (!moveTo(cfg.views[viewIndex])) {
      lapseCode=motionSubmitFailed?500:409;
      lapseAt=now+3000;
      return;
    }
    owner=TIMELAPSE_PATROL;
    settleStarted=false;
  }
  if (owner!=TIMELAPSE_PATROL || moving() || patrolJob) return;
  if (!settleStarted) { settleAt=now+cfg.settle; settleStarted=true; }
  if (!due(now,settleAt)) return;
  char path[160];
  snprintf(path,sizeof path,"/api/capture?session=p_%s&tag=pt%d&framesize=%d&generation=%s",
           remoteToken,viewIndex+1,cfg.frameSize,remoteToken);
  patrolJob=cameraPost(path,"{}",false,patrolRequest);
  if (patrolJob) patrolRequest=patrolJob;
}
void readCamResults() {
  if (!camResults) return;
  CamResult result;
  while (xQueueReceive(camResults,&result,0)==pdTRUE) {
    if (result.id==testJob) {
      testJob=0; cameraTestCode=result.code;
      cameraTestMs=millis()-cameraTestStarted;
    }
    if (result.id==stationaryJob) {
      stationaryJob=0;
      lapseCode=result.code;
      remoteFailed=result.code!=200;
      remotePending=remoteFailed;
      if (!remoteFailed) { remoteLapseActive=lapseActive; remoteKnown=true; }
    }
    if (result.id!=patrolJob) continue;
    patrolJob=0;
    lapseCode=result.code;
    if (result.code==200) {
      ++shots;
      patrolRequest=0;
    } else if (result.code==409 || result.code==503) {
      patrolRequest=0;
    }
    if (owner!=TIMELAPSE_PATROL) continue;
    owner=IDLE;
    if (result.code!=200) { lapseAt=millis()+5000; continue; }
    if (++viewIndex>=cfg.viewCount) { viewIndex=0; lapseAt=millis()+cfg.interval*1000UL; }
  }
}
