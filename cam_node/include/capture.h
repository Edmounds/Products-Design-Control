#pragma once
#include <atomic>
SemaphoreHandle_t lapseMutex;
QueueHandle_t captureJobs;
const char *startupFault="";
bool lapseActive, patrolActive;
std::atomic<bool> previewReady{false};
uint32_t lapseInterval=60, nextShot, lapseGeneration, shotCount, captureOrder;
char deletingSession[49];
struct DeletedSession { char name[49]; uint32_t order; };
DeletedSession deletedSessions[8];
size_t deletedSessionCursor;
int lapseFrame=FRAMESIZE_UXGA, lastCaptureCode;
char lapseSession[49], remoteGeneration[49];
constexpr size_t JPEG_CAP=768*1024, PREVIEW_CAP=128*1024;
struct CaptureJob {
  char id[49], session[49], tag[25];
  int frame;
  uint32_t generation, order;
  bool scoped, stationary;
};
struct CaptureResult {
  char id[49], path[128];
  uint32_t at;
  size_t bytes;
  int code, frame, delivered;
  const char *fault;
};
constexpr size_t CAPTURE_RESULTS=32;
CaptureResult captures[CAPTURE_RESULTS];
uint8_t *captureJpeg, *captureThumb;

framesize_t supportedFrame(int frame) {
  if (!psramFound()) return FRAMESIZE_SVGA;
  return frame==FRAMESIZE_FHD && (sensorPid==OV3660_PID || sensorPid==OV5640_PID)
    ? FRAMESIZE_FHD : FRAMESIZE_UXGA;
}
bool requestedFrame(int frame) { return frame==FRAMESIZE_UXGA || frame==FRAMESIZE_FHD; }
size_t copyMatchingFrame(framesize_t size,uint8_t *buffer,size_t capacity) {
  const uint32_t started=millis();
  for (int i=0;i<4 && millis()-started<2000;++i) {
    auto *fb=esp_camera_fb_get();
    if (!fb) return 0;
    const bool valid=fb->width==resolution[size].width && fb->height==resolution[size].height &&
      fb->format==PIXFORMAT_JPEG && fb->len>=4 && fb->len<=capacity &&
      fb->buf[0]==0xff && fb->buf[1]==0xd8 && fb->buf[fb->len-2]==0xff && fb->buf[fb->len-1]==0xd9;
    const size_t bytes=valid?fb->len:0;
    if (bytes) memcpy(buffer,fb->buf,bytes);
    esp_camera_fb_return(fb);
    if (bytes) return bytes;
  }
  return 0;
}
bool jobCurrent(const CaptureJob &job) {
  if (!strcmp(deletingSession,job.session)) return false;
  for (const auto &deleted:deletedSessions)
    if (!strcmp(deleted.name,job.session) && int32_t(job.order-deleted.order)<=0) return false;
  return !job.scoped || (job.generation==lapseGeneration && (job.stationary?lapseActive:patrolActive));
}
CaptureResult *findCapture(const char *id) {
  for (auto &r:captures) if (r.id[0] && !strcmp(id,r.id)) return &r;
  return nullptr;
}
bool storeCapture(const CaptureJob &job,const uint8_t *data,size_t len,size_t thumb,String &path) {
  MutexGuard sdLock(sdMutex);
  const String session(job.session), tag(job.tag), dir=sessionDir(session);
  {
    MutexGuard stateLock(lapseMutex);
    if (!jobCurrent(job)) return false;
  }
  if (!sdReady || (!SD_MMC.exists(dir) && !SD_MMC.mkdir(dir))) return false;
  if (nextSequence==sequenceEnd && !reserveSequence()) return false;
  char sequence[24];
  snprintf(sequence,sizeof sequence,"m%016llx",static_cast<unsigned long long>(nextSequence++));
  path=dir+"/"+sequence+(tag.length()?"_"+tag:"")+".jpg";
  const auto temp=dir+"/.capture.tmp", thumbTemp=dir+"/.thumb.tmp";
  if (!writeJpeg(temp,data,len)) return false;
  const bool hasThumb=thumb && writeJpeg(thumbTemp,captureThumb,thumb);
  bool committed=false;
  {
    MutexGuard stateLock(lapseMutex);
    if (jobCurrent(job) && !SD_MMC.exists(path)) committed=SD_MMC.rename(temp,path);
  }
  if (!committed) SD_MMC.remove(temp);
  if (hasThumb && (!committed || !SD_MMC.rename(thumbTemp,thumbPath(path))))
    SD_MMC.remove(thumbTemp);
  if (!committed) return false;
  auto it=sessionIndex.find(session);
  if (it!=sessionIndex.end()) ++it->second;
  else if (sessionIndex.size()<INDEX_LIMIT) it=sessionIndex.emplace(session,1).first;
  else indexComplete=false;
  currentSession=session;
  sessionCount=it==sessionIndex.end()?0:it->second;
  ++photoCount;
  diskChanged=true;
  return true;
}
CaptureResult runCapture(const CaptureJob &job) {
  CaptureResult result{};
  strlcpy(result.id,job.id,sizeof result.id);
  result.code=503; result.frame=job.frame; result.delivered=supportedFrame(job.frame);
  {
    MutexGuard lock(lapseMutex);
    if (!jobCurrent(job)) { result.code=409; result.fault="stale_generation"; return result; }
  }
  size_t thumbnail=0;
  {
    MutexGuard lock(cameraMutex);
    auto *sensor=esp_camera_sensor_get();
    const auto size=static_cast<framesize_t>(result.delivered);
    if (!sensor) { result.fault="camera_offline"; return result; }
    previewReady=false;
    if (!sensor->set_framesize(sensor,size))
      result.bytes=copyMatchingFrame(size,captureJpeg,psramFound()?JPEG_CAP:192*1024);
    const bool restored=sensor->set_framesize(sensor,FRAMESIZE_VGA)==0;
    if (restored) thumbnail=copyMatchingFrame(FRAMESIZE_VGA,captureThumb,PREVIEW_CAP);
    previewReady=restored && thumbnail;
    if (!previewReady) { result.fault="preview_restore_failed"; return result; }
    if (!result.bytes) { result.fault="frame_size_or_jpeg_invalid"; return result; }
  }
  String path;
  if (!storeCapture(job,captureJpeg,result.bytes,thumbnail,path)) {
    MutexGuard lock(lapseMutex);
    const bool current=jobCurrent(job);
    result.code=current?503:409; result.fault=current?"sd_write_failed":"stale_generation";
    return result;
  }
  result.code=200;
  strlcpy(result.path,path.c_str(),sizeof result.path);
  return result;
}
void captureWorker(void *) {
  for (;;) {
    CaptureJob job{};
    if (xQueueReceive(captureJobs,&job,pdMS_TO_TICKS(100))!=pdTRUE) {
      MutexGuard lock(lapseMutex);
      if (!lapseActive || int32_t(millis()-nextShot)<0) continue;
      strlcpy(job.session,lapseSession,sizeof job.session);
      job.frame=lapseFrame; job.generation=lapseGeneration; job.order=++captureOrder; job.scoped=job.stationary=true;
      nextShot=millis()+lapseInterval*1000UL;
    }
    auto result=runCapture(job);
    result.at=millis();
    MutexGuard lock(lapseMutex);
    if (job.stationary) {
      if (jobCurrent(job)) { lastCaptureCode=result.code; if (result.code==200) ++shotCount; }
    } else if (auto *slot=findCapture(job.id)) *slot=result;
    reportChanged=true;
  }
}
