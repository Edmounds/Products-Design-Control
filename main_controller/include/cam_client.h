#pragma once
#include <HTTPClient.h>
#include <atomic>
constexpr char CAM_IP[]="192.168.4.10";
struct CamJob { uint32_t id, epoch; char path[180], body[192]; };
struct CamResult { uint32_t id; int code; };
QueueHandle_t camJobs, camControl, camResults;
uint32_t camSerial, heartbeatAt, camBootId;
std::atomic<uint32_t> camEpoch{0};
bool camSeen;
JsonDocument camStatus;
// Allow three missed five-second heartbeats, including scheduling jitter.
bool cameraOnline() { return camSeen && millis()-heartbeatAt<16000; }
int cameraHttp(const CamJob &job) {
  HTTPClient http;
  http.setConnectTimeout(1000);
  http.setTimeout(1500);
  http.setReuse(true);
  if (!http.begin(String("http://")+CAM_IP+job.path)) return -1;
  http.addHeader("Content-Type","application/json");
  int code=http.POST(String(job.body));
  const char *id=strstr(job.path,"&id=");
  if (code==202 && id && !strncmp(job.path,"/api/capture?",13)) {
    // Only poll the existing request, never replay the POST to recover a socket.
    const String path=String("/api/capture?")+(id+1);
    const uint32_t started=millis();
    while (code==202 && job.epoch==camEpoch.load() && millis()-started<6000) {
      const int size=http.getSize();
      if (size<1 || size>512 || int(http.getString().length())!=size || !http.setURL(path)) break;
      vTaskDelay(pdMS_TO_TICKS(millis()-started<300?200:100));
      if (job.epoch!=camEpoch.load()) break;
      code=http.GET();
      if (code<0 && job.epoch==camEpoch.load()) code=http.GET();
    }
    if (code==202) code=-1;
  }
  http.end();
  return code;
}
void camTask(void *) {
  CamJob job;
  for (;;) {
    if (xQueueReceive(camControl,&job,0)!=pdTRUE && xQueueReceive(camJobs,&job,pdMS_TO_TICKS(30))!=pdTRUE) continue;
    const int code=job.epoch==camEpoch.load()?cameraHttp(job):-1;
    const CamResult result{job.id,code};
    xQueueSend(camResults,&result,pdMS_TO_TICKS(50));
  }
}
uint32_t cameraPost(const char *path,const char *body="{}",bool priority=false,uint32_t reuse=0) {
  if (!camJobs || !camControl) return 0;
  CamJob job{};
  job.id=reuse?reuse:++camSerial;
  job.epoch=camEpoch.load();
  if (priority) {
    strlcpy(job.path,path,sizeof job.path);
    strlcpy(job.body,body,sizeof job.body);
    return xQueueOverwrite(camControl,&job)==pdTRUE?job.id:0;
  }
  if (snprintf(job.path,sizeof job.path,"%s&id=m%08lx%08lx%08lx",path,(unsigned long)camBootId,(unsigned long)job.id,(unsigned long)job.epoch)
      >=int(sizeof job.path)) return 0;
  strlcpy(job.body,body,sizeof job.body);
  return xQueueSend(camJobs,&job,0)==pdTRUE?job.id:0;
}
