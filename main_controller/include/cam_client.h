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
bool cameraOnline() { return camSeen && millis()-heartbeatAt<35000; }
int cameraHttp(const String &path,const char *body) {
  HTTPClient http;
  http.setConnectTimeout(1000);
  http.setTimeout(1500);
  if (!http.begin(String("http://")+CAM_IP+path)) return -1;
  if (body) http.addHeader("Content-Type","application/json");
  const int code=body?http.POST(String(body)):http.GET();
  http.end();
  return code;
}
void camTask(void *) {
  CamJob job;
  for (;;) {
    if (xQueueReceive(camControl,&job,0)!=pdTRUE && xQueueReceive(camJobs,&job,pdMS_TO_TICKS(30))!=pdTRUE) continue;
    int code=-1;
    if (job.epoch==camEpoch.load()) {
      code=cameraHttp(job.path,job.body);
      if (code==202 && !strncmp(job.path,"/api/capture?",13)) {
        const String path=String("/api/capture?")+(strstr(job.path,"&id=")+1);
        for (int i=0;i<30 && code==202 && job.epoch==camEpoch.load();++i) {
          vTaskDelay(pdMS_TO_TICKS(200));
          code=cameraHttp(path,nullptr);
        }
        if (code==202) code=-1;
      }
    }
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
