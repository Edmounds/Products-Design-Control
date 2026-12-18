#pragma once
#include <esp_http_server.h>

httpd_handle_t controlServer, albumServer;
void cors(httpd_req_t *r) {
  httpd_resp_set_hdr(r,"Access-Control-Allow-Origin","*");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Headers","Content-Type");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Methods","GET, POST, DELETE, OPTIONS");
}
esp_err_t json(httpd_req_t *r,JsonDocument &d,const char *code="200 OK") {
  cors(r);
  httpd_resp_set_status(r,code);
  httpd_resp_set_type(r,"application/json");
  httpd_resp_set_hdr(r,"Cache-Control","no-store");
  String body; serializeJson(d,body);
  return httpd_resp_send(r,body.c_str(),body.length());
}
esp_err_t error(httpd_req_t *r,const char *reason,const char *code="400 Bad Request") {
  JsonDocument d; d["ok"]=false; d["error"]=reason;
  return json(r,d,code);
}
String query(httpd_req_t *r,const char *key,const char *fallback="") {
  char buf[512], raw[256];
  if (httpd_req_get_url_query_str(r,buf,sizeof buf)!=ESP_OK ||
      httpd_query_key_value(buf,key,raw,sizeof raw)!=ESP_OK) return fallback;
  String decoded;
  for (size_t i=0;raw[i];++i) {
    if (raw[i]=='%') {
      if (!raw[i+1] || !raw[i+2] || !isxdigit(raw[i+1]) || !isxdigit(raw[i+2])) return "";
      char hex[]={raw[i+1],raw[i+2],0};
      const char c=strtol(hex,nullptr,16);
      if (!c) return "";
      decoded+=c; i+=2;
    } else decoded+=raw[i];
  }
  return decoded;
}
unsigned boundedQuery(httpd_req_t *r,const char *key,const char *fallback,unsigned maxValue) {
  const auto text=query(r,key,fallback);
  if (!text.length()) return 0;
  unsigned value=0;
  for (unsigned i=0;i<text.length();++i) {
    if (!isdigit(static_cast<unsigned char>(text[i]))) return 0;
    const unsigned digit=text[i]-'0';
    if (value>maxValue/10 || (value==maxValue/10 && digit>maxValue%10)) return 0;
    value=value*10+digit;
  }
  return value;
}
void camSnapshot(JsonDocument &d) {
  d["sd_ok"]=sdReady;
  if (sdMutex && xSemaphoreTake(sdMutex,pdMS_TO_TICKS(50))==pdTRUE) {
    d["sd_total_mb"]=sdTotal/1048576; d["sd_free_mb"]=sdFree/1048576;
    d["photo_count"]=photoCount; d["session"]=currentSession; d["session_count"]=sessionCount;
    d["index_complete"]=indexComplete;
    xSemaphoreGive(sdMutex);
  }
  {
    MutexGuard lock(lapseMutex);
    d["timelapse_active"]=lapseActive || patrolActive; d["interval_s"]=lapseInterval;
    d["timelapse_generation"]=remoteGeneration;
    d["framesize"]=lapseFrame; d["timelapse_shots"]=shotCount; d["last_capture_code"]=lastCaptureCode;
  }
  d["capture_uxga_delivered"]=supportedFrame(FRAMESIZE_UXGA);
  d["capture_fhd_delivered"]=supportedFrame(FRAMESIZE_FHD);
  d["camera_ok"]=cameraReady; d["preview_ok"]=previewReady.load();
  d["startup_fault"]=startupFault;
  d["preset"]=matchedPreset; d["sensor"]=sensorName(sensorPid);
  d["ip"]=WiFi.localIP().toString();
}
esp_err_t getCamStatus(httpd_req_t *r) { JsonDocument d; camSnapshot(d); return json(r,d); }
esp_err_t captureReply(httpd_req_t *r,const CaptureResult &result) {
  JsonDocument d;
  d["id"]=result.id;
  if (!result.code) { d["state"]="queued"; return json(r,d,"202 Accepted"); }
  if (result.code!=200)
    return error(r,result.fault,result.code==409?"409 Conflict":"503 Service Unavailable");
  d["state"]="completed";
  d["file"]=baseName(result.path); d["path"]=result.path; d["size"]=result.bytes;
  d["requested_frame"]=result.frame; d["delivered_frame"]=result.delivered;
  d["width"]=resolution[result.delivered].width; d["height"]=resolution[result.delivered].height;
  return json(r,d);
}
esp_err_t postCapture(httpd_req_t *r) {
  const auto session=query(r,"session","manual"), tag=query(r,"tag");
  const auto generation=query(r,"generation");
  const auto frame=boundedQuery(r,"framesize","13",14);
  char randomId[24];
  snprintf(randomId,sizeof randomId,"c%08lx%08lx",(unsigned long)esp_random(),(unsigned long)esp_random());
  const auto id=query(r,"id",randomId);
  if (!safeName(session) || !safeName(id) || (tag.length() && (!safeName(tag) || tag.length()>24)) ||
      !requestedFrame(frame)) return error(r,"invalid_capture_parameters");
  if (!captureJobs || !cameraReady || !sdReady) return error(r,"capture_offline","503 Service Unavailable");
  CaptureJob job{};
  strlcpy(job.id,id.c_str(),sizeof job.id);
  strlcpy(job.session,session.c_str(),sizeof job.session);
  strlcpy(job.tag,tag.c_str(),sizeof job.tag);
  job.frame=frame; job.scoped=generation.length()>0;
  CaptureResult copy{};
  const char *fault=nullptr;
  {
    MutexGuard lock(lapseMutex);
    if (session==deletingSession) {
      fault="session_deleting";
    } else if (job.scoped && (!patrolActive || generation!=remoteGeneration || session!=String("p_")+remoteGeneration)) {
      fault="stale_generation";
    } else if (auto *existing=findCapture(job.id)) {
      copy=*existing;
    } else {
      const auto now=millis();
      CaptureResult *slot=nullptr;
      for (auto &entry:captures) {
        if (!entry.id[0] || (entry.code && now-entry.at>=60000)) { slot=&entry; break; }
      }
      job.generation=lapseGeneration;
      job.order=++captureOrder;
      if (!slot || xQueueSend(captureJobs,&job,0)!=pdTRUE) fault="capture_queue_full";
      else {
        *slot={};
        strlcpy(slot->id,job.id,sizeof slot->id);
        copy=*slot;
      }
    }
  }
  if (fault) return error(r,fault,!strcmp(fault,"stale_generation")?"409 Conflict":"503 Service Unavailable");
  return captureReply(r,copy);
}
esp_err_t getCapture(httpd_req_t *r) {
  const auto id=query(r,"id");
  if (!safeName(id)) return error(r,"invalid_capture_id");
  CaptureResult copy{};
  {
    MutexGuard lock(lapseMutex);
    if (const auto *result=findCapture(id.c_str())) copy=*result;
  }
  return copy.id[0]?captureReply(r,copy):error(r,"capture_not_found","404 Not Found");
}
char recentGenerations[8][49];
uint8_t generationCursor;
esp_err_t postLapse(httpd_req_t *r) {
  char body[513];
  if (!r->content_len || r->content_len>=sizeof body) return error(r,"invalid_body");
  size_t received=0;
  const auto started=millis();
  while (received<r->content_len && millis()-started<1500) {
    const int n=httpd_req_recv(r,body+received,r->content_len-received);
    if (n<=0) break;
    received+=n;
  }
  if (received!=r->content_len) return error(r,"incomplete_body");
  body[received]=0;
  JsonDocument d;
  if (deserializeJson(d,body) || !d.is<JsonObject>() || !d["active"].is<bool>())
    return error(r,"invalid_json");
  String generation=d["generation"] | "";
  if (d["generation"].isUnbound()) {
    char tag[24];
    snprintf(tag,sizeof tag,"direct_%08lx",(unsigned long)esp_random());
    generation=tag;
  }
  const uint32_t interval=d["interval_s"] | 60U;
  const int frame=d["framesize"] | int(FRAMESIZE_UXGA);
  const bool active=d["active"], patrol=d["patrol"] | false;
  if ((!d["interval_s"].isUnbound() && !d["interval_s"].is<uint32_t>()) ||
      (!d["framesize"].isUnbound() && !d["framesize"].is<int>()) ||
      (!d["patrol"].isUnbound() && !d["patrol"].is<bool>()))
    return error(r,"invalid_timelapse_parameters");
  if (!safeName(generation) || generation.length()>32 || interval<1 || interval>65535 ||
      !requestedFrame(frame)) return error(r,"invalid_timelapse_parameters");
  if (active && (!cameraReady || !sdReady || !captureJobs))
    return error(r,"camera_or_sd_offline","503 Service Unavailable");
  bool stale=false;
  d.clear();
  {
    MutexGuard lock(lapseMutex);
    if (generation!=remoteGeneration) {
      for (auto &old:recentGenerations) if (generation==old) stale=true;
      if (generation.length()==16 && strlen(remoteGeneration)==16 &&
          !strncmp(generation.c_str(),remoteGeneration,8) &&
          strcmp(generation.c_str()+8,remoteGeneration+8)<0) stale=true;
      if (!stale) {
        strlcpy(recentGenerations[generationCursor],remoteGeneration,sizeof remoteGeneration);
        generationCursor=(generationCursor+1)%8;
        strlcpy(remoteGeneration,generation.c_str(),sizeof remoteGeneration);
        ++lapseGeneration;
        lapseActive=active && !patrol; patrolActive=active && patrol;
        reportChanged=true;
        lapseInterval=interval; lapseFrame=frame;
        nextShot=millis()+lapseInterval*1000UL;
        shotCount=0; lastCaptureCode=0;
        snprintf(lapseSession,sizeof lapseSession,"%c_%s",patrol?'p':'s',remoteGeneration);
      }
    } else if (active!=(lapseActive || patrolActive) || (active && patrol!=patrolActive)) stale=true;
    d["ok"]=true; d["active"]=lapseActive || patrolActive; d["session"]=lapseSession;
    d["generation"]=remoteGeneration;
  }
  return stale?error(r,"stale_generation","409 Conflict"):json(r,d);
}
esp_err_t getSessions(httpd_req_t *r) {
  const unsigned page=boundedQuery(r,"page","1",2000), limit=boundedQuery(r,"limit","20",50);
  if (!page || !limit) return error(r,"invalid_page_or_limit");
  if (!sdReady) return error(r,"sd_offline","503 Service Unavailable");
  JsonDocument d;
  bool more=false, expired=false;
  {
    MutexGuard lock(sdMutex);
    auto list=d["sessions"].to<JsonArray>();
    auto root=SD_MMC.open(PHOTO_ROOT);
    unsigned skip=(page-1)*limit;
    const auto started=millis();
    for (File dir=root.openNextFile();dir;dir=root.openNextFile()) {
      if (millis()-started>=SD_SCAN_MS) { expired=true; break; }
      const auto name=baseName(dir.name());
      if (!dir.isDirectory() || !safeName(name)) continue;
      if (skip) { --skip; continue; }
      if (list.size()==limit) { more=true; break; }
      auto item=list.add<JsonObject>();
      item["name"]=name;
      const auto it=sessionIndex.find(name);
      if (it!=sessionIndex.end()) item["count"]=it->second;
    }
  }
  d["page"]=page; d["limit"]=limit; d["more"]=more;
  return expired?error(r,"sd_scan_budget_exceeded","503 Service Unavailable"):json(r,d);
}
esp_err_t getPhotos(httpd_req_t *r) {
  const auto session=query(r,"session");
  const unsigned page=boundedQuery(r,"page","1",2000), limit=boundedQuery(r,"limit","20",50);
  if (!safeName(session) || !page || !limit) return error(r,"invalid_page_limit_or_session");
  if (!sdReady) return error(r,"sd_offline","503 Service Unavailable");
  JsonDocument d;
  const char *fault=nullptr;
  {
    MutexGuard lock(sdMutex);
    auto dir=SD_MMC.open(sessionDir(session));
    if (!dir || !dir.isDirectory()) fault="session_not_found";
    else {
      auto photos=d["photos"].to<JsonArray>();
      unsigned skip=(page-1)*limit;
      bool more=false;
      const auto started=millis();
      for (File f=dir.openNextFile();f;f=dir.openNextFile()) {
        if (millis()-started>=SD_SCAN_MS) { fault="sd_scan_budget_exceeded"; break; }
        const auto name=baseName(f.name());
        if (f.isDirectory() || !safeName(name,true)) continue;
        if (skip) { --skip; continue; }
        if (photos.size()==limit) { more=true; break; }
        auto item=photos.add<JsonObject>();
        item["name"]=name; item["size"]=f.size();
        item["thumbnail"]=SD_MMC.exists(thumbPath(sessionDir(session)+"/"+name));
      }
      d["more"]=more;
    }
  }
  d["page"]=page; d["limit"]=limit;
  return fault?error(r,fault,!strcmp(fault,"session_not_found")?"404 Not Found":"503 Service Unavailable"):json(r,d);
}
esp_err_t getPhoto(httpd_req_t *r) {
  const auto path=query(r,"path");
  if (!photoPath(path,false)) return error(r,"invalid_path");
  if (!sdReady) return error(r,"sd_offline","503 Service Unavailable");
  File f;
  size_t remaining=0;
  {
    MutexGuard lock(sdMutex);
    f=SD_MMC.open(query(r,"thumb")=="1"?thumbPath(path):path);
    if (f && !f.isDirectory()) remaining=f.size();
  }
  if (!remaining) {
    { MutexGuard lock(sdMutex); f.close(); }
    return error(r,"photo_not_found","404 Not Found");
  }
  cors(r);
  httpd_resp_set_type(r,"image/jpeg");
  const String attachment="attachment; filename=\""+baseName(path.c_str())+"\"";
  if (query(r,"download")=="1") httpd_resp_set_hdr(r,"Content-Disposition",attachment.c_str());
  char buffer[4096];
  esp_err_t result=ESP_OK;
  const auto started=millis();
  while (remaining && millis()-started<8000) {
    size_t n;
    const size_t requested=min(remaining,sizeof buffer);
    { MutexGuard lock(sdMutex); n=f.read(reinterpret_cast<uint8_t *>(buffer),requested); }
    if (!n || n>requested) { result=ESP_FAIL; break; }
    remaining-=n;
    result=httpd_resp_send_chunk(r,buffer,n);
    if (result!=ESP_OK) break;
  }
  { MutexGuard lock(sdMutex); f.close(); }
  return result==ESP_OK && !remaining?httpd_resp_send_chunk(r,nullptr,0):ESP_FAIL;
}
esp_err_t deletePhoto(httpd_req_t *r) {
  const auto path=query(r,"path");
  if (!photoPath(path,true)) return error(r,"invalid_path");
  if (!sdReady) return error(r,"sd_offline","503 Service Unavailable");
  const auto session=path.substring(11,path.indexOf('/',11)<0?path.length():path.indexOf('/',11));
  const bool whole=path==sessionDir(session);
  if (whole) {
    MutexGuard lock(lapseMutex);
    strlcpy(deletingSession,session.c_str(),sizeof deletingSession);
    auto &deleted=deletedSessions[deletedSessionCursor];
    strlcpy(deleted.name,session.c_str(),sizeof deleted.name);
    deleted.order=captureOrder;
    deletedSessionCursor=(deletedSessionCursor+1)%8;
    if (session==lapseSession && (lapseActive || patrolActive)) {
      lapseActive=patrolActive=false;
      ++lapseGeneration;
    }
  }
  const char *fault=nullptr;
  {
    MutexGuard lock(sdMutex);
    auto target=SD_MMC.open(path);
    auto it=sessionIndex.find(session);
    auto removed=[&]() {
      diskChanged=true;
      reportChanged=true;
      if (photoCount) --photoCount;
      if (it!=sessionIndex.end() && it->second) --it->second;
      if (session==currentSession && sessionCount) --sessionCount;
    };
    if (!target) fault="not_found";
    else if (whole && target.isDirectory()) {
      const auto started=millis();
      for (File f=target.openNextFile();f;f=target.openNextFile()) {
        const auto name=baseName(f.name());
        const bool directory=f.isDirectory();
        f.close();
        if (millis()-started>=SD_SCAN_MS) { fault="delete_partial_retry"; break; }
        if (directory || (!safeName(name,true) && !name.endsWith(".thm") &&
            name!=".capture.tmp" && name!=".thumb.tmp") || !SD_MMC.remove(path+"/"+name)) {
          fault="delete_failed"; break;
        }
        if (safeName(name,true)) removed();
      }
      target.close();
      if (!fault && !SD_MMC.rmdir(path)) fault="delete_failed";
      if (!fault) {
        sessionIndex.erase(session);
        if (session==currentSession) { currentSession=""; sessionCount=0; }
      }
    } else if (!whole && !target.isDirectory()) {
      target.close();
      if (!SD_MMC.remove(path)) fault="delete_failed";
      else {
        removed();
        const auto thumbnail=thumbPath(path);
        if (SD_MMC.exists(thumbnail)) SD_MMC.remove(thumbnail);
      }
    } else fault="not_found";
  }
  if (whole) {
    MutexGuard lock(lapseMutex);
    deletingSession[0]=0;
  }
  if (fault) return error(r,fault,!strcmp(fault,"not_found")?"404 Not Found":"503 Service Unavailable");
  JsonDocument d; d["ok"]=true; return json(r,d);
}
bool route(httpd_handle_t server,const char *path,httpd_method_t method,esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t uri{}; uri.uri=path; uri.method=method; uri.handler=handler;
  return httpd_register_uri_handler(server,&uri)==ESP_OK;
}
esp_err_t options(httpd_req_t *r) { JsonDocument d; d["ok"]=true; return json(r,d); }
esp_err_t redirectAlbum(httpd_req_t *r) {
  cors(r);
  httpd_resp_set_status(r,"307 Temporary Redirect");
  const String location=String("http://192.168.4.10:82")+r->uri;
  httpd_resp_set_hdr(r,"Location",location.c_str());
  return httpd_resp_send(r,nullptr,0);
}
bool initServer() {
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  config.stack_size=8192; config.max_uri_handlers=16;
  config.max_open_sockets=4; config.lru_purge_enable=true;
  config.send_wait_timeout=1; config.recv_wait_timeout=1;
  config.uri_match_fn=httpd_uri_match_wildcard;
  if (httpd_start(&controlServer,&config)!=ESP_OK) return false;
  bool ok=route(controlServer,"/api/status",HTTP_GET,getCamStatus) &&
    route(controlServer,"/api/capture",HTTP_POST,postCapture) &&
    route(controlServer,"/api/capture",HTTP_GET,getCapture) &&
    route(controlServer,"/api/timelapse",HTTP_POST,postLapse) &&
    route(controlServer,"/api/sd/*",HTTP_GET,redirectAlbum) &&
    route(controlServer,"/api/sd/*",HTTP_DELETE,redirectAlbum) &&
    route(controlServer,"/api/*",HTTP_OPTIONS,options);
  config.server_port=82; config.ctrl_port++; config.stack_size=12288; config.max_open_sockets=3;
  if (httpd_start(&albumServer,&config)!=ESP_OK) return false;
  return route(albumServer,"/api/sd/sessions",HTTP_GET,getSessions) &&
    route(albumServer,"/api/sd/list",HTTP_GET,getPhotos) &&
    route(albumServer,"/api/sd/file",HTTP_GET,getPhoto) &&
    route(albumServer,"/api/sd/file",HTTP_DELETE,deletePhoto) &&
    route(albumServer,"/api/sd/*",HTTP_OPTIONS,options) && ok;
}
