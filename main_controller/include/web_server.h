#pragma once
#include <esp_http_server.h>
#include <lwip/sockets.h>
#include "commands.h"
#include "web_ui_gz.h"

httpd_handle_t server;
void addCors(httpd_req_t *r) {
  httpd_resp_set_hdr(r,"Access-Control-Allow-Origin","*");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Headers","Content-Type, Idempotency-Key");
  httpd_resp_set_hdr(r,"Access-Control-Allow-Methods","GET, POST, OPTIONS");
}
esp_err_t webJson(httpd_req_t *r,const String &body,const char *status="200 OK") {
  addCors(r);
  httpd_resp_set_status(r,status);
  httpd_resp_set_type(r,"application/json");
  httpd_resp_set_hdr(r,"Cache-Control","no-store");
  return httpd_resp_send(r,body.c_str(),body.length());
}
esp_err_t webError(httpd_req_t *r,const char *reason,const char *status="400 Bad Request") {
  return webJson(r,String("{\"ok\":false,\"error\":\"")+reason+"\"}",status);
}
esp_err_t serveConsole(httpd_req_t *r) {
  addCors(r);
  httpd_resp_set_type(r,"text/html; charset=utf-8");
  httpd_resp_set_hdr(r,"Content-Encoding","gzip");
  return httpd_resp_send(r,reinterpret_cast<const char *>(webUiGz),sizeof webUiGz);
}
esp_err_t serveStatus(httpd_req_t *r) {
  String copy;
  { std::lock_guard<std::mutex> lock(snapshotLock); copy=snapshot; }
  return webJson(r,copy);
}
esp_err_t serveCommand(httpd_req_t *r) {
  char query[48], raw[16], *end;
  if (httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK ||
      httpd_query_key_value(query,"id",raw,sizeof raw)!=ESP_OK)
    return webError(r,"invalid_command_id");
  const auto id=strtoul(raw,&end,10);
  if (!id || *end) return webError(r,"invalid_command_id");
  CommandResult result{};
  { std::lock_guard<std::mutex> lock(requestsLock); result=commandResults[id%RESULT_SLOTS]; }
  if (result.id!=id) return webError(r,"unknown_command","404 Not Found");
  JsonDocument doc;
  commandResponse(result,doc);
  String data;
  serializeJson(doc,data);
  return webJson(r,data);
}
bool isCameraPeer(int fd) {
  sockaddr_storage peer{};
  socklen_t len=sizeof peer;
  in_addr expected{};
  if (inet_pton(AF_INET,CAM_IP,&expected)!=1 ||
      getpeername(fd,reinterpret_cast<sockaddr *>(&peer),&len)!=0) return false;
  if (peer.ss_family==AF_INET && len>=sizeof(sockaddr_in)) {
    sockaddr_in v4{};
    memcpy(&v4,&peer,sizeof v4);
    return v4.sin_addr.s_addr==expected.s_addr;
  }
#if LWIP_IPV6
  // A dual-stack HTTP listener reports IPv4 clients as ::ffff:a.b.c.d.
  if (peer.ss_family==AF_INET6 && len>=sizeof(sockaddr_in6)) {
    sockaddr_in6 v6{};
    memcpy(&v6,&peer,sizeof v6);
    static constexpr uint8_t mapped[]={0,0,0,0,0,0,0,0,0,0,0xff,0xff};
    const auto *bytes=v6.sin6_addr.s6_addr;
    return memcmp(bytes,mapped,sizeof mapped)==0 &&
           memcmp(bytes+sizeof mapped,&expected.s_addr,sizeof expected.s_addr)==0;
  }
#endif
  return false;
}
esp_err_t serveOperation(httpd_req_t *r) {
  const String path(r->uri);
  if (path=="/api/cam/heartbeat" && !isCameraPeer(httpd_req_to_sockfd(r)))
    return webError(r,"invalid_heartbeat_source","403 Forbidden");
  if (r->content_len>4096) return webError(r,"payload_too_large","413 Payload Too Large");
  char body[4097];
  size_t received=0;
  const auto started=millis();
  while (received<r->content_len && millis()-started<1000) {
    const int n=httpd_req_recv(r,body+received,r->content_len-received);
    if (n<=0) break;
    received+=n;
  }
  if (received!=r->content_len) return webError(r,"incomplete_body");
  body[received]=0;
  const char *data=received?body:"{}";
  JsonDocument doc;
  if (deserializeJson(doc,data) || !doc.is<JsonObject>()) return webError(r,"invalid_json");
  const bool stop=path=="/api/estop" && doc["active"]==true;
  uint32_t id=0;
  const bool pumpStop=path=="/api/actuators" && doc["pump_pct"].is<float>() &&
    doc["pump_pct"].as<float>()==0 && doc.size()==1;
  char key[49]{};
  if (!stop && !pumpStop && httpd_req_get_hdr_value_len(r,"Idempotency-Key")) {
    if (httpd_req_get_hdr_value_str(r,"Idempotency-Key",key,sizeof key)!=ESP_OK ||
        strspn(key,"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")!=strlen(key))
      return webError(r,"invalid_idempotency_key");
  }
  bool conflict=false;
  if (!enqueue(path,data,stop,pumpStop,id,key,&conflict)) {
    if (conflict) return webError(r,"idempotency_conflict","409 Conflict");
    return webError(r,"queue_or_control_unavailable","503 Service Unavailable");
  }
  return webJson(r,String("{\"ok\":true,\"queued\":true,\"command_id\":")+id+",\"boot_id\":"+camBootId+"}","202 Accepted");
}
esp_err_t servePreflight(httpd_req_t *r) { return webJson(r,"{}"); }
bool webRoute(const char *path,httpd_method_t method,esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t uri{};
  uri.uri=path; uri.method=method; uri.handler=handler;
  return httpd_register_uri_handler(server,&uri)==ESP_OK;
}
bool initWeb() {
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  config.stack_size=11264; config.max_uri_handlers=24;
  config.send_wait_timeout=1; config.recv_wait_timeout=1;
  config.max_open_sockets=6; config.lru_purge_enable=true;
  config.uri_match_fn=httpd_uri_match_wildcard;
  if (httpd_start(&server,&config)!=ESP_OK) return false;
  bool ok=webRoute("/",HTTP_GET,serveConsole) && webRoute("/api/status",HTTP_GET,serveStatus) &&
    webRoute("/api/command",HTTP_GET,serveCommand) && webRoute("/api/*",HTTP_OPTIONS,servePreflight);
  const char *paths[]={"/api/estop","/api/motion/move","/api/motion/step","/api/motion/enable",
    "/api/motion/set_origin","/api/motion/calibrate","/api/motion/calibration_session","/api/motion/exit_limit",
    "/api/zones/config","/api/actuators","/api/vibration","/api/feeder/dispense","/api/feeder/config","/api/climate/config",
    "/api/timelapse/config","/api/cam/heartbeat","/api/test/run"};
  for (const char *path:paths) ok=webRoute(path,HTTP_POST,serveOperation) && ok;
  return ok;
}
