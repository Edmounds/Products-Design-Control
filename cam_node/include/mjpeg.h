#pragma once
#include <WiFiServer.h>
#include <WiFiClient.h>
#include <lwip/sockets.h>

constexpr size_t STREAM_CLIENTS=2;
WiFiServer mjpegServer(81);
QueueHandle_t streamClients;
bool writeSocket(int fd,const void *data,size_t size,uint32_t deadline) {
  auto *bytes=static_cast<const char *>(data);
  while (size && int32_t(millis()-deadline)<0) {
    const int sent=send(fd,bytes,size,MSG_DONTWAIT);
    if (sent>0) { bytes+=sent; size-=sent; }
    else if (sent<0 && (errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR))
      vTaskDelay(pdMS_TO_TICKS(10));
    else return false;
  }
  return !size;
}
void streamWorker(void *buffer) {
  auto *jpeg=static_cast<uint8_t *>(buffer);
  for (;;) {
    WiFiClient *client=nullptr;
    xQueueReceive(streamClients,&client,portMAX_DELAY);
    const int fd=client->fd();
    char request[2048]{};
    size_t received=0;
    const uint32_t waitUntil=millis()+1500;
    while (received+1<sizeof request && int32_t(millis()-waitUntil)<0) {
      const int n=recv(fd,request+received,sizeof request-received-1,MSG_DONTWAIT);
      if (n>0) {
        received+=n;
        if (strstr(request,"\r\n\r\n")) break;
      } else if (!n || (errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR)) break;
      else vTaskDelay(pdMS_TO_TICKS(10));
    }
    static constexpr char HEAD[]="HTTP/1.1 200 OK\r\nAccess-Control-Allow-Origin: *\r\n"
      "Connection: close\r\nCache-Control: no-store\r\n"
      "Content-Type: multipart/x-mixed-replace;boundary=md_mjpeg_boundary\r\n\r\n";
    constexpr char PREFLIGHT[]="HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: *\r\n"
      "Access-Control-Allow-Headers: Content-Type\r\nAccess-Control-Allow-Methods: GET, OPTIONS\r\n"
      "Connection: close\r\n\r\n";
    if (strstr(request,"\r\n\r\n") && !strncmp(request,"OPTIONS /stream ",16)) {
      writeSocket(fd,PREFLIGHT,sizeof PREFLIGHT-1,millis()+200);
    } else if (strstr(request,"\r\n\r\n") && !strncmp(request,"GET /stream ",12) &&
        cameraReady && writeSocket(fd,HEAD,sizeof HEAD-1,millis()+1500)) {
      while (client->connected()) {
        const uint32_t frameStart=millis();
        size_t size=0;
        if (previewReady && xSemaphoreTake(cameraMutex,pdMS_TO_TICKS(30))==pdTRUE) {
          auto *fb=esp_camera_fb_get();
          if (fb) {
            if (fb->format==PIXFORMAT_JPEG && fb->len<=PREVIEW_CAP &&
                fb->width==640 && fb->height==480) {
              size=fb->len;
              memcpy(jpeg,fb->buf,size);
            }
            esp_camera_fb_return(fb);
          }
          xSemaphoreGive(cameraMutex);
        }
        if (size) {
          char header[128];
          const int length=snprintf(header,sizeof header,
            "\r\n--md_mjpeg_boundary\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",unsigned(size));
          const uint32_t deadline=millis()+1500;
          if (!writeSocket(fd,header,length,deadline) || !writeSocket(fd,jpeg,size,deadline)) break;
        }
        // Count capture and network time towards the frame interval.
        const uint32_t elapsed=millis()-frameStart;
        vTaskDelay(pdMS_TO_TICKS(elapsed<70 ? 70-elapsed : 1));
      }
    } else {
      constexpr char response[]="HTTP/1.1 503 Service Unavailable\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: 0\r\n\r\n";
      writeSocket(fd,response,sizeof response-1,millis()+200);
    }
    delete client;
  }
}
void acceptStream() {
  if (!streamClients) return;
  auto incoming=mjpegServer.available();
  if (!incoming) return;
  auto *client=new(std::nothrow) WiFiClient(incoming);
  if (!client || xQueueSend(streamClients,&client,0)!=pdTRUE) {
    constexpr char response[]="HTTP/1.1 503 Service Unavailable\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: 0\r\n\r\n";
    writeSocket(incoming.fd(),response,sizeof response-1,millis()+50);
    delete client;
  }
}
bool initStream() {
  streamClients=xQueueCreate(1,sizeof(WiFiClient *));
  if (!streamClients) return false;
  size_t workers=0;
  for (size_t i=0;i<STREAM_CLIENTS;++i) {
    auto *buffer=psramFound()?ps_malloc(PREVIEW_CAP):malloc(PREVIEW_CAP);
    if (buffer && xTaskCreatePinnedToCore(streamWorker,"mjpeg",5120,buffer,1,nullptr,1)==pdPASS)
      ++workers;
    else free(buffer);
  }
  if (workers) mjpegServer.begin();
  else { vQueueDelete(streamClients); streamClients=nullptr; }
  return workers==STREAM_CLIENTS;
}
