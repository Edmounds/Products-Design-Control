#pragma once
#include <HTTPClient.h>

// USB-only diagnostics. All requests are read-only and restricted to the camera.
// A low-priority task keeps network and SD timeouts out of the control loop.
namespace CameraProbe {
std::atomic<bool> busy{false};
String response;
char query[148];

class JpegSink : public Stream {
 public:
  size_t count=0;
  uint8_t header[1024]{};
  uint16_t tail=0;
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
  size_t write(uint8_t b) override { return write(&b,1); }
  size_t write(const uint8_t *p,size_t n) override {
    if (count<sizeof header) memcpy(header+count,p,std::min(n,sizeof header-count));
    if (n>1) tail=(p[n-2]<<8)|p[n-1];
    else if (n) tail=(tail<<8)|p[0];
    count+=n;
    return n;
  }
  bool valid(int &w,int &h) const {
    if (count<12 || header[0]!=0xff || header[1]!=0xd8 || tail!=0xffd9) return false;
    for (size_t i=2;i+8<std::min(count,sizeof header) && header[i]==0xff;) {
      const size_t len=(header[i+2]<<8)|header[i+3];
      if (len<2) break;
      if ((header[i+1]==0xc0 || header[i+1]==0xc2) && len>=8) {
        h=(header[i+5]<<8)|header[i+6]; w=(header[i+7]<<8)|header[i+8];
        return w>0 && h>0;
      }
      i+=2+len;
    }
    return false;
  }
};
bool simple(const String &name) {
  if (!name.length() || name.length()>48) return false;
  for (size_t i=0;i<name.length();++i)
    if (!isalnum((unsigned char)name[i]) && name[i]!='-' && name[i]!='_') return false;
  return true;
}
void readPreview(WiFiClient &stream,JsonDocument &out) {
  const uint32_t start=millis();
  uint32_t last=start, gap=0, frames=0, total=0, bad=0;
  uint8_t buf[1460];
  while (millis()-start<8000 && stream.connected()) {
    // Stream::timedRead spins between frames and can starve the idle task.
    // Wait cooperatively for the MIME headers, then read the JPEG in blocks.
    char header[192]{};
    size_t used=0;
    while (used+1<sizeof header && millis()-last<2500) {
      const int c=stream.read();
      if (c<0) { vTaskDelay(2); continue; }
      header[used++]=char(c);
      if (used>=4 && !memcmp(header+used-4,"\r\n\r\n",4)) break;
    }
    const char *length=strstr(header,"Content-Length:");
    int remaining=length?atoi(length+15):0;
    if (!strstr(header,"--md_mjpeg_boundary") || remaining<=0 || remaining>131072) { ++bad; break; }
    JpegSink jpg;
    while (remaining>0 && millis()-last<3000) {
      const int n=stream.read(buf,std::min(size_t(remaining),sizeof buf));
      if (n<=0) { vTaskDelay(2); continue; }
      jpg.write(buf,n);
      remaining-=n;
    }
    int w=0,h=0;
    if (remaining || !jpg.valid(w,h) || w!=640 || h!=480) { ++bad; break; }
    const auto now=millis();
    if (!frames) out["first_ms"]=now-start;
    else gap=std::max(gap,uint32_t(now-last));
    last=now;
    total+=jpg.count;
    ++frames;
    vTaskDelay(1);
  }
  out["frames"]=frames; out["bad"]=bad; out["bytes"]=total;
  out["max_gap_ms"]=gap; out["stream_ms"]=millis()-start;
}
void run(JsonDocument &out) {
  const String cmd(query);
  const int split=cmd.indexOf(' ');
  const String op=split<0?cmd:cmd.substring(0,split);
  const String arg=split<0?"":cmd.substring(split+1);
  out["probe"]=op;
  const String base=String("http://")+CAM_IP;
  String url;
  if (op=="ping") url=base+"/api/status";
  else if (op=="stream") url=base+":81/stream";
  else if (op=="sessions") url=base+":82/api/sd/sessions";
  else if (op=="list" && simple(arg)) url=base+":82/api/sd/list?session="+arg;
  else if (op=="file" || op=="thumb") {
    const int slash=arg.indexOf('/');
    if (slash>0 && arg.endsWith(".jpg") && simple(arg.substring(0,slash)) &&
        simple(arg.substring(slash+1,arg.length()-4)))
      url=base+":82/api/sd/file?path=/timelapse/"+arg+(op=="thumb"?"&thumb=1":"&download=1");
  }
  if (!url.length()) { out["error"]="bad_arguments"; return; }
  HTTPClient http;
  http.setReuse(false);
  http.setConnectTimeout(1200);
  http.setTimeout(2500);
  if (!http.begin(url)) { out["error"]="begin_failed"; return; }
  const uint32_t start=millis();
  const int code=http.GET();
  out["headers_ms"]=millis()-start;
  out["http"]=code;
  if (code==200) {
    if (op=="stream") readPreview(http.getStream(),out);
    else if (op=="file" || op=="thumb") {
      JpegSink sink;
      const int bytes=http.writeToStream(&sink);
      int w=0,h=0;
      out["jpeg"]=bytes>0 && size_t(bytes)==sink.count && sink.valid(w,h);
      out["bytes"]=bytes; out["width"]=w; out["height"]=h;
    } else {
      JsonDocument result;
      if (deserializeJson(result,http.getString())) out["error"]="invalid_json";
      else if (op=="ping") {
        for (const auto key:{"camera_ok","preview_ok","sd_ok","photo_count","timelapse_active","timelapse_shots"})
          out["data"][key]=result[key];
      } else out["data"].set(result.as<JsonObjectConst>());
    }
  }
  out["ms"]=millis()-start;
  http.end();
}
void worker(void *) {
  {
    JsonDocument out;
    run(out);
    serializeJson(out,response);
  }
  busy.store(false);
  vTaskDelete(nullptr);
}
void start(const String &arg) {
  // Replies are pulled by the host, so a sleeping USB host can retry a read
  // without reissuing the HTTP request or losing the end of the JSON.
  if (arg=="result") {
    if (busy.load()) Serial.println("CAM pending");
    else if (response.length()) Serial.println(response);
    else Serial.println("CAM idle");
    return;
  }
  if (arg.length()>=sizeof query || busy.exchange(true)) {
    Serial.println("camera_probe_busy_or_invalid"); return;
  }
  response=String();
  strlcpy(query,arg.c_str(),sizeof query);
  if (xTaskCreatePinnedToCore(worker,"cam-probe",12288,nullptr,1,nullptr,0)!=pdPASS) {
    busy=false;
    Serial.println("camera_probe_init_failed");
  } else Serial.println("CAM queued, use cam result");
}
}
