#pragma once
#include "camera_probe.h"
void serialCommand(String line) {
  line.trim();
  if (line=="help") {
    Serial.println("cam ping | cam stream | cam sessions | cam list SESSION | cam file SESSION/FILE.jpg | cam thumb SESSION/FILE.jpg");
    Serial.println("status | estop | resume GENERATION | origin | release | lock | test DEVICE | POST /api/... {json}");
    Serial.println("vib | vib stop | vib test | vib continuous|pulse|sweep [Hz [percent [seconds]]]");
    return;
  }
  if (line.startsWith("cam ")) { CameraProbe::start(line.substring(4)); return; }
  if (line=="status") {
    String copy;
    { std::lock_guard<std::mutex> lock(snapshotLock); copy=snapshot; }
    Serial.println(copy);
    return;
  }
  if (line=="estop") { requestEmergency(); Serial.println("QUEUED"); return; }
  String path,body="{}";
  if (line.startsWith("resume ")) {
    path="/api/estop";
    body="{\"active\":false,\"confirmed\":true,\"generation\":"+line.substring(7)+"}";
  } else if (line=="origin") path="/api/motion/set_origin";
  else if (line=="release" || line=="lock") {
    path="/api/motion/enable"; body=line=="lock"?"{\"enabled\":true}":"{\"enabled\":false}";
  } else if (line.startsWith("test ")) {
    path="/api/test/run"; body="{\"device\":\""+line.substring(5)+"\"}";
  } else if (line=="vib") {
    auto s=vibration.status();
    Serial.printf("vib %s %.1f Hz %.1f%% %.1f s, %lu ms remaining%s\n",
                  vibrationModeName(s.settings.mode),s.settings.frequency,s.settings.amplitude,
                  s.settings.duration,(unsigned long)s.remainingMs,s.ready?"":" (I2S unavailable)");
    return;
  } else if (line=="vib test") {
    path="/api/test/run"; body="{\"device\":\"vibration\"}";
  } else if (line.startsWith("vib ")) {
    path="/api/vibration";
    char *rest=nullptr;
    char *mode=strtok_r(&line[4]," \t",&rest);
    if (mode && strcmp(mode,"stop")==0) mode=nullptr;
    VibrationMode selected=VibrationMode::Off;
    if (mode && !parseVibrationMode(mode,selected)) { Serial.println("invalid_vibration_mode"); return; }
    JsonDocument params;
    params["mode"]=vibrationModeName(selected);
    params["active"]=selected!=VibrationMode::Off;
    const char *keys[]={"frequency_hz","amplitude_pct","duration_s"};
    for (unsigned i=0;char *token=strtok_r(nullptr," \t",&rest);++i) {
      char *end;
      const float value=strtof(token,&end);
      if (selected==VibrationMode::Off || i>=3 || end==token || *end || !isfinite(value)) {
        Serial.println("invalid_vibration_parameters");
        return;
      }
      params[keys[i]]=value;
    }
    body="";
    serializeJson(params,body);
  } else if (line.startsWith("POST ")) {
    const int split=line.indexOf(' ',5);
    path=split<0?line.substring(5):line.substring(5,split);
    if (split>=0) body=line.substring(split+1);
  } else { Serial.println("Unknown command. Enter help."); return; }
  JsonDocument doc;
  if (deserializeJson(doc,body) || !doc.is<JsonObject>()) { Serial.println("invalid_json"); return; }
  uint32_t id=0;
  const bool pumpStop=path=="/api/actuators" && doc["pump_pct"].is<float>() &&
    doc["pump_pct"].as<float>()==0 && doc.size()==1;
  const bool ok=enqueue(path,body,path=="/api/estop" && doc["active"]==true,pumpStop,id);
  if (ok) Serial.printf("QUEUED %lu\n",(unsigned long)id);
  else Serial.println("queue_or_control_unavailable");
}
void tickSerial() {
  CameraProbe::poll();
  static String line;
  static bool overflow=false;
  for (int n=0;n<128 && Serial.available();++n) {
    const char c=Serial.read();
    if (c=='\r') continue;
    if (c=='\n') {
      if (!overflow && line.length()) serialCommand(line);
      line=""; overflow=false;
    } else if (line.length()<4096) line+=c;
    else overflow=true;
  }
}
