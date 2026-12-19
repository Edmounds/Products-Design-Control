#pragma once
#include <Preferences.h>

struct Point { float x, y; };
struct Config {
  float max[2] = {700, 350}, scale[2] = {80, 80};
  bool invert[2] = {}, enaLow = false, limits = false;
  float speed = 60, accel = 200, rainEdge = 230, desertEdge = 470;
  float pumpMax = 65;
  uint16_t manualSeconds = 15, fanHz = 25000;
  uint16_t servoClose = 0, servoOpen = 60, servoMs = 500;
  float targetT[2] = {25, 30}, targetRh[2] = {70, 35}, hyst = 3;
  bool humidify[2] = {true, false};
  uint16_t pulse = 3, cooldown = 120, perHour = 5, perDay = 20;
  Point spray[2][3] = {{{150,175}}, {{550,175}}};
  uint8_t sprayCount[2] = {1, 1};
  bool patrol = true;
  uint16_t interval = 300, settle = 800;
  int frameSize = 13;
  Point views[4] = {{150,175}};
  uint8_t viewCount = 1;
};

Config cfg;
Preferences preferences;
QueueHandle_t configWrites, configResults;
const char *configFault = "";
bool configOpen;
struct ConfigWrite { Config value; uint32_t command; };
struct ConfigResult { uint32_t command; bool ok; };
uint32_t executingCommand;
bool writingConfig;
Config stagedConfig;
uint32_t configRevision;

bool within(float value,float low,float high) {
  return isfinite(value) && value>=low && value<=high;
}
bool withinTravel(const Config &c,Point p) {
  return within(p.x,0,c.max[0]) && within(p.y,0,c.max[1]);
}
const char *invalidGeometry(const Config &c) {
  if (!within(c.rainEdge,0,c.max[0]) || !within(c.desertEdge,0,c.max[0]) ||
      c.rainEdge>=c.desertEdge) return "invalid_zone_boundary";
  for (int i=0;i<2;++i) {
    if (c.sprayCount[i]<1 || c.sprayCount[i]>3) return "invalid_spray_count";
    for (int j=0;j<c.sprayCount[i];++j) {
      const auto p=c.spray[i][j];
      if (!withinTravel(c,p) || (i==0 ? p.x>c.rainEdge : p.x<c.desertEdge))
        return i==0 ? "rain_spray_point_out_of_bounds" : "desert_spray_point_out_of_bounds";
    }
  }
  if (c.viewCount<1 || c.viewCount>4) return "invalid_view_count";
  for (int i=0;i<c.viewCount;++i)
    if (!withinTravel(c,c.views[i])) return "patrol_point_out_of_bounds";
  return nullptr;
}
bool validConfig(const Config &c) {
  for (int i=0;i<2;++i) {
    if (!within(c.max[i],1,10000) || !within(c.scale[i],1,500) ||
        !within(c.targetT[i],0,34) || !within(c.targetRh[i],1,100)) return false;
  }
  return !invalidGeometry(c) && within(c.speed,1,100) && within(c.accel,1,500) &&
    within(c.pumpMax,0,65) && within(c.manualSeconds,1,15) &&
    (c.fanHz==1000 || c.fanHz==25000) && c.servoClose<=180 && c.servoOpen<=180 &&
    within(c.servoMs,50,10000) && within(c.hyst,0,20) && within(c.pulse,1,15) &&
    c.cooldown && within(c.perHour,1,100) && within(c.perDay,1,100) &&
    c.interval && within(c.settle,100,10000) && (c.frameSize==13 || c.frameSize==14);
}
void loadConfig() {
  configOpen=preferences.begin("microdominion",false);
  if (!configOpen) { configFault="nvs_open_failed"; return; }
  const size_t size=preferences.getBytesLength("settings-v1");
  if (!size) return;
  Config stored;
  uint8_t raw[sizeof stored];
  if (size!=sizeof stored || preferences.getBytes("settings-v1",raw,sizeof raw)!=sizeof raw) {
    configFault="invalid_nvs_version_or_length"; return;
  }
  const size_t boolOffsets[]={offsetof(Config,invert),offsetof(Config,invert)+sizeof(bool),
    offsetof(Config,enaLow),offsetof(Config,limits),offsetof(Config,humidify),
    offsetof(Config,humidify)+sizeof(bool),offsetof(Config,patrol)};
  for (const auto offset:boolOffsets)
    if (raw[offset]>1) { configFault="invalid_nvs_boolean"; return; }
  memcpy(&stored,raw,sizeof stored);
  if (!validConfig(stored)) { configFault="invalid_nvs_range"; return; }
  cfg=stored;
}
bool saveConfig(const Config &next) {
  if (!configOpen || !configWrites || !validConfig(next)) return false;
  const ConfigWrite job{next,executingCommand};
  if (xQueueSend(configWrites,&job,0)!=pdTRUE) return false;
  writingConfig=true;
  stagedConfig=next;
  return true;
}
void persistConfig() {
  ConfigWrite job;
  if (configWrites && xQueueReceive(configWrites,&job,0)==pdTRUE) {
    const ConfigResult result{job.command,preferences.putBytes("settings-v1",&job.value,sizeof job.value)==sizeof job.value};
    xQueueSend(configResults,&result,portMAX_DELAY);
  }
}
