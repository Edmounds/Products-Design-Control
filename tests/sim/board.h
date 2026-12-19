#pragma once
#include "Arduino.h"
#include "pins.h"
#include "config_store.h"
#include "arbiter.h"
#include "readings.h"
#include "actuators.h"
#include "motion.h"
#include "climate.h"
struct CamResult{uint32_t id;int code;};
uint32_t camBootId,camEpoch,camJobs=3,camResults=4,remoteId;
uint32_t cameraPost(...){return ++remoteId;} bool cameraOnline(){return true;}
JsonDocument camStatus;
bool camSeen=true;
uint32_t heartbeatAt=0;
constexpr char CAM_IP[]="192.168.4.10";
#include "timelapse.h"
#include "vibration.h"
const char *vibrationModeName(VibrationMode){return "off";}
bool parseVibrationMode(const char*,VibrationMode&){return false;}
VibrationStatus Vibration::status(){return {};}
const char* Vibration::apply(VibrationSettings,bool,bool,uint32_t){return nullptr;}
void Vibration::emergencyStop(){stopGeneration_.fetch_add(1);}
#include "commands.h"
#include "control.h"
