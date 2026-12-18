#pragma once
#include <SD_MMC.h>
#include <Preferences.h>
#include <map>
#include <atomic>
std::atomic<bool> diskChanged{false}, reportChanged{false};
constexpr char PHOTO_ROOT[]="/timelapse";
constexpr uint32_t SD_SCAN_MS=600;
constexpr size_t INDEX_LIMIT=1024;
bool sdReady, indexComplete=true;
uint64_t sdTotal, sdFree;
uint32_t photoCount, sessionCount;
String currentSession;
std::map<String,uint32_t> sessionIndex;
Preferences photoSequence;
uint64_t nextSequence, sequenceEnd;

bool safeName(const String &s,bool file=false) {
  if (!s.length() || s.length()>48) return false;
  for (unsigned i=0;i<s.length();++i) {
    const unsigned char c=s[i];
    if (!isalnum(c) && c!='_' && c!='-' && !(file && c=='.')) return false;
  }
  return !file || s.endsWith(".jpg");
}
String baseName(const char *value) { String s=value; return s.substring(s.lastIndexOf('/')+1); }
String sessionDir(const String &session) { return String(PHOTO_ROOT)+"/"+session; }
bool photoPath(const String &path,bool directoryAllowed) {
  if (!path.startsWith("/timelapse/")) return false;
  const String rest=path.substring(11);
  const int slash=rest.indexOf('/');
  return slash<0 ? directoryAllowed && safeName(rest) :
    safeName(rest.substring(0,slash)) && safeName(rest.substring(slash+1),true);
}
bool reserveSequence() {
  constexpr uint64_t BLOCK=128;
  const uint64_t first=photoSequence.getULong64("next",1);
  if (!first || first>UINT64_MAX-BLOCK || photoSequence.putULong64("next",first+BLOCK)!=sizeof first)
    return false;
  nextSequence=first; sequenceEnd=first+BLOCK;
  return true;
}
void diskUsage() {
  MutexGuard lock(sdMutex);
  const uint64_t total=SD_MMC.totalBytes();
  const uint64_t used=SD_MMC.usedBytes();
  sdTotal=total; sdFree=used<=total?total-used:0;
}
void initSd() {
  sdReady=SD_MMC.setPins(SD_CLK,SD_CMD,SD_D0) && SD_MMC.begin("/sdcard",true,false) &&
    SD_MMC.cardType()!=CARD_NONE && (SD_MMC.exists(PHOTO_ROOT) || SD_MMC.mkdir(PHOTO_ROOT));
  if (!sdReady) return;
  auto root=SD_MMC.open(PHOTO_ROOT);
  const auto started=millis();
  for (File dir=root.openNextFile();dir;dir=root.openNextFile()) {
    const auto session=baseName(dir.name());
    if (!dir.isDirectory() || !safeName(session)) continue;
    if (sessionIndex.size()>=INDEX_LIMIT || millis()-started>=3000) { indexComplete=false; break; }
    uint32_t count=0;
    for (File f=dir.openNextFile();f;f=dir.openNextFile()) {
      if (millis()-started>=3000) { indexComplete=false; break; }
      if (!f.isDirectory() && safeName(baseName(f.name()),true)) ++count;
    }
    sessionIndex[session]=count;
    photoCount+=count;
    if (!indexComplete) break;
  }
  diskUsage();
}
bool writeJpeg(const String &path,const uint8_t *data,size_t len) {
  auto f=SD_MMC.open(path,FILE_WRITE);
  if (!f) return false;
  const bool ok=f.write(data,len)==len;
  f.close();
  if (!ok) SD_MMC.remove(path);
  return ok;
}
String thumbPath(const String &path) { return path.substring(0,path.length()-4)+".thm"; }
