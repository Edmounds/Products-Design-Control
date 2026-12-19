#pragma once
#include <cassert>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <mutex>
#include <cstdio>
#include <string>
#include <deque>
#include <iostream>
#include <ArduinoJson.h>
using namespace std;
#if !defined(__APPLE__)
inline size_t simCopy(char* dst,const char* src,size_t cap){
  if(cap) snprintf(dst,cap,"%s",src);
  return strlen(src);
}
#define strlcpy simCopy
#endif
struct String: std::string {
  using std::string::string;
  using std::string::operator=;
  size_t write(const uint8_t *p,size_t n){append(reinterpret_cast<const char*>(p),n);return n;}
  size_t write(uint8_t ch){push_back(char(ch));return 1;}
  bool isEmpty() const {return empty();}
  bool endsWith(const char* tail) const {size_t n=strlen(tail);return size()>=n && compare(size()-n,n,tail)==0;}
};
constexpr int HIGH=1,LOW=0,OUTPUT=1,INPUT_PULLUP=2,pdTRUE=1,portMAX_DELAY=1000;
using QueueHandle_t=int; using TaskHandle_t=void*; using httpd_handle_t=void*;
using portMUX_TYPE=int;
constexpr int portMUX_INITIALIZER_UNLOCKED=0;
void portENTER_CRITICAL(int*){} void portEXIT_CRITICAL(int*){} void xTaskNotifyGive(void*){}
template<class T> deque<T> jobs;
template<class T> int xQueueSend(int,const T* t,int){jobs<T>.push_back(*t);return pdTRUE;}
template<class T> int xQueueReceive(int,T* t,int){
  if(jobs<T>.empty()) return 0;
  *t=jobs<T>.front();jobs<T>.pop_front();return pdTRUE;
}
void xQueueReset(int){}
bool writeOk=true;
template<class T> T constrain(T v,T a,T b){return min(max(a,v),b);}
uint32_t nowMs=1000; uint32_t millis(){return nowMs;} uint32_t micros(){return nowMs*1000;}
int lowPin=-1;
int pumpStarts=0;
void digitalWrite(int pin,int value){if(pin==18 && value) ++pumpStarts;} int digitalRead(int p){return p!=lowPin;} void pinMode(int,int){}
int ledcSetup(int,int,int){return 1;} void ledcWrite(int,int){} void ledcAttachPin(int,int){}
