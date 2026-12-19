#pragma once
struct Preferences{
 bool begin(...){return true;}
 size_t getBytesLength(...){return 0;}
 size_t getBytes(...){return 0;}
 size_t putBytes(const char*,const void*,size_t n){return writeOk?n:0;}
};
