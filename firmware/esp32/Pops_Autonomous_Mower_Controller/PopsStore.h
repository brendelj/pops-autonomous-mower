#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
namespace PopsStore {
inline bool begin(){SPI.begin(12,13,11,10);return SD.begin(10,SPI)&& (SD.exists("/data")||SD.mkdir("/data"));}
inline bool save(const char* path,const String& data){
 String tmp=String(path)+".tmp",bak=String(path)+".bak";
 SD.remove(tmp.c_str());File f=SD.open(tmp.c_str(),FILE_WRITE);if(!f)return false;
 size_t n=f.print(data);f.flush();f.close();if(n!=data.length())return false;
 SD.remove(bak.c_str());if(SD.exists(path)&&!SD.rename(path,bak.c_str()))return false;
 if(!SD.rename(tmp.c_str(),path)){SD.rename(bak.c_str(),path);return false;}return true;
}
}
