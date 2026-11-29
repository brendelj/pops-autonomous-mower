#pragma once
#include <Arduino.h>
#include <Wire.h>
// Candidate hardware adapter: LIS3MDL magnetometer + LIS3DH accelerometer.
// Not a calibrated safety device. Hardware model and address must be verified.
namespace PopsImu {
constexpr uint8_t MAG=0x1e, ACC=0x18;
inline bool writeReg(uint8_t a,uint8_t r,uint8_t v){Wire.beginTransmission(a);Wire.write(r);Wire.write(v);return Wire.endTransmission()==0;}
inline bool readReg(uint8_t a,uint8_t r,uint8_t* p,uint8_t n){Wire.beginTransmission(a);Wire.write(r);if(Wire.endTransmission(false))return false;if(Wire.requestFrom(a,n)!=n)return false;for(uint8_t i=0;i<n;i++)p[i]=Wire.read();return true;}
inline bool begin(){Wire.begin(8,9);Wire.setTimeOut(20);uint8_t m=0,a=0;return readReg(MAG,0x0f,&m,1)&&m==0x3d&&readReg(ACC,0x0f,&a,1)&&a==0x33&&writeReg(MAG,0x20,0x70)&&writeReg(MAG,0x22,0)&&writeReg(MAG,0x24,0x40)&&writeReg(ACC,0x20,0x77)&&writeReg(ACC,0x23,0x98);}
inline int16_t word(const uint8_t* p){return int16_t(uint16_t(p[0])|(uint16_t(p[1])<<8));}
struct Sample{double mx,my,mz,ax,ay,az;};
inline bool sample(Sample& s){uint8_t m[6],a[6],ms,as;if(!readReg(MAG,0x27,&ms,1)||!readReg(ACC,0x27,&as,1)||!(ms&8)||!(as&8))return false;if(!readReg(MAG,0xa8,m,6)||!readReg(ACC,0xa8,a,6))return false;s={double(word(m)),double(word(m+2)),double(word(m+4)),(word(a)>>4)*.004,(word(a+2)>>4)*.004,(word(a+4)>>4)*.004};return true;}
}
