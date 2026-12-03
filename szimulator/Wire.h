#pragma once
#include "Arduino.h"
struct TwoWire { bool begin(int,int,uint32_t c); void setClock(uint32_t c); void setTimeOut(uint16_t){}
 void beginTransmission(uint8_t a); size_t write(uint8_t b); uint8_t endTransmission(bool=true);
 uint8_t requestFrom(int a,int n); int read(); int available(); };
extern TwoWire Wire;
