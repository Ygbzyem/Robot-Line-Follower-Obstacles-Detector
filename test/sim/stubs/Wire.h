#pragma once
#include "Arduino.h"
int sim_endtx(int addr); int sim_req(int addr,int n); int sim_read();
struct TwoWire { int a=0; void begin(int=0,int=0,long=0){} void setClock(long){} void setTimeOut(int){} void beginTransmission(int x){a=x;} int write(int){return 1;} int write(const uint8_t*,size_t){return 1;} int endTransmission(bool=true){return sim_endtx(a);} int requestFrom(int x,int n){return sim_req(x,n);} int read(){return sim_read();} int available(){return 0;} };
extern TwoWire Wire;
