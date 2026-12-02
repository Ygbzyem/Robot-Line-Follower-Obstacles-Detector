#pragma once
#include "Arduino.h"
#define WIFI_OFF 0
#define WIFI_AP 2
struct IPAddress { String toString() const {return String("192.168.4.1");} };
struct WiFiClass { void mode(int){} bool softAP(const char*,const char* =nullptr,int=1,int=0,int=4){return true;} int softAPgetStationNum(){return 0;} bool softAPdisconnect(bool=false){return true;} void setTxPower(int){} IPAddress softAPIP(){return IPAddress();} };
#define WIFI_POWER_8_5dBm 34
#define WIFI_POWER_19_5dBm 78
extern WiFiClass WiFi;
