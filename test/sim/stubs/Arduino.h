#pragma once
#define ESP_ARDUINO_VERSION_MAJOR 3
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <algorithm>
using std::min; using std::max;
typedef bool boolean; typedef uint8_t byte;
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define RISING 1
#define FALLING 2
#define CHANGE 3
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232
#define PI 3.14159265358979
template<class T,class A,class B> T constrain(T x,A a,B b){ return x<a?a:(x>b?b:x); }
inline float constrain(float x,double a,double b){ return x<a?a:(x>b?b:x); }
inline float constrain(float x,float a,double b){ return x<a?a:(x>b?b:x); }
inline float constrain(float x,double a,float b){ return x<a?a:(x>b?b:x); }
class String { public: std::string s; String(){} String(const char*c):s(c?c:""){} String(const std::string&x):s(x){} String(int v){s=std::to_string(v);} String(unsigned v){s=std::to_string(v);} String(long v){s=std::to_string(v);} String(unsigned long v){s=std::to_string(v);} String(float v,int d=2){char b[32];snprintf(b,32,"%.*f",d,v);s=b;} String(double v,int d=2){char b[32];snprintf(b,32,"%.*f",d,v);s=b;} String(char c){s=std::string(1,c);}
 int length() const {return s.size();} int indexOf(char c,int from=0) const {auto p=s.find(c,from);return p==std::string::npos?-1:(int)p;} int indexOf(const char*c,int from=0) const {auto p=s.find(c,from);return p==std::string::npos?-1:(int)p;} int indexOf(const String&c,int from=0) const {return indexOf(c.s.c_str(),from);}
 String substring(int a,int b=-1) const { if(b<0||b>(int)s.size()) b=s.size(); if(a>b) a=b; return String(s.substr(a,b-a)); } void trim(){ size_t a=s.find_first_not_of(" \t\r\n"); size_t b=s.find_last_not_of(" \t\r\n"); s = a==std::string::npos? "" : s.substr(a,b-a+1);} float toFloat() const {return atof(s.c_str());} long toInt() const {return atol(s.c_str());} const char* c_str() const {return s.c_str();} void toLowerCase(){for(auto&c:s)c=tolower(c);} bool startsWith(const char*p) const {return s.rfind(p,0)==0;} bool endsWith(const char*p) const { std::string q(p); return s.size()>=q.size() && s.compare(s.size()-q.size(),q.size(),q)==0;} char charAt(int i) const {return s[i];} char operator[](int i) const {return s[i];} void replace(const char*a,const char*b){ std::string A(a),B(b); size_t p=0; while((p=s.find(A,p))!=std::string::npos){s.replace(p,A.size(),B);p+=B.size();} } void reserve(int){} bool isEmpty() const {return s.empty();}
 bool operator==(const char*c) const {return s==c;} bool operator==(const String&o) const {return s==o.s;} bool operator!=(const char*c) const {return s!=c;}
 String& operator+=(const String&o){s+=o.s;return *this;} String& operator+=(const char*c){s+=c;return *this;} String& operator+=(char c){s+=c;return *this;} String& operator+=(int v){s+=std::to_string(v);return *this;}
 friend String operator+(const String&a,const String&b){return String(a.s+b.s);} friend String operator+(const String&a,const char*b){return String(a.s+b);} friend String operator+(const char*a,const String&b){return String(std::string(a)+b.s);} };
struct HardwareSerial { void begin(long){} template<class...A> int printf(const char*f,A...a){return ::printf(f,a...);} template<class T> void println(T){} void println(){} template<class T> void print(T){} template<class T> void print(T,int){} template<class T> void println(T,int){} int available(){return 0;} int read(){return -1;} String readStringUntil(char){return String();} void setRxBufferSize(int){} void flush(){} };
extern HardwareSerial Serial;
unsigned long millis(); unsigned long micros(); void delay(unsigned long); void delayMicroseconds(unsigned);
void pinMode(int,int); void digitalWrite(int,int); int digitalRead(int); int analogRead(int); uint32_t analogReadMilliVolts(int); void analogReadResolution(int);
bool ledcAttach(uint8_t,uint32_t,uint8_t); void ledcWrite(uint8_t,uint32_t); double ledcSetup(uint8_t,double,uint8_t); void ledcAttachPin(uint8_t,uint8_t);
void attachInterrupt(int, void (*)(), int); int digitalPinToInterrupt(int); void yield(); void tone(int,unsigned,unsigned long=0); void noTone(int);
long random(long); long random(long,long);
#define F(x) (x)
#define ADC_11db 3
inline void analogSetPinAttenuation(int,int){}
