#pragma once
#include "WiFi.h"
#include <functional>
#define HTTP_GET 1
#define HTTP_POST 2
#define CONTENT_LENGTH_UNKNOWN ((size_t)-1)
struct WebServer { WebServer(int){} void on(const char*, std::function<void()>){} void on(const char*,int, std::function<void()>){} void begin(){} void stop(){} void handleClient(){} template<class...A> void send(A...){} void sendHeader(const char*,const char*,bool=false){} void sendContent(const String&){} void sendContent(const char*){} void setContentLength(size_t){} String arg(const char*){return String();} bool hasArg(const char*){return false;} };
