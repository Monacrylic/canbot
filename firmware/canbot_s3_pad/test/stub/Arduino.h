// Host stubs for test/sim_s3.cpp (just enough Arduino / FreeRTOS for src/main.cpp).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cstdarg>
#include <string>
#include <deque>
#include <vector>
#include <algorithm>
#include <cctype>
using std::min; using std::max;
#define SERIAL_8N1 0
#define OUTPUT 1
#define HIGH 1
#define LOW 0
template<class T, class U, class V> T constrain(T x, U a, V b){return x<(T)a?(T)a:(x>(T)b?(T)b:x);}
uint32_t millis(); void delay(uint32_t);
inline void pinMode(int,int){} inline void digitalWrite(int,int){}
inline void neopixelWrite(int,int,int,int){}
class String { public: std::string s; String(){} String(const char*c):s(c){} String(std::string x):s(x){}
 int length() const {return s.size();} char operator[](int i) const {return s[i];}
 int indexOf(char c) const {auto p=s.find(c);return p==std::string::npos?-1:(int)p;}
 String substring(int a) const {return s.substr(a);} String substring(int a,int b) const {return s.substr(a,b-a);}
 void trim(){ while(s.size()&&isspace(s.back()))s.pop_back(); size_t i=0; while(i<s.size()&&isspace(s[i]))i++; s=s.substr(i);}
 long toInt() const {return atol(s.c_str());} float toFloat() const {return atof(s.c_str());}
 const char* c_str() const {return s.c_str();}
 bool operator==(const char*c) const {return s==c;} bool operator!=(const char*c) const {return s!=c;}
 bool operator==(const String&o) const {return s==o.s;}
 String& operator+=(char c){s+=c;return *this;} };
struct USBSer { std::deque<char> in; int available(){ return in.size();} int read(){ if(in.empty()) return -1; char c=in.front(); in.pop_front(); return c;}
 void begin(int){} void print(const char*s){fputs(s,stdout);} void println(const char*s=""){puts(s);}
 int printf(const char*f,...){va_list a;va_start(a,f);int r=vprintf(f,a);va_end(a);return r;} };
extern USBSer Serial;
struct HardwareSerial { std::deque<uint8_t> rx; void begin(uint32_t,int,int,int){}
 int available(){return rx.size();} int read(){int c=rx.front();rx.pop_front();return c;}
 size_t write(const uint8_t*b,size_t n); void flush(){} };
extern HardwareSerial Serial1;
// FreeRTOS bits
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) (void)(m)
#define portEXIT_CRITICAL(m) (void)(m)
#define pdMS_TO_TICKS(x) (x)
inline void vTaskDelay(int){}
inline int xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,int,void*,int){return 1;}
