#pragma once
// Host substitutes for peripherals, time, and RTOS. Production algorithms are
// included unchanged by the tests; electrical behavior and ramps are not modeled.
#include <algorithm>
#include <atomic>  // the bridge's own include then runs inside test_system's namespace as a no-op
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>
using std::isfinite;

inline uint32_t fakeNow = 1000;
inline std::function<void()> tickHook;
inline unsigned long millis() { return fakeNow; }
inline unsigned long micros() { return fakeNow * 1000U; }
// backgroundHook models hardware that keeps running whatever a test's tickHook does
// (the bridge's 50 Hz heading stream).
inline std::function<void()> backgroundHook;
inline void delay(unsigned long n) { fakeNow += (uint32_t)n; if (backgroundHook) backgroundHook(); if (tickHook) tickHook(); }
inline void delayMicroseconds(unsigned long) {}
inline bool isDigit(char c){return std::isdigit((unsigned char)c)!=0;}
template<class A, class B> typename std::common_type<A,B>::type min(A a, B b) { typedef typename std::common_type<A,B>::type C; return std::min(C(a), C(b)); }
template<class A, class B> typename std::common_type<A,B>::type max(A a, B b) { typedef typename std::common_type<A,B>::type C; return std::max(C(a), C(b)); }
template<class A, class B, class C> typename std::common_type<A,B,C>::type constrain(A a, B b, C c) { typedef typename std::common_type<A,B,C>::type T; return T(a) < T(b) ? T(b) : (T(c) < T(a) ? T(c) : T(a)); }
class String {
 public:
  std::string text;
  String() = default;
  String(const char* s) : text(s ? s : "") {}
  String(std::string s) : text(std::move(s)) {}
  String(char c) : text(1,c) {}
  template<class T, typename std::enable_if<std::is_arithmetic<T>::value, int>::type = 0>
  String(T v) { std::ostringstream s; s << v; text = s.str(); }
  String(float v, int digits) { std::ostringstream s; s << std::fixed << std::setprecision(digits) << v; text = s.str(); }
  unsigned int length() const { return (unsigned int)text.size(); }
  const char* c_str() const { return text.c_str(); }
  char charAt(unsigned int i) const { return i < text.size() ? text[i] : 0; }
  char operator[](unsigned int i) const { return charAt(i); }
  bool startsWith(const String& s) const { return text.rfind(s.text, 0) == 0; }
  bool endsWith(const String& s) const { return text.size() >= s.text.size() && text.compare(text.size()-s.text.size(), s.text.size(), s.text) == 0; }
  int indexOf(const String& s, int start=0) const { auto p = text.find(s.text, max(start,0)); return p == std::string::npos ? -1 : (int)p; }
  String substring(int a) const { return substring(a, (int)text.size()); }
  String substring(int a, int b) const { a = constrain(a,0,(int)text.size()); b = constrain(b,a,(int)text.size()); return text.substr(a,b-a); }
  void trim() { auto a=text.find_first_not_of(" \t\r\n"); if(a==std::string::npos) text.clear(); else text=text.substr(a,text.find_last_not_of(" \t\r\n")-a+1); }
  void replace(char a, char b) { std::replace(text.begin(),text.end(),a,b); }
  void toUpperCase() { for(auto& c:text) c=(char)std::toupper((unsigned char)c); }
  void remove(unsigned int a) { if(a <= text.size()) text.erase(a); }
  void reserve(size_t n) { text.reserve(n); }
  float toFloat() const { return (float)std::atof(c_str()); }
  long toInt() const { return std::atol(c_str()); }
  String& operator+=(const String& s) { text+=s.text; return *this; }
  friend String operator+(const String& a,const String& b) { return a.text+b.text; }
  friend bool operator==(const String& a,const String& b) { return a.text==b.text; }
  friend bool operator!=(const String& a,const String& b) { return !(a==b); }
  friend std::ostream& operator<<(std::ostream& os, const String& s) { return os<<s.text; }
};
class HardwareSerial {
 public:
  std::string tx, rx;
  explicit HardwareSerial(int=0) {}
  void begin(int,int=0,int=0,int=0) {}
  void setTimeout(int) {}
  void setRxBufferSize(int) {}
  void setTxBufferSize(int) {}
  int available() const { return (int)rx.size(); }
  int read() { if(rx.empty()) return -1; char c=rx.front(); rx.erase(0,1); return (unsigned char)c; }
  void write(int c) { tx+=(char)c; }
  int availableForWrite() const { return 256; }
  template<class T> void print(const T& v) { std::ostringstream s; s<<v; tx+=s.str(); }
  template<class T> void println(const T& v) { print(v); tx+='\n'; }
  void println() { tx+='\n'; }
  template<class... T> void printf(const char* fmt,T... args) { char b[2048]; std::snprintf(b,sizeof(b),fmt,args...); tx+=b; }
};
inline HardwareSerial Serial;
#define RTC_DATA_ATTR
#define RTC_NOINIT_ATTR
struct ESPClass { unsigned restartCount=0; void restart() { ++restartCount; } };
inline ESPClass ESP;
// Arduino core map(): integer arithmetic, truncating like the ESP32 core.
inline long map(long x, long inMin, long inMax, long outMin, long outMax) { return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin; }
// Keeps the last second of writes so a test can tell where the servo pointed earlier.
class Servo { public: int angle=0; unsigned writes=0; std::deque<std::pair<uint32_t,int>> history;
  void setPeriodHertz(int) {} void attach(int,int,int) {}
  void write(int value) { angle=value; ++writes; history.emplace_back(fakeNow,value); while(!history.empty() && fakeNow-history.front().first>1000U) history.pop_front(); }
  // The command in force at time t (the oldest kept one before the history starts).
  int angleAt(uint32_t t) const { int a=history.empty()?angle:history.front().second; for(const auto& w:history){ if((int32_t)(w.first-t)>0) break; a=w.second; } return a; } };
class HX711 {
public:
  bool began = false;
  bool fastProcessor = false;
  bool resetOnBegin = true;
  bool poweredDown = false;
  unsigned powerCycles = 0;
  bool ready = false;
  long rawCounts = 0;
  void begin(uint8_t, uint8_t, bool fast = false, bool reset = true) {
    began = true;
    fastProcessor = fast;
    resetOnBegin = reset;
  }
  void power_down() { poweredDown = true; }
  void power_up() {
    if (poweredDown) ++powerCycles;
    poweredDown = false;
  }
  bool is_ready() { return ready; }
  float read() { return static_cast<float>(rawCounts); }
};
enum MoveResultCode { MOVE_OK=0, MOVE_ERR_SPEED_IS_UNDEFINED=1 };
class FastAccelStepper {
 public:
  long position=0, target=0;
  uint32_t speed=5600, lastUpdate=1000, acceleration=4800;
  bool running=false, rejectNext=false, frozen=false;
  int dirPin=-1; bool dirHighCountsUp=true;
  // Fractional steps carry over, so two wheels at slightly different speeds keep
  // their difference at a 1 ms tick (needed to model continuous steering).
  uint32_t carry=0;
  // With `ramp` the wheel follows its commanded speed at the set acceleration, as the real driver's
  // ramp generator does; it still stops on its target at once.
  bool ramp=false; double rampHz=0.0;
  uint32_t travelHz(uint32_t ms) { if(!ramp) return speed; const double step=acceleration*0.001*ms, before=rampHz; rampHz=rampHz<speed?min((double)speed,rampHz+step):max((double)speed,rampHz-step); return (uint32_t)(0.5*(before+rampHz)); }
  void update() { if(!running) rampHz=0.0; if(running && !frozen) { const uint64_t scaled=(uint64_t)(fakeNow-lastUpdate)*travelHz(fakeNow-lastUpdate)+carry; auto distance=(long)(scaled/1000U); carry=(uint32_t)(scaled%1000U); if(target>=position) position=min(position+distance,target); else position=max(position-distance,target); running=position!=target; } lastUpdate=fakeNow; }
  void setDirectionPin(int pin,bool highCountsUp=true) { dirPin=pin; dirHighCountsUp=highCountsUp; }
  int8_t setSpeedInHz(uint32_t n) { update(); if(rejectSpeed) return -1; speed=n; return 0; }
  bool rejectSpeed=false;
  void setAcceleration(uint32_t n) { acceleration=n; }
  unsigned applies=0;  // ramp re-plans requested while running (developer turn test)
  void applySpeedAcceleration() { ++applies; }
  MoveResultCode moveTo(long n) { update(); if(rejectNext) {rejectNext=false;return MOVE_ERR_SPEED_IS_UNDEFINED;} target=n; running=target!=position; return MOVE_OK; }
  MoveResultCode runForward() {return moveTo(1000000000);}
  MoveResultCode runBackward() {return moveTo(-1000000000);}
  // Ramp-generator speed with sign; the stub has no ramp, so it is the set speed.
  int32_t getCurrentSpeedInMilliHz(bool=true) {update(); if(!running) return 0; return (target>=position?1:-1)*(int32_t)(ramp?rampHz:speed)*1000;}
  bool isRunning() {update();return running;}
  long getCurrentPosition() {update();return position;}
  // Optional pending pulses distinguish a decelerating stop request from a
  // queue abort. This is a boundary test, not a model of a physical motor ramp.
  uint32_t stopRunoutSteps=0;
  unsigned normalStops=0, forcedStops=0;
  void stopMove() {
    update(); ++normalStops;
    if(running && stopRunoutSteps) target=position+(target>position?1:-1)*(long)stopRunoutSteps;
    else {running=false;target=position;}
  }
  void forceStopAndNewPosition(long n) {++forcedStops;position=target=n;running=false;}
};
class FastAccelStepperEngine { public: std::function<FastAccelStepper*(int)> connect; void init(){} FastAccelStepper* stepperConnectToPin(int pin){return connect?connect(pin):nullptr;} };
#define SERIAL_8N1 0
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232
#endif
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define CHANGE 2
#define IRAM_ATTR
inline void setCpuFrequencyMhz(int){}
inline void pinMode(int,int){}
// Last level written to each pin, and a hook on every write (the buzzer test listens to its pin).
inline int pinLevel[64] = {};
inline std::function<void(int,int)> pinWriteHook;
inline void digitalWrite(int pin,int level){ if(pin>=0 && pin<64) pinLevel[pin]=level; if(pinWriteHook) pinWriteHook(pin,level); }
inline int digitalRead(int){return 0;}
inline int digitalPinToInterrupt(int p){return p;}
inline void attachInterrupt(int,void(*)(),int){}
inline unsigned long pulseIn(int,int,unsigned long){return 0;}
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define portENTER_CRITICAL_ISR(x) ((void)0)
#define portEXIT_CRITICAL_ISR(x) ((void)0)
#define pdMS_TO_TICKS(x) (x)
#define pdPASS 1
#define portMAX_DELAY 0
inline void vTaskDelay(unsigned long n){delay(n);}
inline void vTaskDelete(void*){}
inline int xTaskCreate(void(*)(void*),const char*,int,void*,int,void*){return pdPASS;}
struct StaticQueue_t { size_t depth=0,size=0; std::deque<std::vector<uint8_t>> items; };
using QueueHandle_t=StaticQueue_t*;
inline QueueHandle_t xQueueCreateStatic(size_t depth,size_t size,uint8_t*,StaticQueue_t* q){q->depth=depth;q->size=size;return q;}
inline int xQueueSendToBack(QueueHandle_t q,const void* p,int){if(q->items.size()>=q->depth)return 0;auto b=(const uint8_t*)p;q->items.emplace_back(b,b+q->size);return pdPASS;}
inline int xQueueReceive(QueueHandle_t q,void* p,int){if(q->items.empty())return 0;memcpy(p,q->items.front().data(),q->size);q->items.pop_front();return pdPASS;}
inline void xQueueOverwrite(QueueHandle_t q,const void* p){q->items.clear();xQueueSendToBack(q,p,0);}
inline void xQueueReset(QueueHandle_t q){q->items.clear();}
inline size_t uxQueueMessagesWaiting(QueueHandle_t q){return q->items.size();}
using StaticSemaphore_t=int;
using SemaphoreHandle_t=int*;
inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(int* p){return p;}
inline int xSemaphoreTake(int*,int){return pdPASS;}
inline void xSemaphoreGive(int*){}
using esp_err_t=int;
#define ESP_OK 0
#define ESP_ERR_NVS_NO_FREE_PAGES 1
#define ESP_ERR_NVS_NEW_VERSION_FOUND 2
inline int nvs_flash_init(){return ESP_OK;}
inline void nvs_flash_erase(){}
