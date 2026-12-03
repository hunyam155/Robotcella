#pragma once
// PC-s hardver-utanzat az esp32_modbus_szerver v1.2 logikai tesztjehez:
// virtualis ido, idozito-megszakitas, 3 lepteto + AS5600 + vegallaskapcsolok, TMC2209 UART,
// INA219, Ethernet-kliens (a "PLC" a sim.cpp-ben), FreeRTOS-hivasok (ures).
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <string>
#include <deque>
#include <memory>
#include <algorithm>
using std::min; using std::max;
#define HIGH 1
#define LOW 0
#define OUTPUT 3
#define INPUT 1
#define OUTPUT_OPEN_DRAIN 0x13
#define SERIAL_8N1 0x800001c
#define ARDUINO_ISR_ATTR
#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
void pinMode(int,int); void digitalWrite(int,int); int digitalRead(int);
void delay(uint32_t); void delayMicroseconds(uint32_t); unsigned long micros(); unsigned long millis();

// --- FreeRTOS / ESP32 ---
struct portMUX_TYPE { int x; };
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m)  ((void)(m))
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(x) (x)
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskDelayUntil(TickType_t*, TickType_t) {}
inline void vTaskDelay(TickType_t) {}
inline void xTaskCreatePinnedToCore(void(*)(void*), const char*, int, void*, int, void*, int) {}
struct hw_timer_t { int x; };
hw_timer_t *timerBegin(uint32_t hz);
void timerAttachInterrupt(hw_timer_t*, void(*)());
void timerAlarm(hw_timer_t*, uint64_t, bool, uint64_t);

// --- soros portok ---
struct IPAddress { uint8_t b[4]; IPAddress(uint8_t a=0,uint8_t c=0,uint8_t d=0,uint8_t e=0){b[0]=a;b[1]=c;b[2]=d;b[3]=e;} };
struct HardwareSerial { HardwareSerial(int){} void begin(unsigned long,uint32_t=0,int8_t=-1,int8_t=-1){} void end();
 int available(); int read(); size_t write(const uint8_t*,size_t); void flush(){} };
struct USBSerial_ { void begin(unsigned long){}
 size_t print(const char*s){ fputs(s,stdout); return 0;} size_t println(const char*s){ printf("%s\n",s); return 0;}
 size_t println(IPAddress a){ printf("%d.%d.%d.%d\n",a.b[0],a.b[1],a.b[2],a.b[3]); return 0;}
 size_t printf(const char*f,...) __attribute__((format(printf,2,3))); };
extern USBSerial_ Serial;

// --- halozat ---
enum arduino_event_id_t { ARDUINO_EVENT_ETH_START, ARDUINO_EVENT_ETH_CONNECTED, ARDUINO_EVENT_ETH_GOT_IP, ARDUINO_EVENT_ETH_DISCONNECTED };
struct SimConn { std::deque<uint8_t> toSrv, toCli; bool open = true; };
struct NetworkClient { std::shared_ptr<SimConn> c;
 operator bool() const { return (bool)c; } bool connected() { return c && c->open; }
 int available() { return c ? (int)c->toSrv.size() : 0; }
 int read(uint8_t *b, size_t n) { size_t i = 0; for (; i < n && !c->toSrv.empty(); i++) { b[i] = c->toSrv.front(); c->toSrv.pop_front(); } return (int)i; }
 size_t write(const uint8_t *b, size_t n) { if (c && c->open) for (size_t i = 0; i < n; i++) c->toCli.push_back(b[i]); return n; }
 void stop() { if (c) c->open = false; c.reset(); } void setNoDelay(bool) {} IPAddress remoteIP() { return IPAddress(192,168,0,1); } };
struct NetworkServer { NetworkServer(uint16_t) {} NetworkClient accept(); void begin() {} void setNoDelay(bool) {} };
struct NetworkClass { void onEvent(void(*)(arduino_event_id_t)) {} };
extern NetworkClass Network;
struct SPIClass { void begin(int,int,int) {} };
extern SPIClass SPI;
#define ETH_PHY_W5500 1
struct ETHClass { void setHostname(const char*) {} IPAddress localIP() { return IPAddress(192,168,0,40); }
 bool begin(int,int,int,int,int,SPIClass&) { return true; } void config(IPAddress,IPAddress,IPAddress,IPAddress) {} };
extern ETHClass ETH;
