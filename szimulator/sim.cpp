// PC-s szimulator + automatikus tesztek az esp32_modbus_szerver v1.2-hoz.
// Forditas es futtatas:  ./futtat.sh
// A firmware valtozatlanul fordul be; itt van a "robot" (fizika), a "PLC" (Modbus-kliens) es a tesztek.
#include "Arduino.h"
#include "Wire.h"
#include <stdarg.h>
#include <vector>

USBSerial_ Serial; TwoWire Wire; NetworkClass Network; SPIClass SPI; ETHClass ETH;
void setup(); void motionInit(); void motionTick(); void commPoll();

// ====================== virtualis ido + idozito-megszakitas ======================
static uint64_t T = 0, nextIsr = 0; static uint32_t isrPer = 0; static void (*isrFn)() = nullptr;
static void advance(uint64_t us) {
  const uint64_t end = T + us;
  while (isrFn && isrPer && nextIsr <= end) { T = nextIsr; nextIsr += isrPer; isrFn(); }
  T = end;
}
unsigned long micros() { advance(1); return (unsigned long)T; }
unsigned long millis() { advance(1); return (unsigned long)(T / 1000); }
void delay(uint32_t ms) { advance((uint64_t)ms * 1000); }
void delayMicroseconds(uint32_t us) { advance(us); }
hw_timer_t *timerBegin(uint32_t) { static hw_timer_t t; return &t; }
void timerAttachInterrupt(hw_timer_t *, void (*f)()) { isrFn = f; }
void timerAlarm(hw_timer_t *, uint64_t per, bool, uint64_t) { isrPer = (uint32_t)per; nextIsr = T + per; }
size_t USBSerial_::printf(const char *f, ...) { ::printf("      [ESP %7.2f s] ", T / 1e6); va_list ap; va_start(ap, f); vprintf(f, ap); va_end(ap); return 0; }

// ====================== fizika: 3 csuklo ======================
const int STEPP[3] = {16, 7, 5}, DIRP[3] = {15, 6, 4};
const double USD = 3200.0 * 4.45 / 360.0;            // mikrolepes / csuklofok
struct Ax {
  double th0; long field, slip; int physMot, physEnc; double hsMin, hsMax, sw; int limDir;
  bool swAct, broken, forced, encFail; int encOfs; long rotor;
  double theta() const { return th0 + rotor / USD; }
};
// a valodi robot elojeleivel (motDir = {+1,-1,-1}, encSign = {-1,+1,+1}) es kapcsolasi pontjaival
Ax ax[3] = {
  //  th0  field slip physMot physEnc hsMin   hsMax    sw    limDir
  {  20.0, 0, 0, +1, -1, -108.0, 108.0, -105.0, -1, false, false, false, false, 1000, 0},
  {  70.0, 0, 0, -1, +1,  -12.0, 116.5,  113.9, +1, false, false, false, false, 3000, 0},
  {  25.0, 0, 0, -1, +1,    4.0, 123.0,    7.1, -1, false, false, false, false,  200, 0},
};
int  pinv[64];
bool drvEn = false, vmOn = true, enableIn = false, collided = false;
long stepsTotal[3];

static void physClamp(Ax &a) {
  const long rmin = lround((a.hsMin - a.th0) * USD), rmax = lround((a.hsMax - a.th0) * USD);
  a.rotor = std::min(std::max(a.field + a.slip, rmin), rmax);
  a.slip = a.rotor - a.field;                        // az utkozon elvesztett lepesek vegleg elvesztek
  const double th = a.theta();
  if (!a.swAct) { if (a.limDir < 0 ? th <= a.sw : th >= a.sw) a.swAct = true; }
  else          { if (a.limDir < 0 ? th > a.sw + 0.3 : th < a.sw - 0.3) a.swAct = false; }
}
void pinMode(int, int) {}
void digitalWrite(int p, int v) {
  const int old = pinv[p]; pinv[p] = v;
  if (p == 17) drvEn = (v == LOW);
  for (int k = 0; k < 3; k++) if (p == STEPP[k] && v == HIGH && old == LOW && drvEn && vmOn) {
    Ax &a = ax[k];
    a.field += (pinv[DIRP[k]] == HIGH ? 1 : -1) * a.physMot; stepsTotal[k]++;
    physClamp(a);
    const double s = ax[1].theta() + ax[2].theta();
    if (!collided && (s < 33 || s > 152)) { collided = true; printf("[SIM] !!! UTKOZES: theta2+theta3 = %.1f fok !!!\n", s); }
  }
}
int digitalRead(int p) {
  if (p >= 38 && p <= 40) { Ax &a = ax[p - 38]; physClamp(a); return (a.broken || a.forced || a.swAct) ? HIGH : LOW; }   // NC: aktiv -> nincs 24 V -> HIGH
  if (p == 41) return vmOn ? LOW : HIGH;             // SAFETY_OK
  if (p == 42) return enableIn ? LOW : HIGH;
  return HIGH;                                       // 1-Wire: nincs szenzor
}

// ====================== I2C: TCA9548A + AS5600 + INA219 ======================
static uint32_t i2cClk = 100000; static uint8_t curA, tcaMask, regPtr; static std::vector<uint8_t> tx, rx; static size_t rxi;
static void i2cCost(size_t bytes) { advance((uint64_t)(bytes * 9 * 1e6 / i2cClk) + 40); }
static int chAxis() { for (int c = 0; c < 3; c++) if (tcaMask & (1 << c)) return c; return -1; }
static bool present(uint8_t a) { return a == 0x70 || (a == 0x36 && chAxis() >= 0 && !ax[chAxis()].encFail) || a == 0x40 || a == 0x41 || a == 0x44; }
bool TwoWire::begin(int, int, uint32_t c) { i2cClk = c; return true; }
void TwoWire::setClock(uint32_t c) { i2cClk = c; }
void TwoWire::beginTransmission(uint8_t a) { curA = a; tx.clear(); }
size_t TwoWire::write(uint8_t b) { tx.push_back(b); return 1; }
uint8_t TwoWire::endTransmission(bool) {
  i2cCost(1 + tx.size());
  if (!present(curA)) return 2;
  if (curA == 0x70 && !tx.empty()) tcaMask = tx[0]; else if (!tx.empty()) regPtr = tx[0];
  return 0;
}
uint8_t TwoWire::requestFrom(int a, int n) {
  i2cCost(1 + n);
  if (!present(a)) return 0;
  rx.clear(); rxi = 0; int v = 0;
  if (a == 0x36 && regPtr == 0x0B) { rx.push_back(0x20); return n; }
  if (a == 0x36 && regPtr == 0x1A) { rx.push_back(64); return n; }
  if (a == 0x36) { Ax &x = ax[chAxis()]; const long c = x.encOfs + x.physEnc * lround(x.rotor * 4096.0 / 3200.0); v = (int)(((c % 4096) + 4096) % 4096); }
  else v = (regPtr == 0x02) ? ((vmOn ? 6000 : 0) << 3) : (a == 0x40 ? 4900 : 7300);   // busz: 24,0 V; sont: 49 / 73 mV
  rx.push_back(v >> 8); rx.push_back(v & 0xFF);
  return n;
}
int TwoWire::read() { return rxi < rx.size() ? rx[rxi++] : 0; }
int TwoWire::available() { return (int)(rx.size() - rxi); }

// ====================== TMC2209 UART ======================
static std::deque<uint8_t> urx; static uint32_t treg[3][128], gstat[3] = {1, 1, 1};
static int tmcStuck[3] = {0, 0, 0};   // v1.2d-teszt: 1 = nem valaszol, amig a UART ujra nem indul; 2 = soha
static int uartRestarts = 0;
void HardwareSerial::end() { uartRestarts++; for (int i = 0; i < 3; i++) if (tmcStuck[i] == 1) tmcStuck[i] = 0; }
static uint8_t crc(const uint8_t *d, int n) { uint8_t c = 0; for (int i = 0; i < n; i++) { uint8_t b = d[i];
  for (int j = 0; j < 8; j++) { if ((c >> 7) ^ (b & 1)) c = (c << 1) ^ 7; else c <<= 1; b >>= 1; } } return c; }
int HardwareSerial::available() { return (int)urx.size(); }
int HardwareSerial::read() { if (urx.empty()) return -1; int b = urx.front(); urx.pop_front(); return b; }
size_t HardwareSerial::write(const uint8_t *d, size_t n) {
  for (size_t i = 0; i < n; i++) urx.push_back(d[i]);          // egyvezetekes: sajat visszhang
  const int a = d[1]; if (a > 2 || !vmOn || tmcStuck[a]) return n;
  const int reg = d[2] & 0x7F;
  if (n == 8) { const uint32_t v = ((uint32_t)d[3] << 24) | (d[4] << 16) | (d[5] << 8) | d[6];
    if (reg == 0x01) gstat[a] &= ~v; else treg[a][reg] = v; }
  else if (n == 4) { const uint32_t v = (reg == 0x06) ? (0x21000000u | (drvEn ? 0 : 1)) : (reg == 0x01) ? gstat[a] : treg[a][reg];
    uint8_t f[8] = {0x05, 0xFF, (uint8_t)reg, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0};
    f[7] = crc(f, 7); for (int i = 0; i < 8; i++) urx.push_back(f[i]); }
  return n;
}

// ====================== "PLC": Modbus TCP kliens, mint az FB_EspComm ======================
static std::shared_ptr<SimConn> conn; static bool pendingConn = false;
NetworkClient NetworkServer::accept() { NetworkClient c; if (pendingConn) { c.c = conn; pendingConn = false; } return c; }
uint16_t W[10], R[20];           // Write_Buf (40001..), Read_Buf (40101..)
bool plcOn = false; int plcStep = 1; uint16_t tid = 0; bool plcWaiting = false; uint64_t plcNext = 0;
long plcReads = 0; int ackWatch = -1; uint16_t ackStatus = 0;   // az elso olvasas allapota, amelyben ACK == SEQ
static void p16(std::vector<uint8_t> &v, uint16_t x) { v.push_back(x >> 8); v.push_back(x & 0xFF); }
static void plcConnect() { conn = std::make_shared<SimConn>(); pendingConn = true; plcOn = true; plcWaiting = false; plcStep = 1; }
static void plcSend(const std::vector<uint8_t> &pdu) {
  std::vector<uint8_t> f; p16(f, ++tid); p16(f, 0); p16(f, pdu.size() + 1); f.push_back(1);
  f.insert(f.end(), pdu.begin(), pdu.end());
  for (uint8_t b : f) conn->toSrv.push_back(b);
}
static std::vector<uint8_t> plcRecv() { std::vector<uint8_t> r(conn->toCli.begin(), conn->toCli.end()); conn->toCli.clear(); return r; }
static void plcCycle() {         // 10 ms-onkent egy tranzakcio: felvaltva olvasas (FC3) es iras (FC16)
  if (!plcOn || T < plcNext) return;
  plcNext = T + 10000;
  if (plcWaiting) {
    std::vector<uint8_t> r = plcRecv(); plcWaiting = false;
    if (plcStep == 1 && r.size() >= 9 + 40 && r[7] == 3) {
      for (int i = 0; i < 20; i++) R[i] = (r[9 + 2 * i] << 8) | r[10 + 2 * i];
      plcReads++;
      if (ackWatch >= 0 && R[1] == (uint16_t)ackWatch) { ackStatus = R[0]; ackWatch = -1; }
      if (!(W[0] & 1)) { W[3] = R[3]; W[4] = R[4]; W[5] = R[5]; }   // zokkenomentes indulas (FB v0.3)
      W[2]++;
    }
    plcStep ^= 1;
  }
  std::vector<uint8_t> pdu;
  if (plcStep == 0) { pdu.push_back(16); p16(pdu, 0); p16(pdu, 10); pdu.push_back(20); for (int i = 0; i < 10; i++) p16(pdu, W[i]); }
  else              { pdu.push_back(3); p16(pdu, 100); p16(pdu, 20); }
  plcSend(pdu); plcWaiting = true;
}

// ====================== futtatas ======================
static uint64_t nextTick = 0;
static void run(double ms) {
  const uint64_t end = T + (uint64_t)(ms * 1000);
  while (T < end) {
    motionTick();
    commPoll(); plcCycle(); commPoll();
    nextTick += 3000; if (nextTick < T) nextTick = T;   // v1.2g: 3 ms-os szabalyozasi utem (CTRL_US)
    if (nextTick > T) { const uint64_t mid = T + (nextTick - T) / 2; advance(mid - T); commPoll(); advance(nextTick - T); }
  }
}
static bool runUntil(bool (*cond)(), double maxMs) { const uint64_t end = T + (uint64_t)(maxMs * 1000); while (T < end) { if (cond()) return true; run(10); } return cond(); }

// regiszterek rovid nevei (Read_Buf indexek)
#define ST   R[0]
#define ERR  R[6]
#define EAX  R[15]
static double act(int k) { return (int16_t)R[3 + k] / 100.0; }
static bool stReady() { return ST & 1; } static bool stMoving() { return ST & 2; } static bool stInPos() { return ST & 4; }
static bool stFault() { return ST & 8; } static bool stHomed() { return ST & 0x20; }
static void cmd(uint16_t bits) { W[0] = bits; }
static void moveTo(double a, double b, double c, int speed) { W[3] = (int16_t)lround(a * 100); W[4] = (int16_t)lround(b * 100); W[5] = (int16_t)lround(c * 100); W[6] = speed; W[1]++; ackWatch = W[1]; }
static void reset() { W[0] |= 8; run(60); W[0] &= ~8; run(60); }

static int nPass = 0, nFail = 0;
static void check(bool ok, const char *fmt, ...) {
  char b[256]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  printf("  %s  %s\n", ok ? "[ OK ]" : "[HIBA]", b); ok ? nPass++ : nFail++;
}
static void title(const char *s) { printf("\n=== %s   (t = %.2f s) ===\n", s, T / 1e6); }
static void phys() { printf("  fizikai szogek: J1 %.2f  J2 %.2f  J3 %.2f | jelentett: %.2f %.2f %.2f | ST %04X ERR %u/%u\n",
                            ax[0].theta(), ax[1].theta(), ax[2].theta(), act(0), act(1), act(2), ST, ERR, EAX); }
static bool physNear(double a, double b, double c, double tol) { return fabs(ax[0].theta() - a) <= tol && fabs(ax[1].theta() - b) <= tol && fabs(ax[2].theta() - c) <= tol; }

int main() {
  pinv[17] = HIGH;
  for (int k = 0; k < 3; k++) ax[k].rotor = 0;
  setup(); motionInit();

  title("T1  Indulas: a PLC csatlakozik, ENABLE = 0, regi sorszammal (SEQ = 57)");
  W[1] = 57; plcConnect(); run(300);
  check(!stReady() && !stFault() && !drvEn, "nincs READY, nincs hiba, a vegfokok tiltva");
  check(R[1] == 57, "a regi sorszamot csak atvette (ACK = %u), nem hajtotta vegre", R[1]);
  check(R[17] == 120, "firmware-verzio regiszter = %u", R[17]);

  title("T2  ENABLE = 1: vegfokok be, a mert helyzet tartasa");
  cmd(1); run(600);
  check(stReady() && drvEn && !stMoving(), "READY, vegfokok engedelyezve, nem mozog");
  check(stepsTotal[0] + stepsTotal[1] + stepsTotal[2] == 0, "bekapcsolaskor egyetlen lepes sem ment ki");
  check((treg[1][0x10] & 0x1F1F) == ((30 << 8) | 23), "TMC2209 beallitva (J2: IRUN 30, IHOLD 23)");

  title("T3  Mozgasparancs referencia nelkul -> 3-as hiba");
  moveTo(0, 90, 30, 50); run(100);
  check(stFault() && ERR == 3, "FAULT, hibakod %u (3 = nincs referencia)", ERR);
  check(pinv[48] == LOW, "DRIVE_FAULT kimenet: hiba (0 V a PLC fele)");
  reset(); check(!stFault() && ERR == 0 && pinv[48] == HIGH, "RESET utan nincs hiba, DRIVE_FAULT rendben");

  title("T4  Referenciafelvetel (HOME): J2 -> J3 -> J1, elso alkalommal 2 menet");
  cmd(1 | 2); run(100); check(ST & 0x40, "HOMING bit beallt"); cmd(1);
  bool ok = runUntil([] { return stHomed() && !stMoving(); }, 240000);
  phys();
  check(ok && !stFault(), "HOMED, hiba nelkul");
  check(physNear(-98, 108, 10.1, 0.15), "a robot fizikailag a parkolasi helyzetben (-98 / 108 / 10,1 fok, +/-0,15)");
  check(fabs(act(0) - ax[0].theta()) < 0.1 && fabs(act(1) - ax[1].theta()) < 0.1 && fabs(act(2) - ax[2].theta()) < 0.1, "a jelentett szog = a fizikai szog (+/-0,1 fok)");
  check(stInPos(), "IN_POS a referencia utan");
  check(!collided, "nem volt utkozes (konyokszog)");

  title("T5  Mozgas (0 / 60 / 40 fok), 100 %: egyszerre erkezes, nyugta");
  double t0 = T / 1e6; moveTo(0, 60, 40, 100);
  double tArr[3] = {0, 0, 0}; const double tg[3] = {0, 60, 40};
  for (int i = 0; i < 1500 && !(stInPos() && ackWatch < 0 && T / 1e6 - t0 > 0.5); i++) {
    run(10);
    for (int k = 0; k < 3; k++) if (!tArr[k] && fabs(ax[k].theta() - tg[k]) < 0.15) tArr[k] = T / 1e6 - t0;
  }
  phys();
  check((ackStatus & 2) && !(ackStatus & 4), "az elso nyugtazott allapot: MOVING = 1, IN_POS = 0 (ST %04X)", ackStatus);
  check(stInPos() && physNear(0, 60, 40, 0.12), "celban (+/-0,12 fok)");
  printf("  erkezes: J1 %.2f s, J2 %.2f s, J3 %.2f s (ut: 99 / 49 / 30,9 fok)\n", tArr[0], tArr[1], tArr[2]);
  check(fabs(tArr[0] - tArr[1]) < 0.25 && fabs(tArr[0] - tArr[2]) < 0.25, "a harom tengely 0,25 s-on belul egyszerre erkezett");
  check(R[19] == 0, "lepesvesztes: %u", R[19]);
  const double tFull = tArr[0];

  title("T6  Ugyanez visszafele 50 %-on: kb. ketszer annyi ido");
  t0 = T / 1e6; moveTo(-99, 109, 9.1, 50); run(300);
  runUntil([] { return stInPos(); }, 20000);
  const double tHalf = T / 1e6 - t0;
  printf("  100 %%: %.2f s, 50 %%: %.2f s\n", tFull, tHalf);
  check(tHalf > 1.6 * tFull && tHalf < 2.3 * tFull && physNear(-99, 109, 9.1, 0.12), "50 %%-on 1,6-2,3-szoros ido, celban");

  title("T7  Tartomanyon kivuli cel -> 2-es hiba, a robot nem mozdul");
  moveTo(0, 60, 130, 50); run(100);
  check(stFault() && ERR == 2 && physNear(-99, 109, 9.1, 0.12), "theta3 = 130 fok elutasitva (ERR %u)", ERR);
  reset(); moveTo(0, 20, 10, 50); run(100);
  check(stFault() && ERR == 2, "theta2 + theta3 = 30 fok (konyokszog) elutasitva (ERR %u)", ERR);
  reset();

  title("T8  Kommunikacio megszakad mozgas kozben -> 1-es hiba, fekezes, a vegfokok TARTANAK");
  moveTo(50, 60, 40, 100); run(800);
  check(stMoving(), "mozgas kozben");
  plcOn = false; run(1500);
  const long s0 = stepsTotal[0] + stepsTotal[1] + stepsTotal[2]; run(500);
  check(stepsTotal[0] + stepsTotal[1] + stepsTotal[2] == s0, "a robot megallt (nincs tobb lepes)");
  check(drvEn && pinv[48] == LOW, "a vegfokok engedelyezve maradtak (tart), DRIVE_FAULT = hiba");
  plcConnect(); run(200);
  check(stFault() && ERR == 1, "ujracsatlakozas utan: FAULT, hibakod %u", ERR);
  reset(); run(300);
  check(stReady() && !stMoving() && stHomed(), "RESET utan READY, all, a referencia megmaradt");
  moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  check(stInPos() && physNear(0, 60, 40, 0.12), "uj parancs rendben vegrehajtva");

  title("T9  Veszleallitas (SAFETY_OK megszunik) mozgas kozben -> 10-es hiba, fekezes, vegfokok KI");
  moveTo(60, 60, 40, 100); run(700);
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1000);
  check(stFault() && ERR == 10 && !drvEn, "FAULT %u, a vegfokok tiltva", ERR);
  vmOn = true; run(200); reset(); run(600);
  check(stReady() && drvEn && stHomed(), "VM vissza + RESET: READY, a referencia megmaradt (a jeladok vegig mertek)");
  check((treg[2][0x10] & 0x1F1F) == ((30 << 8) | 23) && treg[0][0x6C] == 0x14030053, "a TMC2209-ek ujra be lettek allitva");
  const double j1 = ax[0].theta(); run(500);
  check(fabs(ax[0].theta() - j1) < 0.05, "a regi cel fele NEM indult el (a mert helyzetet tartja: %.2f fok)", ax[0].theta());
  moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  check(physNear(0, 60, 40, 0.12), "uj parancsra celba er");

  title("T10 Akadaly a J1 utjaban 30 foknal -> 6-os hiba (lepesvesztes)");
  ax[0].hsMax = 30.0; moveTo(60, 60, 40, 100); run(300);
  runUntil([] { return stFault(); }, 10000); phys();
  check(stFault() && ERR == 6 && EAX == 1, "FAULT %u a J%u tengelyen", ERR, EAX);
  check(fabs(act(0) - ax[0].theta()) < 0.1, "a jelentett szog tovabbra is a valodi (%.2f fok)", act(0));
  ax[0].hsMax = 108.0; reset(); moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  check(stInPos() && physNear(0, 60, 40, 0.12), "akadaly el, RESET, uj parancs: celban (referencia nem kellett)");

  title("T11 Vegallaskapcsolo jelez mozgas kozben (LIM2 vezetek szakad) -> 4-es hiba");
  moveTo(0, 90, 40, 100); run(400); ax[1].broken = true; run(200);
  check(stFault() && ERR == 4 && EAX == 2 && !stMoving(), "FAULT %u a J%u tengelyen, megallt", ERR, EAX);
  ax[1].broken = false; reset(); moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  check(stInPos(), "javitas + RESET utan mukodik");

  title("T12 Jeladohiba (J3 I2C megszakad) -> 8-as hiba; visszateres utan a referencia megmarad");
  ax[2].encFail = true; run(100);
  check(stFault() && ERR == 8 && EAX == 3, "FAULT %u a J%u tengelyen", ERR, EAX);
  ax[2].encFail = false; reset(); run(100);
  check(!stFault() && stHomed(), "rovid (0,1 s) kieses utan RESET: nincs hiba, HOMED megmaradt");

  title("T13 A kart kezzel elnyomjak tartas kozben (J2, 1 fok) -> a szabalyozo visszaviszi");
  ax[1].slip -= lround(1.0 * USD); physClamp(ax[1]); run(1500); phys();
  check(!stFault() && fabs(ax[1].theta() - 60) < 0.12, "J2 ujra 60 fokon (%.2f)", ax[1].theta());

  title("T13b Egy tengely, 10 fok, 17 % (5,1 fok/s): osszevetes a roboton mert ugrasvalasszal (5 fok/s: 2,02-2,05 s)");
  { const double ts = T / 1e6; moveTo(10, 60, 40, 17); double tin = 0;
    for (int i = 0; i < 2000 && !tin; i++) { run(2); if (fabs(ax[0].theta() - 10) <= 0.1) tin = T / 1e6 - ts; }
    runUntil([] { return stInPos(); }, 5000);
    printf("  a 0,1 fokos savba eres: %.3f s; tullendules: %.3f fok\n", tin, ax[0].theta() - 10);
    check(tin > 1.90 && tin < 2.10 && ax[0].theta() - 10 < 0.1, "beallas 1,90-2,10 s kozott, tullendules nelkul"); }

  title("T14 Ismetelt HOME (mar van referencia): 1 menet, a szogek nem ugranak");
  cmd(1 | 2); run(100); cmd(1);
  ok = runUntil([] { return stHomed() && !stMoving(); }, 240000); phys();
  check(ok && !stFault() && physNear(-98, 108, 10.1, 0.15), "kesz, parkolasi helyzetben");

  title("T15 ENABLE = 0 -> megallas, vegfokok KI; ENABLE = 1 -> ujra tart, referencia megmarad");
  cmd(0); run(300); check(!drvEn && !stReady() && !stFault(), "vegfokok tiltva, nincs hiba");
  cmd(1); run(600); check(drvEn && stReady() && stHomed(), "ujra READY es HOMED");

  title("T17 v1.2d: VM-stabilitas; a nem valaszolo J2 vegfok helyreallitasa (2026-11-16-i hiba)");
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1000);
  check(stFault() && ERR == 10 && !drvEn, "veszleallitas: FAULT %u, vegfokok KI", ERR);
  vmOn = true; reset(); run(300);
  check(!drvEn && !stFault(), "VM + azonnali RESET: a vegfokok meg NEM kapcsolnak be (VM 0,5 s-ig stabil kell)");
  run(1200);
  check(stReady() && drvEn && stHomed(), "kb. 0,5 s mulva bekapcsolnak, a referencia megmaradt");
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1000); tmcStuck[1] = 1; const int u0 = uartRestarts;
  vmOn = true; run(1000); reset(); run(2000);
  check(stReady() && drvEn && uartRestarts > u0, "J2 nem valaszolt -> a UART ujrainditasa utan helyreallt, READY");
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1000); tmcStuck[1] = 2;
  vmOn = true; run(1000); reset(); run(2500);
  check(stFault() && ERR == 9 && R[15] == 2 && !drvEn, "J2 vegleg nema -> 9-es hiba, J2, vegfokok KI (ERR %u/%u)", ERR, R[15]);
  tmcStuck[1] = 0; reset(); run(2000);
  check(stReady() && drvEn, "a hiba megszunese utan RESET -> ujra READY");

  title("T18 v1.2e: mar reteszelt hiba (2-es) MELLETT veszleallitas -> vegfokok KI; nyugtazaskor NEM indul el (2026-11-16-i hiba)");
  moveTo(0, 60, 140, 100); run(300);
  check(stFault() && ERR == 2 && drvEn, "elozetes hiba: FAULT %u, a vegfokok tartanak", ERR);
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1500);
  check(!drvEn, "a veszleallitas a mar meglevo hiba mellett is kikapcsolta a vegfokokat");
  { const long s0 = stepsTotal[0] + stepsTotal[1] + stepsTotal[2];
    const double a0 = ax[0].theta(), a1 = ax[1].theta(), a2 = ax[2].theta();
    vmOn = true; run(3000);                              // PNOZ-nyugtazas: a VM visszajon, RESET nincs
    check(!drvEn && stepsTotal[0] + stepsTotal[1] + stepsTotal[2] == s0, "VM vissza RESET nelkul: a vegfokok KI maradnak, egy lepes sem");
    check(fabs(ax[0].theta() - a0) < 0.05 && fabs(ax[1].theta() - a1) < 0.05 && fabs(ax[2].theta() - a2) < 0.05, "a robot nem mozdult"); }
  W[3] = (uint16_t)(int16_t)lround(ax[0].theta() * 100); W[4] = (uint16_t)(int16_t)lround(ax[1].theta() * 100);
  W[5] = (uint16_t)(int16_t)lround(ax[2].theta() * 100);
  reset(); run(1500);
  check(stReady() && drvEn && stHomed(), "RESET utan: ujra beallitva, READY, a referencia megmaradt");

  title("T19 v1.2f: VM-ciklus utan ugyanabba az iranyba mozgas (DIR-gyorsitotar hiba, 2026-11-16 23:44)");
  moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  moveTo(5, 62, 42, 100); run(300); runUntil([] { return stInPos(); }, 15000);
  check(stInPos() && physNear(5, 62, 42, 0.12), "elozetes mozgas pozitiv iranyban rendben");
  vmOn = false; for (int i = 0; i < 3; i++) { gstat[i] = 1; memset(treg[i], 0, sizeof treg[i]); }
  run(1500); vmOn = true; run(1000); reset(); run(1500);
  check(stReady() && drvEn, "VM vissza + RESET: READY");
  moveTo(10, 64, 44, 100); run(300); runUntil([] { return stInPos() || stFault(); }, 15000);
  check(!stFault() && stInPos() && physNear(10, 64, 44, 0.12), "ujra pozitiv iranyban: celba er (ERR %u, fizikai J1 %.2f)", ERR, ax[0].theta());

  title("T20 v1.2g: PARK parancs (CMD bit2) - a parkolasi helyzetbe referenciafelvetel nelkul");
  moveTo(20, 60, 50, 100); run(300); runUntil([] { return stInPos() || stFault(); }, 15000);
  check(stInPos() && physNear(20, 60, 50, 0.12), "kiindulas: (20; 60; 50) fok");
  { const int lim0 = 0; (void)lim0;
    W[0] |= 4; run(100); W[0] &= ~4; run(300);
    check(stMoving() && !stFault(), "PARK elinditva: MOVING, nincs hiba");
    runUntil([] { return stInPos() || stFault(); }, 15000);
    check(stInPos() && !stFault() && physNear(-98, 108, 10.1, 0.12), "PARK kesz: (-98; 108; 10,1) fok, IN_POS, nem ment vegallasig");
    check(stHomed(), "a referencia megmaradt"); }
  moveTo(0, 60, 40, 100); run(300); runUntil([] { return stInPos() || stFault(); }, 15000);
  check(stInPos() && physNear(0, 60, 40, 0.12), "PARK utan uj SEQ-parancs rendben");

  title("T16 Modbus-kivetelek (mint a v1.1-ben)");
  plcOn = false; run(50); plcRecv();
  plcSend({4, 0, 100, 0, 2}); run(20); std::vector<uint8_t> r = plcRecv();
  check(r.size() == 9 && r[7] == 0x84 && r[8] == 1, "nem tamogatott funkcio (FC4) -> 01-es kivetel");
  plcSend({6, 0, 100, 0, 1}); run(20); r = plcRecv();
  check(r.size() == 9 && r[7] == 0x86 && r[8] == 2, "iras az olvasasi teruletre -> 02-es kivetel");
  plcSend({3, 0, 190, 0, 20}); run(20); r = plcRecv();
  check(r.size() == 9 && r[7] == 0x83 && r[8] == 2, "olvasas a terkepen tul -> 02-es kivetel");

  printf("\n=== OSSZESEN: %d rendben, %d hibas | utem max: %u us | t = %.1f s ===\n", nPass, nFail, R[16], T / 1e6);
  return nFail ? 1 : 0;
}
