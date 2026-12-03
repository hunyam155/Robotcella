// =====================================================================
//  Robot I/O panel - HAJTASTESZT v1.3f (2026-11-16) - a FELSZERELT robothoz
//  ESP32-S3-DevKitC-1, Arduino-kornyezet 3.x, Board: "ESP32S3 Dev Module"
//  Kulso konyvtar NEM kell (csak Wire + HardwareSerial).
//
//  A v1.2f a szabad, terheletlen motorhoz keszult. A v1.3 ujdonsagai:
//    - tengelyenkenti jelado-elojel (n <t>) es motorirany (r <t>)
//    - iranyellenorzes kotelezo: 'c', 'j' es 'H' csak egy sikeres 'm <t> 2' utan indul
//    - vegallaskapcsolok (LIM1-3, X3 sorkapocs) figyelese minden mozgasban, 1 ms-onkent
//    - szoftveres szogkorlat: referencia nelkul +/-20 fok az indulaskori helyzettol,
//      referencia utan a valodi csuklotartomany (es a konyokszog: theta2 + theta3)
//    - referenciafelvetel: H [t] - kereses 5 fok/s-mal, hatralepes, lassu (0,5 fok/s) kozelites
//    - a jeladok fordulatszamlalasa nyugalomban is fut (6 ms-onkent tengelyenkent),
//      mert a referencia utan az abszolut szog ebbol szamol
//    - mozgas elott a TMC2209 GSTAT ellenorzese: VM-kieses utan a vegfok ujraindul,
//      a beallitasai elvesznek -> 't' kell
//    - elakadas-figyeles: nyilt hurokban es referenciafelvetelkor a terhelesi szog
//      2,5 teljes lepes folott -> leallas (utkozo, akadaly)
//
//  Parancsok (soros monitor 115200 baud, "Newline"):
//    i  - I2C-felderites (a jeladok kovetese ujraindul, a referencia elvesz)
//    t  - TMC2209-ek beallitasa (VM legyen bekapcsolva!) - VM-kieses utan is
//    s  - TMC2209 allapot
//    e1 / e0 - vegfokok engedelyezese / tiltasa  (e0: a kar a gravitacio miatt LESULLYEDHET!)
//    v <fok/s>         - sebesseg (alap: 5, max: 30)
//    m <t> <fok>       - nyilt hurku mozgas + IRANYELLENORZES (iranyellenorzes elott max. 10 fok)
//    n <t>             - a jelado elojelenek forditasa (ha az 'm' FIGYELMEZTET)
//    r <t>             - a csuklo + iranyanak forditasa (motorirany ES jelado-elojel egyutt)
//    c <t> <fok> [mp]  - zart hurku ugrasvalasz a jelenlegi helyzethez kepest (CSV-naplo)
//    j <t> <szog> [mp] - zart hurku mozgas abszolut szogre (csak referencia utan)
//                        [mp] nelkul az idotartam automatikus (legalabb 3 s, legfeljebb 60 s)
//    H [t]             - referenciafelvetel; t nelkul a sorrend J2 -> J3 -> J1
//    z <t> <szog>      - kezi referencia: a jelenlegi helyzet legyen <szog> (ha nincs kapcsolo)
//    a  - jeladok (magnes, AGC) es bemenetek    w - folyamatos kiiras (barmely billentyu: stop)
//    L  - bemenetek allapota      l - vegallaskapcsolo-bekotes: bonto (NC) <-> zaro (NO)
//    p  - INA219      T - I2C-idomeres      d <t> [mp] - jelado-stabilitasi teszt
//    k <Kp> | g <fok/s2> | b (fekut-korlat) | I <t> <irun> [ihold] - mint a v1.2f-ben
//    h  - sugo es tengelyallapot
//  Mozgas kozben az 'x' azonnal megallitja a motort (a vegfok tovabb tart).
//
//  Iranyok (a kinematikai modell szerint, FC_InverzKinematika):
//    J1 +: felulrol nezve az oramutatoval ellentetesen (theta1 = atan2(y, x), z felfele)
//    J2 +: a felkar felfele (theta2 a vizszintestol)
//    J3 +: az alkar vege lefele (theta3 = 0: vizszintes alkar)
//  Vegallaskapcsolok: J1 a -100 fokos, J2 a 113,9 fokos, J3 a 7,1 fokos kapcsolasi pontnal
//  (v1.3b: J2 es J3 a 11. 15-i dolesmero-meres szerint; J1 meg nincs bekotve/merve).
//  Bekotes: COM a +24 V-ra, NC a LIMx kapocsra (bonto): szakadas = aktiv kapcsolo.
//
//  USB-n programozva a JP1 legyen KIHUZVA!
// =====================================================================

#include <Wire.h>
#include <math.h>
#include <string.h>
#define UL(x) ((unsigned long)(x))

// ---------- labak (3. melleklet, esp32_modbus_szerver.ino) ----------
const int STEP_PIN[3] = {16, 7, 5};
const int DIR_PIN[3]  = {15, 6, 4};
#define PIN_DRV_EN      17   // TMC2209 ENN, aktiv alacsony (HIGH = tiltva)
#define PIN_TMC_TX      18   // egyvezetekes UART, 1 kOhm-on (R1) at
#define PIN_TMC_RX      21
#define PIN_SDA          8
#define PIN_SCL          9
#define PIN_DRIVE_FAULT 48   // teszt alatt "hiba" (alacsony): a PLC ne lassa kesznek
// terepi bemenetek (X3): optocsatolo, 24 V a bemeneten -> a GPIO LOW (kulso felhuzo)
const int LIM_PIN[3] = {38, 39, 40};   // LIM1..LIM3
#define PIN_SAFETY_OK   41
#define PIN_ENABLE_IN   42

// ---------- mechanika ----------
const float GEAR          = 89.0f / 20.0f;                 // szijattetel 4,45
const float USTEP_PER_REV = 200.0f * 16.0f;                // 1/16 mikrolepes
const float USTEP_PER_DEG = USTEP_PER_REV * GEAR / 360.0f; // ~39,56 mikrolepes / csuklofok
const float CNT_PER_DEG   = 4096.0f * GEAR / 360.0f;       // ~50,63 jeladoszamlalo / csuklofok
const float FS_DEG        = 1.8f / GEAR;                   // 1 teljes lepes = ~0,404 csuklofok = 90 el. fok

// ---------- csuklok (6. fejezet; esp32_modbus_szerver.ino) ----------
// v1.3b: a kapcsolasi pontban MERT csukloszog. 11. 15.: a referencia utan J2 = 108,12 fok (firmware),
//        dolesmerovel 112 fok -> 110 + 3,88 = 113,9; J3 = 1,92 (firmware), merve 9 -> 0 + 7,08 = 7,1.
// v1.3f (11. 16.): J1 kapcsolasi pontja -105 fok (j 1 0 utan merve) -> a tervezett -100 fokos korlat marad
const float HOME_DEG[3] = {-105.0f, 113.9f, 7.1f};
const int   LIM_DIR[3]  = {-1, +1, -1};              // a kapcsolo a tartomany melyik vegen van
const float J_MIN[3]    = {-100.0f, -10.0f,   0.0f};
const float J_MAX[3]    = { 100.0f, 110.0f, 120.0f};
const float SUM23_MIN   = 35.0f, SUM23_MAX = 150.0f; // konyokszog 30..145 fok
const float SW_MARGIN   = 1.0f;   // a kapcsolo felol ennyivel beljebb a szoftveres korlat
const float REL_LIM     = 20.0f;  // referencia nelkul: +/-20 fok az indulaskori helyzettol
const float LIM_TOL     = 0.5f;   // mozgas kozben ekkora korlattullepes -> leallas
const char *DIR_TXT[3]  = {"felulrol nezve az oramutatoval ellentetesen", "a felkar felfele", "az alkar vege lefele"};

// ---------- referenciafelvetel (ketsebesseges, mint a LinuxCNC-ben) ----------
const float HOME_V1   = 5.0f;     // keresesi sebesseg, fok/s
const float HOME_V2   = 0.5f;     // reteszelesi (lassu) sebesseg, fok/s
const float HOME_VB   = 2.0f;     // hatralepesi sebesseg, fok/s
const float HOME_BACK = 2.0f;     // hatralepes az elengedes utan, fok
const float HOME_PARK = 2.0f;     // a vegen ennyivel a kapcsolo elott all meg, fok
const float HOME_MAXTRAVEL[3] = {220.0f, 130.0f, 130.0f};   // J1: +100 -> -105 fok = 205 fok

// ---------- TMC2209 ----------
HardwareSerial TMC(1);
const uint8_t  TMC_ADDR[3]   = {0, 1, 2};                // J6 = 0, J10 = 1, J13 = 2
const uint32_t GCONF_VAL     = 0x000001C0;               // pdn_disable, mstep_reg_select, multistep_filt
const uint32_t CHOPCONF_VAL  = 0x14030053;               // 1/16 (MRES=4), intpol, vsense=1, TBL=2, TOFF=3
const uint8_t  IRUN          = 30;                       // 0,95 A - 7. melleklet
const uint8_t  IHOLD[3]      = {15, 23, 23};             // 0,49 A a talapzaton, 0,73 A a karon
const uint8_t  IHOLDDELAY    = 8;

// ---------- I2C ----------
uint8_t tcaAddr = 0;
int     encCh[3] = {-1, -1, -1};
uint8_t inaAddr[4]; int inaN = 0;
const uint8_t AS5600 = 0x36;

// ---------- zart hurok ----------
float Kp       = 20.0f;      // 1/s
float accDeg   = 100.0f;     // fok/s^2
bool  brakeOn  = true;       // fekut-korlat v <= sqrt(2 a |e|)
const float DEADBAND_DEG = 2.0f / USTEP_PER_DEG;   // +/-2 mikrolepes = ~0,05 fok
const float INA_OFS_MV_PER_V = 0.033f;
const int   ENC_MAXD   = 100;   // legnagyobb hiheto valtozas / 1 ms [szamlalo] (v1.2e)
const int   ENC_MAXREJ = 5;     // ennyi egymas utani elvetett minta -> JELADOHIBA
const float RUNAWAY_DEG = 5.0f; // |e| > |cel| + 5 fok -> leallas (rossz elojel)
const int   MAX_SLIPS   = 15;   // zart hurokban ennyi lepesvesztes felett leallas (akadaly)
const float OTHER_DRIFT = 2.0f; // a tobbi (tarto) tengely legfeljebb ennyit mozdulhat
long  encRej = 0; int encRejRun = 0; int encDMax = 0;
struct LogRow { uint16_t t; float ref, meas, v, lead; };
const int LOGN = 3000;
LogRow logbuf[LOGN];

// ---------- mozgas-motor tipusai (lent: run()) ----------
enum Mode : uint8_t { M_OPEN, M_CLOSED, M_SEEK };
enum Want : uint8_t { W_NONE, W_ACTIVE, W_RELEASE };
struct Res {
  const char *why;
  float abs0;              // kezdo csukloszog
  float meas, cmd;         // vegso elmozdulas: jelado szerint / kiadott lepesek szerint [fok]
  float e, maxOver, maxAbsE, leadMax;
  long  settle, ticks;
  int   slips, nlog, logDec;
  bool  event; float evPos;   // M_SEEK: az esemeny helye (relativ, a jelado szerint)
  float ctlAvg; uint32_t ctlMax;
};
static char whyBuf[80];

// ---------- tengelyallapot ----------
float speedDeg = 5.0f;
bool  enabled  = false;
int   encLast[3];
long  encAcc[3];              // fordulatszamlalt nyers szamlalo - FOLYAMATOS (nem nullazzuk mozgasonkent)
int   idleRej[3];
int   encSign[3] = {-1, +1, +1};      // v1.3e: mindharom a roboton igazolva (J1: 11. 16.)
int   motDir[3]  = {+1, -1, -1};      // v1.3c: +1 = a csuklo + iranya a DIR magas szintnel; J1 ellenorizetlen
bool  dirOk[3]   = {false, false, false};
bool  homed[3]   = {false, false, false};
float posOfs[3]  = {0, 0, 0};         // csukloszog = rawPos + posOfs (referencia utan)
float relC[3]    = {0, 0, 0};         // a referencia nelkuli ablak kozepe (rawPos)

// ---------- bemenetek ----------
bool    limNC = true;         // bonto (NC) bekotes: nyugalomban 24 V; benyomva / szakadas: 0 V = AKTIV
uint8_t inDb  = 0;            // szurt allapot: bit0-2 LIM1-3 AKTIV, bit3 SAFETY_OK 24 V, bit4 ENABLE_IN 24 V
uint8_t inCnt[5];
const uint8_t IN_DEB = 2;     // ennyi egymas utani azonos minta valtoztat a szurt allapoton
const char *IN_NAME[5] = {"LIM1", "LIM2", "LIM3", "SAFETY_OK", "ENABLE_IN"};

float rawPos(int k)   { return encSign[k] * encAcc[k] / CNT_PER_DEG; }
float jointPos(int k) { return rawPos(k) + posOfs[k]; }

void unhome(int k, const char *why) {
  if (homed[k]) Serial.printf("J%d: a referencia elveszett (%s) -> 'H %d'\n", k + 1, why, k + 1);
  homed[k] = false; posOfs[k] = 0; relC[k] = rawPos(k);
}

// =====================================================================
//  Terepi bemenetek
// =====================================================================
uint8_t inRaw() {
  uint8_t m = 0;
  for (int k = 0; k < 3; k++) {
    bool v24 = digitalRead(LIM_PIN[k]) == LOW;
    if (limNC ? !v24 : v24) m |= (1 << k);
  }
  if (digitalRead(PIN_SAFETY_OK) == LOW) m |= 0x08;
  if (digitalRead(PIN_ENABLE_IN) == LOW) m |= 0x10;
  return m;
}
uint8_t inSample() {                         // szures: IN_DEB egymas utani elterő minta kell
  uint8_t raw = inRaw();
  for (int i = 0; i < 5; i++) {
    if (((raw ^ inDb) >> i) & 1) { if (++inCnt[i] >= IN_DEB) { inDb ^= (1 << i); inCnt[i] = 0; } }
    else inCnt[i] = 0;
  }
  return raw;
}
bool limAct(int k) { return (inDb >> k) & 1; }
const char *inTxt(int i, bool b) {
  if (i < 3) return b ? "AKTIV (benyomva vagy szakadas)" : "szabad";
  return b ? "24 V" : "0 V";
}
void inPrint() {
  Serial.printf("Bemenetek (%s bekotes): ", limNC ? "bonto/NC" : "zaro/NO");
  for (int i = 0; i < 5; i++) Serial.printf("%s %s%s", IN_NAME[i], inTxt(i, (inDb >> i) & 1), i < 4 ? " | " : "\n");
}

// =====================================================================
//  TMC2209 UART (adatlap: 4. fejezet, CRC8 polinom x^8+x^2+x+1)
// =====================================================================
uint8_t crc8(const uint8_t *d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; j++) {
      if ((crc >> 7) ^ (b & 0x01)) crc = (crc << 1) ^ 0x07;
      else                         crc = (crc << 1);
      b >>= 1;
    }
  }
  return crc;
}

void tmcDrain(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { while (TMC.available()) TMC.read(); }
}

void tmcWrite(uint8_t addr, uint8_t reg, uint32_t val) {
  uint8_t d[8] = {0x05, addr, (uint8_t)(reg | 0x80),
                  (uint8_t)(val >> 24), (uint8_t)(val >> 16), (uint8_t)(val >> 8), (uint8_t)val, 0};
  d[7] = crc8(d, 7);
  while (TMC.available()) TMC.read();
  TMC.write(d, 8);
  TMC.flush();
  tmcDrain(3);
}

bool tmcRead(uint8_t addr, uint8_t reg, uint32_t &val) {
  uint8_t d[4] = {0x05, addr, reg, 0};
  d[3] = crc8(d, 3);
  while (TMC.available()) TMC.read();
  TMC.write(d, 4);
  TMC.flush();
  uint8_t buf[24]; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 15 && n < (int)sizeof(buf)) { if (TMC.available()) buf[n++] = TMC.read(); }
  for (int i = 0; i + 8 <= n; i++) {
    if (buf[i] == 0x05 && buf[i + 1] == 0xFF && buf[i + 2] == reg && crc8(buf + i, 7) == buf[i + 7]) {
      val = ((uint32_t)buf[i + 3] << 24) | ((uint32_t)buf[i + 4] << 16) | ((uint32_t)buf[i + 5] << 8) | buf[i + 6];
      return true;
    }
  }
  return false;
}

float csAmp(int cs) { return (cs + 1) / 32.0f * 0.180f / 0.13f / 1.41421f; }
void setCurrent(int k, int irun, int ihold) {
  uint8_t a = TMC_ADDR[k]; uint32_t if0, if1;
  if (!tmcRead(a, 0x02, if0)) { Serial.printf("J%d: nincs valasz (VM? 't' futott?)\n", k + 1); return; }
  tmcWrite(a, 0x10, ((uint32_t)IHOLDDELAY << 16) | ((uint32_t)irun << 8) | (uint32_t)ihold);
  bool ok = tmcRead(a, 0x02, if1) && ((if1 - if0) & 0xFF) == 1;
  Serial.printf("J%d: IRUN %d (%.2f A), IHOLD %d (%.2f A) %s  - visszaallitas: 't'\n", k + 1,
                irun, csAmp(irun), ihold, csAmp(ihold), ok ? "OK" : "IRAS SIKERTELEN");
}

void tmcSetup() {
  Serial.println("\n--- TMC2209 beallitas (a VM legyen bekapcsolva!) ---");
  for (int k = 0; k < 3; k++) {
    uint8_t a = TMC_ADDR[k];
    uint32_t ioin, if0, if1, gconf, chop;
    if (!tmcRead(a, 0x06, ioin)) {
      Serial.printf("J%d (cim %d): NINCS VALASZ  -> VM? modul a foglalatban? MS1/MS2 cim? UART-vezetek?\n", k + 1, a);
      continue;
    }
    tmcRead(a, 0x02, if0);
    tmcWrite(a, 0x01, 0x07);                                 // GSTAT torlese (reset, drv_err, uv_cp)
    tmcWrite(a, 0x00, GCONF_VAL);
    tmcWrite(a, 0x6C, CHOPCONF_VAL);
    tmcWrite(a, 0x10, ((uint32_t)IHOLDDELAY << 16) | ((uint32_t)IRUN << 8) | IHOLD[k]);
    tmcWrite(a, 0x11, 20);                                   // TPOWERDOWN ~0,4 s
    bool ok1 = tmcRead(a, 0x02, if1);
    bool ok2 = tmcRead(a, 0x00, gconf);
    bool ok3 = tmcRead(a, 0x6C, chop);
    int writes = (int)((if1 - if0) & 0xFF);
    Serial.printf("J%d (cim %d): verzio 0x%02X, sikeres irasok %d/5, GCONF 0x%08lX %s, CHOPCONF 0x%08lX %s, IRUN %d, IHOLD %d\n",
                  k + 1, a, (unsigned)(ioin >> 24), ok1 ? writes : -1,
                  (unsigned long)gconf, (ok2 && gconf == GCONF_VAL) ? "OK" : "ELTER",
                  (unsigned long)chop, (ok3 && chop == CHOPCONF_VAL) ? "OK" : "ELTER", IRUN, IHOLD[k]);
  }
}

// v1.3: mozgas elott - valaszol-e a vegfok, es nem indult-e ujra (VM-kieses -> a beallitas elveszett)
bool tmcReady(int k) {
  uint32_t gs;
  if (!tmcRead(TMC_ADDR[k], 0x01, gs)) { Serial.printf("J%d: a TMC2209 nem valaszol (VM bekapcsolva? veszleallito?)\n", k + 1); return false; }
  if (gs & 0x01) { Serial.printf("J%d: a TMC2209 ujraindult (bekapcsolas / VM-kieses) -> 't' parancs!\n", k + 1); return false; }
  if (gs & 0x06) { Serial.printf("J%d: TMC2209 hiba (GSTAT 0x%lX: drv_err / uv_cp) -> 's', majd 't'\n", k + 1, UL(gs)); return false; }
  return true;
}

void tmcStatus() {
  Serial.println("\n--- TMC2209 allapot ---");
  for (int k = 0; k < 3; k++) {
    uint8_t a = TMC_ADDR[k];
    uint32_t gs, ds, ioin;
    if (!tmcRead(a, 0x06, ioin)) { Serial.printf("J%d: nincs valasz\n", k + 1); continue; }
    tmcRead(a, 0x01, gs); tmcRead(a, 0x6F, ds);
    Serial.printf("J%d: GSTAT reset=%lu drv_err=%lu uv_cp=%lu | ENN-lab=%s | CS_ACTUAL=%lu stst=%lu stealth=%lu "
                  "| ot=%lu otpw=%lu s2g=%lu%lu s2vs=%lu%lu ola=%lu olb=%lu\n",
                  k + 1, UL(gs & 1), UL((gs >> 1) & 1), UL((gs >> 2) & 1),
                  (ioin & 1) ? "tiltva" : "engedelyezve",
                  UL((ds >> 16) & 0x1F), UL((ds >> 31) & 1), UL((ds >> 30) & 1),
                  UL((ds >> 1) & 1), UL(ds & 1), UL((ds >> 2) & 1), UL((ds >> 3) & 1), UL((ds >> 4) & 1), UL((ds >> 5) & 1),
                  UL((ds >> 6) & 1), UL((ds >> 7) & 1));
  }
  Serial.println("(ola/olb = nyitott tekercs gyanu - allo motornal ertelmetlen; ot/otpw = tulmelegedes; s2g = zarlat)");
}

// =====================================================================
//  I2C: TCA9548A, AS5600, INA219
// =====================================================================
bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

bool tcaSelect(int ch) {
  if (!tcaAddr) return false;
  Wire.beginTransmission(tcaAddr);
  Wire.write(ch < 0 ? 0 : (1 << ch));
  return Wire.endTransmission() == 0;
}

bool asRead16(uint8_t reg, uint16_t &v) {
  Wire.beginTransmission(AS5600); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600, 2) != 2) return false;
  v = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}
bool asRead8(uint8_t reg, uint8_t &v) {
  Wire.beginTransmission(AS5600); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600, 1) != 1) return false;
  v = Wire.read(); return true;
}

bool encRaw(int k, int &raw) {                 // RAW ANGLE, 0..4095
  if (encCh[k] < 0 || !tcaSelect(encCh[k])) return false;
  uint16_t v; if (!asRead16(0x0C, v)) return false;
  raw = v & 0x0FFF; return true;
}

void encZero(int k) { int r; if (encRaw(k, r)) { encLast[k] = r; encAcc[k] = 0; } }

bool encUpdate(int k) {                         // fordulatszamlalas: a 0/4095 atmenet kezelese
  int r; if (!encRaw(k, r)) return false;
  int d = r - encLast[k];
  if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
  encAcc[k] += d; encLast[k] = r; return true;
}

// zart hurokhoz (1 ms): 1 = elfogadva, 0 = elvetve (fizikailag lehetetlen ugras), -1 = I2C-hiba
int encCheck(int k, int maxd) {
  int r; if (!encRaw(k, r)) return -1;
  int d = r - encLast[k];
  if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
  if (abs(d) > encDMax) encDMax = abs(d);
  if (abs(d) > maxd) { encRej++; encRejRun++; return 0; }
  encAcc[k] += d; encLast[k] = r; encRejRun = 0; return 1;
}

// v1.3: nyugalmi kovetes (tengelyenkent ~6 ms-onkent). 1/4 motorfordulat 6 ms alatt (~3400 csuklofok/s)
// fizikailag lehetetlen -> elvetes; 5 egymas utani elvetes utan uj alap, a referencia elvesz.
void encTrack(int k) {
  int r; if (!encRaw(k, r)) return;
  int d = r - encLast[k];
  if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
  if (abs(d) > 1024) {
    if (++idleRej[k] >= 5) {
      encLast[k] = r; idleRej[k] = 0;
      Serial.printf("J%d: hihetetlen jelado-ugras nyugalomban (DIR-lab? kabel?)\n", k + 1);
      unhome(k, "jelado-ugras");
    }
    return;
  }
  idleRej[k] = 0; encAcc[k] += d; encLast[k] = r;
}

void encInitAll() {
  for (int k = 0; k < 3; k++) {
    encZero(k); idleRej[k] = 0;
    homed[k] = false; dirOk[k] = false; posOfs[k] = 0; relC[k] = 0;
  }
}

void i2cScan() {
  Serial.println("\n--- I2C-felderites (100 kHz) ---");
  Wire.setClock(100000);
  tcaAddr = 0;
  for (uint8_t a = 0x70; a <= 0x77; a++) if (i2cPresent(a)) { tcaAddr = a; break; }
  if (tcaAddr) { tcaSelect(-1); Serial.printf("TCA9548A: 0x%02X\n", tcaAddr); }
  else Serial.println("TCA9548A: NEM TALALHATO (0x70-0x77)");

  Serial.print("Fobusz:");
  inaN = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.printf(" 0x%02X", a);
      if (a >= 0x40 && a <= 0x4F && inaN < 4) inaAddr[inaN++] = a;
    }
  }
  Serial.printf("   (INA219-jeloltek: %d db)\n", inaN);

  int found = 0;
  for (int k = 0; k < 3; k++) encCh[k] = -1;
  for (int ch = 0; ch < 8 && tcaAddr; ch++) {
    tcaSelect(ch);
    Serial.printf("Csatorna %d:", ch);
    bool any = false;
    for (uint8_t a = 1; a < 127; a++) {
      if (a == tcaAddr) continue;
      bool onMain = false;
      for (int i = 0; i < inaN; i++) if (inaAddr[i] == a) onMain = true;
      if (onMain) continue;
      if (i2cPresent(a)) { Serial.printf(" 0x%02X", a); any = true; if (a == AS5600 && ch < 3) { encCh[ch] = ch; found++; } }   // v1.3d: rogzitett csatorna: J19 = 0 -> J1, J20 = 1 -> J2, J21 = 2 -> J3
    }
    Serial.println(any ? "" : " -");
  }
  tcaSelect(-1);
  Serial.printf("Jeladok (rogzitett: csatorna 0 = J1, 1 = J2, 2 = J3): J1->%d  J2->%d  J3->%d  (%d db)\n", encCh[0], encCh[1], encCh[2], found);
  encInitAll();
  Serial.println("A jeladok kovetese ujraindult: referencia es iranyellenorzes tengelyenkent ujra kell (m, H).");
  Serial.println("Ellenorizd 'w'-vel: kezzel mozditsd meg egyenkent a csuklokat, es nezd, melyik szam valtozik!");
}

void posPrint() {
  for (int k = 0; k < 3; k++) {
    if (encCh[k] < 0) { Serial.printf("J%d:   --     ", k + 1); continue; }
    Serial.printf("J%d:%8.2f%s ", k + 1, jointPos(k), homed[k] ? "    " : "rel ");
  }
  Serial.printf("| LIM %c%c%c  SAFETY %s\n", limAct(0) ? '1' : '-', limAct(1) ? '2' : '-', limAct(2) ? '3' : '-',
                (inDb & 0x08) ? "24V" : "0V");
}

void encPrint() {
  for (int k = 0; k < 3; k++) {
    int r; uint8_t st = 0, agc = 0;
    if (!encRaw(k, r)) { Serial.printf("J%d: --  ", k + 1); continue; }
    asRead8(0x0B, st); asRead8(0x1A, agc);
    const char *m = (st & 0x20) ? ((st & 0x10) ? "GYENGE" : (st & 0x08) ? "EROS" : "OK") : "NINCS MAGNES";
    Serial.printf("J%d: nyers %4d magnes:%s AGC:%3u   ", k + 1, r, m, agc);
  }
  Serial.println();
  posPrint();
  inPrint();
}

// v1.3: a jeladok folyamatos kovetese nyugalomban + a bemenetek valtozasainak kiirasa
void idleService() {
  static uint32_t t = 0; static int rr = 0;
  uint32_t now = millis();
  if (now - t < 2) return;
  t = now;
  uint8_t old = inDb; inSample();
  if (inDb != old)
    for (int i = 0; i < 5; i++) if (((old ^ inDb) >> i) & 1) Serial.printf("[bemenet] %s: %s\n", IN_NAME[i], inTxt(i, (inDb >> i) & 1));
  int k = rr; rr = (rr + 1) % 3;
  if (encCh[k] >= 0) encTrack(k);
}

void encTest(int k, float durS) {
  if (encCh[k] < 0) { Serial.println("Nincs jelado ehhez a tengelyhez ('i')"); return; }
  if (durS <= 0 || durS > 60) durS = 10;
  Wire.setClock(400000);
  encUpdate(k);
  const long acc0 = encAcc[k];
  encRej = 0; encRejRun = 0;
  long n = (long)(durS * 1000), ioErr = 0, maxRun = 0, accMin = 0, accMax = 0; int dMax = 0;
  long firstBad[5]; int nb = 0;
  uint32_t tNext = micros();
  Serial.printf("Jelado-teszt J%d: %.0f s, 1 kHz, hihetetlen ugras: > %d szamlalo/ms ('x' = stop)\n", k + 1, durS, ENC_MAXD);
  long i = 0;
  for (; i < n; i++) {
    while ((int32_t)(micros() - tNext) < 0) {}
    tNext += 1000;
    if ((i % 10) == 0) { int j = (k + 1 + (i / 10) % 2) % 3; if (encCh[j] >= 0) encUpdate(j); }   // a tobbi tengely kovetese
    int r; if (!encRaw(k, r)) { ioErr++; continue; }
    int d = r - encLast[k];
    if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
    if (abs(d) > dMax) dMax = abs(d);
    if (abs(d) > ENC_MAXD) { encRej++; encRejRun++; if (encRejRun > maxRun) maxRun = encRejRun;
                             if (nb < 5) firstBad[nb++] = i; }
    else { encAcc[k] += d; encLast[k] = r; encRejRun = 0; }
    long rel = encAcc[k] - acc0;
    if (rel < accMin) accMin = rel;
    if (rel > accMax) accMax = rel;
    if (Serial.available() && Serial.peek() == 'x') { Serial.read(); break; }
  }
  Wire.setClock(100000);
  Serial.printf("  %ld minta, I2C-hiba: %ld, hihetetlen ugras: %ld (leghosszabb sorozat %ld), legnagyobb valtozas: %d szamlalo/ms\n",
                i, ioErr, encRej, maxRun, dMax);
  Serial.printf("  elmozdulas: %.3f .. %.3f csuklofok\n", encSign[k] * accMin / CNT_PER_DEG, encSign[k] * accMax / CNT_PER_DEG);
  if (nb) { Serial.print("  az elso ugrasok ideje [ms]:"); for (int j = 0; j < nb; j++) Serial.printf(" %ld", firstBad[j]); Serial.println(); }
  if (encRej) { Serial.println("  HIBA: a jelado ugral -> AS5600 DIR-lab (GND!), kabel, magnes!"); unhome(k, "jelado-ugras a tesztben"); }
  else Serial.println("  OK: nem volt hihetetlen ugras.");
  encPrint();
}

void inaPrint() {
  Serial.println("\n--- INA219 (alapbeallitas: 32 V, +/-320 mV, sont 0,1 Ohm) ---");
  if (tcaAddr) tcaSelect(-1);
  if (!inaN) { Serial.println("Nincs INA219 - futtasd elobb az 'i' parancsot."); return; }
  for (int i = 0; i < inaN; i++) {
    uint8_t a = inaAddr[i]; int16_t vsh = 0; uint16_t vb = 0;
    Wire.beginTransmission(a); Wire.write(0x01); Wire.endTransmission(false);
    if (Wire.requestFrom((int)a, 2) == 2) vsh = (int16_t)((Wire.read() << 8) | Wire.read());
    Wire.beginTransmission(a); Wire.write(0x02); Wire.endTransmission(false);
    if (Wire.requestFrom((int)a, 2) == 2) vb = (Wire.read() << 8) | Wire.read();
    float ush = vsh * 0.01f;
    float ubus = (vb >> 3) * 0.004f;
    float ushc = ush - INA_OFS_MV_PER_V * ubus;
    Serial.printf("0x%02X: VM = %.2f V   sont = %.2f mV   I = %.0f mA   (korrigalva: %.0f mA)\n",
                  a, ubus, ush, ush / 0.1f, ushc / 0.1f);
  }
}

void timing() {
  Serial.println("\n--- Idomeres: 3 jelado kiolvasasa (mux-valtas + RAW ANGLE) ---");
  long freqs[2] = {100000, 400000};
  for (int f = 0; f < 2; f++) {
    Wire.setClock(freqs[f]);
    int ok = 0; uint32_t t0 = micros();
    for (int i = 0; i < 500; i++) for (int k = 0; k < 3; k++) { if (encUpdate(k)) ok++; }   // kovetes kozben is
    uint32_t dt = micros() - t0;
    Serial.printf("%3ld kHz: %.0f us / 3 tengely (sikeres: %d/1500)\n", freqs[f] / 1000, dt / 500.0f, ok);
  }
  Wire.setClock(100000);
}

// =====================================================================
//  Szoftveres szogkorlat
// =====================================================================
// A p helyzet ennyivel van a megengedett tartomanyon kivul (0 = belul). Referencia utan
// a csuklotartomany (a kapcsolo felol SW_MARGIN-nal beljebb) es a konyokszog, elotte
// +/-REL_LIM az indulaskori (vagy a referencia elvesztesekori) helyzettol.
// v1.3b: a kapcsolo felol a korlat a kapcsolasi pont + SW_MARGIN, ha az beljebb van a tervezett
// tartomanynal (J3: a kapcsolo 7,1 foknal jelez -> also korlat 8,1 fok a tervezett 0 helyett).
float swLo(int k) { return (LIM_DIR[k] < 0) ? fmaxf(J_MIN[k], HOME_DEG[k] + SW_MARGIN) : J_MIN[k]; }
float swHi(int k) { return (LIM_DIR[k] > 0) ? fminf(J_MAX[k], HOME_DEG[k] - SW_MARGIN) : J_MAX[k]; }
void  swLimits(int k, float &lo, float &hi) { lo = swLo(k); hi = swHi(k); }

float outDist(int k, float p) {
  float lo, hi;
  if (homed[k]) {
    swLimits(k, lo, hi);
  } else { lo = relC[k] - REL_LIM; hi = relC[k] + REL_LIM; }
  float od = (p < lo) ? lo - p : (p > hi) ? p - hi : 0.0f;
  if ((k == 1 || k == 2) && homed[1] && homed[2]) {
    float s = p + jointPos(k == 1 ? 2 : 1);
    float os = (s < SUM23_MIN) ? SUM23_MIN - s : (s > SUM23_MAX) ? s - SUM23_MAX : 0.0f;
    if (os > od) od = os;
  }
  return od;
}

bool targetOk(int k, float from, float to) {
  float o1 = outDist(k, from), o2 = outDist(k, to);
  if (o2 == 0.0f || o2 < o1) return true;           // belul marad, vagy kivulrol befele halad
  if (homed[k]) {
    Serial.printf("J%d: a cel (%.2f fok) a szoftveres korlaton kivul van: %.1f .. %.1f fok", k + 1, to,
                  swLo(k), swHi(k));
    if ((k == 1 || k == 2) && homed[1] && homed[2]) Serial.printf(", theta2 + theta3 = %.0f .. %.0f fok", SUM23_MIN, SUM23_MAX);
    Serial.println();
  } else
    Serial.printf("J%d: referencia nelkul legfeljebb +/-%.0f fok az indulaskori helyzettol (most %.2f, cel %.2f) -> elobb 'H %d'\n",
                  k + 1, REL_LIM, from - relC[k], to - relC[k], k + 1);
  return false;
}

// =====================================================================
//  Mozgas-motor: 1 ms-os utem, a lepesek az utemek kozott
//    M_OPEN   - nyilt hurok, 'target' csuklofok (relativ), trapez profil
//    M_CLOSED - P-szabalyozo, 'target' a relativ cel, 'durS' ideig
//    M_SEEK   - allando sebesseg 'sdir' iranyba, amig a 'want' esemeny be nem kovetkezik
//               (W_ACTIVE: a sajat kapcsolo bekapcsol, W_RELEASE: elenged, W_NONE: 'maxTravel' ut)
//  Minden utemben: jelado-hihetoseg, vegallaskapcsolok, SAFETY_OK, a tobbi tengely
//  elmozdulasa, elakadas / lepesvesztes, szoftveres korlat, 'x'.
// =====================================================================
// (a Mode, Want es Res tipus a fajl elejen van, mert az Arduino a prototipusokat
//  az elso fuggveny ele szurja be)
bool precheck(int k, bool needDir) {
  for (int i = 0; i <= IN_DEB; i++) { inSample(); delay(1); }   // friss, szurt bemeneti allapot
  if (!enabled) { Serial.println("A vegfokok tiltva vannak - elobb: e1"); return false; }
  if (encCh[k] < 0) { Serial.println("Nincs jelado ehhez a tengelyhez ('i')"); return false; }
  if (needDir && !dirOk[k]) { Serial.printf("J%d: elobb iranyellenorzes kell: 'm %d 2' (es ha kell 'n %d')\n", k + 1, k + 1, k + 1); return false; }
  return tmcReady(k);
}

bool run(int k, Mode mode, float target, float durS, int sdir, float vSeek, float maxTravel, Want want, Res &r, bool log) {
  memset(&r, 0, sizeof(r)); r.why = ""; r.settle = -1;
  Wire.setClock(400000);
  if (!encUpdate(k)) { Wire.setClock(100000); r.why = "JELADOHIBA (I2C)"; return false; }
  const long acc0 = encAcc[k];
  r.abs0 = jointPos(k);
  const float out0 = outDist(k, r.abs0);
  int oth[2], no = 0; float oth0[2];
  for (int j = 0; j < 3; j++) if (j != k && encCh[j] >= 0) { encUpdate(j); oth[no] = j; oth0[no] = jointPos(j); no++; }
  inSample(); uint8_t prev = inDb;
  const uint8_t me = 1 << k;
  const bool safe0 = prev & 0x08;
  if (mode == M_SEEK && want == W_ACTIVE && (prev & me))  { Wire.setClock(100000); r.event = true; return true; }
  if (mode == M_SEEK && want == W_RELEASE && !(prev & me)) { Wire.setClock(100000); r.event = true; return true; }

  const uint32_t TS = 1000;
  const float spsMin = (mode == M_CLOSED) ? 20.0f : 5.0f;   // a zart hurok a v1.2f-ben mert ertekkel
  float v = 0, stepPeriod = 0; bool stepping = false; int dirNow = 0;
  uint32_t tNext = micros(), tLastStep = tNext, tStep = tNext;
  long tick = 0, ticks = (mode == M_CLOSED) ? (long)(durS * 1000) : 600000L;   // legfeljebb 10 perc
  long nTarget = (mode == M_OPEN) ? lroundf(target * USTEP_PER_DEG) : 0;
  long stepCnt = 0; float slipRef = 0;
  r.logDec = (int)((ticks + LOGN - 1) / LOGN); if (r.logDec < 2) r.logDec = 2;
  bool pend = false; long pendAcc = 0, settleTick = -1; uint32_t ctlSum = 0;
  encRej = 0; encRejRun = 0; encDMax = 0;
  const char *why = "";
  bool done = false;

  while (tick < ticks) {
    uint32_t now = micros();
    // ---- lepesgeneralas (az utemek kozott) ----
    if (stepping && (int32_t)(now - tStep) >= 0) {
      if (mode == M_OPEN && stepCnt == nTarget) stepping = false;
      else {
        digitalWrite(STEP_PIN[k], HIGH); delayMicroseconds(3); digitalWrite(STEP_PIN[k], LOW);
        tLastStep = tStep; tStep += (uint32_t)stepPeriod; stepCnt += dirNow;
      }
    }
    if ((int32_t)(now - tNext) < 0) continue;
    uint32_t c0 = micros();
    tNext += TS; tick++;

    // (1) jelado
    int ec = encCheck(k, ENC_MAXD);
    if (ec < 0) { why = "JELADOHIBA (I2C)"; break; }
    if (encRejRun >= ENC_MAXREJ) { why = "JELADOHIBA (hihetetlen ugras - DIR-lab? kabel?)"; break; }
    const float meas = encSign[k] * (encAcc[k] - acc0) / CNT_PER_DEG;
    const float stepPos = stepCnt / USTEP_PER_DEG;
    const float lead = stepPos - meas;               // terhelesi szog: mezo - forgoresz

    // (2) a tobbi tengely (20 ms-onkent felvaltva): kovetes es elmozdulas-figyeles
    if (no && (tick % 10) == 0) {
      int i = (tick / 10) % no, j = oth[i];
      if (encUpdate(j) && fabsf(jointPos(j) - oth0[i]) > OTHER_DRIFT) {
        snprintf(whyBuf, sizeof whyBuf, "J%d ELMOZDULT (%.1f fok) - tartas? lepesvesztes?", j + 1, jointPos(j) - oth0[i]);
        why = whyBuf; break;
      }
    }

    // (3) bemenetek
    const uint8_t raw = inSample();
    uint8_t rise = (inDb & ~prev) & 0x07;
    const uint8_t fall = prev & ~inDb;
    prev = inDb;
    if (mode == M_SEEK && want == W_ACTIVE) {          // a kapcsolasi pont: az elso aktiv minta helye
      if (raw & me) { if (!pend) { pend = true; pendAcc = encAcc[k]; } } else if (!(inDb & me)) pend = false;
      if (rise & me) { r.event = true; r.evPos = encSign[k] * ((pend ? pendAcc : encAcc[k]) - acc0) / CNT_PER_DEG; done = true; break; }
    }
    if (mode == M_SEEK && want == W_RELEASE) {
      if (!(raw & me)) { if (!pend) { pend = true; pendAcc = encAcc[k]; } } else if (inDb & me) pend = false;
      if (fall & me) { r.event = true; r.evPos = encSign[k] * ((pend ? pendAcc : encAcc[k]) - acc0) / CNT_PER_DEG; done = true; break; }
    }
    if (rise) {
      int b = (rise & 1) ? 0 : (rise & 2) ? 1 : 2;
      snprintf(whyBuf, sizeof whyBuf, "VEGALLAS: a LIM%d bekapcsolt%s", b + 1, b == k ? "" : " (MASIK tengely! bekotes?)");
      why = whyBuf; break;
    }
    if ((inDb & me) && v * LIM_DIR[k] > 0.0f) { why = "VEGALLAS: a sajat kapcsolo fele mozogna"; break; }
    if (safe0 && !(inDb & 0x08)) { why = "SAFETY_OK megszunt (veszleallitas? VM?)"; break; }

    // (4) sebessegparancs
    float vcmd = 0;
    if (mode == M_CLOSED) {
      const float e = target - meas;
      if (fabsf(e) > r.maxAbsE) r.maxAbsE = fabsf(e);
      const float leadEff = lead - slipRef;              // lepesvesztes: a terhelesi szog > 2,5 teljes lepes
      if (fabsf(leadEff) > fabsf(r.leadMax)) r.leadMax = leadEff;
      if (leadEff > 2.5f * FS_DEG)       { r.slips++; slipRef += 4.0f * FS_DEG; }
      else if (leadEff < -2.5f * FS_DEG) { r.slips++; slipRef -= 4.0f * FS_DEG; }
      if (r.slips > MAX_SLIPS) { why = "TUL SOK LEPESVESZTES - akadaly? tul kicsi aram?"; break; }
      if (fabsf(e) > fabsf(target) + RUNAWAY_DEG) { why = "A HIBA NO - rossz elojel? ('m', 'n')"; break; }
      vcmd = (fabsf(e) < DEADBAND_DEG) ? 0.0f : Kp * e;
      if (brakeOn && vcmd != 0.0f) {
        float vb = sqrtf(2.0f * accDeg * fabsf(e));
        if (fabsf(vcmd) > vb) vcmd = (e > 0) ? vb : -vb;
      }
      vcmd = constrain(vcmd, -speedDeg, speedDeg);
      const float sgn = (target > 0) ? 1.0f : -1.0f;
      if (target != 0 && meas * sgn - fabsf(target) > r.maxOver) r.maxOver = meas * sgn - fabsf(target);
      if (fabsf(e) <= 0.1f) { if (settleTick < 0) settleTick = tick; } else settleTick = -1;
    } else {
      if (fabsf(lead) > fabsf(r.leadMax)) r.leadMax = lead;
      if (dirOk[k] && fabsf(lead) > 2.5f * FS_DEG) { why = "ELAKADAS / LEPESVESZTES (utkozo? akadaly?)"; break; }
      if (mode == M_OPEN) {
        long rem = nTarget - stepCnt;
        if (rem == 0) { done = true; break; }
        float vv = fminf(speedDeg, sqrtf(2.0f * accDeg * fabsf(rem / USTEP_PER_DEG)));
        if (vv < 1.0f) vv = 1.0f;
        vcmd = (rem > 0) ? vv : -vv;
      } else {
        if (fabsf(stepPos) >= maxTravel) {
          if (want == W_NONE) done = true;
          else why = (want == W_ACTIVE) ? "NEM TALALTA A KAPCSOLOT (max. ut) - bekotes? NC/NO ('l')?"
                                        : "A KAPCSOLO NEM ENGED EL - szakadas? NC/NO ('l')? beragadt kar?";
          break;
        }
        vcmd = sdir * vSeek;
      }
    }

    // (5) szoftveres korlat (referenciafelvetelkor nem; ott a kapcsolo, a max. ut es az elakadas ved)
    if (mode != M_SEEK) {
      const float pchk = r.abs0 + ((dirOk[k] || mode == M_CLOSED) ? meas : stepPos);
      if (outDist(k, pchk) > fmaxf(LIM_TOL, out0 + LIM_TOL)) { why = "SZOFTVERES KORLAT"; break; }
    }

    // (6) gyorsulaskorlat es lepesutemezes
    const float dv = accDeg * TS * 1e-6f;
    if (vcmd > v + dv) v += dv; else if (vcmd < v - dv) v -= dv; else v = vcmd;
    const float sps = fabsf(v) * USTEP_PER_DEG;
    if (sps < spsMin) stepping = false;
    else {
      int d = v > 0 ? 1 : -1;
      if (d != dirNow) { digitalWrite(DIR_PIN[k], (d * motDir[k] > 0) ? HIGH : LOW); dirNow = d; delayMicroseconds(2); }
      stepPeriod = 1e6f / sps;
      if (!stepping) { tStep = micros() + 50; stepping = true; }
      else tStep = tLastStep + (uint32_t)stepPeriod;
    }

    // (7) naplo, ido, megszakitas
    if (log && (tick % r.logDec) == 0 && r.nlog < LOGN) logbuf[r.nlog++] = {(uint16_t)tick, target, meas, v, lead};
    uint32_t c1 = micros() - c0; ctlSum += c1; if (c1 > r.ctlMax) r.ctlMax = c1;
    if (Serial.available() && Serial.peek() == 'x') { Serial.read(); why = "MEGSZAKITVA"; break; }
  }
  stepping = false;
  if (!why[0] && !done && mode != M_CLOSED) why = "IDOTULLEPES";
  delay(30);
  encUpdate(k);
  Wire.setClock(100000);
  r.meas = encSign[k] * (encAcc[k] - acc0) / CNT_PER_DEG;
  r.cmd = stepCnt / USTEP_PER_DEG;
  r.e = target - r.meas;
  r.settle = settleTick; r.ticks = tick;
  r.ctlAvg = tick ? (float)ctlSum / tick : 0.0f;
  r.why = why;
  return why[0] == 0;
}

// =====================================================================
//  Parancsok
// =====================================================================
void cmdMove(int k, float deg) {                    // m: nyilt hurok + iranyellenorzes
  if (!precheck(k, false)) return;
  float lim = dirOk[k] ? 90.0f : 10.0f;
  if (fabsf(deg) > lim) { Serial.printf("Legfeljebb %.0f fok%s.\n", lim, dirOk[k] ? "" : " (iranyellenorzes elott)"); return; }
  float p = jointPos(k);
  if (!targetOk(k, p, p + deg)) return;
  if (limAct(k) && deg * LIM_DIR[k] > 0) { Serial.printf("J%d: a LIM%d aktiv - csak ellenkezo iranyba mozoghat\n", k + 1, k + 1); return; }
  Res r;
  bool ok = run(k, M_OPEN, deg, 0, 0, 0, 0, W_NONE, r, false);
  Serial.printf("J%d: %.2f csuklofok kiadva (nyilt hurok)  %s\n", k + 1, r.cmd, ok ? "" : r.why);
  Serial.printf("    jelado: %.2f csuklofok (elojel %+d), elteres %.3f fok, legnagyobb terhelesi szog %.3f fok\n",
                r.meas, encSign[k], r.meas - r.cmd, r.leadMax);
  Serial.printf("    helyzet: %.2f fok%s\n", jointPos(k), homed[k] ? "" : " (relativ, nincs referencia)");
  if (fabsf(r.cmd) > 0.5f) {
    if (r.meas * r.cmd < 0) {
      dirOk[k] = false;
      Serial.printf("    FIGYELEM: a jelado ellentetes iranyt mer -> 'n %d', majd ujra 'm %d 2'\n", k + 1, k + 1);
    } else if (fabsf(r.meas) < 0.5f * fabsf(r.cmd)) {
      dirOk[k] = false;
      Serial.printf("    FIGYELEM: a jelado alig mozdult (%.2f / %.2f fok) - masik tengely jeladoja? ('w') megcsuszott?\n", r.meas, r.cmd);
    } else {
      bool first = !dirOk[k]; dirOk[k] = true;
      Serial.printf("    Iranyellenorzes OK (elojel %+d).%s\n", encSign[k], first ? " A 'c', 'j' es 'H' mostantol indithato." : "");
    }
    Serial.printf("    A J%d + iranya: %s. A csuklo a %s iranyba mozdult? Ha forditva: 'r %d'.\n",
                  k + 1, DIR_TXT[k], r.cmd > 0 ? "+" : "-", k + 1);
  }
}

void cmdClosed(int k, float rel, float durS, bool absMode) {   // c (relativ) es j (abszolut, atszamolva)
  if (!precheck(k, true)) return;
  if (durS == 0) {                                  // alapertek: legalabb 3 s, de a mozgas biztosan beferjen
    durS = fabsf(rel) / speedDeg + speedDeg / accDeg + 1.5f;
    if (durS < 3.0f) durS = 3.0f;
    if (durS > 60.0f) durS = 60.0f;
  }
  if ((!absMode && fabsf(rel) > 90) || durS <= 0 || durS > 60) { Serial.println("Tartomany: c-nel |elmozdulas| <= 90 fok, 0 < mp <= 60"); return; }
  float p = jointPos(k);
  if (!targetOk(k, p, p + rel)) return;
  if (limAct(k) && rel * LIM_DIR[k] > 0) { Serial.printf("J%d: a LIM%d aktiv - csak ellenkezo iranyba mozoghat\n", k + 1, k + 1); return; }
  Res r;
  run(k, M_CLOSED, rel, durS, 0, 0, 0, W_NONE, r, true);
  Serial.printf("\nZart hurok J%d: %.2f -> %.2f fok%s (cel %+.2f), Kp = %.1f 1/s, vmax = %.1f fok/s, a = %.0f fok/s2, fekut-korlat %s  %s\n",
                k + 1, r.abs0, jointPos(k), homed[k] ? "" : " rel", rel, Kp, speedDeg, accDeg, brakeOn ? "BE" : "KI", r.why);
  Serial.printf("  vegso hiba: %.3f fok   tullendules: %.3f fok   beallas (|e| <= 0,1 fok): ", r.e, r.maxOver);
  if (r.settle > 0) Serial.printf("%ld ms\n", r.settle); else Serial.println("nem allt be");
  if (rel == 0) Serial.printf("  legnagyobb kiteres (tartas): %.3f fok\n", r.maxAbsE);
  Serial.printf("  elvetett jelado-mintak: %ld%s   legnagyobb valtozas: %d szamlalo/ms\n", encRej,
                encRej ? "  <- FIGYELEM: DIR-lab / kabel!" : "", encDMax);
  Serial.printf("  lepesvesztes: %d   legnagyobb terhelesi szog: %.3f csuklofok = %.0f el. fok\n",
                r.slips, r.leadMax, r.leadMax / FS_DEG * 90.0f);
  Serial.printf("  utem: atlag %.0f us, max %lu us\n", r.ctlAvg, (unsigned long)r.ctlMax);
  Serial.printf("--- CSV kezdete (%d ms-onkent; a szogek a kiindulashoz kepest) ---\nt_ms;cel_fok;mert_fok;v_fok_s;terh_fok\n", r.logDec);
  for (int i = 0; i < r.nlog; i++)
    Serial.printf("%u;%.3f;%.3f;%.2f;%.3f\n", logbuf[i].t, logbuf[i].ref, logbuf[i].meas, logbuf[i].v, logbuf[i].lead);
  Serial.println("--- CSV vege ---");
}

bool homeFail(int k, const char *phase, const Res &r) {
  Serial.printf("J%d referenciafelvetel MEGSZAKADT (%s): %s\n", k + 1, phase, r.why);
  return false;
}

bool homeAxis(int k) {
  const int d = LIM_DIR[k];
  Serial.printf("\n--- Referenciafelvetel J%d: a LIM%d fele (%s irany), kapcsolasi pont = %.1f fok ('x' = stop) ---\n",
                k + 1, k + 1, d > 0 ? "+" : "-", HOME_DEG[k]);
  if (!precheck(k, true)) return false;
  if (k == 2 && !homed[1]) { Serial.println("A J3 elott a J2 referenciaja kell ('H 2'), kulonben a konyokszog nem ellenorizheto."); return false; }
  // konyokszog: a J2 felfele (theta2 + theta3 no), a J3 a 0 fok fele (az osszeg csokken) keres
  if (k == 1 && homed[2] && HOME_DEG[1] + jointPos(2) > SUM23_MAX) {
    Serial.printf("theta3 = %.1f fok: a %.1f fokos felkarral theta2 + theta3 > %.0f fok lenne -> elobb 'j 3 20'\n", jointPos(2), HOME_DEG[1], SUM23_MAX);
    return false;
  }
  if (k == 2 && jointPos(1) + HOME_DEG[2] < SUM23_MIN) {
    Serial.printf("theta2 = %.1f fok: a vizszintes alkarral theta2 + theta3 < %.0f fok lenne -> elobb 'j 2 90'\n", jointPos(1), SUM23_MIN);
    return false;
  }
  if (k == 1 && !homed[2]) Serial.println("FIGYELEM: a felkar a vegallas (kb. 114 fok) fele emelkedik - az alkar legyen kozel vizszintes "
                                          "(theta3 < 30 fok), kulonben a paralelogramma rudjai osszeerhetnek!");
  Res r;
  if (limAct(k)) {
    Serial.println("  a kapcsolo mar aktiv -> hatralepes az elengedesig");
    if (!run(k, M_SEEK, 0, 0, -d, HOME_VB, 10.0f, W_RELEASE, r, false)) return homeFail(k, "elengedes", r);
    if (!run(k, M_SEEK, 0, 0, -d, HOME_VB, HOME_BACK, W_NONE, r, false)) return homeFail(k, "hatralepes", r);
  }
  // 1. kereses
  if (!run(k, M_SEEK, 0, 0, d, HOME_V1, HOME_MAXTRAVEL[k], W_ACTIVE, r, false)) return homeFail(k, "kereses", r);
  const float p1 = r.abs0 + r.evPos;
  Serial.printf("  1. kereses (%.1f fok/s): kapcsolt %.2f fok ut utan\n", HOME_V1, fabsf(r.cmd));
  // 2. hatralepes az elengedesig, majd meg HOME_BACK
  if (!run(k, M_SEEK, 0, 0, -d, HOME_VB, 10.0f, W_RELEASE, r, false)) return homeFail(k, "elengedes", r);
  const float pr = r.abs0 + r.evPos;
  if (!run(k, M_SEEK, 0, 0, -d, HOME_VB, HOME_BACK, W_NONE, r, false)) return homeFail(k, "hatralepes", r);
  // 3. lassu kozelites: ez adja a referenciat
  if (!run(k, M_SEEK, 0, 0, d, HOME_V2, HOME_BACK + 5.0f, W_ACTIVE, r, false)) return homeFail(k, "lassu kozelites", r);
  const float p2 = r.abs0 + r.evPos;
  const bool was = homed[k];
  const float dev = p2 - HOME_DEG[k];               // ha mar volt referencia: az ismetelhetoseg
  posOfs[k] = HOME_DEG[k] - (p2 - posOfs[k]);
  homed[k] = true;
  Serial.printf("  2. kapcsolasi pont (%.1f fok/s): beallitva %.2f fok\n", HOME_V2, HOME_DEG[k]);
  Serial.printf("     gyors - lassu kapcsolasi pont: %+.3f fok   kapcsolo-hiszterezis: %.3f fok\n",
                (p1 - p2) * d, fabsf(pr - p1));
  if (was) Serial.printf("     ELTERES az elozo referenciatol: %+.3f fok  (ismetelhetoseg / szijfog-ugras)\n", dev);
  // 4. parkolas a kapcsolo elott
  // v1.3b: legalabb HOME_PARK, de mindenkepp 1 fokkal a szoftveres korlaton belulre (J2: 113,9 -> 109 fok)
  const float lim = (d < 0) ? swLo(k) : swHi(k);
  const float park = fmaxf(HOME_PARK, fabsf(HOME_DEG[k] - lim) + 1.0f);
  if (!run(k, M_OPEN, -d * park, 0, 0, 0, 0, W_NONE, r, false)) return homeFail(k, "parkolas", r);
  Serial.printf("  KESZ: J%d = %.2f fok, LIM%d %s\n", k + 1, jointPos(k), k + 1, limAct(k) ? "MEG AKTIV!" : "szabad");
  return true;
}

void cmdHome(int k) {
  if (k >= 0) { homeAxis(k); return; }
  const int order[3] = {1, 2, 0};
  for (int i = 0; i < 3; i++) if (!homeAxis(order[i])) return;
  Serial.println("Mindharom tengely referenciaja kesz.");
}

// =====================================================================
void help() {
  Serial.println("\nParancsok: i | t | s | e1 | e0 | v <fok/s> | m <t> <fok> | n <t> | r <t> | a | w | L | l | p | T | h  (x = stop)");
  Serial.println("  c <t> <fok> [mp] | j <t> <szog> [mp] | H [t] | z <t> <szog> | d <t> [mp] | k <Kp> | g <fok/s2> | b | I <t> <irun> [ihold]");
  Serial.printf("Kp = %.1f 1/s, a = %.0f fok/s2, fekut-korlat %s, v = %.1f fok/s, vegfokok: %s\n",
                Kp, accDeg, brakeOn ? "BE" : "KI", speedDeg, enabled ? "ENGEDELYEZVE" : "tiltva");
  for (int k = 0; k < 3; k++)
    Serial.printf("J%d: jelado-csatorna %d, elojel %+d, motorirany %+d, irany: %s, referencia: %s, szog %.2f%s\n",
                  k + 1, encCh[k], encSign[k], motDir[k], dirOk[k] ? "OK" : "NINCS ELLENORIZVE",
                  homed[k] ? "VAN" : "nincs", jointPos(k), homed[k] ? "" : " (rel)");
  Serial.printf("A Modbus-firmware-be: encSign = {%d, %d, %d}; motDir = {%d, %d, %d};\n",
                encSign[0], encSign[1], encSign[2], motDir[0], motDir[1], motDir[2]);
  inPrint();
}

void setup() {
  pinMode(PIN_DRV_EN, OUTPUT); digitalWrite(PIN_DRV_EN, HIGH);       // vegfokok tiltva
  for (int k = 0; k < 3; k++) {
    pinMode(STEP_PIN[k], OUTPUT); digitalWrite(STEP_PIN[k], LOW);
    pinMode(DIR_PIN[k], OUTPUT);  digitalWrite(DIR_PIN[k], LOW);
    pinMode(LIM_PIN[k], INPUT);                                      // kulso felhuzo a panelen
  }
  pinMode(PIN_SAFETY_OK, INPUT); pinMode(PIN_ENABLE_IN, INPUT);
  pinMode(PIN_DRIVE_FAULT, OUTPUT); digitalWrite(PIN_DRIVE_FAULT, LOW); // a PLC fele: nem kesz
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(1500);
  Serial.println("\n=== Robot I/O panel - HAJTASTESZT v1.3f (felszerelt robot) ===");
  TMC.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
  Serial.printf("Attetel %.2f, %.2f mikrolepes/csuklofok, %.2f jeladoszamlalo/csuklofok\n", GEAR, USTEP_PER_DEG, CNT_PER_DEG);
  inDb = inRaw();
  i2cScan();
  if (inDb & 0x07) Serial.println("FIGYELEM: aktiv vegallaskapcsolo - benyomva, vagy szakadas / rossz NC-NO beallitas ('l')!");
  Serial.println("Elso lepesek: t -> e1 -> m 1 2 / m 2 2 / m 3 2 (iranyellenorzes) -> H");
  help();
}

int argAxis(const char *s) { int k = 0; return (sscanf(s, "%d", &k) == 1 && k >= 1 && k <= 3) ? k - 1 : -1; }

void loop() {
  idleService();
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n'); line.trim();
  if (!line.length()) return;
  const char c = line[0];
  const char *a = line.c_str() + 1;
  int k = -1, n; float f1 = 0, f2 = 0;
  if (c == 'i') i2cScan();
  else if (c == 't') tmcSetup();
  else if (c == 's') tmcStatus();
  else if (line == "e1") {
    digitalWrite(PIN_DRV_EN, LOW); enabled = true;
    for (int j = 0; j < 3; j++) if (!homed[j]) relC[j] = rawPos(j);   // v1.3a: a +/-20 fokos ablak az engedelyezeskori helyzettol
    Serial.println("Vegfokok ENGEDELYEZVE (a motorok tartanak); a referencia nelkuli +/-20 fokos ablak innen szamit");
  }
  else if (line == "e0") { digitalWrite(PIN_DRV_EN, HIGH); enabled = false;
                           Serial.println("Vegfokok tiltva - a kar a gravitacio miatt lesullyedhet (a jeladok kovetik)"); }
  else if (c == 'v') { float v = atof(a); if (v > 0 && v <= 30) speedDeg = v; help(); }
  else if (c == 'm') {
    n = sscanf(a, "%d %f", &k, &f1);
    if (n < 2 || k < 1 || k > 3) Serial.println("Hasznalat: m <1..3> <fok>, pl. m 2 2");
    else cmdMove(k - 1, f1);
  }
  else if (c == 'n') {
    k = argAxis(a);
    if (k < 0) Serial.println("Hasznalat: n <1..3>");
    else { encSign[k] = -encSign[k]; dirOk[k] = false; unhome(k, "elojelvaltas");
           Serial.printf("J%d jelado-elojel: %+d - ellenorzes: 'm %d 2'\n", k + 1, encSign[k], k + 1); }
  }
  else if (c == 'r') {
    k = argAxis(a);
    if (k < 0) Serial.println("Hasznalat: r <1..3>");
    else { motDir[k] = -motDir[k]; encSign[k] = -encSign[k]; unhome(k, "iranyvaltas");
           Serial.printf("J%d: motorirany %+d, jelado-elojel %+d (a ketto egyutt fordult, a hurok helyes marad)\n", k + 1, motDir[k], encSign[k]); }
  }
  else if (c == 'c' || c == 'j') {
    n = sscanf(a, "%d %f %f", &k, &f1, &f2);
    if (n < 2 || k < 1 || k > 3) { Serial.printf("Hasznalat: %c <1..3> <%s> [mp]\n", c, c == 'c' ? "fok" : "szog"); return; }
    k--;
    float dur = (n >= 3) ? f2 : 0.0f;               // 0: automatikus idotartam
    if (c == 'j') {
      if (!homed[k]) { Serial.printf("J%d: abszolut szoghoz referencia kell ('H %d')\n", k + 1, k + 1); return; }
      f1 -= jointPos(k);
    }
    cmdClosed(k, f1, dur, c == 'j');
  }
  else if (c == 'H') {
    String r = String(a); r.trim();
    if (!r.length()) cmdHome(-1);
    else if ((k = argAxis(r.c_str())) < 0) Serial.println("Hasznalat: H [1..3]  (tengely nelkul: J2 -> J3 -> J1)");
    else cmdHome(k);
  }
  else if (c == 'z') {
    n = sscanf(a, "%d %f", &k, &f1);
    if (n < 2 || k < 1 || k > 3) Serial.println("Hasznalat: z <1..3> <szog>");
    else { k--; posOfs[k] = f1 - rawPos(k); homed[k] = true;
           Serial.printf("J%d KEZI referencia: %.2f fok. Csak akkor hasznald, ha a szoget megmerted (szogmero)!\n", k + 1, jointPos(k)); }
  }
  else if (c == 'a') encPrint();
  else if (c == 'w') {
    uint32_t tp = 0;
    while (!Serial.available()) { idleService(); if (millis() - tp >= 100) { tp = millis(); posPrint(); } }
    while (Serial.available()) Serial.read();
  }
  else if (c == 'L') inPrint();
  else if (c == 'l') { limNC = !limNC; inDb = inRaw(); Serial.printf("Vegallaskapcsolo-bekotes: %s\n", limNC ? "bonto (NC)" : "zaro (NO) - szakadast NEM jelez!"); inPrint(); }
  else if (c == 'p') inaPrint();
  else if (c == 'T') timing();
  else if (c == 'k') { float x = atof(a); if (x > 0 && x <= 500) Kp = x; help(); }
  else if (c == 'g') { float x = atof(a); if (x > 0 && x <= 2000) accDeg = x; help(); }
  else if (c == 'b') { brakeOn = !brakeOn; help(); }
  else if (c == 'I') {
    int ir = -1, ih = -1;
    n = sscanf(a, "%d %d %d", &k, &ir, &ih);
    if (n < 2 || k < 1 || k > 3 || ir < 0 || ir > 31) Serial.println("Hasznalat: I <1..3> <irun 0..31> [ihold 0..31], pl. I 1 8 4");
    else { if (n < 3 || ih < 0 || ih > 31) ih = ir / 2; setCurrent(k - 1, ir, ih); }
  }
  else if (c == 'd') {
    n = sscanf(a, "%d %f", &k, &f1);
    if (n < 1 || k < 1 || k > 3) Serial.println("Hasznalat: d <1..3> [mp], pl. d 1 10");
    else encTest(k - 1, n >= 2 ? f1 : 10.0f);
  }
  else help();
}
