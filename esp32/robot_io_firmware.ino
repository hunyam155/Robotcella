// =====================================================================
//  Robot I/O panel - ESP32-S3 + W5500 - MODBUS TCP SZERVER + HAJTASVEZERLES
//  Verzio: v1.2g (2026-11-17 02:00): szabalyozasi utem 2 -> 3 ms (a roboton a 2 ms-os utem 1,8-2,4 ms-ig tartott,
//          ebbol a 3 jelado I2C-olvasasa 1,5-1,7 ms); minden idozites ms-ban megadva (TICKS); uj PARK parancsbit
//          (CMD bit2, felfuto el): a parkolasi helyzetbe megy referenciafelvetel nelkul
//          (v1.2f 2026-11-17 00:05: JAVITAS - a DIR-lab kenyszeritett alacsonyra allitasa utan a firmware
//          iranygyorsitotara (stepDir) is torlodik; e nelkul a v1.2d/e ujraengedelyezes utan forditott iranyba
//          lephetett (pozitiv visszacsatolas, a J1 a szoftveres korlatig ment))
//          (v1.2e 2026-11-16 23:50: BIZTONSAGI JAVITAS - ha mar volt reteszelt hiba, a kesobbi hiba (veszleallitas,
//          TMC-ujraindulas, megszaladas) megallitasa is vegrehajtodik; VM-figyeles; parkolas 2 fokkal a korlaton belul)
//          (v1.2d 2026-11-16 23:30: a vegfokok csak stabil VM utan indulnak; TMC-helyreallitasi probalkozas
//          (mi hozza vissza a nem valaszolo vegfokot); tiltaskor STEP/DIR alacsony; jelado-idomeres)
//          (v1.2c: TMC-diagnosztika (mi nem sikerult), a hajtasfeladat prioritasa a halozat folott)
//          (v1.2b: a hajtas uzenetei sorban allnak, a 0-s mag irja ki oket)
//          (v1.2a: jeladodiagnosztika az allapotsorban: I2C-hibak, ugrasok, AGC, magnes)
//
//  Kell: ESP32 board package (Espressif) 3.x, Board: "ESP32S3 Dev Module"
//  Kulso konyvtar NEM kell (Modbus, TMC2209 UART, 1-Wire: mind ebben a fajlban).
//  USB-n programozva a JP1 legyen KIHUZVA!
//
//  MIT CSINAL?
//    A PLC (MB_CLIENT) Modbus TCP-n celszogeket kuld, ez a program a harom csuklot
//    zart hurokban (AS5600 jeladok) a celra viszi, es visszakuldi az allapotot.
//
//  FELEPITES - ket feladat (task), ket processzormagon:
//    1-es mag: motionTask -> motionTick() 3 ms-onkent (v1.2g): jeladok, bemenetek, szabalyozo,
//              referenciafelvetel, hibafigyeles. A lepesimpulzusokat egy 25 kHz-es
//              idozito-megszakitas (stepIsr) adja ki, ezert a lepesek egyenletesek
//              akkor is, ha a 3 ms-os utem nehany szaz mikroszekundumot csuszik.
//    0-s mag:  commTask -> commPoll(): Ethernet, Modbus-keretek, PLC-felugyelet
//              (watchdog), DS18B20 homerok, masodpercenkenti allapotsor.
//    A ket feladat csak ket kis adatszerkezeten at beszel (shIn: PLC -> hajtas,
//    shOut: hajtas -> PLC), mindig zarolva (LOCK/UNLOCK), igy egy lassu halozati
//    keret nem zavarja a szabalyozast.
//
//  A v1.1-hez kepest (az csak szimulalta a mozgast):
//    - valodi hajtas: a hajtasteszt v1.3f-ben a roboton kimert szabalyozo (Kp = 20 1/s,
//      a = 100 fok/s2, fekut-korlat), elojelek, kapcsolasi pontok, vedelmek
//    - HOME parancsbit + HOMED / HOMING allapotbit; referencia nelkul nincs mozgas
//    - a harom tengely EGYSZERRE er celba (a sebessegek az utak aranyaban)
//    - uj cel csak uj parancssorszammal (SEQ) indul
//    - szamozott hibakodok (lent), a hibas tengely szama a 115. regiszterben
//    - kommunikacios hiba: fekezett megallas, a vegfokok TARTANAK (a kar nem sullyed le)
//
//  ELLENORIZENDO A ROBOTON (a v1.2 megirasakor; a kesobbi meresek: docs/firmware_v12_jegyzet.md):
//    - a 2 ms-os utem es a megszakitasos lepeskiadas (a hajtasteszt 1 ms-os volt, egy tengellyel)
//    - VMAX_100: a 100 %-hoz tartozo sebesseg (sebessegproba: v 10 / v 20 / v 30)
//    - DS18B20 homerok (meg sosem voltak bekotve); a szenzor-tengely hozzarendeles
//    - USE_ENABLE_IN: ha az ENABLE_IN (X3) be van kotve a PLC-rol, allitsd true-ra
// =====================================================================

#include <ETH.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// =====================================================================
//  1. BEALLITASOK
// =====================================================================
// ---------- W5500 ----------
#define ETH_PHY_TYPE  ETH_PHY_W5500
#define ETH_PHY_ADDR  1
#define ETH_PHY_CS    10
#define ETH_PHY_IRQ   14
#define ETH_PHY_RST   47
#define ETH_SPI_SCK   12
#define ETH_SPI_MISO  13
#define ETH_SPI_MOSI  11

// ---------- panel labak (dolgozat: 8. tablazat) ----------
const int STEP_PIN[3] = {16, 7, 5};
const int DIR_PIN[3]  = {15, 6, 4};
#define PIN_DRV_EN      17   // TMC2209 ENN, aktiv alacsony: HIGH = vegfokok tiltva
#define PIN_TMC_TX      18   // egyvezetekes UART, 1 kOhm-on (R1) at
#define PIN_TMC_RX      21
#define PIN_SDA          8
#define PIN_SCL          9
#define PIN_ONEWIRE      2   // DS18B20 homerok
#define PIN_DRIVE_FAULT 48   // HIGH = rendben -> az X4 kapcson ~24 V; hiba / allo ESP32 -> 0 V
const int LIM_PIN[3] = {38, 39, 40};   // optocsatolo: 24 V a bemeneten -> a GPIO LOW
#define PIN_SAFETY_OK   41
#define PIN_ENABLE_IN   42

// ---------- halozat ----------
// PLC: 192.168.0.1 | HMI: 192.168.0.2 | ESP32: 192.168.0.40 | Laptop: 192.168.0.100
IPAddress ip     (192, 168, 0, 40);
IPAddress gateway(0, 0, 0, 0);
IPAddress subnet (255, 255, 255, 0);
IPAddress dns    (0, 0, 0, 0);
const uint16_t MODBUS_PORT     = 502;
const uint32_t COMM_TIMEOUT_MS = 1000;   // ennyi ideig iras nelkul -> 1-es hiba

// ---------- regiszterterkep (holding regiszterek, 0-tol; PLC: 40001 = 0. regiszter) ----------
// IRAS (PLC -> ESP32), 0..99
#define REG_CMD        0   // parancsszo (bitek lent)
#define REG_SEQ        1   // parancs sorszama: uj celnal a PLC noveli
#define REG_PLC_HB     2   // PLC eletjel
#define REG_TGT_J1     3   // celszog J1..J3, 0,01 fok (INT)
#define REG_SPEED      6   // sebesseg 1..100 % (0 -> 50 %); 100 % = VMAX_100
#define WRITE_LIMIT  100
// OLVASAS (ESP32 -> PLC), 100..119
#define REG_STATUS   100   // allapotszo (bitek lent)
#define REG_ACK_SEQ  101   // visszaigazolt sorszam
#define REG_ESP_HB   102   // ESP32 eletjel (100 ms-onkent +1)
#define REG_ACT_J1   103   // mert szog J1..J3, 0,01 fok (referencia elott: relativ ertek)
#define REG_ERROR    106   // hibakod (lent)
#define REG_CUR_M1   107   // motortap-aram M1..M3, mA (INA219)
#define REG_TEMP_M1  110   // motorhomerseklet M1..M3, 0,1 fok C (-32768 = nincs szenzor)
#define REG_VM       113   // VM tapfeszultseg, 0,1 V
#define REG_INPUTS   114   // bit0-2: LIM1-3 bemeneten 24 V, bit3 SAFETY_OK, bit4 ENABLE_IN
#define REG_ERR_AXIS 115   // v1.2: a hibat okozo tengely (1..3), 0 = nem tengelyhez kotott
#define REG_CTL_US   116   // v1.2: a szabalyozasi utem leghosszabb ideje az utolso mp-ben, us
#define REG_FW_VER   117   // v1.2: firmware-verzio * 100 (120 = v1.2)
#define REG_HOMED    118   // v1.2: bit0-2: J1-J3 referenciaja megvan
#define REG_SLIPS    119   // v1.2: lepesvesztesek szama az utolso mozgasban (osszesen)
#define REG_COUNT    200

// Parancsbitek (REG_CMD)
#define CMD_ENABLE   (1 << 0)   // 1 = vegfokok be, mozgas engedelyezve; 0 = megallas, vegfokok KI
#define CMD_HOME     (1 << 1)   // felfuto el: referenciafelvetel (J2 -> J3 -> J1)
#define CMD_PARK     (1 << 2)   // v1.2g, felfuto el: a parkolasi helyzetbe (PARK_DEG) megy, referenciafelvetel NELKUL
#define CMD_RESET    (1 << 3)   // felfuto el: hiba nyugtazasa
// Allapotbitek (REG_STATUS)
#define ST_READY     (1 << 0)   // vegfokok bekapcsolva, nincs hiba
#define ST_MOVING    (1 << 1)   // mozgas vagy referenciafelvetel folyik
#define ST_IN_POS    (1 << 2)   // az utolso cel elerve (|hiba| <= 0,1 fok)
#define ST_FAULT     (1 << 3)   // reteszelt hiba (torles: RESET)
#define ST_COMM_OK   (1 << 4)   // a PLC 1 s-on belul irt
#define ST_HOMED     (1 << 5)   // mindharom tengely referenciaja megvan
#define ST_HOMING    (1 << 6)   // referenciafelvetel folyik

// Hibakodok (REG_ERROR). A HMI ezeket szovegesen irja ki.
enum : uint16_t {
  ERR_NONE = 0,
  ERR_COMM_TIMEOUT = 1,   // a PLC 1 s-ig nem irt                      -> fekezett megallas, tartas
  ERR_TARGET_RANGE = 2,   // celszog a megengedett tartomanyon kivul   -> a cel elutasitva
  ERR_NOT_HOMED    = 3,   // mozgasparancs referencia nelkul           -> elutasitva
  ERR_LIMIT_SWITCH = 4,   // vegallaskapcsolo jelzett mozgas kozben    -> azonnali megallas
  ERR_SOFT_LIMIT   = 5,   // a mert szog a szoftveres korlaton kivul   -> azonnali megallas
  ERR_STALL        = 6,   // elakadas / tul sok lepesvesztes (akadaly) -> azonnali megallas
  ERR_RUNAWAY      = 7,   // a szabalyozasi hiba no (rossz elojel?)    -> azonnali megallas
  ERR_ENCODER      = 8,   // jeladohiba (I2C vagy hihetetlen ugras)    -> megallas, referencia elveszhet
  ERR_TMC          = 9,   // TMC2209 nem valaszol / ujraindult         -> vegfokok KI
  ERR_SAFETY       = 10,  // SAFETY_OK megszunt (veszleallitas)        -> fekezes, vegfokok KI
  ERR_HOME_FAIL    = 11,  // a referenciafelvetel nem sikerult         -> megallas
  ERR_MOVE_TIMEOUT = 12,  // a mozgas nem fejezodott be idoben         -> megallas
  ERR_ENABLE_IN    = 13,  // az ENABLE_IN megszunt mozgas kozben       -> fekezes, vegfokok KI
};
const char *ERR_TXT[14] = {"-", "PLC-kommunikacio idotullepes", "celszog a tartomanyon kivul", "nincs referencia",
  "vegallaskapcsolo", "szoftveres korlat", "elakadas / lepesvesztes", "a hiba no (elojel?)", "jeladohiba",
  "TMC2209 hiba", "SAFETY_OK megszunt", "referenciafelvetel sikertelen", "mozgas idotullepes", "ENABLE_IN megszunt"};

// ---------- mechanika ----------
const float GEAR          = 89.0f / 20.0f;                 // szijattetel 4,45
const float USTEP_PER_DEG = 200.0f * 16.0f * GEAR / 360.0f; // ~39,56 mikrolepes / csuklofok
const float CNT_PER_DEG   = 4096.0f * GEAR / 360.0f;       // ~50,63 jeladoszamlalo / csuklofok
const float FS_DEG        = 1.8f / GEAR;                   // 1 teljes lepes = ~0,404 csuklofok

// ---------- csuklok (a roboton merve, 11. 15-16.; egyezik a FC_InverzKinematika blokkal) ----------
// J1 = theta1 talapzat: + felulrol nezve az oramutatoval ellentetesen
// J2 = theta2 felkar:   + felfele (a vizszintestol)
// J3 = theta3 alkar:    + az alkar vege lefele (0 = vizszintes)
const float HOME_DEG[3] = {-105.0f, 113.9f, 7.1f};   // a vegallaskapcsolok kapcsolasi pontja
const int   LIM_DIR[3]  = {-1, +1, -1};              // a kapcsolo a tartomany melyik vegen van
const float J_MIN[3]    = {-100.0f, -10.0f,   8.1f}; // szoftveres tartomany (J3: LIM3 + 1 fok)
const float J_MAX[3]    = { 100.0f, 110.0f, 120.0f};
const float SUM23_MIN   = 35.0f, SUM23_MAX = 150.0f; // konyokszog 30..145 fok -> theta2 + theta3
const float LIM_TOL     = 0.5f;                      // ekkora korlattullepes mar hiba
const int   encSign[3]  = {-1, +1, +1};              // jelado-elojel   (hajtasteszt 'h' parancs)
const int   motDir[3]   = {+1, -1, -1};              // motorirany: +1 = a csuklo + iranya DIR magasnal
// Parkolas a referencia utan (a kapcsolotol befele, a szoftveres korlaton belul 1 fokkal):
const float PARK_DEG[3] = {-98.0f, 108.0f, 10.1f};  // v1.2e: 2 fokkal a szoftveres korlaton belul (tartalek a korlat-figyelesnek)

// ---------- szabalyozo (hajtasteszt v1.3f, a roboton merve) ----------
const uint32_t CTRL_US   = 3000;      // szabalyozasi utem: 3 ms (v1.2g; a roboton a 3 jelado olvasasa 1,5-1,7 ms)
#define TICKS(ms) ((int)(((ms) * 1000UL + CTRL_US - 1) / CTRL_US))   // v1.2g: ms -> utemszam (felfele kerekitve)
const float    CTRL_DT        = CTRL_US * 1e-6f;
// v1.2d: a vegfokok bekapcsolasa elott a motortapnak stabilnak kell lennie (a PNOZ nyugtazasakor a SAFETY_OK
//        es a VM egyszerre jon, a TMC2209 pedig csak a VM felfutasa utan valaszol)
const uint16_t VM_MIN_DECIV   = 200;   // 20,0 V
const uint32_t VM_STABLE_TICK = TICKS(500);   // 0,5 s folyamatosan 20 V felett
const uint16_t VM_LOST_DECIV  = 160;   // v1.2e: bekapcsolt vegfokoknal 16 V alatt -> vegfokok KI
const float    KP        = 20.0f;     // 1/s
const float    ACC_DEG   = 100.0f;    // fok/s2
const float    VMAX_100  = 30.0f;     // fok/s a 100 %-os sebessegnel  <-- a sebessegproba utan veglegesitendo
const float    DEADBAND  = 2.0f / USTEP_PER_DEG;   // +/-2 mikrolepes = ~0,05 fok: ezen belul nem lep
const float    INPOS_TOL = 0.10f;     // "pozicioban": |hiba| <= 0,1 fok
const int      INPOS_TICKS = TICKS(50);   // ... 50 ms-ig folyamatosan
const float    RUNAWAY_DEG = 5.0f;    // |hiba| > indulo hiba + 5 fok -> 7-es hiba
const int      MAX_SLIPS   = 15;      // ennyi lepesvesztes folott 6-os hiba (akadaly)
const int      ENC_MAXD    = 100 * CTRL_US / 1000;   // legnagyobb hiheto valtozas utemenkent [szamlalo] (100 / ms)
const int      ENC_MAXREJ  = 5;       // ennyi egymas utani rossz minta -> 8-as hiba
const bool     USE_ENABLE_IN = false; // true: a vegfokokhoz az ENABLE_IN bemenet (X3) is kell

// ---------- referenciafelvetel (ketsebesseges) ----------
const float HOME_V1   = 5.0f;     // keresesi sebesseg, fok/s
const float HOME_V2   = 0.5f;     // lassu kozelites: ez adja a referenciat
const float HOME_VB   = 2.0f;     // hatralepes sebessege
const float HOME_BACK = 2.0f;     // hatralepes az elengedes utan, fok
const float HOME_MAXTRAVEL[3] = {220.0f, 130.0f, 130.0f};
const int   HOME_ORDER[3] = {1, 2, 0};   // J2 -> J3 -> J1 (a J3-hoz a J2 szoge kell a konyokszog miatt)

// ---------- TMC2209 ----------
HardwareSerial TMC(1);
const uint8_t  TMC_ADDR[3]  = {0, 1, 2};
const uint32_t GCONF_VAL    = 0x000001C0;   // pdn_disable, mstep_reg_select, multistep_filt
const uint32_t CHOPCONF_VAL = 0x14030053;   // 1/16 mikrolepes, interpolacio, vsense = 1
const uint8_t  IRUN         = 30;           // 0,95 A
const uint8_t  IHOLD[3]     = {15, 23, 23}; // 0,49 A a talapzaton, 0,73 A a karon
const uint8_t  IHOLDDELAY   = 8;

// ---------- I2C ----------
const uint8_t AS5600_ADDR = 0x36;
const uint8_t INA_ADDR[3] = {0x40, 0x41, 0x44};   // J1, J2, J3 (11. 16-an azonositva)
const float   INA_OFS_MV_PER_V = 0.033f;          // a sontfeszultseg eltolodasa a buszfeszultseggel

// =====================================================================
//  2. KOZOS ADATOK A KET FELADAT KOZOTT (mindig LOCK ... UNLOCK kozott!)
// =====================================================================
portMUX_TYPE shMux = portMUX_INITIALIZER_UNLOCKED;
#define SH_LOCK()   portENTER_CRITICAL(&shMux)
#define SH_UNLOCK() portEXIT_CRITICAL(&shMux)

// A hajtas sajat tipusai. (Azert itt, a fajl elejen, mert az Arduino a fuggvenyek
// prototipusait az elso fuggveny ele szurja be, es addigra a tipusoknak letezniuk kell.)
enum Drive  : uint8_t { D_OFF, D_ON };                         // vegfokok ki / be
enum Motion : uint8_t { MO_HOLD, MO_MOVE, MO_STOP, MO_HOME };  // tartas / mozgas / fekezes / referencia
enum Stop   : uint8_t { STOP_NOW, STOP_RAMP, STOP_RAMP_OFF, STOP_OFF };   // hiba eseten hogyan alljon meg
enum HStage : uint8_t { HS_PRE, HS_FREE, HS_FREEBACK, HS_SEEK, HS_REL, HS_BACK, HS_LATCH, HS_PARK };
enum Want   : uint8_t { W_NONE, W_ACTIVE, W_RELEASE };         // a kereses mire var: semmire / kapcsol / elenged

struct CmdIn {                // commTask -> motionTask
  uint16_t cmd, seq, speed;
  int16_t  tgt[3];
  bool     commSeen, commOk;  // irt-e mar a PLC; 1 s-on belul irt-e
  bool     evReset, evHome, evPark;   // felfuto elek (a hajtas olvasaskor torli)
};
struct StatOut {              // motionTask -> commTask
  uint16_t status, ackSeq, error, errAxis, inputs, ctlUs, homedBits, slips, vm;
  int16_t  act[3], cur[3];
  uint16_t encIo[3], encRej[3];     // v1.2a: osszes I2C-hiba / elvetett ugras bekapcsolas ota
  uint8_t  agc[3], mag[3];          // v1.2a: AS5600 AGC (0..128 3,3 V-on) es STATUS (MD/ML/MH)
  uint16_t encUs;                   // v1.2d: a harom jelado kiolvasasanak leghosszabb ideje (us, 1 s-onkent)
};
CmdIn   shIn;
StatOut shOut;

// v1.2b: a hajtas (1-es mag) uzenetei NEM kozvetlenul a soros portra mennek: a soros kiiras
// tele puffernel 7-11 ms-ig is varakoztat (a roboton merve, a hibauzeneteknel), ez 4-5 kimaradt
// szabalyozasi utem lenne. Ezert LOGF() csak sorba teszi a szoveget, a commTask (0-s mag) irja ki.
#include <stdarg.h>
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
const int LOG_N = 24, LOG_LEN = 120;   // v1.2d: 8 -> 24 (a TMC-helyreallitas egyszerre sok sort ir)
char logBuf[LOG_N][LOG_LEN]; volatile int logHead = 0, logTail = 0; volatile uint16_t logLost = 0;
void LOGF(const char *fmt, ...) {
  char tmp[LOG_LEN];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);   // formazas a zaron kivul
  portENTER_CRITICAL(&logMux);
  const int nx = (logHead + 1) % LOG_N;
  if (nx == logTail) logLost++;                       // tele: az uzenet elveszik (a szamat kiirjuk)
  else { memcpy(logBuf[logHead], tmp, LOG_LEN); logHead = nx; }
  portEXIT_CRITICAL(&logMux);
}
void logDrain() {                                     // commTask: a sorban allo uzenetek kiirasa
  char tmp[LOG_LEN];
  for (;;) {
    bool have = false; uint16_t lost = 0;
    portENTER_CRITICAL(&logMux);
    if (logTail != logHead) { memcpy(tmp, logBuf[logTail], LOG_LEN); logTail = (logTail + 1) % LOG_N; have = true; }
    lost = logLost; logLost = 0;
    portEXIT_CRITICAL(&logMux);
    if (lost) Serial.printf("(%u uzenet elveszett)\n", lost);
    if (!have) return;
    Serial.print(tmp);
  }
}


// =====================================================================
//  3. LEPESKIADAS: 25 kHz-es idozito-megszakitas (az 1-es magon)
// =====================================================================
// Tengelyenkent egy 32 bites "fazisszamlalo": minden megszakitasban hozzaadjuk a
// sebesseggel aranyos novekmenyt (stepInc); amikor tulcsordul, kimegy egy lepes.
// Igy barmilyen (akar tort) lepesfrekvencia kiadhato, a hiba legfeljebb 40 us.
const uint32_t STEP_ISR_HZ = 25000;
const float    INC_PER_SPS = 4294967296.0f / STEP_ISR_HZ;
volatile uint32_t stepInc[3]   = {0, 0, 0};   // 0 = all
volatile uint32_t stepPhase[3] = {0, 0, 0};
volatile int32_t  stepCnt[3]   = {0, 0, 0};   // kiadott lepesek, csuklo-iranyban elojelezve
volatile int8_t   stepDir[3]   = {0, 0, 0};
volatile bool     stepHigh[3]  = {false, false, false};
hw_timer_t *stepTimer = nullptr;

void ARDUINO_ISR_ATTR stepIsr() {
  for (int k = 0; k < 3; k++)                       // az elozo impulzus vege (szelesseg: 40 us)
    if (stepHigh[k]) { digitalWrite(STEP_PIN[k], LOW); stepHigh[k] = false; }
  for (int k = 0; k < 3; k++) {
    const uint32_t inc = stepInc[k];
    if (!inc) continue;
    const uint32_t p = stepPhase[k], n = p + inc;
    stepPhase[k] = n;
    if (n < p) { digitalWrite(STEP_PIN[k], HIGH); stepHigh[k] = true; stepCnt[k] += stepDir[k]; }
  }
}

// A k. csuklo sebessege [fok/s]; iranyvaltaskor elobb megall, DIR-t valt, utana lep.
void setVel(int k, float v) {
  const int d = (v > 0) ? 1 : (v < 0) ? -1 : 0;
  const float sps = fabsf(v) * USTEP_PER_DEG;
  if (d == 0 || sps < 1.0f) { stepInc[k] = 0; return; }
  if (d != stepDir[k]) {
    stepInc[k] = 0;
    stepDir[k] = d;
    digitalWrite(DIR_PIN[k], (d * motDir[k] > 0) ? HIGH : LOW);
  }
  stepInc[k] = (uint32_t)(sps * INC_PER_SPS);
}
// v1.2f: STEP es DIR alacsonyra, az iranygyorsitotar torlesevel. A setVel csak iranyvaltaskor irja a DIR-labat;
// ha a labat kozvetlenul alacsonyra allitjuk, a stepDir-t is nullazni kell, kulonben a kovetkezo, azonos iranyu
// mozgasnal a DIR rossz szinten marad -> a motor forditva lep (2026-11-16 23:44, J1 -98 -> -100,5 fok, HIBA 5).
void stepDirPinsLow() {
  for (int k = 0; k < 3; k++) {
    stepInc[k] = 0; stepDir[k] = 0;
    digitalWrite(STEP_PIN[k], LOW); stepHigh[k] = false;
    digitalWrite(DIR_PIN[k], LOW);
  }
}

// =====================================================================
//  4. HAJTAS (motionTask, 1-es mag) - allapotvaltozok
// =====================================================================

Drive    drive = D_OFF;
Motion   mo    = MO_HOLD;
uint16_t fault = ERR_NONE, faultAxis = 0;
bool     offPending = false;       // a fekezes vegen a vegfokok kikapcsolnak
bool     moveDone   = false;       // az utolso mozgas celba ert
uint16_t ackSeq     = 0;
bool     seqInit    = false;       // az elso PLC-iras sorszamat csak atvesszuk (nem parancs)

// jeladok
uint8_t tcaAddr = 0;
bool    encPresent[3] = {false, false, false};
int     encLast[3];
long    encAcc[3];                 // fordulatszamlalt nyers szamlalo
int     encRejRun[3], encIoRun[3];
uint16_t encIoTot[3], encRejTot[3];   // v1.2a: osszes I2C-hiba / elvetett minta (diagnosztika)
uint8_t  encAgc[3], encMag[3];        // v1.2a: AS5600 AGC es STATUS (0x1A, 0x0B)
bool    homed[3]  = {false, false, false};
float   posOfs[3] = {0, 0, 0};     // csukloszog = rawPos + posOfs

// szabalyozo
float tgt[3], vel[3] = {0, 0, 0};
float vmaxK[3], accK[3];           // tengelyenkenti sebesseg / gyorsulas (egyszerre erkezeshez)
float e0[3];                       // a hiba nagysaga a parancs indulasakor (megszaladas-figyeles)
float out0[3];                     // a korlaton kivuli tavolsag a parancs indulasakor
long  stepRef[3]; float rawRef[3]; // a terhelesi szog nullpontja
float slipRef[3]; int slips[3];
long  moveTicks = 0, moveTimeout = 0; int inPosCnt = 0;

// bemenetek (szurt): bit0-2 LIMx AKTIV (bonto/NC: nincs 24 V), bit3 SAFETY_OK 24 V, bit4 ENABLE_IN 24 V
uint8_t inDb = 0, inCnt[5];
const uint8_t IN_DEB = 2;

// referenciafelvetel
int    hIdx, hk, hPass, hPasses, hDir, hDwell; HStage hStage; Want hWant;
float  hV, hMax, hEvRaw; long hStep0, hPendAcc, hParkTicks; bool hPend;

// diagnosztika
int16_t  curMa[3]; uint16_t vmDeciV; uint32_t ctlMax = 0, ctlMaxHold = 0;
uint32_t encMax = 0, encMaxHold = 0, vmOkTicks = 0;   // v1.2d

float rawPos(int k)   { return encSign[k] * encAcc[k] / CNT_PER_DEG; }
float jointPos(int k) { return rawPos(k) + posOfs[k]; }
bool  allHomed()      { return homed[0] && homed[1] && homed[2]; }

// =====================================================================
//  5. TMC2209 UART (adatlap 4. fejezet; CRC8: x^8 + x^2 + x + 1)
// =====================================================================
uint8_t crc8(const uint8_t *d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; j++) {
      if ((crc >> 7) ^ (b & 0x01)) crc = (crc << 1) ^ 0x07; else crc = (crc << 1);
      b >>= 1;
    }
  }
  return crc;
}
void tmcWrite(uint8_t addr, uint8_t reg, uint32_t val) {
  uint8_t d[8] = {0x05, addr, (uint8_t)(reg | 0x80), (uint8_t)(val >> 24), (uint8_t)(val >> 16), (uint8_t)(val >> 8), (uint8_t)val, 0};
  d[7] = crc8(d, 7);
  while (TMC.available()) TMC.read();
  TMC.write(d, 8); TMC.flush();
  uint32_t t0 = millis();                              // a sajat visszhang eldobasa
  while (millis() - t0 < 3) { while (TMC.available()) TMC.read(); }
}
bool tmcRead(uint8_t addr, uint8_t reg, uint32_t &val) {
  uint8_t d[4] = {0x05, addr, reg, 0};
  d[3] = crc8(d, 3);
  while (TMC.available()) TMC.read();
  TMC.write(d, 4); TMC.flush();
  uint8_t buf[24]; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 15 && n < 12) { if (TMC.available()) buf[n++] = TMC.read(); }   // 4 visszhang + 8 valasz
  for (int i = 0; i + 8 <= n; i++)
    if (buf[i] == 0x05 && buf[i + 1] == 0xFF && buf[i + 2] == reg && crc8(buf + i, 7) == buf[i + 7]) {
      val = ((uint32_t)buf[i + 3] << 24) | ((uint32_t)buf[i + 4] << 16) | ((uint32_t)buf[i + 5] << 8) | buf[i + 6];
      return true;
    }
  return false;
}
// Mindharom vegfok beallitasa es visszaolvasasa. Hiba eseten a rossz tengely szama (1..3), kulonben 0.
int tmcSetupOnce() {
  for (int k = 0; k < 3; k++) {
    const uint8_t a = TMC_ADDR[k]; uint32_t v;
    if (!tmcRead(a, 0x06, v)) { LOGF("  J%d TMC2209 (cim %d): nem valaszol (IOIN) - VM? modul? UART?\n", k + 1, a); return k + 1; }
    tmcWrite(a, 0x01, 0x07);                                   // GSTAT torlese
    tmcWrite(a, 0x00, GCONF_VAL);
    tmcWrite(a, 0x6C, CHOPCONF_VAL);
    tmcWrite(a, 0x10, ((uint32_t)IHOLDDELAY << 16) | ((uint32_t)IRUN << 8) | IHOLD[k]);
    tmcWrite(a, 0x11, 20);                                     // TPOWERDOWN ~0,4 s
    if (!tmcRead(a, 0x00, v))  { LOGF("  J%d TMC2209: GCONF visszaolvasas sikertelen\n", k + 1); return k + 1; }
    if (v != GCONF_VAL)        { LOGF("  J%d TMC2209: GCONF = 0x%08lX (vart 0x%08lX)\n", k + 1, (unsigned long)v, (unsigned long)GCONF_VAL); return k + 1; }
    if (!tmcRead(a, 0x6C, v))  { LOGF("  J%d TMC2209: CHOPCONF visszaolvasas sikertelen\n", k + 1); return k + 1; }
    if (v != CHOPCONF_VAL)     { LOGF("  J%d TMC2209: CHOPCONF = 0x%08lX (vart 0x%08lX)\n", k + 1, (unsigned long)v, (unsigned long)CHOPCONF_VAL); return k + 1; }
    LOGF("  J%d TMC2209: beallitva\n", k + 1);
  }
  return 0;
}
// v1.2d: ha egy vegfok nem valaszol, lepesenkent probaljuk visszahozni, es kiirjuk, melyik lepes segitett
//        (a 2026-11-16-i proba: VM-kieses utan a J2 neha csak az ESP32 ujrainditasara valaszolt ujra).
//        1. ujra 100 ms mulva; 2. a TMC-UART ujrainditasa; 3. STEP/DIR alacsony + ENN tiltas 300 ms-ig, UART ujra.
//        Legfeljebb kb. 0,6 s, csak bekapcsolaskor (a vegfokok ekkor ki vannak kapcsolva, a robot nem mozog).
void tmcUartRestart() {
  TMC.end(); vTaskDelay(pdMS_TO_TICKS(5));
  TMC.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  vTaskDelay(pdMS_TO_TICKS(5));
}
int tmcSetup() {
  int bad = tmcSetupOnce();
  if (!bad) return 0;
  const int first = bad;
  for (int step = 1; step <= 3 && bad; step++) {
    if (step == 1) { vTaskDelay(pdMS_TO_TICKS(100)); }
    if (step == 2) { tmcUartRestart(); }
    if (step == 3) {
      digitalWrite(PIN_DRV_EN, HIGH);
      stepDirPinsLow();
      vTaskDelay(pdMS_TO_TICKS(300));
      tmcUartRestart();
    }
    LOGF("  TMC-helyreallitas %d. lepes (%s)...\n", step, step == 1 ? "ujra 100 ms mulva" : step == 2 ? "UART ujrainditas" : "STEP/DIR le, ENN tiltas, UART ujra");
    bad = tmcSetupOnce();
    if (!bad) LOGF("  J%d TMC2209: a %d. lepes utan ujra valaszol (ezt a lepest jegyezd fel!)\n", first, step);
  }
  if (bad) LOGF("  J%d TMC2209: egyik lepes sem segitett -> ESP32-ujrainditas kell\n", bad);
  return bad;
}
// Nyugalomban: valaszol-e, es nem indult-e ujra (VM-kieses utan a beallitas elvesz!)
bool tmcHealthy(int k) {
  uint32_t gs;
  if (!tmcRead(TMC_ADDR[k], 0x01, gs)) { LOGF("  J%d TMC2209: nem valaszol (GSTAT)\n", k + 1); return false; }
  if (gs & 0x07) { LOGF("  J%d TMC2209: GSTAT = 0x%lX (bit0 reset, bit1 drv_err, bit2 uv_cp)\n", k + 1, (unsigned long)gs); return false; }
  return true;
}

// =====================================================================
//  6. I2C: TCA9548A, AS5600, INA219
// =====================================================================
bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
bool tcaSelect(int ch) {
  if (!tcaAddr) return false;
  Wire.beginTransmission(tcaAddr); Wire.write(ch < 0 ? 0 : (1 << ch));
  return Wire.endTransmission() == 0;
}
bool encRaw(int k, int &raw) {                       // RAW ANGLE, 0..4095
  if (!encPresent[k] || !tcaSelect(k)) return false; // rogzitett csatorna: 0 = J1, 1 = J2, 2 = J3
  Wire.beginTransmission(AS5600_ADDR); Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600_ADDR, 2) != 2) return false;
  raw = (((uint16_t)Wire.read() << 8) | Wire.read()) & 0x0FFF;
  return true;
}
// I2C-felderites: megvan-e a multiplexer es a harom jelado. A szamlalas ujraindul -> a referencia elvesz.
bool i2cScan() {
  tcaAddr = 0;
  for (uint8_t a = 0x70; a <= 0x77; a++) if (i2cPresent(a)) { tcaAddr = a; break; }
  bool ok = tcaAddr != 0;
  for (int k = 0; k < 3; k++) {
    encPresent[k] = tcaAddr && tcaSelect(k) && i2cPresent(AS5600_ADDR);
    int r = 0;
    if (encPresent[k] && encRaw(k, r)) encLast[k] = r; else ok = false;
    encAcc[k] = 0; encRejRun[k] = encIoRun[k] = 0; homed[k] = false; posOfs[k] = 0;
  }
  LOGF("I2C: TCA9548A %s, jeladok J1:%d J2:%d J3:%d\n", tcaAddr ? "OK" : "NINCS", encPresent[0], encPresent[1], encPresent[2]);
  return ok;
}
// Egy jelado kiolvasasa es fordulatszamlalasa. 1 = rendben, 0 = elvetett minta, -1 = I2C-hiba
int encService(int k) {
  int r;
  if (!encRaw(k, r)) { encIoRun[k]++; if (encIoTot[k] < 65535) encIoTot[k]++; return -1; }
  encIoRun[k] = 0;
  int d = r - encLast[k];
  if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;      // a 0/4095 atmenet kezelese
  if (abs(d) > ENC_MAXD) { encRejRun[k]++; if (encRejTot[k] < 65535) encRejTot[k]++; return 0; }   // fizikailag lehetetlen ugras
  encAcc[k] += d; encLast[k] = r; encRejRun[k] = 0;
  return 1;
}
// INA219: utemenkent legfeljebb egy regiszter (felvaltva a 3 aram es a VM)
// v1.2a: a magnes allapota (0,5 s-onkent egy jelado). AS5600 adatlap: STATUS 0x0B (bit5 MD = van magnes,
// bit4 ML = tul gyenge, bit3 MH = tul eros), AGC 0x1A (3,3 V-on 0..128; a 128 = a lehetseges legnagyobb
// erosites, vagyis gyenge ter; a kozepe, kb. 64 a jo).
bool as5600Reg(int k, uint8_t reg, uint8_t &v) {
  if (!encPresent[k] || !tcaSelect(k)) return false;
  Wire.beginTransmission(AS5600_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600_ADDR, 1) != 1) return false;
  v = Wire.read(); return true;
}
void magService(int i) {            // i = 0..5: felvaltva STATUS es AGC, egyszerre csak egy regiszter (rovid utem)
  const int k = i / 2; uint8_t v;
  if (i & 1) { if (as5600Reg(k, 0x1A, v)) encAgc[k] = v; } else if (as5600Reg(k, 0x0B, v)) encMag[k] = v;
}

void inaService() {
  static int i = 0;
  const int k = i % 3; const bool bus = (i >= 3);
  i = (i + 1) % 4;                                             // 0,1,2: sont J1-J3; 3: buszfeszultseg (J1)
  const uint8_t a = INA_ADDR[bus ? 0 : k];
  Wire.beginTransmission(a); Wire.write(bus ? 0x02 : 0x01);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((int)a, 2) != 2) return;
  const uint16_t w = ((uint16_t)Wire.read() << 8) | Wire.read();
  if (bus) vmDeciV = (uint16_t)lroundf((w >> 3) * 0.04f);      // LSB 4 mV -> 0,1 V
  else {
    const float ush = (int16_t)w * 0.01f - INA_OFS_MV_PER_V * vmDeciV * 0.1f;   // mV, korrigalva
    curMa[k] = (int16_t)constrain(lroundf(ush / 0.1f), -32000L, 32000L);        // 0,1 ohmos sont
  }
}

// =====================================================================
//  7. Bemenetek
// =====================================================================
uint8_t inRaw() {
  uint8_t m = 0;
  for (int k = 0; k < 3; k++) if (digitalRead(LIM_PIN[k]) != LOW) m |= (1 << k);   // NC: nincs 24 V = AKTIV
  if (digitalRead(PIN_SAFETY_OK) == LOW) m |= 0x08;
  if (digitalRead(PIN_ENABLE_IN) == LOW) m |= 0x10;
  return m;
}
uint8_t inSample() {                                 // szures: IN_DEB egymas utani eltero minta kell
  const uint8_t raw = inRaw();
  for (int i = 0; i < 5; i++) {
    if (((raw ^ inDb) >> i) & 1) { if (++inCnt[i] >= IN_DEB) { inDb ^= (1 << i); inCnt[i] = 0; } }
    else inCnt[i] = 0;
  }
  return raw;
}

// =====================================================================
//  8. Szoftveres korlat
// =====================================================================
// A p szog ennyivel van a megengedett tartomanyon kivul (0 = belul); a J2/J3-nal a konyokszog is.
float outDist(int k, float p) {
  float od = (p < J_MIN[k]) ? J_MIN[k] - p : (p > J_MAX[k]) ? p - J_MAX[k] : 0.0f;
  if ((k == 1 || k == 2) && homed[1] && homed[2]) {
    const float s = p + jointPos(k == 1 ? 2 : 1);
    const float os = (s < SUM23_MIN) ? SUM23_MIN - s : (s > SUM23_MAX) ? s - SUM23_MAX : 0.0f;
    if (os > od) od = os;
  }
  return od;
}
bool targetValid(const float t[3]) {
  for (int k = 0; k < 3; k++) if (t[k] < J_MIN[k] || t[k] > J_MAX[k]) return false;
  const float s = t[1] + t[2];
  return s >= SUM23_MIN && s <= SUM23_MAX;
}

// =====================================================================
//  9. Hajtas: segedfuggvenyek
// =====================================================================
void leadZero(int k) { stepRef[k] = stepCnt[k]; rawRef[k] = rawPos(k); slipRef[k] = 0; }
float leadOf(int k)  { return (stepCnt[k] - stepRef[k]) / USTEP_PER_DEG - (rawPos(k) - rawRef[k]) - slipRef[k]; }

// Mindent megallit es a jelenlegi helyzetet teszi cella (tartas)
void holdHere() {
  for (int k = 0; k < 3; k++) {
    vel[k] = 0; setVel(k, 0); tgt[k] = jointPos(k);
    e0[k] = 0; slips[k] = 0; out0[k] = homed[k] ? outDist(k, tgt[k]) : 0; leadZero(k);
    vmaxK[k] = HOME_V1; accK[k] = ACC_DEG;
  }
  mo = MO_HOLD; inPosCnt = 0;
}
void driveOff() {
  digitalWrite(PIN_DRV_EN, HIGH);
  for (int k = 0; k < 3; k++) { vel[k] = 0; setVel(k, 0); }
  // v1.2d: a DIR is alacsony, hogy VM nelkul ne alljon magas logikai szint a vegfok bemenetein (a STEP mar alacsony)
  stepDirPinsLow();
  drive = D_OFF; mo = MO_HOLD; offPending = false; moveDone = false;
}
// Hiba: az elso hiba reteszelodik; 'how' mondja meg, hogyan all meg a robot
void setFault(uint16_t code, int axis, Stop how) {
  if (fault) {
    // v1.2e (2026-11-16-i hiba): mar van reteszelt hiba. A hibakod marad (az elso az ok), de a megallitast
    // MINDIG vegre kell hajtani. Korabban itt csak "return" volt: egy 5-os hiba utan a veszleallitas (10) nem
    // kapcsolta ki a vegfokokat, a megszaladas-figyeles pedig a sebesseget sem nullazta -> a PNOZ nyugtazasakor
    // (VM vissza, a TMC gyari beallitasokkal) a robot parancs nelkul elindult.
    if (drive == D_OFF) return;
    switch (how) {
      case STOP_OFF:      driveOff(); LOGF("Tovabbi hiba %u -> vegfokok KI\n", code); break;
      case STOP_RAMP_OFF: if (mo == MO_HOLD) { driveOff(); LOGF("Tovabbi hiba %u -> vegfokok KI\n", code); }
                          else { mo = MO_STOP; offPending = true; } break;
      case STOP_NOW:      holdHere(); break;
      default:            if (mo != MO_HOLD) mo = MO_STOP; break;
    }
    return;
  }
  fault = code; faultAxis = axis + 1;
  LOGF("HIBA %u%s: %s\n", code, axis >= 0 ? (axis == 0 ? " (J1)" : axis == 1 ? " (J2)" : " (J3)") : "", ERR_TXT[code]);
  moveDone = false;
  if (drive == D_OFF) return;
  if (how == STOP_OFF)  { driveOff(); return; }
  if (how == STOP_NOW)  { holdHere(); return; }
  mo = MO_STOP; offPending = (how == STOP_RAMP_OFF);            // fekezes a = 100 fok/s2-tel
}
// Vegfokok bekapcsolasa: TMC-beallitas, majd a mert helyzet tartasa (a kar nem ugrik a regi celra)
void driveStart() {
  const int bad = tmcSetup();
  if (bad) { setFault(ERR_TMC, bad - 1, STOP_OFF); return; }
  for (int k = 0; k < 3; k++) encService(k);
  digitalWrite(PIN_DRV_EN, LOW);
  drive = D_ON; holdHere();
  LOGF("Vegfokok BE - a mert helyzet tartasa\n");
}

// Egy tengely zart hurku szabalyozasa (egy utem). stopping: a sebessegparancs 0 (fekezes).
void ctlAxis(int k, bool stopping) {
  const float e = tgt[k] - jointPos(k);
  // lepesvesztes: a kiadott lepesek es a jelado kulonbsege (terhelesi szog) > 2,5 teljes lepes
  const float lead = leadOf(k);
  if (lead > 2.5f * FS_DEG)       { slips[k]++; slipRef[k] += 4.0f * FS_DEG; }
  else if (lead < -2.5f * FS_DEG) { slips[k]++; slipRef[k] -= 4.0f * FS_DEG; }
  if (!stopping) {                       // fekezes kozben a (mar ervenytelen) celhoz nem viszonyitunk
    if (slips[k] > MAX_SLIPS)            { setFault(ERR_STALL, k, STOP_NOW); return; }
    if (fabsf(e) > e0[k] + RUNAWAY_DEG)  { setFault(ERR_RUNAWAY, k, STOP_NOW); return; }
  }

  float vcmd = 0;
  if (!stopping && fabsf(e) >= DEADBAND) {
    vcmd = KP * e;                                             // P-szabalyozo
    const float vb = sqrtf(2.0f * accK[k] * fabsf(e));         // fekut-korlat: meg meg tudjon allni
    if (fabsf(vcmd) > vb) vcmd = (e > 0) ? vb : -vb;
    vcmd = constrain(vcmd, -vmaxK[k], vmaxK[k]);
  }
  const float dv = (stopping ? ACC_DEG : accK[k]) * CTRL_DT;        // gyorsulaskorlat
  if (vcmd > vel[k] + dv) vel[k] += dv; else if (vcmd < vel[k] - dv) vel[k] -= dv; else vel[k] = vcmd;
  setVel(k, vel[k]);
}

// Uj mozgas: a sebessegek es gyorsulasok az utak aranyaban -> a tengelyek egyszerre ernek celba,
// es a (theta2, theta3) palya egyenes szakasz, igy ervenyes kezdo- es vegpont kozott a konyokszog is ervenyes.
void startMove(const float t[3], float v100) {
  float d[3], dmax = 0;
  for (int k = 0; k < 3; k++) { d[k] = fabsf(t[k] - jointPos(k)); if (d[k] > dmax) dmax = d[k]; }
  for (int k = 0; k < 3; k++) {
    const float f = (dmax > 0.01f) ? d[k] / dmax : 1.0f;
    vmaxK[k] = fmaxf(v100 * f, fminf(v100, 1.0f));             // a nagyon rovid utakhoz also korlat
    accK[k]  = fmaxf(ACC_DEG * f, 20.0f);
    tgt[k] = t[k]; e0[k] = d[k]; slips[k] = 0; out0[k] = outDist(k, jointPos(k));
  }
  mo = MO_MOVE; moveDone = false; inPosCnt = 0; moveTicks = 0;
  moveTimeout = (long)((dmax / v100 + v100 / ACC_DEG + 10.0f) / CTRL_DT);
}

// =====================================================================
//  10. Referenciafelvetel (allapotgep, utemenkent egy lepes)
// =====================================================================
// Tengelyenkent: [ha a kapcsolo aktiv: elengedes + hatralepes] -> kereses 5 fok/s -> elengedes ->
// hatralepes 2 fok -> lassu kozelites 0,5 fok/s (EZ a referencia) -> parkolas.
// Bekapcsolas utani elso alkalommal a teljes menet ketszer fut, es a masodik ad referenciat
// (a roboton merve az elso felvetel 0,1-0,4 fokkal elter, az ismetlesek <= 0,02 fokkal).
void seekStart(HStage st, int dir, float v, float maxTravel, Want want) {
  hStage = st; hDir = dir; hV = v; hMax = maxTravel; hWant = want;
  hStep0 = stepCnt[hk]; hPend = false; hDwell = TICKS(30);     // 30 ms szunet a szakaszok kozott
  vel[hk] = 0; setVel(hk, 0); leadZero(hk);
}
void homeAxisStart() {
  hk = HOME_ORDER[hIdx]; hPass = 1; hPasses = homed[hk] ? 1 : 2;
  homed[hk] = false;
  LOGF("Referencia J%d (%d menet)\n", hk + 1, hPasses);
  if (inDb & (1 << hk)) seekStart(HS_FREE, -LIM_DIR[hk], HOME_VB, 10.0f, W_RELEASE);
  else                  seekStart(HS_SEEK,  LIM_DIR[hk], HOME_V1, HOME_MAXTRAVEL[hk], W_ACTIVE);
}
// Ha a J2 es a J3 szoge mar ismert, elobb (egyutt, egyenes palyan) a parkolasi helyzetbe mennek:
// kulonben a J2 a 113,9 fokos kapcsolo fele emelkedve theta3 > 36 foknal atlepne a konyokszog-korlatot.
// Bekapcsolas utan (ismeretlen szogek) ezt nem tudjuk ellenorizni: az elso HOME elott az alkar
// legyen kozel vizszintes (theta3 < 30 fok) - ugyanaz a feltetel, mint a hajtastesztben.
void homeStart() {
  hIdx = 0; hk = -1;
  if (homed[1] && homed[2]) {
    const float t[3] = {jointPos(0), PARK_DEG[1], PARK_DEG[2]};
    startMove(t, 10.0f);
    mo = MO_HOME; hStage = HS_PRE;
  } else { mo = MO_HOME; moveDone = false; homeAxisStart(); }
}

void homeTick(uint8_t raw) {
  const int k = hk, d = LIM_DIR[k]; const uint8_t me = 1 << k;
  if (hStage == HS_PARK) {                                     // zart hurokban a parkolasi helyzetre
    ctlAxis(k, false);
    if (fault) return;
    if (fabsf(tgt[k] - jointPos(k)) <= INPOS_TOL && vel[k] == 0) inPosCnt++; else inPosCnt = 0;
    if (++hParkTicks > (long)(30.0f / CTRL_DT)) { setFault(ERR_HOME_FAIL, k, STOP_NOW); return; }
    if (inPosCnt < INPOS_TICKS) return;
    if (hPass < hPasses) { hPass++; seekStart(HS_SEEK, d, HOME_V1, HOME_MAXTRAVEL[k], W_ACTIVE); return; }
    homed[k] = true; out0[k] = 0;
    LOGF("  J%d kesz: %.2f fok\n", k + 1, jointPos(k));
    if (++hIdx < 3) { homeAxisStart(); return; }
    LOGF("Referenciafelvetel KESZ\n");
    holdHere(); moveDone = true;
    return;
  }
  if (hDwell > 0) { hDwell--; return; }

  // --- nyilt hurku kereses allando sebesseggel ---
  if (fabsf(leadOf(k)) > 2.5f * FS_DEG) { setFault(ERR_STALL, k, STOP_NOW); return; }   // utkozo / akadaly
  bool ev = false;
  if (hWant == W_ACTIVE) {             // a kapcsolasi pont az ELSO aktiv nyers minta helye
    if (raw & me) { if (!hPend) { hPend = true; hPendAcc = encAcc[k]; } } else if (!(inDb & me)) hPend = false;
    ev = inDb & me;
  } else if (hWant == W_RELEASE) {
    if (!(raw & me)) { if (!hPend) { hPend = true; hPendAcc = encAcc[k]; } } else if (inDb & me) hPend = false;
    ev = !(inDb & me);
  }
  const float travel = fabsf((float)(stepCnt[k] - hStep0)) / USTEP_PER_DEG;
  if (!ev && travel >= hMax) {
    if (hWant != W_NONE) { setFault(ERR_HOME_FAIL, k, STOP_NOW); return; }   // nem talalta / nem enged el
    ev = true;
  }
  if (!ev) {
    const float vcmd = hDir * hV, dv = ACC_DEG * CTRL_DT;
    if (vcmd > vel[k] + dv) vel[k] += dv; else if (vcmd < vel[k] - dv) vel[k] -= dv; else vel[k] = vcmd;
    setVel(k, vel[k]);
    return;
  }
  hEvRaw = encSign[k] * (hPend ? hPendAcc : encAcc[k]) / CNT_PER_DEG;
  switch (hStage) {
    case HS_FREE:     seekStart(HS_FREEBACK, -d, HOME_VB, HOME_BACK, W_NONE); break;
    case HS_FREEBACK: seekStart(HS_SEEK, d, HOME_V1, HOME_MAXTRAVEL[k], W_ACTIVE); break;
    case HS_SEEK:     seekStart(HS_REL, -d, HOME_VB, 10.0f, W_RELEASE); break;
    case HS_REL:      seekStart(HS_BACK, -d, HOME_VB, HOME_BACK, W_NONE); break;
    case HS_BACK:     seekStart(HS_LATCH, d, HOME_V2, HOME_BACK + 5.0f, W_ACTIVE); break;
    case HS_LATCH: {
      const float newOfs = HOME_DEG[k] - hEvRaw;               // a kapcsolasi pontban a szog = HOME_DEG
      if (hPass > 1) LOGF("  J%d: elteres az elso menettol %+.3f fok\n", k + 1, newOfs - posOfs[k]);
      posOfs[k] = newOfs;
      vel[k] = 0; setVel(k, 0); leadZero(k);
      tgt[k] = PARK_DEG[k]; vmaxK[k] = HOME_V1; accK[k] = ACC_DEG;
      e0[k] = fabsf(tgt[k] - jointPos(k)); slips[k] = 0;
      hStage = HS_PARK; hParkTicks = 0; inPosCnt = 0;
      break;
    }
    default: break;
  }
}

// =====================================================================
//  11. A hajtas egy uteme (3 ms-onkent, v1.2g)
// =====================================================================
void motionTick() {
  const uint32_t c0 = micros();
  static uint32_t tickNo = 0; tickNo++;

  // (1) parancsok atvetele a kommunikacios feladattol
  CmdIn in;
  SH_LOCK(); in = shIn; shIn.evReset = shIn.evHome = shIn.evPark = false; SH_UNLOCK();
  const bool cmdEn = in.cmd & CMD_ENABLE;

  // (2) bemenetek
  const uint8_t prevIn = inDb;
  const uint8_t raw = inSample();
  const uint8_t rise = (inDb & ~prevIn) & 0x07;
  const bool safetyOk = inDb & 0x08;
  const bool enIn = !USE_ENABLE_IN || (inDb & 0x10);

  // (3) jeladok (mindharom, minden utemben - nyugalomban is, mert a referencia ebbol szamol)
  const uint32_t e0us = micros();
  for (int k = 0; k < 3; k++) encService(k);
  { const uint32_t d = micros() - e0us; if (d > encMax) encMax = d; }               // v1.2d: idomeres
  for (int k = 0; k < 3; k++) {
    if (encRejRun[k] >= ENC_MAXREJ) {                          // tartos ugras: uj alap, a referencia elveszett
      int r; if (encRaw(k, r)) encLast[k] = r;
      encRejRun[k] = 0; homed[k] = false;
      if (!fault) LOGF("  J%d jelado: %d egymas utani minta > %d szamlalo/utem ugrassal (zaj / gyenge magnes?)\n", k + 1, ENC_MAXREJ, ENC_MAXD);
      setFault(ERR_ENCODER, k, STOP_NOW);
    }
    if (encIoRun[k] == ENC_MAXREJ) {
      if (!fault) LOGF("  J%d jelado: %d egymas utani I2C-hiba (kabel / csatlakozo?)\n", k + 1, ENC_MAXREJ);
      setFault(ERR_ENCODER, k, STOP_NOW);
    }
    if (encIoRun[k] == TICKS(500)) homed[k] = false;           // 0,5 s-ig vak volt: a szog mar nem megbizhato
  }

  // (4) hiba nyugtazasa (RESET felfuto el)
  if (in.evReset && fault) {
    LOGF("Hiba nyugtazva (RESET), volt: %u\n", fault);
    fault = ERR_NONE; faultAxis = 0;
    if (!tcaAddr || !encPresent[0] || !encPresent[1] || !encPresent[2]) i2cScan();
    if (drive == D_ON) holdHere();
  }

  // (5) az elso PLC-iras sorszamat csak atvesszuk: ujraindulas utan ne induljon regi parancs
  if (in.commSeen && !seqInit) { ackSeq = in.seq; seqInit = true; }

  // (6) allapotfuggetlen hibak
  if (in.commSeen && !in.commOk) setFault(ERR_COMM_TIMEOUT, -1, STOP_RAMP);
  if (!tcaAddr || !encPresent[0] || !encPresent[1] || !encPresent[2]) setFault(ERR_ENCODER, -1, STOP_OFF);

  // (7) vegfokok: be / ki
  if (safetyOk && vmDeciV >= VM_MIN_DECIV) { if (vmOkTicks < VM_STABLE_TICK) vmOkTicks++; } else vmOkTicks = 0;   // v1.2d
  if (drive == D_OFF) {
    if (cmdEn && in.commOk && safetyOk && enIn && !fault && vmOkTicks >= VM_STABLE_TICK) driveStart();
  } else {
    if (!safetyOk)   setFault(ERR_SAFETY, -1, STOP_RAMP_OFF);     // veszleallitas: 0,5 s mulva a VM is megszunik
    else if (vmDeciV < VM_LOST_DECIV) {                         // v1.2e: a VM a SAFETY_OK nelkul is figyelve
      if (!fault) LOGF("  VM = %u.%u V -> a vegfokok beallitasa elveszhet\n", vmDeciV / 10, vmDeciV % 10);
      setFault(ERR_SAFETY, -1, STOP_OFF);
    }
    else if (!enIn)  setFault(ERR_ENABLE_IN, -1, STOP_RAMP_OFF);
    else if (!cmdEn && in.commOk && mo != MO_STOP) {           // a PLC elvette az engedelyezest
      mo = MO_STOP; offPending = true; moveDone = false;
    }
  }

  // (8) mozgas
  if (drive == D_ON) {
    // vegallaskapcsolok: barmelyik bekapcsolasa hiba (kiveve a referenciat kereso tengely sajat kapcsoloja)
    for (int b = 0; b < 3; b++) {
      const bool homingThis = (mo == MO_HOME && b == hk);
      if (homingThis) continue;
      if (rise & (1 << b)) setFault(ERR_LIMIT_SWITCH, b, STOP_NOW);
      else if ((inDb & (1 << b)) && vel[b] * LIM_DIR[b] > 1.0f) setFault(ERR_LIMIT_SWITCH, b, STOP_NOW);
    }
    // szoftveres korlat a mert szogre (csak a referenciaval rendelkezo tengelyekre; a referenciat
    // eppen kereso tengely homed[] jelzoje a menet vegeig hamis, igy ra nem vonatkozik)
    for (int k = 0; k < 3; k++)
      if (homed[k] && outDist(k, jointPos(k)) > fmaxf(LIM_TOL, out0[k] + LIM_TOL)) setFault(ERR_SOFT_LIMIT, k, STOP_NOW);

    // uj parancsok (csak nyugalomban vagy mozgas kozben, hiba nelkul)
    if (!fault && cmdEn && in.evHome && mo == MO_HOLD) homeStart();
    // v1.2g: PARK - a parkolasi helyzetbe, a SPEED szerinti sebesseggel (a (theta2, theta3) palya egyenes, ervenyes
    //        kezdo- es vegpont kozott a konyokszog is ervenyes). Referencia kell; IN_POS jelzi a beerkezest.
    if (!fault && cmdEn && in.evPark && (mo == MO_HOLD || mo == MO_MOVE)) {
      int sp = in.speed; if (sp <= 0 || sp > 100) sp = 50;
      if (!allHomed()) setFault(ERR_NOT_HOMED, -1, STOP_NOW);
      else { LOGF("PARK: a parkolasi helyzetbe\n"); startMove(PARK_DEG, VMAX_100 * sp / 100.0f); }
    }
    if (in.seq != ackSeq && seqInit) {
      if (!fault && cmdEn && (mo == MO_HOLD || mo == MO_MOVE)) {
        const float t[3] = {in.tgt[0] * 0.01f, in.tgt[1] * 0.01f, in.tgt[2] * 0.01f};
        int sp = in.speed; if (sp <= 0 || sp > 100) sp = 50;
        if (!allHomed())          setFault(ERR_NOT_HOMED, -1, STOP_NOW);
        else if (!targetValid(t)) setFault(ERR_TARGET_RANGE, -1, STOP_NOW);
        else startMove(t, VMAX_100 * sp / 100.0f);
      }
      ackSeq = in.seq;        // a nyugta ugyanabban az utemben megy ki, mint az uj allapot (MOVING / FAULT)
    }

    switch (mo) {
      case MO_HOME:
        for (int k = 0; k < 3; k++) if (k != hk) ctlAxis(k, false);   // a tobbi tengely tart
        if (mo != MO_HOME) break;                                      // kozben hiba tortent
        if (hStage == HS_PRE) {                                        // elomozgas a parkolasi helyzetbe
          bool in_pos = true;
          for (int k = 0; k < 3; k++) if (fabsf(tgt[k] - jointPos(k)) > INPOS_TOL || vel[k] != 0) in_pos = false;
          inPosCnt = in_pos ? inPosCnt + 1 : 0;
          if (inPosCnt >= INPOS_TICKS) homeAxisStart();
          else if (++moveTicks > moveTimeout) setFault(ERR_HOME_FAIL, -1, STOP_NOW);
        } else homeTick(raw);
        break;
      case MO_MOVE: {
        bool in_pos = true;
        for (int k = 0; k < 3; k++) {
          ctlAxis(k, false);
          if (fabsf(tgt[k] - jointPos(k)) > INPOS_TOL || vel[k] != 0) in_pos = false;
        }
        if (mo != MO_MOVE) break;                                      // kozben hiba tortent
        inPosCnt = in_pos ? inPosCnt + 1 : 0;
        if (inPosCnt >= INPOS_TICKS) { mo = MO_HOLD; moveDone = true; }
        else if (++moveTicks > moveTimeout) setFault(ERR_MOVE_TIMEOUT, -1, STOP_NOW);
        break;
      }
      case MO_STOP: {
        bool stopped = true;
        for (int k = 0; k < 3; k++) { ctlAxis(k, true); if (vel[k] != 0) stopped = false; }
        if (mo == MO_STOP && stopped) { const bool off = offPending; holdHere(); if (off) { driveOff(); LOGF("Vegfokok KI\n"); } }
        break;
      }
      default:   // MO_HOLD: a cel tartasa
        for (int k = 0; k < 3; k++) ctlAxis(k, false);
        break;
    }
  }

  // (9) diagnosztika: 50 ms-onkent egy INA219-regiszter, 0,25 s-onkent egy AS5600-regiszter (magnes-allapot)
  if ((tickNo % TICKS(50)) == 0) inaService();
  if ((tickNo % TICKS(250)) == (uint32_t)TICKS(120)) magService((tickNo / TICKS(250)) % 6);

  // (10) hibakimenet a PLC fele es allapot a kommunikacios feladatnak
  digitalWrite(PIN_DRIVE_FAULT, fault ? LOW : HIGH);
  uint16_t st = 0;
  if (drive == D_ON && !fault) st |= ST_READY;
  if (mo != MO_HOLD)           st |= ST_MOVING;
  if (fault)                   st |= ST_FAULT;
  if (allHomed())              st |= ST_HOMED;
  if (mo == MO_HOME)           st |= ST_HOMING;
  bool inPos = moveDone && mo == MO_HOLD && drive == D_ON;
  for (int k = 0; k < 3 && inPos; k++) if (fabsf(tgt[k] - jointPos(k)) > 1.5f * INPOS_TOL) inPos = false;
  if (inPos) st |= ST_IN_POS;

  const uint32_t c1 = micros() - c0;
  if (c1 > ctlMax) ctlMax = c1;
  if ((tickNo % TICKS(1000)) == 0) { ctlMaxHold = ctlMax; ctlMax = 0; encMaxHold = encMax; encMax = 0; }

  StatOut o;
  o.status = st; o.ackSeq = ackSeq; o.error = fault; o.errAxis = faultAxis;
  o.inputs = ((~inDb) & 0x07) | (inDb & 0x18);                  // a PLC fele: bit = 1, ha a bemeneten 24 V van
  o.ctlUs = (uint16_t)min(ctlMaxHold, (uint32_t)65535);
  o.homedBits = homed[0] | (homed[1] << 1) | (homed[2] << 2);
  o.slips = slips[0] + slips[1] + slips[2]; o.vm = vmDeciV;
  o.encUs = (uint16_t)min(encMaxHold, (uint32_t)65535);
  for (int k = 0; k < 3; k++) {
    o.act[k] = (int16_t)constrain(lroundf(jointPos(k) * 100.0f), -32000L, 32000L);
    o.cur[k] = curMa[k];
  }
  for (int k = 0; k < 3; k++) { o.encIo[k] = encIoTot[k]; o.encRej[k] = encRejTot[k]; o.agc[k] = encAgc[k]; o.mag[k] = encMag[k]; }
  SH_LOCK(); shOut = o; SH_UNLOCK();

  // (11) TMC-felugyelet nyugalomban, masodpercenkent egy tengely (~2 ms, ezert az idomeres utan):
  //      VM-kieses utan a vegfok ujraindul es a beallitasa (aram, mikrolepes) elvesz -> 9-es hiba, vegfokok KI
  if (drive == D_ON && mo == MO_HOLD && (tickNo % TICKS(1000)) == (uint32_t)TICKS(500)) {
    const int k = (tickNo / TICKS(1000)) % 3;
    if (!tmcHealthy(k)) setFault(ERR_TMC, k, STOP_OFF);
  }
}

void motionInit() {
  TMC.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(20);
  inDb = inRaw();
  i2cScan();
  for (int k = 0; k < 3; k++) tgt[k] = 0;
  // A megszakitas azon a magon fut, amelyik beallitja -> ezt a motionTask (1-es mag) hivja
  stepTimer = timerBegin(1000000);                              // 1 MHz-es alaporajel
  timerAttachInterrupt(stepTimer, &stepIsr);
  timerAlarm(stepTimer, 1000000 / STEP_ISR_HZ, true, 0);        // 40 us-onkent, ismetlodve
}

void motionTask(void *) {
  motionInit();
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    motionTick();
    if (xTaskGetTickCount() - last > pdMS_TO_TICKS(10)) last = xTaskGetTickCount();   // hosszu muvelet (TMC) utan nem potol
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_US / 1000));
  }
}

// =====================================================================
//  12. DS18B20 homerok - sajat, minimalis 1-Wire (commTask, 0-s mag)
// =====================================================================
// Egy bit ~70 us, ennyi idore tiltjuk a megszakitasokat a 0-s magon (a lepeskiadas az 1-es magon fut).
portMUX_TYPE owMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t owRom[3][8]; int owN = 0;
int16_t tempDeci[3] = {-32768, -32768, -32768};

bool owReset() {
  digitalWrite(PIN_ONEWIRE, LOW); delayMicroseconds(480);
  portENTER_CRITICAL(&owMux);
  digitalWrite(PIN_ONEWIRE, HIGH); delayMicroseconds(70);
  const bool present = digitalRead(PIN_ONEWIRE) == LOW;
  portEXIT_CRITICAL(&owMux);
  delayMicroseconds(410);
  return present;
}
void owWriteBit(bool b) {
  portENTER_CRITICAL(&owMux);
  digitalWrite(PIN_ONEWIRE, LOW); delayMicroseconds(b ? 6 : 60);
  digitalWrite(PIN_ONEWIRE, HIGH); delayMicroseconds(b ? 64 : 10);
  portEXIT_CRITICAL(&owMux);
}
bool owReadBit() {
  portENTER_CRITICAL(&owMux);
  digitalWrite(PIN_ONEWIRE, LOW); delayMicroseconds(3);
  digitalWrite(PIN_ONEWIRE, HIGH); delayMicroseconds(9);
  const bool b = digitalRead(PIN_ONEWIRE) == HIGH;
  portEXIT_CRITICAL(&owMux);
  delayMicroseconds(55);
  return b;
}
void    owWrite(uint8_t v) { for (int i = 0; i < 8; i++) owWriteBit((v >> i) & 1); }
uint8_t owRead()           { uint8_t v = 0; for (int i = 0; i < 8; i++) if (owReadBit()) v |= (1 << i); return v; }
uint8_t owCrc(const uint8_t *d, int n) {                       // Dallas CRC8 (x^8 + x^5 + x^4 + 1)
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) { uint8_t b = d[i];
    for (int j = 0; j < 8; j++) { const uint8_t mix = (crc ^ b) & 1; crc >>= 1; if (mix) crc ^= 0x8C; b >>= 1; } }
  return crc;
}
// A buszon levo eszkozok 64 bites azonositoinak felderitese (Maxim AN187 szerinti kereses), legfeljebb 3
void owSearch() {
  owN = 0; int lastDisc = 0; uint8_t rom[8] = {0};
  for (int dev = 0; dev < 3; dev++) {
    if (!owReset()) return;
    owWrite(0xF0);                                             // SEARCH ROM
    int disc = 0;
    for (int bit = 1; bit <= 64; bit++) {
      const bool b = owReadBit(), c = owReadBit();             // a bit es a komplemense
      if (b && c) return;                                      // senki sem valaszolt
      bool dir;
      if (b != c) dir = b;                                     // mindenki ugyanazt mondja
      else {                                                   // utkozes: elagazas
        if (bit < lastDisc) dir = (rom[(bit - 1) / 8] >> ((bit - 1) % 8)) & 1;
        else dir = (bit == lastDisc);
        if (!dir) disc = bit;
      }
      if (dir) rom[(bit - 1) / 8] |= (1 << ((bit - 1) % 8)); else rom[(bit - 1) / 8] &= ~(1 << ((bit - 1) % 8));
      owWriteBit(dir);
    }
    if (owCrc(rom, 7) == rom[7] && rom[0] == 0x28) { memcpy(owRom[owN], rom, 8); owN++; }   // 0x28 = DS18B20
    lastDisc = disc;
    if (!lastDisc) return;
  }
}
// Masodpercenkent: egy szenzor kiolvasasa (az 1 s-mal korabban inditott meresbol), majd uj meres inditasa.
// Egy meres 12 biten legfeljebb 750 ms (adatlap) - ezert nem varjuk ki, hanem kesobb olvassuk.
void tempService() {
  static int i = 0; static bool started = false;
  if (!owN) { owSearch(); if (owN) { Serial.printf("DS18B20: %d db\n", owN); } else return; }
  if (started && owReset()) {
    uint8_t sp[9];
    owWrite(0x55); for (int b = 0; b < 8; b++) owWrite(owRom[i][b]);   // MATCH ROM
    owWrite(0xBE); for (int b = 0; b < 9; b++) sp[b] = owRead();       // READ SCRATCHPAD
    if (owCrc(sp, 8) == sp[8]) tempDeci[i] = (int16_t)(((int16_t)((sp[1] << 8) | sp[0])) * 10 / 16);
    i = (i + 1) % owN;
  }
  if (owReset()) { owWrite(0xCC); owWrite(0x44); started = true; }     // SKIP ROM + CONVERT T (mind egyszerre)
}

// =====================================================================
//  13. Modbus TCP szerver (commTask, 0-s mag)
// =====================================================================
uint16_t reg[REG_COUNT];
NetworkServer server(MODBUS_PORT);
NetworkClient client;
uint8_t rxBuf[260]; size_t rxLen = 0;
uint8_t txBuf[260];
bool     ethUp = false, commSeen = false;
uint32_t lastPlcWrite = 0, frameCount = 0;
uint16_t lastCmd = 0;

void onEvent(arduino_event_id_t event) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:        Serial.println("ETH: elindult"); ETH.setHostname("robot-esp32"); break;
    case ARDUINO_EVENT_ETH_CONNECTED:    Serial.println("ETH: link FEL"); break;
    case ARDUINO_EVENT_ETH_GOT_IP:       Serial.print("ETH: IP = "); Serial.println(ETH.localIP()); ethUp = true; break;
    case ARDUINO_EVENT_ETH_DISCONNECTED: Serial.println("ETH: link LE"); ethUp = false; break;
    default: break;
  }
}
static inline uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] << 8) | p[1]; }
static inline void     put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
size_t buildException(uint8_t fc, uint8_t code) { txBuf[7] = fc | 0x80; txBuf[8] = code; return 2; }

bool commOkNow() { return client && client.connected() && commSeen && millis() - lastPlcWrite < COMM_TIMEOUT_MS; }

// A PLC irt: a parancsok atadasa a hajtasnak (a RESET es a HOME felfuto elet itt fogjuk meg)
void onPlcWrite() {
  lastPlcWrite = millis(); commSeen = true;
  const uint16_t cmd = reg[REG_CMD], edge = cmd & ~lastCmd;
  lastCmd = cmd;
  SH_LOCK();
  shIn.cmd = cmd; shIn.seq = reg[REG_SEQ]; shIn.speed = reg[REG_SPEED];
  for (int j = 0; j < 3; j++) shIn.tgt[j] = (int16_t)reg[REG_TGT_J1 + j];
  shIn.commSeen = true; shIn.commOk = true;
  if (edge & CMD_RESET) shIn.evReset = true;
  if (edge & CMD_HOME)  shIn.evHome = true;
  if (edge & CMD_PARK)  shIn.evPark = true;
  SH_UNLOCK();
}
// A hajtas allapota a regiszterekbe (olvasas elott es masodpercenkent)
void pullStatus() {
  StatOut o; SH_LOCK(); o = shOut; SH_UNLOCK();
  reg[REG_STATUS]  = o.status | (commOkNow() ? ST_COMM_OK : 0);
  reg[REG_ACK_SEQ] = o.ackSeq; reg[REG_ERROR] = o.error; reg[REG_ERR_AXIS] = o.errAxis;
  reg[REG_INPUTS]  = o.inputs; reg[REG_CTL_US] = o.ctlUs; reg[REG_HOMED] = o.homedBits;
  reg[REG_SLIPS]   = o.slips;  reg[REG_VM] = o.vm; reg[REG_FW_VER] = 120;
  for (int j = 0; j < 3; j++) {
    reg[REG_ACT_J1 + j]  = (uint16_t)o.act[j];
    reg[REG_CUR_M1 + j]  = (uint16_t)o.cur[j];
    reg[REG_TEMP_M1 + j] = (uint16_t)tempDeci[j];
  }
}

// Egy Modbus TCP keret: [MBAP 7 bajt][funkciokod][adatok]
// MBAP: tranzakcio ID (2) | protokoll ID = 0 (2) | hossz (2) | egysegazonosito (1)
void processFrame(const uint8_t *f, size_t n) {
  if (get16(&f[2]) != 0) return;                     // nem Modbus keret
  const uint8_t fc = f[7];
  size_t pduLen;
  txBuf[0] = f[0]; txBuf[1] = f[1]; txBuf[2] = 0; txBuf[3] = 0; txBuf[6] = f[6];
  switch (fc) {
    case 3: {   // holding regiszterek olvasasa (PLC: MB_MODE 0)
      if (n < 12) { pduLen = buildException(fc, 3); break; }
      const uint16_t start = get16(&f[8]), qty = get16(&f[10]);
      if (qty < 1 || qty > 125)              { pduLen = buildException(fc, 3); break; }
      if ((uint32_t)start + qty > REG_COUNT) { pduLen = buildException(fc, 2); break; }
      pullStatus();
      txBuf[7] = 3; txBuf[8] = qty * 2;
      for (uint16_t i = 0; i < qty; i++) put16(&txBuf[9 + i * 2], reg[start + i]);
      pduLen = 2 + qty * 2;
      break;
    }
    case 6: {   // egy regiszter irasa (teszteszkozokhoz)
      if (n < 12) { pduLen = buildException(fc, 3); break; }
      const uint16_t addr = get16(&f[8]);
      if (addr >= WRITE_LIMIT) { pduLen = buildException(fc, 2); break; }
      reg[addr] = get16(&f[10]);
      onPlcWrite();
      memcpy(&txBuf[7], &f[7], 5);
      pduLen = 5;
      break;
    }
    case 16: {  // tobb regiszter irasa (PLC: MB_MODE 1)
      if (n < 13) { pduLen = buildException(fc, 3); break; }
      const uint16_t start = get16(&f[8]), qty = get16(&f[10]);
      const uint8_t bc = f[12];
      if (qty < 1 || qty > 123 || bc != qty * 2 || n < 13u + bc) { pduLen = buildException(fc, 3); break; }
      if ((uint32_t)start + qty > WRITE_LIMIT) { pduLen = buildException(fc, 2); break; }
      for (uint16_t i = 0; i < qty; i++) reg[start + i] = get16(&f[13 + i * 2]);
      onPlcWrite();
      txBuf[7] = 16; put16(&txBuf[8], start); put16(&txBuf[10], qty);
      pduLen = 5;
      break;
    }
    default: pduLen = buildException(fc, 1); break;  // nem tamogatott funkcio
  }
  put16(&txBuf[4], pduLen + 1);                      // MBAP hossz = egysegazonosito + PDU
  client.write(txBuf, 7 + pduLen);
  frameCount++;
}

void handleModbus() {
  NetworkClient newClient = server.accept();         // a PLC ujracsatlakozasakor a regit lecsereljuk
  if (newClient) {
    if (client) client.stop();
    client = newClient; client.setNoDelay(true); rxLen = 0;
    Serial.print("Modbus kliens csatlakozott: "); Serial.println(client.remoteIP());
  }
  if (!client || !client.connected()) return;
  const int avail = client.available();
  if (avail > 0) {
    const size_t space = sizeof(rxBuf) - rxLen;
    const int got = client.read(&rxBuf[rxLen], min((size_t)avail, space));
    if (got > 0) rxLen += got;
  }
  while (rxLen >= 7) {                               // a bajtokat gyujtjuk, amig egy teljes keret ossze nem all
    const uint16_t len = get16(&rxBuf[4]);
    const size_t frameLen = 6 + len;
    if (len < 2 || frameLen > sizeof(rxBuf)) { client.stop(); rxLen = 0; return; }   // ertelmetlen keret
    if (rxLen < frameLen) break;
    processFrame(rxBuf, frameLen);
    memmove(rxBuf, &rxBuf[frameLen], rxLen - frameLen);
    rxLen -= frameLen;
  }
}

const char *magTxt(uint8_t m) { return !(m & 0x20) ? "NINCS-MAGNES" : (m & 0x10) ? "GYENGE" : (m & 0x08) ? "EROS" : "ok"; }

void commPoll() {
  logDrain();
  handleModbus();
  // PLC-felugyelet: 1 s-ig nincs iras -> a hajtas 1-es hibaval megall (es tart)
  if (commSeen) { const bool ok = commOkNow(); SH_LOCK(); shIn.commOk = ok; SH_UNLOCK(); }
  const uint32_t now = millis();
  static uint32_t hbT = 0, prT = 0;
  if (now - hbT >= 100) { hbT = now; reg[REG_ESP_HB]++; }      // ESP32 eletjel
  if (now - prT >= 1000) {                                     // homerok + allapotsor
    prT = now;
    tempService();
    pullStatus();
    Serial.printf("keret/s:%lu CMD:%04X SEQ:%u/%u cel:[%d %d %d] akt:[%d %d %d] ST:%04X ERR:%u/%u BE:%02X I:[%d %d %d]mA VM:%u T:[%d %d %d] utem:%u us\n",
      (unsigned long)frameCount, reg[REG_CMD], reg[REG_SEQ], reg[REG_ACK_SEQ],
      (int16_t)reg[REG_TGT_J1], (int16_t)reg[REG_TGT_J1 + 1], (int16_t)reg[REG_TGT_J1 + 2],
      (int16_t)reg[REG_ACT_J1], (int16_t)reg[REG_ACT_J1 + 1], (int16_t)reg[REG_ACT_J1 + 2],
      reg[REG_STATUS], reg[REG_ERROR], reg[REG_ERR_AXIS], reg[REG_INPUTS],
      (int16_t)reg[REG_CUR_M1], (int16_t)reg[REG_CUR_M1 + 1], (int16_t)reg[REG_CUR_M1 + 2], reg[REG_VM],
      (int16_t)reg[REG_TEMP_M1], (int16_t)reg[REG_TEMP_M1 + 1], (int16_t)reg[REG_TEMP_M1 + 2], reg[REG_CTL_US]);
    frameCount = 0;
    // v1.2a: jeladodiagnosztika (io = I2C-hiba, ugr = elvetett ugras, osszesen bekapcsolas ota)
    StatOut o; SH_LOCK(); o = shOut; SH_UNLOCK();
    Serial.printf("    jel: J1 io:%u ugr:%u AGC:%u %s | J2 io:%u ugr:%u AGC:%u %s | J3 io:%u ugr:%u AGC:%u %s | jeladok:%u us\n",
      o.encIo[0], o.encRej[0], o.agc[0], magTxt(o.mag[0]), o.encIo[1], o.encRej[1], o.agc[1], magTxt(o.mag[1]),
      o.encIo[2], o.encRej[2], o.agc[2], magTxt(o.mag[2]), o.encUs);
  }
}

void commTask(void *) {
  for (;;) { commPoll(); vTaskDelay(1); }
}

// =====================================================================
//  14. setup / loop
// =====================================================================
void setup() {
  // Kimenetek biztonsagos alapallapotban: vegfokok tiltva, nincs lepes, a PLC fele "hiba"
  pinMode(PIN_DRV_EN, OUTPUT); digitalWrite(PIN_DRV_EN, HIGH);
  for (int k = 0; k < 3; k++) {
    pinMode(STEP_PIN[k], OUTPUT); digitalWrite(STEP_PIN[k], LOW);
    pinMode(DIR_PIN[k], OUTPUT);  digitalWrite(DIR_PIN[k], LOW);
    pinMode(LIM_PIN[k], INPUT);                                 // kulso felhuzo a panelen
  }
  pinMode(PIN_SAFETY_OK, INPUT); pinMode(PIN_ENABLE_IN, INPUT);
  pinMode(PIN_DRIVE_FAULT, OUTPUT); digitalWrite(PIN_DRIVE_FAULT, LOW);
  pinMode(PIN_ONEWIRE, OUTPUT_OPEN_DRAIN); digitalWrite(PIN_ONEWIRE, HIGH);

  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== ESP32 Modbus TCP szerver + hajtas v1.2g ===");
  memset(reg, 0, sizeof(reg));
  memset(&shIn, 0, sizeof(shIn)); memset(&shOut, 0, sizeof(shOut));

  Network.onEvent(onEvent);
  SPI.begin(ETH_SPI_SCK, ETH_SPI_MISO, ETH_SPI_MOSI);
  if (!ETH.begin(ETH_PHY_TYPE, ETH_PHY_ADDR, ETH_PHY_CS, ETH_PHY_IRQ, ETH_PHY_RST, SPI)) {
    Serial.println("HIBA: a W5500 nem indult el");              // a DRIVE_FAULT hibat jelez, a hajtas nem indul
    return;
  }
  ETH.config(ip, gateway, subnet, dns);
  server.begin(); server.setNoDelay(true);
  Serial.println("Modbus szerver figyel a 502-es porton");

  // A hajtas prioritasa (20) a halozati feladatok (lwIP tcpip 18, Ethernet-fogadas 15) folott van: a roboton merve
  // 10-es prioritasnal Ethernet-forgalom mellett az utem 2,05 ms-ra nott (a halozat a hajtas magjan is futott).
  xTaskCreatePinnedToCore(motionTask, "motion", 8192, nullptr, 20, nullptr, 1);   // 1-es mag
  xTaskCreatePinnedToCore(commTask,   "comm",   8192, nullptr,  2, nullptr, 0);   // 0-s mag
}

void loop() { vTaskDelay(1000); }   // minden a ket feladatban tortenik
