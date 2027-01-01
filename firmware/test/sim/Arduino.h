// Nachbildung von XIAO, Lagesensor und Funk fuer den PC. Damit laufen helm.ino und lampe.ino unveraendert,
// und die Tests koennen Ausfaelle einspielen. Verhalten nach dem Quelltext des Boardpakets (Seeed nRF52):
// I2C wartet ohne Zeitlimit, notify() blockiert bis 100 ms, connect() laeuft ohne Zeitlimit.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <random>
using std::isfinite;

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define PIN_WIRE1_SDA 17
#define PIN_WIRE1_SCL 16
#define INPUT_PULLUP 2
#define PIN_LSM6DS3TR_C_POWER 15
#define PIN_VBAT 32
#define VBAT_ENABLE 14
#define PWM_PRESCALER_PRESCALER_DIV_16 4UL
#define WDT_CONFIG_SLEEP_Run 1
#define WDT_CONFIG_SLEEP_Pos 0
#define WDT_RR_RR_Reload 0x6E524635UL
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
static const uint8_t D0 = 0, D1 = 1, D2 = 2, D6 = 6, A5 = 5;
enum eAnalogReference { AR_INTERNAL_3_0 };

namespace sim {
struct Neustart {};                                // der Watchdog hat ausgeloest
struct Geweckt {};                                // das Programm hat sich selbst neu gestartet (Taster nach dem Abschalten)
struct Haengt {};                                  // Programm steht fuer immer, niemand startet neu
struct Quat { double w, x, y, z; };
inline Quat mal(Quat a, Quat b) { return { a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z, a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y, a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x, a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w }; }
inline Quat konj(Quat q) { return { q.w, -q.x, -q.y, -q.z }; }
const double GR = 0.017453292519943295;
inline Quat stellung(double gier, double nick) { double a = gier*GR/2, b = -nick*GR/2; return mal({ cos(a),0,0,sin(a) }, { cos(b),0,sin(b),0 }); }

// ---------- Uhr ----------
static uint64_t us = 0; static uint32_t uhrStart = 0;  // uhrStart: Test des Ueberlaufs
static std::mt19937 rng(1);
inline double rausch() { return std::normal_distribution<double>(0, 1)(rng); }
inline double sek() { return us*1e-6; }
// ---------- Stoerungen, vom Test gesetzt ----------
static bool sensorWeg = false, busHaengt = false, eingefroren = false, schreibenDefekt = false, funkStau = false, funkHaengt = false;
static double ruettelnG = 0, bias = 1.2;           // Grad/s Nullpunktfehler um die Hochachse
static int vorne = 1; static std::function<Quat(double)> wahr = [](double) { return Quat{1,0,0,0}; };
static int tasterPin = HIGH; static std::function<uint32_t(uint32_t)> adc = [](uint32_t) { return 0u; };
static uint16_t puls[2] = { 0, 0 };
static bool servoStrom = false;                   // D2: Schalter zwischen Akku und Servos
// ---------- Watchdog ----------
static bool wdt = false; static uint32_t wdtCrv = 0, wdtAn = 0; static uint64_t gefuettert[8];
// ---------- Sensor ----------
static bool strom = false, neueDaten = false; static uint8_t reg[128]; static int16_t roh[6]; static uint64_t naechste = 0; static Quat qAlt{1,0,0,0};
inline bool misst() { return strom && !sensorWeg && reg[0x10] >> 4 && reg[0x11] >> 4; }
inline void probe() {
  static uint64_t vorher = 0; const double dt = (us - vorher)*1e-6; vorher = us; Quat k = wahr(sek()), d = mal(konj(qAlt), k); qAlt = k; if (d.w < 0) d = { -d.w,-d.x,-d.y,-d.z };
  if (eingefroren) { neueDaten = true; return; }
  double g[3] = { 2*d.x/dt/GR + .08*rausch(), 2*d.y/dt/GR + .08*rausch(), 2*d.z/dt/GR + bias + .08*rausch() };
  Quat o = mal(mal(konj(k), {0,0,0,1}), k); double s = .004 + ruettelnG, a[3] = { o.x + s*rausch(), o.y + s*rausch(), o.z + s*rausch() };
  auto r = [](double v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : lrint(v)); };
  for (int i = 0; i < 3; i++) { double v = i < 2 ? vorne : 1; roh[i] = r(v*g[i]/(reg[0x11] == 0x58 ? .035 : .00875)); roh[i+3] = r(v*a[i]/.000244); }
  neueDaten = true;
}
// ---------- Zweite Aufgabe (Scheduler) ----------
static void (*aufgabe)() = nullptr; static bool inAufgabe = false; static uint64_t aufgabeFrei = 0;
static void (*funkPumpe)() = nullptr;
inline void weiter(uint64_t d) {
  if (inAufgabe) { aufgabeFrei = us + d; return; }
  static bool drin = false;
  for (uint64_t ende = us + d; us < ende;) {
    us += ende - us < 250 ? ende - us : 250;
    if (us >= naechste) { naechste = us + 4808; if (misst()) probe(); else { qAlt = wahr(sek()); } }
    if (!drin) { drin = true;
      if (funkPumpe) funkPumpe();
      if (aufgabe && us >= aufgabeFrei) { inAufgabe = true; aufgabeFrei = us; aufgabe(); inAufgabe = false; }
      drin = false; }
    if (wdt) for (int i = 0; i < 8; i++) if (wdtAn >> i & 1 && us - gefuettert[i] > (uint64_t)wdtCrv*1000000/32768) throw Neustart{};
  }
}
inline void fuerImmer() { uint64_t t = us; while (us - t < 30000000) weiter(1000); throw Haengt{}; }

struct Reg { uint32_t v = 0; std::function<void(uint32_t)> f; void operator=(uint32_t n) { v = n; if (f) f(n); } operator uint32_t() const { return v; } };
struct Bereit { void operator=(uint32_t) {} operator uint32_t() const { return 1; } };
struct Zufall { operator uint32_t() const { return rng(); } };
struct Wdt { Reg CONFIG, CRV, RREN, TASKS_START, RR[8];
  Wdt() { TASKS_START.f = [this](uint32_t) { if (wdt) return; wdt = true; wdtCrv = CRV; wdtAn = RREN; for (auto& g : gefuettert) g = us; };
          for (int i = 0; i < 8; i++) RR[i].f = [i](uint32_t n) { if (n == WDT_RR_RR_Reload) gefuettert[i] = us; }; } };
struct Rng { uint32_t TASKS_START, TASKS_STOP; Bereit EVENTS_VALRDY; Zufall VALUE; };
struct P1 { uint32_t PIN_CNF[32]; };
}  // namespace sim
static sim::Wdt simWdt; static sim::Rng simRng; static sim::P1 simP1;
#define NRF_WDT (&simWdt)
#define NRF_RNG (&simRng)
#define NRF_P1 (&simP1)

inline uint32_t micros() { return (uint32_t)(sim::us + (uint64_t)sim::uhrStart*1000); }
inline uint32_t millis() { return (uint32_t)(sim::us/1000 + sim::uhrStart); }
inline void delay(uint32_t ms) { sim::weiter((uint64_t)ms*1000); }
inline void pinMode(uint32_t, uint32_t) {}
inline void NVIC_SystemReset() { throw sim::Geweckt{}; }
inline void digitalWrite(uint32_t p, uint32_t v) { if (p == D2) sim::servoStrom = v; if (p == PIN_LSM6DS3TR_C_POWER) { sim::strom = v; if (!v) { memset(sim::reg, 0, sizeof sim::reg); sim::neueDaten = false; } } }
inline int digitalRead(uint32_t p) { return p == D6 ? sim::tasterPin : HIGH; }
inline void analogReference(eAnalogReference) {}
inline void analogReadResolution(int) {}
inline uint32_t analogRead(uint32_t p) { return sim::adc(p); }

struct SimSerial { void begin(uint32_t) {} template<class T> void print(T) {} void print(double, int) {} template<class T> void println(T) {} void println(double, int) {} };
static SimSerial Serial;
struct SimPwm { bool addPin(uint8_t) { return true; } bool removePin(uint8_t p) { sim::puls[p] = 0; return true; } void begin() {} void stop() {} void setMaxValue(uint16_t) {} void setClockDiv(uint8_t) {}
  std::function<void()> geschrieben; bool writePin(uint8_t p, uint16_t v) { sim::puls[p] = v; if (geschrieben) geschrieben(); return true; } };
static SimPwm HwPWM0;
struct SimScheduler { bool startLoop(void (*f)()) { sim::aufgabe = f; return true; } };
static SimScheduler Scheduler;

struct SimWire { uint8_t b[8], n = 0, zeiger = 0, aus[16]; int na = 0, i = 0;
  void begin() {} void end() {} void setClock(uint32_t) {} void beginTransmission(uint8_t) { n = 0; }
  size_t write(uint8_t v) { if (n < 8) b[n++] = v; return 1; }
  uint8_t endTransmission(bool = true) { if (sim::busHaengt) sim::fuerImmer(); sim::weiter(80); if (sim::sensorWeg || !sim::strom) return 2;
    zeiger = b[0]; if (n > 1) sim::reg[zeiger] = sim::schreibenDefekt && zeiger == 0x11 ? 0x50 : b[1];   // Defekt: falscher Messbereich
     return 0; }
  uint8_t requestFrom(uint8_t, size_t m) { if (sim::busHaengt) sim::fuerImmer(); sim::weiter(40 + 25*m); if (sim::sensorWeg || !sim::strom) return 0;
    for (size_t k = 0; k < m; k++) { uint8_t r = zeiger + k; aus[k] = r == 0x0F ? 0x6A : r == 0x1E ? (sim::neueDaten ? 3 : 0) : r >= 0x22 && r < 0x2E ? (uint8_t)((uint16_t)sim::roh[(r-0x22)/2] >> 8*(r & 1)) : sim::reg[r]; }
    if (zeiger == 0x22) sim::neueDaten = false;
    i = 0; return (uint8_t)m; }
  int read() { return aus[i++]; } };
static SimWire Wire1;

// ---------- Funk ----------
struct ble_gap_evt_adv_report_t { int wer; };
enum SecureMode_t { SECMODE_OPEN, SECMODE_NO_ACCESS };
enum { CHR_PROPS_NOTIFY = 16, BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE = 6 };
struct BLEUuid { BLEUuid(uint8_t const[16]) {} };
struct BLEService { BLEService(BLEUuid) {} int begin() { return 0; } };
struct BLEClientCharacteristic { typedef void (*cb)(BLEClientCharacteristic*, uint8_t*, uint16_t);
  BLEClientCharacteristic(BLEUuid) {} bool discover() { return true; } bool enableNotify(); void setNotifyCallback(cb); bool begin() { return true; } };
struct BLEClientService { BLEUuid uuid; BLEClientService(BLEUuid u) : uuid(u) {} bool begin() { return true; } bool discover(uint16_t) { return true; } };
namespace sim { namespace funk {
  const int EIGENER = 1, FREMDER = 2;
  static bool eigenerDa = true, fremderRuft = false, abo = false, stumm = false, connectFehler = false;   // stumm: verbunden, aber keine Daten
  static bool sucht = false, pausiert = false; static int wirdVerbunden = 0, verbunden = 0; static uint64_t seit = 0, naechstes = 0; static bool neuSuchen = true;
  static void (*onScan)(ble_gap_evt_adv_report_t*) = nullptr; static void (*onVerb)(uint16_t) = nullptr; static BLEClientCharacteristic::cb onDaten = nullptr;
  static std::function<int(uint8_t*)> paket;       // fuellt den Puffer, gibt die Laenge zurueck
  inline void trennen() { verbunden = 0; abo = false; sucht = neuSuchen; pausiert = false; }
  inline void pumpe() {                            // nur Lampe
    static uint64_t dran = 0; if (us < dran) return; dran = us + 1000;
    if (verbunden) { if (eigenerDa) seit = us; else if (us - seit > 4000000) { trennen(); return; }
      if (eigenerDa && abo && !stumm && us >= naechstes) { naechstes = us + 9600; uint8_t b[32]; int n = paket(b); if (n) onDaten(nullptr, b, (uint16_t)n); } return; }
    if (wirdVerbunden) { if (wirdVerbunden == EIGENER && eigenerDa && us - seit > 20000) { verbunden = EIGENER; wirdVerbunden = 0; sucht = false; seit = us; onVerb(0); } return; }
    if (sucht && !pausiert && (fremderRuft || eigenerDa)) { ble_gap_evt_adv_report_t r { fremderRuft ? FREMDER : EIGENER }; pausiert = true; onScan(&r); }
  }
  static std::function<void(const uint8_t*, uint16_t)> gesendet; } }
inline bool BLEClientCharacteristic::enableNotify() { sim::funk::abo = true; return true; }
inline void BLEClientCharacteristic::setNotifyCallback(cb f) { sim::funk::onDaten = f; }
struct BLECharacteristic { BLECharacteristic(BLEUuid) {} void setProperties(uint8_t) {} void setPermission(SecureMode_t, SecureMode_t) {} void setFixedLen(uint16_t) {} int begin() { return 0; }
  bool notify(const void* d, uint16_t n) { if (sim::funkHaengt) { sim::weiter(1000000000000ull); return false; } if (sim::funkStau) { sim::weiter(100000); return false; } if (sim::funk::gesendet) sim::funk::gesendet((const uint8_t*)d, n); return true; } };
inline uint32_t sd_ble_gap_connect_cancel() { if (!sim::funk::wirdVerbunden) return 8; sim::funk::wirdVerbunden = 0; return 0; }
struct SimAdv { bool laeuft = false; bool addFlags(uint8_t) { return true; } bool addService(BLEService&) { return true; } void restartOnDisconnect(bool) {} void setInterval(uint16_t, uint16_t) {} bool start(uint16_t = 0) { return laeuft = true; } bool isRunning() { return laeuft; } };
struct SimPer { bool setConnInterval(uint16_t, uint16_t) { return true; } };
struct SimCen { bool setConnInterval(uint16_t, uint16_t) { return true; } void setConnectCallback(void (*f)(uint16_t)) { sim::funk::onVerb = f; } uint8_t connected() { return sim::funk::verbunden != 0; }
  bool connect(const ble_gap_evt_adv_report_t* r) { if (sim::funk::connectFehler) return false; sim::funk::wirdVerbunden = r->wer; sim::funk::sucht = false; sim::funk::seit = sim::us; return true; } };
struct SimSca { void setRxCallback(void (*f)(ble_gap_evt_adv_report_t*)) { sim::funk::onScan = f; } void filterUuid(BLEUuid) {} void restartOnDisconnect(bool b) { sim::funk::neuSuchen = b; } void setInterval(uint16_t, uint16_t) {}
  bool start(uint16_t = 0) { if (sim::funk::wirdVerbunden || sim::funk::sucht) return false; sim::funk::sucht = true; sim::funk::pausiert = false; return true; }
  bool stop() { sim::funk::sucht = false; return true; } bool resume() { sim::funk::pausiert = false; return sim::funk::sucht; } };
struct SimBf { SimAdv Advertising; SimPer Periph; SimCen Central; SimSca Scanner; bool istVerbunden = true;
  bool begin(uint8_t, uint8_t c) { if (c) sim::funkPumpe = sim::funk::pumpe; sim::weiter(300000); return true; }
  bool setTxPower(int8_t) { return true; } void setName(const char*) {} void autoConnLed(bool) {} uint8_t connected() { return istVerbunden; }
  bool disconnect(uint16_t) { sim::funk::trennen(); return true; } };
static SimBf Bluefruit;

// ---------- Jeder Fall laeuft in einem eigenen Prozess, damit das Programm frisch startet ----------
#include <sys/wait.h>
#include <unistd.h>
namespace sim {
static int faelle = 0, fehler = 0; static bool gut = true;
#define SOLL(ok, ...) do { if (!(ok)) { sim::gut = false; printf("        "); printf(__VA_ARGS__); puts(""); } } while (0)
inline void fall(const char* name, std::function<void()> f) {
  fflush(stdout); faelle++; pid_t p = fork();
  if (!p) { alarm(20); int e = 0;                 // Zeitgrenze, falls sich ein Fall aufhaengt
    try { f(); } catch (Neustart&) { SOLL(false, "unerwarteter Neustart nach %.1f s", sek()); } catch (Geweckt&) { SOLL(false, "unerwartet aufgewacht nach %.1f s", sek()); } catch (Haengt&) { SOLL(false, "Programm haengt fuer immer"); }
    e = gut ? 0 : 1; fflush(stdout); _exit(e); }
  int s = 0; waitpid(p, &s, 0); bool ok = WIFEXITED(s) && WEXITSTATUS(s) == 0; if (!ok) fehler++;
  printf("%s  %s\n", ok ? "ok    " : "FEHLER", name);
}
inline int ende() { printf("\n%s (%d Faelle, %d Fehler)\n", fehler ? "NICHT BESTANDEN" : "ALLE AUSFAELLE BEHERRSCHT", faelle, fehler); return fehler != 0; }
}
