// Lampe: empfaengt die Kopfrichtung, vergleicht sie mit der eigenen Lage und stellt die Servos.
// Das Licht ist eine Lupine Piko BT. Sie hat eigene Elektronik und wird am Taster, per Fernbedienung oder App geschaltet.
// Board: "Seeed XIAO nRF52840 Sense" aus dem Paket "Seeed nRF52 Boards" (NICHT mbed).
// Einbau: Bestueckung oben, USB-Buchse zeigt nach hinten zum Fahrer.
#include <bluefruit.h>
#include "blick.h"
#include "imu.h"
#include "funk.h"

#define DIAGNOSE 1        // 1 = Werte ueber USB ausgeben (Werkbank), 0 = Fahrbetrieb

// ---------- Pins ----------
const uint8_t P_SCHWENK = D0, P_NEIG = D1;        // direkt an die Signaladern der Servos (KST X08 Plus: HIGH ab 3.3 V)
const uint8_t P_AKKU = A5;                        // Akkuspannung ueber 100k/27k (8.4 V ergeben 1.79 V)
const uint8_t P_TASTER = D6;                      // gegen GND
const uint8_t P_SERVO = D2;                       // Servoschalter (Pololu 2810), HIGH = Servos haben Strom. Ohne Signal sind sie aus
// ---------- Beim Zusammenbau einstellen ----------
const float SCHWENK_VORZ = +1, NEIG_VORZ = +1;    // -1, falls eine Achse verkehrt herum laeuft
const float SCHWENK_TRIM = 0, NEIG_TRIM = 0;      // Mikrosekunden, bis die Lampe genau geradeaus zeigt

BLEClientService dienst(FUNK_DIENST);
BLEClientCharacteristic richtung(FUNK_RICHTUNG);
blick::Lage lage;
blick::Richtung blickR;
blick::Regler regler;
blick::Akku akku;
blick::Winkel kopf { 0, 0 };
volatile bool neuesPaket = false, jeEmpfangen = false;
volatile uint32_t tPaket = 0;
volatile uint16_t verbindung = 0;
blick::Paket paketFunk, paket;                    // paketFunk: vom Funk geschrieben, paket: Arbeitskopie
blick::Q helm { 1, 0, 0, 0 };
bool folgen = true, akkuOk = true;
float akkuV = 0;
uint32_t tAkku = 0, tQuitt = 0, tMeldung = 0;
volatile uint32_t tFunk = 0;
blick::Geste geste = blick::KEINE;
blick::Taster knopf;
bool sensorOk = false;
blick::Abschaltung abschaltung;
bool aus = false;                                 // true = abgeschaltet, wartet nur noch auf den Taster

void onPaket(BLEClientCharacteristic*, uint8_t* d, uint16_t n) {
  blick::Paket p;
  if (n != sizeof p) return;
  memcpy(&p, d, n);
  if (!blick::gueltig(p)) return;                  // zaehlt nicht als Signal
  taskENTER_CRITICAL();
  paketFunk = p; neuesPaket = true; jeEmpfangen = true; tPaket = millis();
  taskEXIT_CRITICAL();
}
void onScan(ble_gap_evt_adv_report_t* r) { if (!Bluefruit.Central.connect(r)) Bluefruit.Scanner.resume(); }
void onVerbunden(uint16_t c) {
  verbindung = c; tFunk = millis();
  if (!dienst.discover(c) || !richtung.discover() || !richtung.enableNotify()) Bluefruit.disconnect(c);
}
void servos(blick::Winkel w) {
  if (geste != blick::KEINE) { uint32_t ms = millis() - tQuitt; if (ms > 2000) geste = blick::KEINE; w = blick::zeigen(w, geste, ms); }
  HwPWM0.writePin(P_SCHWENK, blick::servoUs(w.schwenk, SCHWENK_VORZ, SCHWENK_TRIM));
  HwPWM0.writePin(P_NEIG,    blick::servoUs(w.neig,    NEIG_VORZ,    NEIG_TRIM));
}
float akkuMessen() { return analogRead(P_AKKU)*3.0f/4096*127/27; }

void setup() {
  pinMode(P_SERVO, OUTPUT); digitalWrite(P_SERVO, HIGH);
  HwPWM0.addPin(P_SCHWENK); HwPWM0.addPin(P_NEIG);
  HwPWM0.begin(); HwPWM0.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16); HwPWM0.setMaxValue(3003);   // 333 Hz, 1 Schritt = 1 us
  servos(regler.ist);                              // zuerst geradeaus, erst danach alles, was haengen kann
  imu::wachhund(1);
  pinMode(P_TASTER, INPUT_PULLUP);
  Serial.begin(115200);
  analogReference(AR_INTERNAL_3_0); analogReadResolution(12);
  imu::start();                                    // fehlt der Sensor, versucht es loop() jede Sekunde wieder
  akkuV = akkuMessen();                            // erst jetzt ist der Kondensator am Teiler sicher geladen

  imu::fuettern();
  Bluefruit.begin(0, 1);
  imu::fuettern();
  Bluefruit.setName("MTB-Lampe");
  Bluefruit.autoConnLed(false);
  dienst.begin();
  richtung.setNotifyCallback(onPaket);
  richtung.begin();
  Bluefruit.Central.setConnInterval(6, 6);
  Bluefruit.Central.setConnectCallback(onVerbunden);
  Bluefruit.Scanner.setRxCallback(onScan);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160, 80);
  Bluefruit.Scanner.filterUuid(dienst.uuid);
  Bluefruit.Scanner.start(0);
  tFunk = millis();
}
uint32_t signalAlter() { return jeEmpfangen ? blick::alterMs(millis(), tPaket) : 99999; }

// 5 s ohne Daten: Verbindung neu aufbauen. Noetig, weil ein Verbindungsversuch im Boardpaket kein Zeitlimit hat,
// zum Beispiel wenn ein fremder Helm mit gleichem PAAR_CODE vorbeifaehrt.
void funkWache() {
  uint32_t t = millis();
  if (signalAlter() < 1000) tFunk = t;
  if (blick::alterMs(t, tFunk) < 5000) return;
  tFunk = t;
  if (Bluefruit.Central.connected()) Bluefruit.disconnect(verbindung);       // danach sucht der Scanner von selbst
  else { sd_ble_gap_connect_cancel(); Bluefruit.Scanner.stop(); Bluefruit.Scanner.start(0); }
}

// Niemand faehrt: Servos, Lagesensor und Funk aus. Der Rechner bleibt an und schlaeft zwischen den Abfragen des Tasters.
// Der tiefste Schlafzustand (System OFF) waere sparsamer, aber ob er mit Strom am 5-V-Anschluss haelt, ist nicht geklaert.
void ausschalten() {
#if DIAGNOSE
  Serial.println("Abgeschaltet, Taster druecken");
#endif
  aus = true;
  HwPWM0.removePin(P_SCHWENK); HwPWM0.removePin(P_NEIG); HwPWM0.stop();      // Signaladern auf 0 V, sonst fliesst darueber Strom in die Servos
  digitalWrite(P_SERVO, LOW);
  Wire1.end(); digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);
  pinMode(PIN_WIRE1_SDA, INPUT); pinMode(PIN_WIRE1_SCL, INPUT);              // ohne Pullup, sonst fliesst darueber Strom in den Sensor
  Bluefruit.Scanner.restartOnDisconnect(false);
  if (Bluefruit.Central.connected()) Bluefruit.disconnect(verbindung);
  sd_ble_gap_connect_cancel(); Bluefruit.Scanner.stop();
}
void schlafen() {                                  // Taster 50 bis 100 ms gedrueckt: ganz neu starten, dann ist alles in bekanntem Zustand
  static bool los = false; static uint8_t n = 0;   // los: Der Taster war seit dem Abschalten einmal offen. Ein klemmender weckt nicht
  bool unten = digitalRead(P_TASTER) == LOW;
  if (!unten) los = true;
  n = unten && los ? n + 1 : 0;
  if (n >= 2) NVIC_SystemReset();
  if (Bluefruit.Central.connected()) Bluefruit.disconnect(verbindung);       // falls beim Abschalten gerade eine Verbindung entstand
  delay(50);
}

void taster() {                                    // kurz = folgen / fest geradeaus, 1 s halten = geradeaus kalibrieren
  blick::Taster::Druck d = knopf.neu(digitalRead(P_TASTER) == LOW, millis());
  if (d == blick::Taster::KURZ || d == blick::Taster::LANG) abschaltung.wach();
  if (d == blick::Taster::KURZ) folgen = !folgen;
  if (d == blick::Taster::LANG) {                  // nur kalibrieren, wenn alles stimmt; sonst schuetteln und alles lassen, wie es ist
    bool gut = sensorOk && akkuOk && signalAlter() < 200 && lage.gelernt && paket.gelernt && lage.steht();
    if (gut) { blickR.kalibrieren(helm, lage.q, paket.sitzung); folgen = true; }
    geste = blick::quittung(gut, paket.akku); tQuitt = millis();
  }
}

void loop() {
  imu::fuettern();
  if (aus) { schlafen(); return; }
  taster();
  funkWache();
  blick::V3 g, a; float dt;
  imu::Stand s = imu::lesen(g, a, dt, -1);
  if (s == imu::AUSFALL) {                         // geradeaus, und danach nur mit neuer Kalibrierung weiter
    sensorOk = false; blickR.kalibriert = false; lage.neustart();
    servos(regler.neu(kopf, 99999, false, 0.005f)); delay(5);
#if DIAGNOSE
    if (millis() - tMeldung > 1000) { tMeldung = millis(); Serial.println("Lagesensor fehlt oder misst Unsinn"); }
#endif
    return;
  }
  if (s != imu::NEU) return;
  sensorOk = true;
  lage.neu(g, a, dt);
  if (neuesPaket) {
    taskENTER_CRITICAL(); paket = paketFunk; neuesPaket = false; taskEXIT_CRITICAL();
    helm = blick::auspacken(paket);
    blickR.pruefen(paket.sitzung);
  }
  uint32_t alter = signalAlter();
  if (blickR.kalibriert && alter < blick::FUNK_HALTEN_MS) kopf = blickR.rechnen(helm, lage.q, dt);
  servos(regler.neu(kopf, alter, blickR.kalibriert && folgen && akkuOk, dt));
  if (abschaltung.neu(lage.steht(), alter < 1000, helm, dt)) { ausschalten(); return; }

  if (millis() - tAkku > 50) {
    tAkku = millis();
    akkuV += 0.02f*(akkuMessen() - akkuV);            // traege, damit Servospitzen nicht zaehlen
    akkuOk = akku.neu(akkuV);
#if DIAGNOSE
    static uint8_t z = 0;
    if (++z % 10 == 0) {
      Serial.print("Nick Lampe (vorne hoch = +) "); Serial.print(asinf(blick::dreh(lage.q, { 1, 0, 0 }).z)/blick::RAD, 1);
      Serial.print(" | Kopf "); Serial.print(kopf.schwenk, 1); Serial.print(" / "); Serial.print(kopf.neig, 1);
      Serial.print(" | Servo "); Serial.print(regler.ist.schwenk, 1); Serial.print(" / "); Serial.print(regler.ist.neig, 1);
      Serial.print(" | Signal ms "); Serial.print(alter); Serial.print(folgen ? " | folgt" : " | fest");
      Serial.print(lage.gelernt && paket.gelernt ? " | Nullpunkt ok" : " | Nullpunkt fehlt"); Serial.print(lage.steht() ? " | steht" : " | bewegt"); Serial.print(blickR.kalibriert ? " | kalibriert" : " | nicht kalibriert");
      Serial.print(" | Helm % "); Serial.print(paket.akku); Serial.print(" | Akku V "); Serial.println(akkuV, 2);
    }
#endif
  }
}
