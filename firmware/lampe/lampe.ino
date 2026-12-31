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
const uint8_t P_SCHWENK = D0, P_NEIG = D1;        // direkt an die Signaladern der Servos (KST X08: HIGH ab 3.3 V)
const uint8_t P_AKKU = A5;                        // Akkuspannung ueber 100k/27k (8.4 V ergeben 1.79 V)
const uint8_t P_TASTER = D6;                      // gegen GND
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
blick::Paket paketFunk, paket;                    // paketFunk: vom Funk geschrieben, paket: Arbeitskopie
blick::Q helm { 1, 0, 0, 0 };
bool folgen = true, akkuOk = true;
float akkuV = 7.4f;
uint32_t tMess = 0, tAkku = 0, tDruck = 0, tQuitt = 0;
blick::Geste geste = blick::KEINE;
bool gedrueckt = false, langErledigt = false;

void onPaket(BLEClientCharacteristic*, uint8_t* d, uint16_t n) {
  if (n != sizeof(blick::Paket)) return;
  taskENTER_CRITICAL();
  memcpy(&paketFunk, d, n); neuesPaket = true; jeEmpfangen = true; tPaket = millis();
  taskEXIT_CRITICAL();
}
void onScan(ble_gap_evt_adv_report_t* r) { Bluefruit.Central.connect(r); }
void onVerbunden(uint16_t c) {
  if (!dienst.discover(c) || !richtung.discover() || !richtung.enableNotify()) Bluefruit.disconnect(c);
}
void servos(blick::Winkel w) {
  if (geste != blick::KEINE) { uint32_t ms = millis() - tQuitt; if (ms > 2000) geste = blick::KEINE; w = blick::zeigen(w, geste, ms); }
  HwPWM0.writePin(P_SCHWENK, blick::servoUs(w.schwenk, SCHWENK_VORZ, SCHWENK_TRIM));
  HwPWM0.writePin(P_NEIG,    blick::servoUs(w.neig,    NEIG_VORZ,    NEIG_TRIM));
}
void setup() {
  HwPWM0.addPin(P_SCHWENK); HwPWM0.addPin(P_NEIG);
  HwPWM0.begin(); HwPWM0.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16); HwPWM0.setMaxValue(3003);   // 333 Hz, 1 Schritt = 1 us
  servos(regler.ist);
  pinMode(P_TASTER, INPUT_PULLUP);
  Serial.begin(115200);
  analogReference(AR_INTERNAL_3_0); analogReadResolution(12);

  // Ohne Lagesensor bleibt die Lampe geradeaus. Das Licht ist davon unabhaengig.
  bool ok = false;
  for (int i = 0; i < 5 && !ok; i++) ok = imu::start();
  while (!ok) { delay(1000); Serial.println("Lagesensor fehlt"); ok = imu::start(); }

  Bluefruit.begin(0, 1);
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
  tMess = micros();
  imu::wachhund();
}
uint32_t signalAlter() { return jeEmpfangen ? blick::alterMs(millis(), tPaket) : 99999; }

void taster() {                                    // kurz = folgen / fest geradeaus, 1 s halten = geradeaus kalibrieren
  bool d = digitalRead(P_TASTER) == LOW; uint32_t t = millis();
  if (d && !gedrueckt) { gedrueckt = true; langErledigt = false; tDruck = t; }
  if (d && gedrueckt && !langErledigt && t - tDruck > 1000) {
    langErledigt = true;
    if (signalAlter() < 200) {
      blickR.kalibrieren(helm, lage.q, paket.sitzung);
      geste = blick::quittung(lage.gelernt && paket.gelernt, paket.akku); tQuitt = t;
    }
  }
  if (!d && gedrueckt) { gedrueckt = false; if (!langErledigt && t - tDruck > 30) folgen = !folgen; }
}

void loop() {
  imu::fuettern();
  taster();
  blick::V3 g, a;
  if (!imu::neu(g, a, -1)) {
    // Faellt der Sensor waehrend der Fahrt aus: nach 100 ms sanft geradeaus, jede Sekunde neu starten
    static uint32_t tStart = 0;
    if (micros() - tMess > 100000) {
      servos(regler.neu(kopf, 99999, false, 0.005f)); delay(5);
      if (millis() - tStart > 1000) { tStart = millis(); imu::start(); }
    }
    return;
  }
  uint32_t t = micros(); float dt = (t - tMess)*1e-6f; tMess = t;
  if (dt <= 0 || dt > 0.05f) dt = 0.0048f;
  lage.neu(g, a, dt);
  if (neuesPaket) {
    taskENTER_CRITICAL(); paket = paketFunk; neuesPaket = false; taskEXIT_CRITICAL();
    helm = blick::auspacken(paket);
    blickR.pruefen(paket.sitzung);
  }
  uint32_t alter = signalAlter();
  if (blickR.kalibriert && alter < blick::FUNK_HALTEN_MS) kopf = blickR.rechnen(helm, lage.q, dt);
  servos(regler.neu(kopf, alter, blickR.kalibriert && folgen && akkuOk, dt));

  if (millis() - tAkku > 50) {
    tAkku = millis();
    akkuV += 0.02f*(analogRead(P_AKKU)*3.0f/4096*127/27 - akkuV);      // traege, damit Servospitzen nicht zaehlen
    akkuOk = akku.neu(akkuV);
#if DIAGNOSE
    static uint8_t z = 0;
    if (++z % 10 == 0) {
      Serial.print("Nick Lampe (vorne hoch = +) "); Serial.print(asinf(blick::dreh(lage.q, { 1, 0, 0 }).z)/blick::RAD, 1);
      Serial.print(" | Kopf "); Serial.print(kopf.schwenk, 1); Serial.print(" / "); Serial.print(kopf.neig, 1);
      Serial.print(" | Servo "); Serial.print(regler.ist.schwenk, 1); Serial.print(" / "); Serial.print(regler.ist.neig, 1);
      Serial.print(" | Signal ms "); Serial.print(alter); Serial.print(folgen ? " | folgt" : " | fest");
      Serial.print(lage.gelernt && paket.gelernt ? " | Nullpunkt ok" : " | Nullpunkt fehlt"); Serial.print(blickR.kalibriert ? " | kalibriert" : " | nicht kalibriert");
      Serial.print(" | Helm % "); Serial.print(paket.akku); Serial.print(" | Akku V "); Serial.println(akkuV, 2);
    }
#endif
  }
}
