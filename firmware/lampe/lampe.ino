// Lampe: empfaengt die Kopfrichtung, vergleicht sie mit der eigenen Lage und stellt Servos und LEDs.
// Board: "Seeed XIAO nRF52840 Sense" aus dem Paket "Seeed nRF52 Boards" (NICHT mbed).
// Einbau: Bestueckung oben, USB-Buchse zeigt nach hinten zum Fahrer.
#include <bluefruit.h>
#include "blick.h"
#include "imu.h"
#include "funk.h"

#define TROCKENTEST 1     // 1 = LEDs hoechstens 5 %, fuer die Werkbank. Erst mit Kuehlkoerper auf 0 stellen!

// ---------- Pins ----------
const uint8_t P_SCHWENK = D0, P_NEIG = D1;        // ueber Pegelwandler 74AHCT125 zu den Servos
const uint8_t P_FERN = D2, P_BREIT = D3;          // PWM-Eingaenge der RECOM RCD-24-1.20 (LOW oder offen = an, HIGH = aus)
const uint8_t P_NTC = A4, P_AKKU = A5;            // Kuehlkoerper-Fuehler, Akkuspannung ueber 100k/27k
const uint8_t P_TASTER = D6;                      // gegen GND
// ---------- Beim Zusammenbau einstellen ----------
const float SCHWENK_VORZ = +1, NEIG_VORZ = +1;    // -1, falls eine Achse verkehrt herum laeuft
const float SCHWENK_TRIM = 0, NEIG_TRIM = 0;      // Mikrosekunden, bis die Lampe genau geradeaus zeigt

BLEClientService dienst(FUNK_DIENST);
BLEClientCharacteristic richtung(FUNK_RICHTUNG);
blick::Lage lage;
blick::Richtung blickR;
blick::Regler regler;
blick::Winkel kopf { 0, 0 };
volatile bool neuesPaket = false, jeEmpfangen = false;
volatile uint32_t tPaket = 0;
blick::Paket paketFunk;
blick::Q helm { 1, 0, 0, 0 };
int stufe = 1;
float grad = 25, akkuV = 11.1f;
uint32_t tMess = 0, tLicht = 0, tDruck = 0, tQuitt = 0;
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
  HwPWM0.writePin(P_SCHWENK, blick::servoUs(w.schwenk, SCHWENK_VORZ, SCHWENK_TRIM));
  HwPWM0.writePin(P_NEIG,    blick::servoUs(w.neig,    NEIG_VORZ,    NEIG_TRIM));
}
void leds(blick::Licht l) {
  if (TROCKENTEST) { l.fern = fminf(l.fern, .05f); l.breit = fminf(l.breit, .05f); }
  // Der RCD-24 dimmt umgekehrt: der Ausgang ist waehrend der LOW-Zeit an
  HwPWM1.writePin(P_FERN,  (uint16_t)((1 - l.fern)*5000));
  HwPWM1.writePin(P_BREIT, (uint16_t)((1 - l.breit)*5000));
}

void setup() {
  // Zuerst das Licht begrenzen: offene PWM-Eingaenge bedeuten volle Leistung
  HwPWM1.addPin(P_FERN); HwPWM1.addPin(P_BREIT);
  HwPWM1.begin(); HwPWM1.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16); HwPWM1.setMaxValue(5000);   // 200 Hz, Maximum fuer lineares Dimmen
  leds({ .1f, .1f });
  HwPWM0.addPin(P_SCHWENK); HwPWM0.addPin(P_NEIG);
  HwPWM0.begin(); HwPWM0.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16); HwPWM0.setMaxValue(3003);   // 333 Hz, 1 Schritt = 1 us
  servos(regler.ist);
  pinMode(P_TASTER, INPUT_PULLUP);
  Serial.begin(115200);
  analogReference(AR_INTERNAL_3_0); analogReadResolution(12);

  // Ohne Lagesensor bleibt die Lampe geradeaus und leuchtet trotzdem
  bool ok = false;
  for (int i = 0; i < 5 && !ok; i++) ok = imu::start();
  while (!ok) { leds({ .4f, .4f }); delay(1000); Serial.println("Lagesensor fehlt"); ok = imu::start(); }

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
}

void taster() {                                    // kurz = Helligkeit, 1 s halten = geradeaus kalibrieren
  bool d = digitalRead(P_TASTER) == LOW; uint32_t t = millis();
  if (d && !gedrueckt) { gedrueckt = true; langErledigt = false; tDruck = t; }
  if (d && gedrueckt && !langErledigt && t - tDruck > 1000) {
    langErledigt = true;
    if (jeEmpfangen && t - tPaket < 200) { blickR.kalibrieren(helm, lage.q); tQuitt = t; }
  }
  if (!d && gedrueckt) { gedrueckt = false; if (!langErledigt && t - tDruck > 30) stufe = (stufe + 1) % 3; }
}

void loop() {
  taster();
  blick::V3 g, a;
  if (!imu::neu(g, a, -1)) {
    // Faellt der Sensor waehrend der Fahrt aus: nach 100 ms sanft geradeaus
    if (micros() - tMess > 100000) { servos(regler.neu(kopf, 99999, false, 0.005f)); delay(5); }
    return;
  }
  uint32_t t = micros(); float dt = (t - tMess)*1e-6f; tMess = t;
  if (dt <= 0 || dt > 0.05f) dt = 0.0048f;
  lage.neu(g, a, dt);
  if (neuesPaket) {
    blick::Paket p;
    taskENTER_CRITICAL(); p = paketFunk; neuesPaket = false; taskEXIT_CRITICAL();
    helm = blick::auspacken(p);
  }
  uint32_t alter = jeEmpfangen ? millis() - tPaket : 99999;
  if (blickR.kalibriert && alter < blick::FUNK_HALTEN_MS) kopf = blickR.rechnen(helm, lage.q, dt);
  servos(regler.neu(kopf, alter, blickR.kalibriert, dt));

  if (millis() - tLicht > 50) {
    tLicht = millis();
    akkuV += 0.05f*(analogRead(P_AKKU)*3.0f/4096*127/27 - akkuV);
    grad = blick::ntcGrad(analogRead(P_NTC)*3.0f/4096, 3.3f);
    blick::Licht l = blick::licht(stufe, grad, akkuV);
    if (tQuitt && millis() - tQuitt < 400) l = { l.fern*.3f, l.breit*.3f };   // kurzes Abdunkeln = kalibriert
    leds(l);
#if TROCKENTEST
    static uint8_t z = 0;
    if (++z % 10 == 0) {
      Serial.print("Nick Lampe (vorne hoch = +) "); Serial.print(asinf(blick::dreh(lage.q, { 1, 0, 0 }).z)/blick::RAD, 1);
      Serial.print(" | Kopf "); Serial.print(kopf.schwenk, 1); Serial.print(" / "); Serial.print(kopf.neig, 1);
      Serial.print(" | Servo "); Serial.print(regler.ist.schwenk, 1); Serial.print(" / "); Serial.print(regler.ist.neig, 1);
      Serial.print(" | Signal ms "); Serial.print(alter); Serial.print(" | Grad "); Serial.print(grad, 1);
      Serial.print(" | Akku V "); Serial.println(akkuV, 2);
    }
#endif
  }
}
