// Helmsensor: misst die Kopfrichtung und funkt sie ~100x pro Sekunde an die Lampe.
// Board: "Seeed XIAO nRF52840 Sense" aus dem Paket "Seeed nRF52 Boards" (NICHT mbed).
// Einbau: Bestueckung oben, USB-Buchse und Pfeil zeigen nach vorne.
#include <bluefruit.h>
#include "blick.h"
#include "imu.h"
#include "funk.h"

#define DIAGNOSE 0        // 1 = Werte ueber USB ausgeben (Achsen pruefen)

BLEService dienst(FUNK_DIENST);
BLECharacteristic richtung(FUNK_RICHTUNG);
blick::Lage lage;
uint8_t nr = 0, akku = 100;
uint16_t sitzung = 0;                             // bei jedem Einschalten neu, siehe blick.h
uint32_t tMess = 0, tAkku = 0, tStart = 0;
bool jedes2 = false;

uint8_t akkuProzent() {
  float v = analogRead(PIN_VBAT)*3.0f/4096*2.961f;             // Teiler 1M / 510k auf dem Board
  return (uint8_t)blick::klemm((v - 3.5f)/(4.15f - 3.5f)*100, 0, 100);
}

void setup() {
  Serial.begin(115200);
  pinMode(VBAT_ENABLE, OUTPUT); digitalWrite(VBAT_ENABLE, LOW);  // immer LOW lassen, schuetzt P0.31 beim Laden
  analogReference(AR_INTERNAL_3_0); analogReadResolution(12);
  while (!imu::start()) { Serial.println("Lagesensor fehlt: ist es die Version 'Sense'?"); delay(1000); }

  NRF_RNG->TASKS_START = 1;                                    // Zufall aus der Hardware, vor dem Start des Funks
  for (int i = 0; i < 2; i++) { NRF_RNG->EVENTS_VALRDY = 0; while (!NRF_RNG->EVENTS_VALRDY) {} sitzung = sitzung << 8 | (NRF_RNG->VALUE & 0xFF); }
  NRF_RNG->TASKS_STOP = 1;
  Bluefruit.begin(1, 0);
  Bluefruit.setTxPower(4);
  Bluefruit.setName("MTB-Helm");
  Bluefruit.autoConnLed(false);
  Bluefruit.Periph.setConnInterval(6, 6);                      // 7.5 ms, schnellstes BLE-Intervall
  dienst.begin();
  richtung.setProperties(CHR_PROPS_NOTIFY);
  richtung.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  richtung.setFixedLen(sizeof(blick::Paket));
  richtung.begin();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(dienst);
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.start(0);
  tMess = micros();
  imu::wachhund();
}

void loop() {
  imu::fuettern();
  blick::V3 g, a;
  if (!imu::neu(g, a, +1)) {
    if (micros() - tMess > 500000 && millis() - tStart > 1000) { tStart = millis(); imu::start(); }   // Sensor ausgefallen: neu starten
    delay(1); return;
  }
  uint32_t t = micros(); float dt = (t - tMess)*1e-6f; tMess = t;
  if (dt <= 0 || dt > 0.05f) dt = 0.0048f;
  lage.neu(g, a, dt);
  if (millis() - tAkku > 10000 || tAkku == 0) { tAkku = millis() | 1; akku = akkuProzent(); }
  jedes2 = !jedes2;
  if (!jedes2) return;
  blick::V3 gk { g.x - lage.bias.x, g.y - lage.bias.y, g.z - lage.bias.z };
  blick::Paket p = blick::packen(blick::schritt(lage.q, gk, blick::VORHALT_S), nr++, akku, sitzung, lage.gelernt);
  if (Bluefruit.connected()) richtung.notify(&p, sizeof p);
#if DIAGNOSE
  static uint8_t z = 0;
  if (++z % 20 == 0) {
    blick::V3 v = blick::dreh(lage.q, { 1, 0, 0 });
    Serial.print("Gier "); Serial.print(blick::gier(lage.q)/blick::RAD, 1);
    Serial.print("  Nick (vorne hoch = +) "); Serial.print(asinf(v.z)/blick::RAD, 1);
    Serial.print(lage.gelernt ? "  Nullpunkt ok" : "  Nullpunkt fehlt"); Serial.print("  Akku % "); Serial.println(akku);
  }
#endif
}
