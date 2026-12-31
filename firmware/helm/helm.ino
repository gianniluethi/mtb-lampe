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
uint32_t tAkku = 0, tFunk = 0;
blick::Paket ausgang; volatile bool ausgangNeu = false;   // von loop() an senden()
bool jedes2 = false;

uint8_t akkuProzent() {
  float v = analogRead(PIN_VBAT)*3.0f/4096*2.961f;             // Teiler 1M / 510k auf dem Board
  return (uint8_t)blick::klemm((v - 3.5f)/(4.15f - 3.5f)*100, 0, 100);
}

// Laeuft als eigene Aufgabe: Bei gestoertem Funk wartet notify() bis 100 ms. In loop() ginge dabei die Drehung verloren.
void senden() {
  imu::fuettern(1);
  if (!ausgangNeu) { delay(1); return; }
  blick::Paket p;
  taskENTER_CRITICAL(); p = ausgang; ausgangNeu = false; taskEXIT_CRITICAL();
  if (Bluefruit.connected()) richtung.notify(&p, sizeof p);
}

void setup() {
  imu::wachhund(2);
  Serial.begin(115200);
  pinMode(VBAT_ENABLE, OUTPUT); digitalWrite(VBAT_ENABLE, LOW);  // immer LOW lassen, schuetzt P0.31 beim Laden
  analogReference(AR_INTERNAL_3_0); analogReadResolution(12);
  imu::start();                                                // fehlt der Sensor, versucht es loop() jede Sekunde wieder

  NRF_RNG->TASKS_START = 1;                                    // Zufall aus der Hardware, vor dem Start des Funks
  for (int i = 0; i < 2; i++) { NRF_RNG->EVENTS_VALRDY = 0; while (!NRF_RNG->EVENTS_VALRDY) {} sitzung = sitzung << 8 | (NRF_RNG->VALUE & 0xFF); }
  NRF_RNG->TASKS_STOP = 1;
  imu::fuettern(0); imu::fuettern(1);
  Bluefruit.begin(1, 0);
  imu::fuettern(0); imu::fuettern(1);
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
  Scheduler.startLoop(senden);
}

void loop() {
  imu::fuettern();
  if (millis() - tFunk > 5000) {                                // Lampe muss den Helm immer finden koennen
    tFunk = millis();
    if (!Bluefruit.connected() && !Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.start(0);
  }
  blick::V3 g, a; float dt;
  static bool aus = false;
  imu::Stand s = imu::lesen(g, a, dt, +1);
  if (s == imu::AUSFALL) {                                      // nichts senden: die Lampe geht nach 0.3 s geradeaus
    if (!aus) { aus = true; sitzung++; lage.neustart(); }       // Drehung verloren: neue Sitzung, Lampe verlangt neue Kalibrierung
#if DIAGNOSE
    static uint32_t tMeldung = 0;
    if (millis() - tMeldung > 1000) { tMeldung = millis(); Serial.println("Lagesensor fehlt oder misst Unsinn (Version 'Sense'?)"); }
#endif
  }
  if (s != imu::NEU) { delay(1); return; }
  aus = false;
  lage.neu(g, a, dt);
  if (millis() - tAkku > 10000 || tAkku == 0) { tAkku = millis() | 1; akku = akkuProzent(); }
  jedes2 = !jedes2;
  if (!jedes2) return;
  blick::V3 gk { g.x - lage.bias.x, g.y - lage.bias.y, g.z - lage.bias.z };
  blick::Paket p = blick::packen(blick::schritt(lage.q, gk, blick::VORHALT_S), nr++, akku, sitzung, lage.gelernt);
  taskENTER_CRITICAL(); ausgang = p; ausgangNeu = true; taskEXIT_CRITICAL();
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
