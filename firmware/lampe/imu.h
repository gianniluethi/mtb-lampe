// imu.h - LSM6DS3TR-C auf dem XIAO nRF52840 Sense (Wire1). Liegt identisch in helm/ und lampe/.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "blick.h"

namespace imu {
const uint8_t ADR = 0x6A;
inline void schreib(uint8_t r, uint8_t v) { Wire1.beginTransmission(ADR); Wire1.write(r); Wire1.write(v); Wire1.endTransmission(); }
inline bool lies(uint8_t r, uint8_t* b, uint8_t n) {
  Wire1.beginTransmission(ADR); Wire1.write(r);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(ADR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire1.read();
  return true;
}
static bool eingerichtet = false;
inline bool start() {
  eingerichtet = false;
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);        // Sensor kurz stromlos: loest auch einen haengenden Sensor
  delay(20);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  NRF_P1->PIN_CNF[8] = 1UL | (3UL << 8);           // P1.08 als Ausgang mit hohem Strom: versorgt den Sensor
  delay(30);
  Wire1.begin(); Wire1.setClock(400000);
  uint8_t id = 0;
  if (!lies(0x0F, &id, 1) || id != 0x6A) return false;
  schreib(0x12, 0x44);                             // BDU, Adresse automatisch hochzaehlen
  schreib(0x10, 0x5C);                             // Beschleunigung 208 Hz, +-8 g
  schreib(0x11, 0x58);                             // Drehrate 208 Hz, +-1000 Grad/s
  uint8_t k[3];                                    // zuruecklesen: mit falschem Messbereich waeren alle Winkel falsch
  return eingerichtet = lies(0x10, k, 3) && k[0] == 0x5C && k[1] == 0x58 && (k[2] & 0x44) == 0x44;
}
// Einbau: Bestueckung nach oben. vorne = +1: USB-Buchse zeigt nach vorne (Helm), -1: nach hinten (Lampe).
// SENSOR_VIERTEL: Viertelumdrehungen, falls der Chip anders auf der Platine sitzt als angenommen (0..3).
// Wird einmal beim Probelauf ermittelt, siehe Anleitung "Achsen pruefen". In beiden Ordnern gleich setzen.
#define SENSOR_VIERTEL 0
inline blick::V3 achsen(float x, float y, float z, int vorne) {
  int n = (SENSOR_VIERTEL + (vorne < 0 ? 2 : 0)) & 3;
  if (n == 1) return { -y,  x, z };
  if (n == 2) return { -x, -y, z };
  if (n == 3) return {  y, -x, z };
  return { x, y, z };
}
static blick::Sensorwache wache;
enum Stand : uint8_t { WARTEN, NEU, AUSFALL };
inline Stand neu(blick::V3& g, blick::V3& a, int vorne) {
  uint8_t s, b[12];
  if (!eingerichtet || !lies(0x1E, &s, 1) || (s & 3) != 3 || !lies(0x22, b, 12)) return WARTEN;
  int16_t v[6]; for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[2*i] | b[2*i+1] << 8);
  if (!wache.neu(v)) return AUSFALL;
  const float kg = 0.035f*blick::RAD, ka = 0.000244f;
  g = achsen(v[0]*kg, v[1]*kg, v[2]*kg, vorne);
  a = achsen(v[3]*ka, v[4]*ka, v[5]*ka, vorne);
  return NEU;
}
// Wie neu(), dazu die Zeit seit der letzten Messung. AUSFALL heisst: Die Drehung seit der letzten Messung ist nicht
// mehr bekannt, wer danach weitermacht, muss neu kalibrieren. Waehrenddessen wird der Sensor jede Sekunde neu gestartet.
inline Stand lesen(blick::V3& g, blick::V3& a, float& dt, int vorne) {
  static bool erst = true, aus = false; static uint32_t tGut = 0, tMess = 0, tStart = 0;
  if (erst) { erst = false; tGut = tStart = millis(); tMess = micros(); }
  Stand s = neu(g, a, vorne);
  if (aus && s == NEU) { aus = false; tGut = millis(); tMess = micros(); return WARTEN; }   // wieder da: ab hier neu messen
  if (s == AUSFALL || millis() - tGut > blick::SENSOR_LUECKE_MS) aus = true;
  if (aus) { if (millis() - tStart > 1000) { start(); tStart = millis(); } return AUSFALL; }
  if (s != NEU) return WARTEN;
  uint32_t t = micros(); dt = (t - tMess)*1e-6f; tMess = t; tGut = millis();
  if (!(dt > 0.0005f && dt < 0.2f)) dt = 0.0048f;
  return NEU;
}
// Watchdog: Haengt eine Aufgabe 2 s (die Sensorabfrage wartet im Boardpaket ohne Zeitlimit), startet der Rechner neu.
// Der Bootloader fuettert ihn selbst, Hochladen ueber USB geht darum weiterhin.
// aufgaben: 1 = nur loop(), 2 = zusaetzlich eine zweite Aufgabe. Jede muss sich selbst melden.
inline void wachhund(uint8_t aufgaben) {
  NRF_WDT->CONFIG = WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos;
  NRF_WDT->CRV = 2*32768;
  NRF_WDT->RREN = aufgaben == 2 ? 3 : 1;
  NRF_WDT->TASKS_START = 1;
}
inline void fuettern(uint8_t aufgabe = 0) { NRF_WDT->RR[aufgabe] = WDT_RR_RR_Reload; }
}  // namespace imu
