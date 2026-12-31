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
inline bool start() {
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
  return true;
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
inline bool neu(blick::V3& g, blick::V3& a, int vorne) {
  uint8_t s, b[12];
  if (!lies(0x1E, &s, 1) || (s & 3) != 3 || !lies(0x22, b, 12)) return false;
  int16_t v[6]; for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[2*i] | b[2*i+1] << 8);
  const float kg = 0.035f*blick::RAD, ka = 0.000244f;
  g = achsen(v[0]*kg, v[1]*kg, v[2]*kg, vorne);
  a = achsen(v[3]*ka, v[4]*ka, v[5]*ka, vorne);
  return true;
}
// Watchdog: Haengt das Programm 2 s (die Sensorabfrage wartet im Boardpaket ohne Zeitlimit), startet der Rechner neu.
// Der Bootloader fuettert ihn selbst, Hochladen ueber USB geht darum weiterhin.
inline void wachhund() {
  NRF_WDT->CONFIG = WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos;
  NRF_WDT->CRV = 2*32768;
  NRF_WDT->RREN = 1;
  NRF_WDT->TASKS_START = 1;
}
inline void fuettern() { NRF_WDT->RR[0] = WDT_RR_RR_Reload; }
}  // namespace imu
