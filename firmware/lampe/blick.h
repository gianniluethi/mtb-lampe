// blick.h - Rechenkern der Blicksteuerung (ohne Arduino-Abhaengigkeit, auf dem PC testbar)
// Achsen: x = vorne, y = links, z = oben. Schwenken + = links, Neigen + = hoch. Winkel in Grad.
// Diese Datei liegt identisch in helm/ und lampe/.
#pragma once
#include <math.h>
#include <stdint.h>

namespace blick {

// ---------- Einstellungen ----------
const float SCHWENK_MAX = 60, NEIG_HOCH = 5, NEIG_RUNTER = -25;  // Blendschutz-Grenzen
const float AUGE_H = 1.65f, LAMPE_H = 1.05f, AUGE_DX = 0.38f;    // m: an deinem Bike nachmessen
const float TEMPO_MAX = 500;            // Grad/s, knapp unter Servo-Leerlauf (533 bei 7.5 V)
const float NOTFALL_NEIG = -8;          // Lampenstellung ohne Helmsignal
const uint32_t FUNK_HALTEN_MS = 300;    // so lange letzte Richtung halten
const float VORHALT_S = 0.020f;         // Helm rechnet die Funkverzoegerung voraus

const float RAD = 0.01745329252f;
inline float klemm(float v, float a, float b) { return v < a ? a : v > b ? b : v; }

struct V3 { float x, y, z; };
struct Q  { float w, x, y, z; };
inline Q mal(Q a, Q b) {
  return { a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z, a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
           a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x, a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w };
}
inline Q konj(Q q) { return { q.w, -q.x, -q.y, -q.z }; }
inline Q norm(Q q) {
  float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (!(n > 1e-6f)) return { 1, 0, 0, 0 };
  return { q.w/n, q.x/n, q.y/n, q.z/n };
}
inline V3 dreh(Q q, V3 v) { Q r = mal(mal(q, { 0, v.x, v.y, v.z }), konj(q)); return { r.x, r.y, r.z }; }
inline Q umZ(float rad) { return { cosf(rad/2), 0, 0, sinf(rad/2) }; }
inline Q schritt(Q q, V3 g, float dt) {            // g in rad/s, Koerperachsen
  float n = sqrtf(g.x*g.x + g.y*g.y + g.z*g.z), h = n*dt/2, s = n > 1e-6f ? sinf(h)/n : dt/2;
  return norm(mal(q, { cosf(h), g.x*s, g.y*s, g.z*s }));
}
inline float gier(Q q) { V3 v = dreh(q, { 1, 0, 0 }); return atan2f(v.y, v.x); }

// ---------- Lage aus Drehraten- und Beschleunigungssensor ----------
class Lage {
 public:
  Q q { 1, 0, 0, 0 };
  V3 bias { 0, 0, 0 };
  bool bereit = false;
  void neu(V3 g, V3 a, float dt) {                 // g rad/s, a in g
    float an = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z);
    ruhe(g, an, dt);
    g = { g.x - bias.x, g.y - bias.y, g.z - bias.z };
    if (!bereit && an > 0.8f && an < 1.2f) {       // Start: Schwerkraft uebernehmen
      float roll = atan2f(a.y, a.z), nick = atan2f(-a.x, sqrtf(a.y*a.y + a.z*a.z));
      q = norm(mal({ cosf(nick/2), 0, sinf(nick/2), 0 }, { cosf(roll/2), sinf(roll/2), 0, 0 }));
      bereit = true;
    } else if (an > 0.7f && an < 1.3f) {           // Stoesse ignorieren, sonst sanft nachfuehren
      V3 o = dreh(konj(q), { 0, 0, 1 });
      V3 e { (a.y*o.z - a.z*o.y)/an, (a.z*o.x - a.x*o.z)/an, (a.x*o.y - a.y*o.x)/an };
      const float kp = 0.35f;
      g = { g.x + kp*e.x, g.y + kp*e.y, g.z + kp*e.z };
    }
    q = schritt(q, g, dt);
  }
 private:
  V3 mitte { 0, 0, 0 }; float t = 0;
  void ruhe(V3 g, float an, float dt) {            // Nullpunkt lernen, wenn 1 s alles still ist
    V3 d { g.x - mitte.x, g.y - mitte.y, g.z - mitte.z };
    float ab = sqrtf(d.x*d.x + d.y*d.y + d.z*d.z), gr = sqrtf(g.x*g.x + g.y*g.y + g.z*g.z);
    float k = dt/0.3f; if (k > 1) k = 1;
    mitte = { mitte.x + k*d.x, mitte.y + k*d.y, mitte.z + k*d.z };
    if (ab < 0.8f*RAD && gr < 6*RAD && fabsf(an - 1) < 0.05f) t += dt; else t = 0;
    if (t > 1) { float b = dt; bias = { bias.x + b*(mitte.x-bias.x), bias.y + b*(mitte.y-bias.y), bias.z + b*(mitte.z-bias.z) }; }
  }
};

// ---------- Funkpaket Helm -> Lampe ----------
struct __attribute__((packed)) Paket { uint8_t nr, akku; int16_t q[4]; };
inline Paket packen(Q q, uint8_t nr, uint8_t akku) {
  Paket p; p.nr = nr; p.akku = akku;
  float v[4] = { q.w, q.x, q.y, q.z };
  for (int i = 0; i < 4; i++) p.q[i] = (int16_t)lrintf(klemm(v[i], -1, 1)*32767);
  return p;
}
inline Q auspacken(const Paket& p) { return norm({ p.q[0]/32767.f, p.q[1]/32767.f, p.q[2]/32767.f, p.q[3]/32767.f }); }

// ---------- Kopfrichtung relativ zum Lenker ----------
struct Winkel { float schwenk, neig; };
class Richtung {
 public:
  bool kalibriert = false;
  void kalibrieren(Q helm, Q lenker) {             // Bike gerade und eben, Blick geradeaus
    aH = norm(mal(konj(helm), umZ(gier(helm))));
    aL = norm(mal(konj(lenker), umZ(gier(lenker))));
    psi = gier(lenker) - gier(helm);
    kalibriert = true;
  }
  Winkel rechnen(Q helm, Q lenker, float dt) {
    V3 v = dreh(mal(helm, aH), { 1, 0, 0 });
    v = dreh(umZ(psi), v);
    v = dreh(konj(mal(lenker, aL)), v);
    Winkel w { atan2f(v.y, v.x)/RAD, asinf(klemm(v.z, -1, 1))/RAD };
    // Drift: im Mittel schaut man nach vorne, also Nullpunkt langsam nachziehen
    float tau = fabsf(w.schwenk) < 20 ? 25.f : 60.f;
    psi -= w.schwenk*RAD*dt/tau;
    return w;
  }
 private:
  Q aH { 1, 0, 0, 0 }, aL { 1, 0, 0, 0 }; float psi = 0;
};

// Lampe sitzt tiefer und weiter vorne als das Auge: gleicher Bodenpunkt, anderer Winkel
inline float augeZuLampe(float neig) {
  if (neig >= -0.5f) return neig*LAMPE_H/AUGE_H;
  float d = AUGE_H/tanf(-neig*RAD) - AUGE_DX;
  return d < 0.3f ? -90 : -atanf(LAMPE_H/d)/RAD;
}

// ---------- Regler: Grenzen, Glaettung, Notfall ----------
class Regler {
 public:
  Winkel ist { 0, NOTFALL_NEIG };
  bool notfall = true;
  Winkel neu(Winkel kopf, uint32_t signalAlterMs, bool gueltig, float dt) {
    notfall = !gueltig || signalAlterMs > FUNK_HALTEN_MS;
    float maxT = TEMPO_MAX;
    if (notfall) { ziel = { 0, NOTFALL_NEIG }; maxT = 60; }
    else if (isfinite(kopf.schwenk) && isfinite(kopf.neig))
      ziel = { klemm(kopf.schwenk, -SCHWENK_MAX, SCHWENK_MAX), klemm(augeZuLampe(kopf.neig), NEIG_RUNTER, NEIG_HOCH) };
    ist.schwenk = achse(ist.schwenk, ziel.schwenk, vS, maxT, dt);
    ist.neig = klemm(achse(ist.neig, ziel.neig, vN, maxT, dt), NEIG_RUNTER, NEIG_HOCH);
    ist.schwenk = klemm(ist.schwenk, -SCHWENK_MAX, SCHWENK_MAX);
    return ist;
  }
 private:
  Winkel ziel { 0, NOTFALL_NEIG }; float vS = 0, vN = 0;
  // Ruhig bei kleinen, schnell bei grossen Abweichungen
  static float achse(float x, float z, float& v, float maxT, float dt) {
    float e = z - x, fc = klemm(1.5f + 3.0f*fabsf(e), 1.5f, 35.f);   // Hz
    float k = 1 - expf(-6.2832f*fc*dt);
    v = klemm(e*k/dt, -maxT, maxT);
    return x + v*dt;
  }
};

// ---------- Licht: Stufen, Waerme, Akku ----------
struct Licht { float fern, breit; };
const Licht STUFEN[3] = { { .40f, .25f }, { .70f, .60f }, { 1, 1 } };   // Eco, Normal, Boost
inline float ntcGrad(float volt, float vcc) {      // 10k NTC (B3950) nach GND, 10k nach 3V3
  if (volt < 0.05f || volt > 2.95f) return NAN;
  float r = 10000*volt/(vcc - volt);
  return 1/(1/298.15f + logf(r/10000)/3950) - 273.15f;
}
inline Licht licht(int stufe, float grad, float akkuV) {
  Licht l = STUFEN[stufe < 0 ? 0 : stufe > 2 ? 2 : stufe];
  float g = isnan(grad) ? 0.40f : klemm((75 - grad)/15, 0.15f, 1);    // ab 60 Grad dimmen, 75 = Minimum
  if (akkuV < 9.6f) g = fminf(g, 0.12f); else if (akkuV < 10.2f) g = fminf(g, 0.40f);
  return { fminf(l.fern, g), fminf(l.breit, g) };
}
inline uint16_t servoUs(float grad, float vorz, float trimUs) {       // KST X08: 1000/1500/2000 us = -60/0/+60
  return (uint16_t)klemm(1500 + trimUs + vorz*grad*500/60, 950, 2050);
}
}  // namespace blick
