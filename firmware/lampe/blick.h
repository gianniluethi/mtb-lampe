// blick.h - Rechenkern der Blicksteuerung (ohne Arduino-Abhaengigkeit, auf dem PC testbar)
// Achsen: x = vorne, y = links, z = oben. Schwenken + = links, Neigen + = hoch. Winkel in Grad.
// Diese Datei liegt identisch in helm/ und lampe/.
#pragma once
#include <math.h>
#include <stdint.h>

namespace blick {

// ---------- Einstellungen ----------
const float SCHWENK_MAX = 60, NEIG_HOCH = 5, NEIG_RUNTER = -25;  // Blendschutz-Grenzen
const float KOPF_MAX = 100, KOPF_MAX_S = 2;  // weiter dreht niemand den Kopf: laenger als 2 s heisst, der Bezug stimmt nicht mehr
const float AUGE_H = 1.65f, LAMPE_H = 1.05f, AUGE_DX = 0.38f;    // m: an deinem Bike nachmessen
const float TEMPO_MAX = 420;            // Grad/s, knapp unter Servo-Leerlauf bei fast leerem 2S-Akku (430 bei 6.4 V)
const float NOTFALL_NEIG = -8;          // Lampenstellung ohne Helmsignal
const uint32_t FUNK_HALTEN_MS = 300;    // so lange letzte Richtung halten
const uint32_t SENSOR_LUECKE_MS = 100;  // laenger ohne Messwert: die Drehung dazwischen fehlt, neu kalibrieren
const float VORHALT_S = 0.020f;         // Helm rechnet die Funkverzoegerung voraus
const float NULL_WANDERN = 1.0f;        // Grad/s: so weit darf der gelernte Nullpunkt spaeter noch wandern (Temperatur)
const uint8_t HELM_AKKU_TIEF = 20;      // Prozent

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
// Alter des letzten Pakets. Kommt es genau waehrend der Abfrage an, waere die Differenz negativ: dann ist es frisch.
inline uint32_t alterMs(uint32_t jetzt, uint32_t paket) { int32_t d = (int32_t)(jetzt - paket); return d < 0 ? 0 : (uint32_t)d; }
inline float gier(Q q) { V3 v = dreh(q, { 1, 0, 0 }); return atan2f(v.y, v.x); }

// ---------- Sind die Rohwerte glaubwuerdig? (Drehrate x/y/z, Beschleunigung x/y/z) ----------
class Sensorwache {
 public:
  bool neu(const int16_t v[6]) {                   // false = diesen Werten nicht trauen
    bool gleich = true, satt = false; float a2 = 0;
    for (int i = 0; i < 6; i++) {
      gleich = gleich && v[i] == alt[i]; alt[i] = v[i];
      if (i < 3) satt = satt || v[i] > 32700 || v[i] < -32700; else a2 += (float)v[i]*v[i];
    }
    zaehl(nGleich, gleich);                        // ein echter Sensor rauscht immer
    zaehl(nSatt, satt);                            // schneller als der Messbereich: Drehung ist verloren
    zaehl(nLeer, a2 < 820.f*820.f);                // unter 0.2 g: so lange faellt niemand
    return nGleich < 20 && nSatt < 5 && nLeer < 300;
  }
 private:
  int16_t alt[6] = { 0, 0, 0, 0, 0, 0 }; uint16_t nGleich = 0, nSatt = 0, nLeer = 0;
  static void zaehl(uint16_t& n, bool ja) { n = ja ? (n < 1000 ? n + 1 : n) : 0; }
};

// ---------- Abschaltung: niemand faehrt mehr ----------
// Zaehlt nur, wenn das Bike steht UND der Kopf still ist oder der Helm aus ist. Wer den Helm traegt, bewegt ihn immer.
// Verglichen wird ueber je 1 s, damit langsames Wandern des Helmsensors nicht als Bewegung gilt.
const int AUS_NACH_S = 30*60;
class Abschaltung {
 public:
  void wach() { n = 0; }
  bool neu(bool steht, bool signal, Q helm, float dt) {     // true = Servos und Funk duerfen aus
    if (!steht) n = 0;
    if (!signal) war = false;
    if ((t += dt) >= 1) {
      t -= 1; n++;
      float c = fabsf(alt.w*helm.w + alt.x*helm.x + alt.y*helm.y + alt.z*helm.z);
      if (signal && war && c < 0.99966f) n = 0;             // Kopf mehr als 3 Grad in 1 s gedreht
      alt = helm; war = signal;
    }
    return n >= AUS_NACH_S;
  }
 private:
  Q alt { 1, 0, 0, 0 }; float t = 0; int n = 0; bool war = false;
};

// ---------- Lage aus Drehraten- und Beschleunigungssensor ----------
class Lage {
 public:
  Q q { 1, 0, 0, 0 };
  V3 bias { 0, 0, 0 };
  bool bereit = false;
  bool gelernt = false;                            // Nullpunkt der Drehrate ist bekannt
  // Nach einer Messluecke: Lage neu aus der Schwerkraft holen, der gelernte Nullpunkt bleibt
  void neustart() { bereit = false; seit = 0; t = 0; unruhe = 1; }
  bool steht() const { return bereit && seit > 1 && unruhe < 0.2f; }        // Bike steht: 12 Grad/s, wenig Ruetteln
  void neu(V3 g, V3 a, float dt) {                 // g rad/s, a in g
    float an = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z);
    ruhe(g, an, dt);
    g = { g.x - bias.x, g.y - bias.y, g.z - bias.z };
    seit += dt;
    float u = sqrtf(g.x*g.x + g.y*g.y + g.z*g.z) + fabsf(an - 1);
    unruhe += (dt < 0.4f ? dt/0.4f : 1)*(u - unruhe);
    if (!bereit && an > 0.8f && an < 1.2f) {       // Start: Schwerkraft uebernehmen
      float roll = atan2f(a.y, a.z), nick = atan2f(-a.x, sqrtf(a.y*a.y + a.z*a.z));
      q = norm(mal({ cosf(nick/2), 0, sinf(nick/2), 0 }, { cosf(roll/2), sinf(roll/2), 0, 0 }));
      bereit = true; lot = { 0, 0, 1 };
    } else {
      // Ruetteln: Eine einzelne Messung zeigt irgendwohin. Darum die Schwerkraft im festen Raum ueber 0.5 s mitteln,
      // harte Schlaege weglassen, und erst mit dem Mittelwert sanft nachfuehren.
      if (an < 3) { V3 w = dreh(q, a); float k = dt/(seit < 3 ? 0.1f : 0.5f); if (k > 1) k = 1;
        lot = { lot.x + k*(w.x-lot.x), lot.y + k*(w.y-lot.y), lot.z + k*(w.z-lot.z) }; }
      a = dreh(konj(q), lot); an = sqrtf(a.x*a.x + a.y*a.y + a.z*a.z);
      if (an > 0.7f && an < 1.3f) {
        V3 o = dreh(konj(q), { 0, 0, 1 });
        V3 e { (a.y*o.z - a.z*o.y)/an, (a.z*o.x - a.x*o.z)/an, (a.x*o.y - a.y*o.x)/an };
        const float kp = seit < 3 ? 2.0f : gelernt ? 0.10f : 0.35f;   // nach dem Start schnell, dann schwach, damit Bremsen und Kurven die Lage kaum verziehen
        g = { g.x + kp*e.x, g.y + kp*e.y, g.z + kp*e.z };
      }
    }
    q = schritt(q, g, dt);
  }
 private:
  V3 lot { 0, 0, 1 };                              // gemittelte Schwerkraft im festen Raum
  V3 mitte { 0, 0, 0 }, start { 0, 0, 0 }; float t = 0, seit = 0, unruhe = 1;
  void ruhe(V3 g, float an, float dt) {            // Nullpunkt lernen, wenn 1 s alles still ist
    V3 d { g.x - mitte.x, g.y - mitte.y, g.z - mitte.z };
    float ab = sqrtf(d.x*d.x + d.y*d.y + d.z*d.z), gr = sqrtf(g.x*g.x + g.y*g.y + g.z*g.z);
    float k = dt/0.3f; if (k > 1) k = 1;
    mitte = { mitte.x + k*d.x, mitte.y + k*d.y, mitte.z + k*d.z };
    if (ab < 0.8f*RAD && gr < 6*RAD && fabsf(an - 1) < 0.05f) t += dt; else t = 0;
    if (t <= 1) return;
    // Eine lange, ruhige Kurve sieht fast aus wie Stillstand. Darum nach dem ersten Lernen nur noch kleine
    // Aenderungen zulassen, ausser alles bleibt 15 s lang voellig ruhig.
    V3 w { mitte.x - start.x, mitte.y - start.y, mitte.z - start.z };
    if (gelernt && t < 15 && sqrtf(w.x*w.x + w.y*w.y + w.z*w.z) > NULL_WANDERN*RAD) return;
    bias = { bias.x + dt*(mitte.x-bias.x), bias.y + dt*(mitte.y-bias.y), bias.z + dt*(mitte.z-bias.z) };
    if (t > 4 && (!gelernt || t > 19)) { start = bias; gelernt = true; }
  }
};

// ---------- Funkpaket Helm -> Lampe ----------
// sitzung: Zufallszahl, die der Helm bei jedem Einschalten neu waehlt. So merkt die Lampe einen Neustart.
struct __attribute__((packed)) Paket { uint8_t nr, akku, gelernt; uint16_t sitzung; int16_t q[4]; };
inline Paket packen(Q q, uint8_t nr, uint8_t akku, uint16_t sitzung, bool gelernt) {
  Paket p; p.nr = nr; p.akku = akku; p.sitzung = sitzung; p.gelernt = gelernt;
  float v[4] = { q.w, q.x, q.y, q.z };
  for (int i = 0; i < 4; i++) p.q[i] = (int16_t)lrintf(klemm(v[i], -1, 1)*32767);
  return p;
}
inline Q auspacken(const Paket& p) { return norm({ p.q[0]/32767.f, p.q[1]/32767.f, p.q[2]/32767.f, p.q[3]/32767.f }); }

// Nullen, Datenmuell oder ein fremdes Format gelten nicht als Signal
inline bool gueltig(const Paket& p) {
  float s = 0; for (int i = 0; i < 4; i++) { float v = p.q[i]/32767.f; s += v*v; }
  return s > 0.95f && s < 1.05f && p.akku <= 100 && p.gelernt <= 1;
}

// ---------- Kopfrichtung relativ zum Lenker ----------
struct Winkel { float schwenk, neig; };
class Richtung {
 public:
  bool kalibriert = false;
  void kalibrieren(Q helm, Q lenker, uint16_t helmSitzung) {   // Bike gerade und eben, Blick geradeaus
    sitzung = helmSitzung;
    aH = norm(mal(konj(helm), umZ(gier(helm))));
    aL = norm(mal(konj(lenker), umZ(gier(lenker))));
    psi = gier(lenker) - gier(helm);
    kalibriert = true; fern = 0; alt = 0;
  }
  // Nach einem Neustart des Helms gilt die alte Kalibrierung nicht mehr: lieber fest geradeaus als falsch
  void pruefen(uint16_t helmSitzung) { if (helmSitzung != sitzung) kalibriert = false; }
  Winkel rechnen(Q helm, Q lenker, float dt) {
    V3 v = dreh(mal(helm, aH), { 1, 0, 0 });
    v = dreh(umZ(psi), v);
    v = dreh(konj(mal(lenker, aL)), v);
    Winkel w { atan2f(v.y, v.x)/RAD, asinf(klemm(v.z, -1, 1))/RAD };
    if (v.x*v.x + v.y*v.y < 0.0625f) { w.schwenk = alt; return w; }         // Blick fast senkrecht: seitlich ist unbestimmt
    alt = w.schwenk;
    if (fabsf(w.schwenk) > KOPF_MAX) { fern += dt; if (fern > KOPF_MAX_S) kalibriert = false; return w; }
    fern = 0;
    // Drift: im Mittel schaut man nach vorne, also Nullpunkt langsam nachziehen
    float tau = fabsf(w.schwenk) < 20 ? 25.f : 60.f;
    psi -= w.schwenk*RAD*dt/tau;
    return w;
  }
 private:
  Q aH { 1, 0, 0, 0 }, aL { 1, 0, 0, 0 }; float psi = 0, fern = 0, alt = 0; uint16_t sitzung = 0;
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
    if (!(dt > 0)) return ist;
    if (dt > 0.1f) dt = 0.1f;
    notfall = !gueltig || signalAlterMs > FUNK_HALTEN_MS || !isfinite(kopf.schwenk) || !isfinite(kopf.neig);
    maxT = notfall ? 60 : fminf(maxT + 800*dt, TEMPO_MAX);                  // nach einem Notfall in 0.5 s wieder auf volles Tempo
    if (notfall) ziel = { 0, NOTFALL_NEIG };
    else ziel = { klemm(kopf.schwenk, -SCHWENK_MAX, SCHWENK_MAX), klemm(augeZuLampe(kopf.neig), NEIG_RUNTER, NEIG_HOCH) };
    ist.schwenk = achse(ist.schwenk, ziel.schwenk, vS, maxT, dt);
    ist.neig = klemm(achse(ist.neig, ziel.neig, vN, maxT, dt), NEIG_RUNTER, NEIG_HOCH);
    ist.schwenk = klemm(ist.schwenk, -SCHWENK_MAX, SCHWENK_MAX);
    return ist;
  }
 private:
  Winkel ziel { 0, NOTFALL_NEIG }; float vS = 0, vN = 0, maxT = 60;
  // Ruhig bei kleinen, schnell bei grossen Abweichungen
  static float achse(float x, float z, float& v, float maxT, float dt) {
    float e = z - x, fc = klemm(1.5f + 3.0f*fabsf(e), 1.5f, 35.f);   // Hz
    float k = 1 - expf(-6.2832f*fc*dt);
    v = klemm(e*k/dt, -maxT, maxT);
    return x + v*dt;
  }
};

// ---------- Akku (2S, 7.2 V): das Licht regelt die Lupine selbst, hier geht es nur um die Servos ----------
const float AKKU_LEER = 6.3f, AKKU_WIEDER = 6.7f, AKKU_UNMOEGLICH = 9.0f;   // Volt
class Akku {
 public:
  bool neu(float volt) {                           // true = Lampe darf dem Blick folgen
    // Unter 6.3 V ist der Akku leer oder die Messleitung ab, ueber 9 V fehlt die Masse des Teilers: beides heisst geradeaus
    if (!(volt >= AKKU_LEER && volt <= AKKU_UNMOEGLICH)) folgen = false; else if (volt > AKKU_WIEDER) folgen = true;
    return folgen;
  }
 private:
  bool folgen = true;
};

// ---------- Taster: entprellt. Klemmt er schon beim Einschalten, zaehlt er erst nach dem Loslassen ----------
class Taster {
 public:
  enum Druck : uint8_t { NICHTS, KURZ, LANG };
  Druck neu(bool unten, uint32_t ms) {
    if (unten != roh) { roh = unten; tRoh = ms; }
    if (ms - tRoh >= 30) {
      if (!roh && !fest) frei = true;
      if (roh != fest) {
        fest = roh;
        if (fest) { tDruck = tRoh; erledigt = !frei; }
        else if (!erledigt) return KURZ;
      }
    }
    if (fest && !erledigt && ms - tDruck > 1000) { erledigt = true; return LANG; }
    return NICHTS;
  }
 private:
  bool roh = false, fest = false, frei = false, erledigt = false; uint32_t tRoh = 0, tDruck = 0;
};

// Quittung nach langem Druck: 1x nicken = gut, 3x nicken = gut, aber Helm-Akku fast leer.
// Kopfschuetteln = nicht kalibriert: Helmsignal fehlt, Bike bewegt sich oder Nullpunkt fehlt (beide 6 s ruhig hinlegen),
// Akku leer oder Sensor defekt
enum Geste : uint8_t { KEINE, NICKEN, DREIMAL, SCHUETTELN };
inline Geste quittung(bool kalibriert, uint8_t helmAkku) { return !kalibriert ? SCHUETTELN : helmAkku < HELM_AKKU_TIEF ? DREIMAL : NICKEN; }
inline Winkel zeigen(Winkel w, Geste g, uint32_t ms) {
  uint32_t teil = ms/250;                          // Viertelsekunden: Bewegung, Pause, Bewegung ...
  if (g == NICKEN  && teil == 0) w.neig -= 6;
  if (g == DREIMAL && teil < 6 && teil%2 == 0) w.neig -= 6;
  if (g == SCHUETTELN && teil < 6) w.schwenk += teil%2 ? -10 : 10;
  return { klemm(w.schwenk, -SCHWENK_MAX, SCHWENK_MAX), klemm(w.neig, NEIG_RUNTER, NEIG_HOCH) };
}
inline uint16_t servoUs(float grad, float vorz, float trimUs) {       // KST X08 Plus: 1000/1500/2000 us = -60/0/+60
  if (!isfinite(grad)) grad = 0;
  return (uint16_t)klemm(1500 + trimUs + vorz*grad*500/60, 950, 2050);
}
}  // namespace blick
