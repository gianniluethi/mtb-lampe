// Test des Rechenkerns auf dem PC:  clang++ -std=c++17 -O2 test.cpp -o test && ./test
#include "../lampe/blick.h"
#include <cstdio>
#include <random>
#include <functional>
#include <algorithm>
using namespace blick;
static int fehler = 0;
#define PRUEF(ok, ...) do { bool k = (ok); printf("%s  ", k ? "ok    " : "FEHLER"); printf(__VA_ARGS__); puts(""); if (!k) fehler++; } while (0)
static std::mt19937 rng(1);
static float r() {                                 // Normalverteilung selbst gerechnet: std::normal_distribution liefert je nach Compiler andere Zahlen
  float u = (rng() + 1.0) / 4294967297.0, v = rng() / 4294967296.0; return sqrtf(-2*logf(u))*cosf(6.2831853f*v); }
static Q euler(float gz, float ny, float rx) {   // Grad; Nicken + = vorne hoch
  float a = gz*RAD/2, b = -ny*RAD/2, c = rx*RAD/2;
  return norm(mal(mal({cosf(a),0,0,sinf(a)}, {cosf(b),0,sinf(b),0}), {cosf(c),sinf(c),0,0}));
}
// simulierter Sensor: wahre Lage -> Messwerte mit Einbaufehler, Nullpunktfehler, Rauschen, Stoessen
struct Sim { Q montage; V3 bias; float stoss; Q alt{1,0,0,0}; bool erst = true;
  void mess(Q wahr, float dt, V3& g, V3& a) {
    Q k = norm(mal(wahr, montage)); if (erst) { alt = k; erst = false; }
    Q d = mal(konj(alt), k); if (d.w < 0) d = {-d.w,-d.x,-d.y,-d.z}; alt = k;
    g = { 2*d.x/dt + bias.x*RAD + r()*.1f*RAD, 2*d.y/dt + bias.y*RAD + r()*.1f*RAD, 2*d.z/dt + bias.z*RAD + r()*.1f*RAD };
    V3 o = dreh(konj(k), {0,0,1}); a = { o.x + r()*stoss, o.y + r()*stoss, o.z + r()*stoss }; } };
struct Erg { float rmsS, rmsN, maxS, endS; };
static Erg fahrt(float sek, float restBias, std::function<void(float, Q&, Q&, float&, float&)> f) {
  const float dt = 1/208.f; Lage h, l; Richtung R; double s2 = 0, n2 = 0; int n = 0; float mx = 0, e = 0;
  Sim sh{euler(4, 12, -6), {1.2f,-.8f,.9f}, .01f}, sl{euler(-2, -5, 3), {-.7f,.5f,-1.1f}, .01f};
  V3 g, a; for (int i = 0; i < 208*6; i++) { sh.mess({1,0,0,0}, dt, g, a); h.neu(g, a, dt); sl.mess({1,0,0,0}, dt, g, a); l.neu(g, a, dt); }
  R.kalibrieren(h.q, l.q, 7); sh.stoss = .15f; sl.stoss = .4f; sh.bias.z += restBias;
  for (int i = 0; i < (int)(sek*208); i++) { float t = i*dt, ws, wn; Q wh, wl; f(t, wh, wl, ws, wn);
    sh.mess(wh, dt, g, a); h.neu(g, a, dt); sl.mess(wl, dt, g, a); l.neu(g, a, dt);
    Winkel w = R.rechnen(auspacken(packen(h.q, 0, 0, 7, true)), l.q, dt); e = w.schwenk - ws;
    s2 += e*e; n2 += (w.neig-wn)*(w.neig-wn); mx = std::max(mx, fabsf(e)); n++; }
  return { (float)sqrt(s2/n), (float)sqrt(n2/n), mx, e };
}
int main() {
  puts("-- Richtung");
  auto kurz = [](float t, float T) { return t < T ? 0.5f - 0.5f*cosf(6.2832f*t/T) : 0; };
  Erg e = fahrt(4, 0, [&](float t, Q& h, Q& l, float& s, float& n) { s = 40*kurz(t,2); n = -20*kurz(t,2); h = euler(s,n,0); l = euler(0,0,0); });
  PRUEF(e.rmsS < 3 && e.rmsN < 2, "Kopf dreht 40 / -20 Grad, Sensoren schief montiert: Fehler rms %.1f / %.1f", e.rmsS, e.rmsN);
  e = fahrt(6, 0, [&](float t, Q& h, Q& l, float& s, float& n) { float k = 90*(t/6); s = 0; n = 0; h = euler(k,0,0); l = euler(k,0,0); });
  PRUEF(e.maxS < 3, "Bike und Kopf fahren zusammen eine 90-Grad-Kurve: Lampe bleibt vorne, max %.1f Grad", e.maxS);
  e = fahrt(4, 0, [&](float t, Q& h, Q& l, float& s, float& n) { float k = 25*kurz(t,4); s = 0; n = 0; h = euler(0,0,k); l = euler(0,0,k); });
  PRUEF(e.maxS < 3 && e.rmsN < 2, "Schraeglage 25 Grad: max %.1f Grad", e.maxS);
  e = fahrt(4, 0, [&](float t, Q& h, Q& l, float& s, float& n) { float k = -20*kurz(t,4); s = 0; n = 0; h = euler(0,k,0); l = euler(0,k,0); });
  PRUEF(e.rmsN < 2, "Steilhang -20 Grad, Blick parallel zum Boden: Neigefehler rms %.1f", e.rmsN);
  for (float b : {.05f, .1f, .2f}) { e = fahrt(300, b, [&](float, Q& h, Q& l, float& s, float& n) { s = n = 0; h = l = {1,0,0,0}; });
    PRUEF(e.maxS < b*25*1.5f + 1.5f, "5 min Fahrt mit %.2f Grad/s Restdrift: max %.1f Grad (ohne Korrektur %.0f)", b, e.maxS, b*300); }

  puts("-- Abfahrt: 3.4 g Effektivwert am Lenker, alle 0.5 s ein Schlag mit 40 g, Sensor uebersteuert bei 8 g, je 8 Zufallsfolgen");
  for (bool prall : {false, true}) for (float hang : {-10.f, -25.f}) { bool heil = true; float mxS = 0, mxN = 0; double s2 = 0; int n = 0;   // prall: Schlag mit Rueckprall, Ruetteln ohne Gleichanteil
   for (int saat = 1; saat <= 8; saat++) { rng.seed(saat); const float dt = 1/208.f; Lage h, l; Richtung R; Sensorwache wh, wl; V3 g, a;
    Sim sh{euler(4, 12, -6), {1.2f,-.8f,.9f}, .01f}, sl{euler(-2, -5, 3), {-.7f,.5f,-1.1f}, .01f};
    auto roh = [&](Sensorwache& w, V3 gr, V3& be) {            // wie der echte Sensor: ganze Zahlen, bei 8 g und 1000 Grad/s ist Schluss
      auto z = [](float x) { return (int16_t)klemm(x, -32768, 32767); };
      int16_t v[6] = { z(gr.x/RAD/.035f), z(gr.y/RAD/.035f), z(gr.z/RAD/.035f), z(be.x/.000244f), z(be.y/.000244f), z(be.z/.000244f) };
      be = { v[3]*.000244f, v[4]*.000244f, v[5]*.000244f }; heil &= w.neu(v); };
    for (int i = 0; i < 208*6; i++) { sh.mess({1,0,0,0}, dt, g, a); h.neu(g, a, dt); sl.mess({1,0,0,0}, dt, g, a); l.neu(g, a, dt); }
    R.kalibrieren(h.q, l.q, 7); V3 rh{0,0,0}, rl{0,0,0}, th{0,0,0}, tl{0,0,0};
    for (int i = 0; i < 208*180; i++) { float t = i*dt, auf = std::min(t/3, 1.f);
      float lenk = auf*(12*sinf(6.2832f*.7f*t) + 1.5f*sinf(6.2832f*14*t)), nick = auf*(hang + 1.0f*sinf(6.2832f*11*t));   // Lenker schlaegt, Kopf bleibt ruhig
      sh.mess(euler(0, auf*hang, 0), dt, g, a);
      auto ruettle = [&](V3& zst, V3& tief, float eff, float schlag) {    // Ruetteln um 25 Hz, senkrecht staerker als quer
        float k = .53f, st = sqrtf((2-k)/k); zst = { zst.x + k*(r()*eff*.45f*st - zst.x), zst.y + k*(r()*eff*.35f*st - zst.y), zst.z + k*(r()*eff*.82f*st - zst.z) };
        float ts = fmodf(t, .5f), p = ts < .010f ? schlag*sinf(3.1416f*ts/.010f) : 0;
        if (prall) { if (ts >= .010f && ts < .110f) p = -schlag*.1f*sinf(3.1416f*(ts-.010f)/.1f);
          tief = { tief.x + .12f*(zst.x-tief.x), tief.y + .12f*(zst.y-tief.y), tief.z + .12f*(zst.z-tief.z) }; }
        a = { a.x + auf*(zst.x - tief.x - .5f*p), a.y + auf*(zst.y - tief.y + .2f*p), a.z + auf*(zst.z - tief.z + .84f*p) }; };
      ruettle(rh, th, .8f, 6); roh(wh, g, a); h.neu(g, a, dt);
      sl.mess(euler(lenk, nick, 0), dt, g, a); ruettle(rl, tl, 3.4f, 40); roh(wl, g, a); l.neu(g, a, dt);
      Winkel w = R.rechnen(auspacken(packen(h.q, 0, 0, 7, true)), l.q, dt);
      float eS = w.schwenk + lenk, eN = w.neig - (auf*hang - nick)*cosf(lenk*RAD); if (t > 3) { mxS = std::max(mxS, fabsf(eS)); mxN = std::max(mxN, fabsf(eN)); s2 += eS*eS; n++; } } }
    PRUEF(heil, "Hang %.0f Grad, 3 min%s: Schlaege gelten nicht als Sensorausfall", hang, prall ? " mit Rueckprall" : "");
    PRUEF(mxS < 6 && mxN < 5, "Hang %.0f Grad, 3 min%s: Richtung bleibt, Fehler hoechstens %.1f / %.1f Grad, rms %.1f", hang, prall ? " mit Rueckprall" : "", mxS, mxN, sqrt(s2/n)); }

  puts("-- Grenzen und Blendschutz");
  float minAbst = 180; bool drin = true; Regler rg;
  for (int i = 0; i < 400000; i++) { Winkel k { r()*90, r()*60 }; if (i % 9973 == 0) k.schwenk = NAN;
    Winkel w = rg.neu(k, i % 700, i % 5000 > 50, .0048f);
    drin &= w.schwenk >= -60 && w.schwenk <= 60 && w.neig >= -25 && w.neig <= 5;
    float ex = -AUGE_DX, ez = AUGE_H-LAMPE_H, en = sqrtf(ex*ex+ez*ez);
    minAbst = std::min(minAbst, acosf((cosf(w.neig*RAD)*cosf(w.schwenk*RAD)*ex + sinf(w.neig*RAD)*ez)/en)/RAD); }
  PRUEF(drin, "400'000 wilde Eingaben inkl. NaN: Winkel immer innerhalb der Grenzen");
  PRUEF(minAbst > 95, "kleinster Winkel Strahlmitte-Auge: %.0f Grad", minAbst);
  PRUEF(servoUs(60,1,0) == 2000 && servoUs(-60,1,0) == 1000 && servoUs(60,1,900) == 2050, "Servopulse 1000..2000 us, hart begrenzt");
  PRUEF(fabsf(augeZuLampe(-9.4f) + 6.2f) < .4f, "Parallaxe: Auge -9.4 -> Lampe %.1f Grad", augeZuLampe(-9.4f));

  puts("-- Tempo (20 ms Totzeit; Servo ohne Regler direkt am 2S-Akku: 500 Grad/s bei 7.2 V, 430 bei 6.4 V)");
  for (float grenz : {500.f, 430.f}) for (float z : {10.f, 20.f, 40.f, 60.f}) { Regler q; for (int i = 0; i < 2000; i++) q.neu({0,0}, 0, true, .0048f);
    float servo = 0, t = 0; while (servo < .9f*z && t < 2) { Winkel w = t < .020f ? q.ist : q.neu({z,0}, 0, true, .0048f);
      servo += klemm(w.schwenk - servo, -grenz*.0048f, grenz*.0048f); t += .0048f; }
    PRUEF(t < .18f, "Servo %.0f Grad/s, Kopfsprung %2.0f Grad: 90 %% erreicht nach %.0f ms", grenz, z, t*1000); }
  { Regler q; float mn = 99, mx = -99; for (int i = 0; i < 4000; i++) { Winkel w = q.neu({r()*.3f, 0}, 0, true, .0048f); if (i > 500) { mn = std::min(mn, w.schwenk); mx = std::max(mx, w.schwenk); } }
    PRUEF(mx - mn < .8f, "Zittern bei 0.3 Grad Kopfrauschen: %.2f Grad Spitze-Spitze", mx - mn); }

  puts("-- Notfall, Akku, Quittung");
  { Regler q; for (int i = 0; i < 500; i++) q.neu({50,-20}, 0, true, .0048f); float vor = q.ist.schwenk; q.neu({50,-20}, 250, true, .0048f); float halt = q.ist.schwenk;
    for (int i = 0; i < 416; i++) q.neu({50,-20}, 1000, true, .0048f);
    PRUEF(fabsf(vor-halt) < .5f && fabsf(q.ist.schwenk) < 1 && fabsf(q.ist.neig+8) < 1, "Funkausfall: kurz halten, nach 2 s geradeaus (%.1f / %.1f)", q.ist.schwenk, q.ist.neig); }
  { Akku k; bool ok = k.neu(7.4f) && k.neu(6.35f); bool leer = !k.neu(6.25f) && !k.neu(6.5f); bool wieder = k.neu(6.8f);
    PRUEF(ok && leer && wieder, "2S-Akku: unter 6.3 V geradeaus, erst ab 6.7 V folgt die Lampe wieder"); }
  { Akku ak; PRUEF(ak.neu(7.4f) && !ak.neu(0.0f), "Messleitung ab (0 V): geradeaus"); }
  { Akku ak; PRUEF(!ak.neu(14.f) && !ak.neu(9.1f) && ak.neu(8.4f) && !ak.neu(NAN), "Masse des Teilers ab (14 V) oder keine Zahl: geradeaus"); }
  { bool g = true; for (int ms = 0; ms < 2000; ms++) for (float n : {-25.f, -8.f, 5.f}) { float w = 0; for (Geste q : {NICKEN, DREIMAL, SCHUETTELN}) for (float s : {-60.f, 0.f, 60.f}) { Winkel k = zeigen({s, n}, q, ms); w = k.neig; g &= w >= NEIG_RUNTER && w <= NEIG_HOCH && fabsf(k.schwenk) <= SCHWENK_MAX; } }
    PRUEF(g && zeigen({0,-8}, NICKEN, 100).neig == -14 && zeigen({0,-8}, NICKEN, 600).neig == -8, "Quittung: Lampe nickt kurz 6 Grad und bleibt in den Grenzen"); }
  PRUEF(quittung(true, 90) == NICKEN && quittung(true, 10) == DREIMAL && quittung(false, 90) == SCHUETTELN, "Quittung unterscheidet gut, Helm-Akku tief und Nullpunkt fehlt");


  puts("-- Schutzpruefungen");
  { auto s = [](int n, std::function<void(int, int16_t*)> f) { Sensorwache w; bool ok = true; for (int i = 0; i < n; i++) { int16_t v[6] = { (int16_t)(i % 3), 0, 1, 5, (int16_t)(i % 2), 4096 }; f(i, v); ok = w.neu(v); } return ok; };
    PRUEF(s(500, [](int, int16_t*) {}), "Sensorwache: rauschende Werte sind glaubwuerdig");
    PRUEF(!s(30, [](int, int16_t* v) { v[0] = v[4] = 0; }), "Sensorwache: 0.1 s genau gleiche Werte sind es nicht");
    PRUEF(!s(10, [](int, int16_t* v) { v[2] = 32767; }) && !s(10, [](int, int16_t* v) { v[0] = -32768; }), "Sensorwache: Drehrate am Anschlag ist es nicht");
    PRUEF(s(200, [](int, int16_t* v) { v[5] = 100; }) && !s(400, [](int, int16_t* v) { v[5] = 100; }), "Sensorwache: 1 s Sprung ist erlaubt, 2 s Schwerelosigkeit nicht"); }
  { Paket p = packen({1,0,0,0}, 0, 50, 1, true), n = p, a = p, f = p; for (int i = 0; i < 4; i++) n.q[i] = 0; a.akku = 200; f.gelernt = 7; PRUEF(gueltig(p) && !gueltig(n) && !gueltig(a) && !gueltig(f), "Pakete: Nullen, Akku 200 %% und fremdes Format werden verworfen"); }
  { auto tasten = [](std::function<bool(int)> unten, int ms) { Taster t; int k = 0, l = 0; for (int i = 0; i < ms; i++) { auto d = t.neu(unten(i), i); k += d == Taster::KURZ; l += d == Taster::LANG; } return k*10 + l; };
    PRUEF(tasten([](int i) { return i > 100 && i < 300; }, 600) == 10 && tasten([](int i) { return i > 100 && i < 1900; }, 2500) == 1, "Taster: kurz zaehlt einmal kurz, lang einmal lang");
    PRUEF(tasten([](int i) { return i > 100 && i < 120; }, 600) == 0, "Taster: 20 ms Stoerung zaehlt nicht");
    PRUEF(tasten([](int i) { return i < 3000; }, 4000) == 0 && tasten([](int i) { return i < 3000 || (i > 3500 && i < 3700); }, 4000) == 10, "Taster: beim Einschalten gedrueckt zaehlt nicht, danach schon"); }
  { Regler q; for (int i = 0; i < 500; i++) q.neu({40,0}, 0, true, .0048f); q.neu({40,0}, 0, true, 0); q.neu({40,0}, 0, true, NAN); bool heil = isfinite(q.ist.schwenk); for (int i = 0; i < 400; i++) q.neu({NAN, 0}, 0, true, .0048f);
    PRUEF(heil && fabsf(q.ist.schwenk) < 1 && servoUs(NAN, 1, 0) == 1500, "Zeitschritt 0 und Rechenfehler (NaN): Lampe geht geradeaus"); }
  { Regler q; for (int i = 0; i < 300; i++) q.neu({0,0}, 9999, false, .0048f); float a = q.ist.schwenk; for (int i = 0; i < 20; i++) q.neu({60,0}, 0, true, .0048f); float v = (q.ist.schwenk - a)/(20*.0048f); PRUEF(v > 40 && v < 130, "Signal wieder da: sanfter Beginn mit %.0f Grad/s", v); }
  { Richtung R; Q o = euler(0,0,0); R.kalibrieren(o, o, 1); R.rechnen(euler(10,-20,0), o, .005f); float mx = 0; for (int i = 0; i < 400; i++) { Winkel w = R.rechnen(euler(10 + 40*sinf(i*.1f), -84, 0), o, .005f); mx = fmaxf(mx, fabsf(w.schwenk - 10)); }
    PRUEF(mx < 3 && R.kalibriert, "Blick fast senkrecht nach unten: Lampe wedelt nicht (%.1f Grad)", mx); }
  { Richtung R; Q o = euler(0,0,0); R.kalibrieren(o, o, 1); for (int i = 0; i < 300; i++) R.rechnen(euler(120,0,0), o, .005f); bool kurz = R.kalibriert; for (int i = 0; i < 200; i++) R.rechnen(euler(120,0,0), o, .005f);
    PRUEF(kurz && !R.kalibriert, "Schulterblick 1.5 s ist erlaubt, laenger als 2 s ueber 100 Grad heisst Bezug verloren"); }
  { Lage l; auto lauf = [&](float s, float rate, float ruettel) { for (int i = 0; i < 208*s; i++) l.neu({ rate*RAD*sinf(i*.1f), 0, 0 }, { 0, 0, 1 + ruettel*r() }, 1/208.f); };
    lauf(3, 0, .01f); bool still = l.steht(); lauf(2, 40, .01f); bool lenkt = l.steht(); lauf(2, 0, .01f); bool wieder = l.steht(); lauf(2, 0, .5f); bool holpert = l.steht(); l.neustart();
    PRUEF(still && !lenkt && wieder && !holpert && !l.steht(), "Bike steht: erkannt, beim Lenken, Holpern und nach Sensorausfall nicht"); }

  { const float dt = 1/208.f; auto bis = [&](std::function<bool(float, Abschaltung&)> f) { Abschaltung A; for (int i = 0; i < 208*4000; i++) if (f(i*dt, A)) return i*dt; return -1.f; };
    Q o = euler(0,0,0); float s = AUS_NACH_S;
    float t1 = bis([&](float, Abschaltung& A) { return A.neu(true, false, o, dt); }), t2 = bis([&](float t, Abschaltung& A) { return A.neu(fabsf(t - 600) > .1f, false, o, dt); });
    PRUEF(fabsf(t1 - s) < 2 && fabsf(t2 - s - 600) < 3, "Abschaltung: nach %.0f s Stillstand, nach einer Bewegung bei 600 s erst nach %.0f s", t1, t2);
    float t3 = bis([&](float t, Abschaltung& A) { return A.neu(true, true, euler(t*.05f, 0, 0), dt); }), t4 = bis([&](float t, Abschaltung& A) { return A.neu(true, true, euler(fmodf(t, 60) < 30 ? 0 : 20, 0, 0), dt); });
    PRUEF(fabsf(t3 - s) < 2 && t4 < 0, "Abschaltung: langsames Wandern des Helms zaehlt nicht als Bewegung, ein Blick alle 30 s schon");
    float t5 = bis([&](float t, Abschaltung& A) { if (fabsf(t - 1000) < .01f) A.wach(); return A.neu(true, false, o, dt); });
    PRUEF(fabsf(t5 - s - 1000) < 2, "Abschaltung: ein Tastendruck beginnt die Zeit neu"); }

  puts("-- Fahrsituationen, die frueher Fehler ausloesten");
  { const float dt = 1/208.f; auto n = [] { return r()*.1f*RAD; };
    auto lauf = [&](Lage& l, float s, float gz) { for (int i = 0; i < 208*s; i++) l.neu({n(), n(), gz*RAD + n()}, {0,0,1}, dt); };
    Lage l; PRUEF(!l.gelernt, "Nullpunkt gilt nach dem Einschalten als unbekannt");
    lauf(l, 6, 1.5f); PRUEF(l.gelernt && fabsf(l.bias.z/RAD - 1.5f) < .1f, "nach 6 s Ruhe ist der Nullpunkt gelernt: %.2f statt 1.50 Grad/s", l.bias.z/RAD);
    lauf(l, 12, 5); PRUEF(fabsf(l.bias.z/RAD - 1.5f) < .2f, "12 s ruhige Kurve wird nicht als Stillstand gelernt: %.2f", l.bias.z/RAD);
    lauf(l, 30, 2.1f); PRUEF(fabsf(l.bias.z/RAD - 2.1f) < .1f, "langsames Wandern durch Temperatur wird nachgelernt: %.2f statt 2.10", l.bias.z/RAD); }
  { Richtung R; Q o = euler(0,0,0), b = euler(120,0,0); R.kalibrieren(o, o, 1); R.pruefen(1); bool vor = R.kalibriert; R.pruefen(2); bool nach = R.kalibriert; R.kalibrieren(o, b, 2); R.pruefen(2);
    PRUEF(vor && !nach && R.kalibriert, "Helm neu gestartet: Lampe geht geradeaus, bis neu kalibriert wird"); }
  PRUEF(alterMs(1000, 1001) == 0 && alterMs(1000, 900) == 100 && alterMs(5, 0xFFFFFFFBu) == 10, "Signalalter stimmt auch, wenn das Paket genau dazwischen kommt oder die Uhr ueberlaeuft");
  { auto rampe = [](float t, float a, float e) { return klemm(fminf((t-a)*2, (e-t)*2), 0, 1); };
    struct M { float s, n; };
    auto test = [&](float T, std::function<void(float, Q&, Q&, V3&)> f) { const float dt = 1/208.f; Lage h, l; Richtung R; M m{0,0};
      for (int i = 0; i < 208*6; i++) { h.neu({0,0,0}, {0,0,1}, dt); l.neu({0,0,0}, {0,0,1}, dt); } R.kalibrieren(h.q, l.q, 1); Q ah = h.q, al = l.q;
      auto dg = [&](Q& a, Q k) { Q d = mal(konj(a), k); if (d.w < 0) d = {-d.w,-d.x,-d.y,-d.z}; a = k; return V3{2*d.x/dt, 2*d.y/dt, 2*d.z/dt}; };
      for (int i = 0; i < T*208; i++) { Q wh, wl; V3 b; f(i*dt, wh, wl, b); V3 s{b.x, b.y, 1}; V3 a = dreh(konj(wh), s), c = dreh(konj(wl), s);
        a = {a.x + r()*.15f, a.y + r()*.15f, a.z + r()*.15f}; c = {c.x + r()*.4f, c.y + r()*.4f, c.z + r()*.4f};
        h.neu(dg(ah, wh), a, dt); l.neu(dg(al, wl), c, dt); Winkel w = R.rechnen(h.q, l.q, dt); m.s = fmaxf(m.s, fabsf(w.schwenk)); m.n = fmaxf(m.n, fabsf(w.neig)); } return m; };
    M m = test(6, [&](float t, Q& h, Q& l, V3& b) { h = l = euler(0,0,0); b = {-.5f*rampe(t,1,4), 0, 0}; });
    PRUEF(m.n < 4, "3 s bremsen mit 0.5 g: Lampe weicht hoechstens %.1f Grad ab", m.n);
    float G = 0; m = test(8, [&](float t, Q& h, Q& l, V3& b) { float k = rampe(t,1,5), c = .6f*k; G += 40*k/208; h = euler(G,0,0); l = euler(G,0,-31*k); b = {-c*sinf(G*RAD), c*cosf(G*RAD), 0}; });
    PRUEF(m.n < 4 && m.s < 4, "Kurve mit 0.6 g, Bike 31 Grad geneigt, Kopf aufrecht: hoechstens %.1f / %.1f Grad", m.s, m.n); }
  printf("\n%s (%d Fehler)\n", fehler ? "NICHT BESTANDEN" : "ALLE TESTS BESTANDEN", fehler); return fehler != 0;
}
