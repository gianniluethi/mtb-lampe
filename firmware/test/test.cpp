// Test des Rechenkerns auf dem PC:  clang++ -std=c++17 -O2 test.cpp -o test && ./test
#include "../lampe/blick.h"
#include <cstdio>
#include <random>
#include <functional>
#include <algorithm>
using namespace blick;
static int fehler = 0;
#define PRUEF(ok, ...) do { bool k = (ok); printf("%s  ", k ? "ok    " : "FEHLER"); printf(__VA_ARGS__); puts(""); if (!k) fehler++; } while (0)
static std::mt19937 rng(1); static float r() { return std::normal_distribution<float>(0, 1)(rng); }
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
  { Akku ak; PRUEF(ak.neu(0.0f) && ak.neu(2.0f), "Messleitung ab: Lampe folgt weiter statt faelschlich 'leer' zu melden"); }
  { bool g = true; for (int ms = 0; ms < 2000; ms++) for (float n : {-25.f, -8.f, 5.f}) { float w = 0; for (Geste q : {NICKEN, DREIMAL, SCHUETTELN}) for (float s : {-60.f, 0.f, 60.f}) { Winkel k = zeigen({s, n}, q, ms); w = k.neig; g &= w >= NEIG_RUNTER && w <= NEIG_HOCH && fabsf(k.schwenk) <= SCHWENK_MAX; } }
    PRUEF(g && zeigen({0,-8}, NICKEN, 100).neig == -14 && zeigen({0,-8}, NICKEN, 600).neig == -8, "Quittung: Lampe nickt kurz 6 Grad und bleibt in den Grenzen"); }
  PRUEF(quittung(true, 90) == NICKEN && quittung(true, 10) == DREIMAL && quittung(false, 90) == SCHUETTELN, "Quittung unterscheidet gut, Helm-Akku tief und Nullpunkt fehlt");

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
