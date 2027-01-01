// Ausfalltest Lampe: laesst das echte lampe.ino laufen und spielt Stoerungen ein. Beobachtet werden nur die Servos.
// Grundregel: Ist etwas unklar, zeigt die Lampe geradeaus (0 / -8 Grad) und folgt erst wieder, wenn alles stimmt.
//   clang++ -std=c++17 -O2 -I sim ausfall_lampe.cpp -o ausfall_lampe && ./ausfall_lampe
#include "../lampe/lampe.ino"
#include <algorithm>
using namespace sim;
static double kopfGier = 0, kopfNick = 0, bikeRate = 0; static uint16_t sitz = 77; static uint8_t helmAkku = 90, gelerntH = 1; static bool muell = false; static double volt = 7.6;
static double pan() { return (puls[0] - 1500)*60/500.; } static double tilt() { return (puls[1] - 1500)*60/500.; }
static bool gerade() { return fabs(pan()) < 3 && fabs(tilt() + 8) < 3; }
static double bikeW = 0;                           // Fahrtrichtung, wird ueber die Zeit aufsummiert
static void welt() {
  vorne = -1; wahr = [](double t) { static double t0 = t; bikeW += bikeRate*(t - t0); t0 = t; return stellung(bikeW, 0); };
  adc = [](uint32_t) { double v = volt*27/127/3*4096; return (uint32_t)(v < 0 ? 0 : v > 4095 ? 4095 : v); };
  funk::paket = [](uint8_t* b) { Quat q = stellung(bikeW + kopfGier + 25, kopfNick);     // +25: Helm und Bike haben nie dieselbe Nullrichtung
    blick::Paket p = blick::packen({ (float)q.w, (float)q.x, (float)q.y, (float)q.z }, 0, helmAkku, sitz, gelerntH);
    if (muell) { static int n = 0; for (int i = 0; i < 4; i++) p.q[i] = n % 2 ? 0 : (int16_t)(rng() % 9000); if (n++ % 3 == 0) p.akku = 200; }
    memcpy(b, &p, sizeof p); return (int)sizeof p; };
}
static void lauf(double s) { uint64_t e = us + (uint64_t)(s*1e6); while (us < e) { loop(); weiter(20); } }
static bool an() { return servoStrom && puls[0] && puls[1]; }
static bool ausgeschaltet() { return !servoStrom && !puls[0] && !puls[1] && !strom && !funk::sucht && !funk::verbunden; }   // strom: Lagesensor
static void druck(double s) { tasterPin = LOW; lauf(s); tasterPin = HIGH; lauf(.1); }
static void start() { welt(); setup(); lauf(7); }
static void bereit() { start(); druck(1.3); lauf(1.5); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 4, "folgt nicht: %.0f statt 40 Grad", pan()); }
// bewegt die Lampe sich in den naechsten s Sekunden? (Quittung erkennen)
static double weg(int achse, double s) { double a = 1e9, b = -1e9; uint64_t e = us + (uint64_t)(s*1e6); while (us < e) { loop(); weiter(20); double v = achse ? tilt() : pan(); a = std::min(a, v); b = std::max(b, v); } return b - a; }

int main() {
  fall("Normalbetrieb: kalibrieren, folgen, kurzer Druck stellt fest", [] { bereit(); druck(.2); lauf(2); SOLL(gerade(), "nicht fest: %.0f / %.0f", pan(), tilt()); SOLL(an(), "Servos ohne Strom"); druck(.2); lauf(1); SOLL(fabs(pan() - 40) < 4, "folgt nicht wieder"); });
  puts("-- Lagesensor");
  fall("Sensor fehlt beim Einschalten: geradeaus, laeuft an, sobald er da ist", [] { sensorWeg = true; welt(); auto w = wahr; wahr = [w](double t) { if (t > 8) sensorWeg = false; return w(t); };
    setup(); lauf(8); SOLL(gerade(), "nicht geradeaus"); lauf(9); druck(1.3); lauf(1.5); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 4, "folgt nicht: %.0f", pan()); });
  fall("Sensorleitung haengt beim Einschalten: Neustart statt Stillstand", [] { busHaengt = true; welt(); try { setup(); lauf(5); SOLL(false, "kein Neustart"); } catch (Neustart&) {} SOLL(gerade(), "nicht geradeaus"); });
  fall("Sensorleitung haengt waehrend der Fahrt: Neustart in hoechstens 2.5 s", [] { bereit(); busHaengt = true; double t = sek(); try { lauf(5); SOLL(false, "kein Neustart"); } catch (Neustart&) { SOLL(sek() - t < 2.5, "erst nach %.1f s", sek() - t); } });
  fall("Sensor liefert immer dieselben Werte: geradeaus", [] { bereit(); eingefroren = true; lauf(2); SOLL(gerade(), "zeigt nach %.0f / %.0f", pan(), tilt()); });
  fall("Sensor nimmt die Einstellungen nicht an: geradeaus, spaeter wieder da", [] { schreibenDefekt = true; start(); druck(1.3); kopfGier = 40; lauf(2); SOLL(gerade(), "nicht geradeaus"); });
  fall("Sensor 1 s weg, waehrend das Bike 90 Grad abbiegt: zeigt danach nicht falsch", [] { bereit(); kopfGier = 0; lauf(1); sensorWeg = true; bikeRate = 90; lauf(1); sensorWeg = false; bikeRate = 0;
    double m = weg(0, 5); SOLL(m < 4 && gerade(), "schwenkt %.0f Grad, zeigt nach %.0f", m, pan()); });
  fall("Sensor nur 60 ms weg: folgt ohne Fehler weiter", [] { bereit(); kopfGier = 0; lauf(1); bikeRate = 90; lauf(.5); sensorWeg = true; lauf(.06); sensorWeg = false; lauf(.5); bikeRate = 0; lauf(1); kopfGier = 30; lauf(1); SOLL(fabs(pan() - 30) < 5, "%.0f statt 30", pan()); });
  puts("-- Funk");
  fall("Helm weg: geradeaus, kommt er wieder, folgt die Lampe weiter", [] { bereit(); funk::eigenerDa = false; lauf(1.5); SOLL(gerade(), "nicht geradeaus"); kopfGier = 0; lauf(10); funk::eigenerDa = true; lauf(8); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 5, "folgt nicht wieder: %.0f", pan()); });
  fall("Signal zurueck: Lampe schwenkt sanft statt mit vollem Tempo", [] { bereit(); funk::stumm = true; lauf(1.5); static double alt = pan(), mx = 0; static uint64_t ta = us; funk::stumm = false;
    HwPWM0.geschrieben = [] { if (us - ta > 20000) { mx = std::max(mx, fabs(pan() - alt)/((us - ta)*1e-6)); alt = pan(); ta = us; } }; lauf(.15); SOLL(mx < 200, "%.0f Grad/s", mx); });
  fall("Fremder Helm mit gleichem Code verschwindet beim Verbinden", [] { funk::fremderRuft = true; welt(); setup(); lauf(1); funk::fremderRuft = false; lauf(12); druck(1.3); lauf(1.5); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 4, "eigener Helm wird nie gefunden"); });
  fall("Verbindungsaufbau schlaegt fehl: sucht weiter", [] { funk::connectFehler = true; welt(); setup(); lauf(2); funk::connectFehler = false; lauf(1); SOLL(funk::verbunden, "nach 1 s noch nicht verbunden"); lauf(7); druck(1.3); lauf(1.5); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 4, "sucht nicht mehr"); });
  fall("Verbunden, aber es kommen keine Daten: baut neu auf", [] { bereit(); funk::stumm = true; kopfGier = 0; lauf(4); bool getrennt = false; uint64_t e = us + 8000000; while (us < e) { loop(); weiter(20); if (!funk::verbunden) { getrennt = true; funk::stumm = false; } } SOLL(getrennt, "bleibt in der toten Verbindung"); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 5, "folgt nicht wieder"); });
  fall("Helm neu gestartet: geradeaus bis neu kalibriert", [] { bereit(); sitz = 78; lauf(2); SOLL(gerade(), "zeigt nach %.0f", pan()); druck(1.3); lauf(1.5); kopfGier = 70; lauf(1); SOLL(fabs(pan() - 30) < 4, "%.0f statt 30", pan()); });
  fall("Unsinnige Pakete: gelten nicht als Signal", [] { bereit(); muell = true; lauf(2); SOLL(gerade(), "zeigt nach %.0f / %.0f", pan(), tilt()); });
  fall("Kopfrichtung unmoeglich weit hinten: Bezug stimmt nicht, geradeaus bis neu kalibriert", [] { bereit(); kopfGier = 150; lauf(4); SOLL(gerade(), "zeigt nach %.0f", pan()); kopfGier = 40; lauf(2); SOLL(gerade(), "folgt wieder ohne Kalibrierung"); });
  puts("-- Akku");
  fall("Messleitung zum Akku unterbrochen (0 V): geradeaus", [] { bereit(); volt = 0; lauf(8); SOLL(gerade(), "nicht geradeaus"); });
  fall("Masse des Spannungsteilers unterbrochen (Anzeige 14 V): geradeaus", [] { bereit(); volt = 20; lauf(8); SOLL(gerade(), "folgt weiter, obwohl der Akku unbekannt ist"); });
  fall("Akku leer: geradeaus, kein Pendeln bei Spannungserholung", [] { bereit(); volt = 6.1; lauf(12); SOLL(gerade(), "nicht geradeaus"); volt = 6.5; lauf(8); SOLL(gerade(), "pendelt"); });
  puts("-- Taster und Kalibrieren");
  fall("Taster klemmt schon beim Einschalten: keine Kalibrierung", [] { tasterPin = LOW; start(); kopfGier = 40; lauf(2); SOLL(gerade(), "hat sich selbst kalibriert"); });
  fall("Taster klemmt waehrend der Fahrt (Wasser): alte Kalibrierung bleibt", [] { bereit(); ruettelnG = .3; auto w = wahr; wahr = [w](double t) { w(t); return stellung(bikeW + 6*sin(t*9), 3*sin(t*13)); }; lauf(2); tasterPin = LOW; lauf(3); tasterPin = HIGH; ruettelnG = 0; wahr = w; lauf(1); SOLL(fabs(pan() - 40) < 9, "neu kalibriert, zeigt nach %.0f statt 40", pan()); });
  fall("Taster prellt: ein Druck zaehlt genau einmal", [] { bereit(); for (int i = 0; i < 20; i++) { tasterPin = i % 5 == 4 ? HIGH : LOW; lauf(i % 5 == 4 ? .003 : .04); } tasterPin = HIGH; lauf(2); SOLL(gerade(), "Druck mehrfach gezaehlt"); });
  fall("Kalibrieren ohne gelernten Nullpunkt: schuettelt und bleibt geradeaus", [] { gelerntH = 0; start(); tasterPin = LOW; double m = weg(0, 2.8); tasterPin = HIGH; SOLL(m > 15, "schuettelt nicht"); kopfGier = 40; lauf(2); SOLL(gerade(), "folgt trotzdem"); });
  fall("Kalibrieren ohne Helm: schuettelt", [] { funk::eigenerDa = false; start(); tasterPin = LOW; double m = weg(0, 2.8); tasterPin = HIGH; lauf(1); SOLL(m > 15, "keine Rueckmeldung"); SOLL(gerade(), "nicht geradeaus"); });
  fall("Kalibrieren mit leerem Akku: schuettelt statt «gut» zu nicken", [] { volt = 6.0; start(); tasterPin = LOW; double m = weg(0, 2.8); tasterPin = HIGH; lauf(1); SOLL(m > 15, "meldet gut, folgt aber nicht"); SOLL(gerade(), "nicht geradeaus"); });
  fall("Kalibrieren, waehrend die Lampe fest gestellt ist: folgt danach", [] { start(); druck(.2); druck(1.3); lauf(1.5); kopfGier = 40; lauf(1); SOLL(fabs(pan() - 40) < 4, "nickt, folgt aber nicht"); });
  fall("Langer Druck, waehrend das Helmsignal fehlt: schuettelt, alte Kalibrierung bleibt", [] { bereit(); funk::stumm = true; lauf(1.5); kopfGier = 0; tasterPin = LOW; double m = weg(0, 2.5); tasterPin = HIGH; SOLL(m > 15, "schuettelt nicht"); lauf(.5); funk::stumm = false; kopfGier = 30; lauf(7); SOLL(fabs(pan() - 30) < 6, "%.0f statt 30", pan()); });
  puts("-- Abschaltung");
  fall("Bike steht 30 min, Helm liegt daneben: Servos und Funk aus", [] { bereit(); lauf(1750); SOLL(an(), "zu frueh abgeschaltet"); lauf(80); SOLL(ausgeschaltet(), "nach 30 min noch an"); lauf(60); SOLL(ausgeschaltet(), "geht von selbst wieder an"); });
  fall("Bike steht 30 min, Helm ausgeschaltet: aus", [] { bereit(); funk::eigenerDa = false; lauf(1830); SOLL(ausgeschaltet(), "noch an"); });
  fall("Nie kalibriert und stehen gelassen: aus", [] { start(); lauf(1830); SOLL(ausgeschaltet(), "noch an"); });
  fall("Akku leer und stehen gelassen: aus", [] { bereit(); volt = 6.1; lauf(1830); SOLL(ausgeschaltet(), "noch an"); });
  fall("Aus, dann Taster: startet neu", [] { bereit(); lauf(1830); tasterPin = LOW; bool da = false; try { lauf(1); } catch (Geweckt&) { da = true; } SOLL(da, "wacht nicht auf"); });
  fall("Aus und 20 ms Stoerung am Taster: bleibt aus", [] { bereit(); lauf(1830); for (int i = 0; i < 20; i++) { tasterPin = LOW; lauf(.02); tasterPin = HIGH; lauf(.5); } SOLL(ausgeschaltet(), "laeuft wieder"); });
  fall("Taster klemmt beim Abschalten: bleibt aus, naechster Druck weckt", [] { bereit(); lauf(1700); tasterPin = LOW; lauf(1900); SOLL(ausgeschaltet(), "noch an"); tasterPin = HIGH; lauf(1); tasterPin = LOW; bool da = false; try { lauf(1); } catch (Geweckt&) { da = true; } SOLL(da, "wacht nicht auf"); });
  fall("Fahrt, 40 min: bleibt an", [] { bereit(); auto w = wahr; ruettelnG = .2; wahr = [w](double t) { w(t); return stellung(bikeW + 6*sin(t*2), 2*sin(t*3)); }; lauf(2400); SOLL(an(), "waehrend der Fahrt abgeschaltet"); });
  fall("Bike ganz ruhig, aber der Kopf bewegt sich, 40 min: bleibt an und folgt", [] { bereit(); for (int i = 0; i < 24; i++) { kopfGier = 30; lauf(50); kopfGier = 0; lauf(50); } SOLL(an(), "abgeschaltet, obwohl jemand schaut"); kopfGier = 30; lauf(1); SOLL(fabs(pan() - 30) < 9, "%.0f statt 30", pan()); });
  fall("Kurzer Stoss nach 29 min: die Zeit beginnt neu", [] { bereit(); lauf(1740); bikeRate = 60; lauf(.5); bikeRate = 0; lauf(1740); SOLL(an(), "zu frueh abgeschaltet"); lauf(120); SOLL(ausgeschaltet(), "danach nie mehr"); });
  fall("Lagesensor tot: schaltet nie ab, weil unklar ist, ob das Bike faehrt", [] { bereit(); sensorWeg = true; lauf(2000); SOLL(an() && gerade(), "abgeschaltet"); });
  puts("-- Dauer");
  fall("Ueberlauf der Uhr nach 49 Tagen: keine Stoerung", [] { uhrStart = 0xFFFFFFFFu - 14000; bereit(); lauf(6); SOLL(fabs(pan() - 40) < 9, "%.0f statt 40", pan()); });
  fall("20 min Zufallsstoerungen: Servos immer in den Grenzen, jede Stoerung endet geradeaus", [] { bereit(); static bool drin = true;
    HwPWM0.geschrieben = [] { drin &= fabs(pan()) <= 60.2 && tilt() >= -25.2 && tilt() <= 5.2; }; int schief = 0, neu = 0;
    while (sek() < 1200) { bool* s[] = { &sensorWeg, &eingefroren, &funk::stumm, &muell }; bool& x = *s[rng() % 4]; kopfGier = (int)(rng() % 120) - 60; kopfNick = (int)(rng() % 40) - 30; x = true; lauf(2.2); if (!gerade()) schief++; x = false; kopfGier = kopfNick = 0; lauf(12); druck(1.3); lauf(2); kopfGier = 35; lauf(1.2); if (fabs(pan() - 35) > 6) neu++; kopfGier = 0; lauf(.5); }
    SOLL(drin, "Servo ausserhalb der Grenzen"); SOLL(schief == 0, "%d-mal nicht geradeaus", schief); SOLL(neu == 0, "%d-mal danach nicht wieder kalibrierbar", neu); });
  return ende();
}
