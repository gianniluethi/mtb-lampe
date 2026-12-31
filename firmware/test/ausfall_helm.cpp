// Ausfalltest Helm: laesst das echte helm.ino laufen und spielt Stoerungen ein. Beobachtet werden nur die Funkpakete.
//   clang++ -std=c++17 -O2 -I sim ausfall_helm.cpp -o ausfall_helm && ./ausfall_helm
#include "../helm/helm.ino"
using namespace sim;
static blick::Paket letztes; static int anzahl = 0; static double kopf = 0, rate = 0;
static void welt() { wahr = [](double t) { static double t0 = t; kopf += rate*(t - t0); t0 = t; return stellung(kopf, 0); }; adc = [](uint32_t) { return (uint32_t)(4.0/2.961/3*4096); };
  funk::gesendet = [](const uint8_t* d, uint16_t n) { if (n == sizeof letztes) memcpy(&letztes, d, n); anzahl++; }; }
static void lauf(double s) { uint64_t e = us + (uint64_t)(s*1e6); while (us < e) { loop(); weiter(20); } }
static double gier() { return blick::gier(blick::auspacken(letztes))/blick::RAD; }
static double diff(double a, double b) { return remainder(a - b, 360); }
static void start() { welt(); setup(); lauf(7); }
int main() {
  fall("Normalbetrieb: rund 100 Pakete pro Sekunde, Drehung stimmt", [] { start(); int n = anzahl; double g = gier(); rate = 90; lauf(1); rate = 0; lauf(.2); SOLL(anzahl - n > 110 && anzahl - n < 135, "%d Pakete in 1.2 s", anzahl - n); SOLL(fabs(diff(gier(), g + 90)) < 2, "Drehung %.0f statt 90", diff(gier(), g)); SOLL(letztes.gelernt, "Nullpunkt nicht gelernt"); });
  fall("Funk gestoert: der Helm misst weiter und verliert keine Drehung", [] { start(); double g = gier(); funkStau = true; rate = 90; lauf(1); rate = 0; funkStau = false; lauf(.5); SOLL(fabs(diff(gier(), g + 90)) < 3, "Drehung %.0f statt 90 Grad", diff(gier(), g)); });
  fall("Sensorleitung haengt beim Einschalten: Neustart statt Stillstand", [] { busHaengt = true; welt(); try { setup(); lauf(5); SOLL(false, "kein Neustart"); } catch (Neustart&) {} });
  fall("Sensorleitung haengt unterwegs: Neustart in hoechstens 2.5 s", [] { start(); busHaengt = true; double t = sek(); try { lauf(5); SOLL(false, "kein Neustart"); } catch (Neustart&) { SOLL(sek() - t < 2.5, "erst nach %.1f s", sek() - t); } });
  fall("Senden haengt fuer immer: Neustart, obwohl die Messung weiterlaeuft", [] { start(); funkHaengt = true; double t = sek(); try { lauf(5); SOLL(false, "kein Neustart"); } catch (Neustart&) { SOLL(sek() - t < 2.5, "erst nach %.1f s", sek() - t); } });
  fall("Sensor kurz ausgefallen: meldet eine neue Sitzung, damit die Lampe geradeaus bleibt", [] { start(); uint16_t s = letztes.sitzung; sensorWeg = true; rate = 90; lauf(.3); sensorWeg = false; rate = 0; lauf(2); SOLL(letztes.sitzung != s, "gleiche Sitzung trotz verlorener Drehung"); });
  fall("Sensor liefert immer dieselben Werte: sendet nichts mehr", [] { start(); eingefroren = true; lauf(.5); int n = anzahl; lauf(2); SOLL(anzahl - n < 40, "%d Pakete mit falscher Richtung", anzahl - n); });
  fall("Sensor nimmt die Einstellungen nicht an: sendet nichts", [] { schreibenDefekt = true; welt(); setup(); lauf(5); SOLL(anzahl == 0, "%d Pakete", anzahl); });
  fall("Sensor fehlt beim Einschalten: laeuft an, sobald er da ist", [] { sensorWeg = true; welt(); auto w = wahr; wahr = [w](double t) { if (t > 6) sensorWeg = false; return w(t); }; setup(); lauf(14); SOLL(anzahl > 300 && letztes.gelernt, "%d Pakete", anzahl); });
  fall("Werbung fuer die Verbindung bricht ab: startet wieder", [] { start(); Bluefruit.istVerbunden = false; Bluefruit.Advertising.laeuft = false; lauf(8); SOLL(Bluefruit.Advertising.laeuft, "Lampe kann den Helm nicht mehr finden"); });
  fall("Ueberlauf der Uhr nach 49 Tagen", [] { uhrStart = 0xFFFFFFFFu - 9000; start(); double g = gier(); rate = 45; lauf(4); rate = 0; lauf(.2); SOLL(fabs(diff(gier(), g + 180)) < 3, "Drehung %.0f statt 180", diff(gier(), g)); });
  return ende();
}
