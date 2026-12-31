# MTB-Lampe mit Blicksteuerung

[![Prüfen](https://github.com/gianniluethi/mtb-lampe/actions/workflows/pruefen.yml/badge.svg?branch=main)](https://github.com/gianniluethi/mtb-lampe/actions/workflows/pruefen.yml)

Eine Lupine Piko auf einem kleinen Zwei-Achsen-Gimbal am Lenker. Ein Sensor am Helm misst die Kopfrichtung, zwei Servos drehen die Lampe dorthin. Der Akku sitzt separat am Rahmen.

![Version 2 auf einer Garmin-Halterung](docs/bilder/01_lampe_vorne.png)

> **Stand: Version 2, Entwurf.** Die Programme kompilieren für den XIAO. Gedruckt, aufgebaut oder nass getestet wurde noch nichts.

## Neu in Version 2

- **Licht:** Lupine Piko BT mit 2100 Lumen statt selbst gebautem LED-Kopf
- **Wasserschutz:** Gehäuse ohne Naht nach oben, TPU-Dichtungen, Tropfkante, gedichtete Lager, vergossene Kabel
- **Halterungen:** fünf wechselbare Füsse für Garmin, Wahoo, Hammerhead, Lenker und Vorbau
- **Form:** rundum abgerundet, auch der Helmsensor
- **Korrektur:** Die Laschen am Garmin-Fuss der Version 1 lagen um 90° falsch. Bitte nicht mehr drucken.

## Zuletzt verbessert

- **Dichtungen:** schmale Raupe und fester Anschlag. Die flachen Dichtungen hätten rund 5000 N gebraucht, die Schrauben geben etwa 1200 N. Neues Material: TPU 85A.
- **Helm neu gestartet:** Die Lampe bleibt geradeaus, bis du neu kalibrierst. Vorher konnte sie weit daneben zeigen.
- **Lange Kurven:** Die Lampe lernt eine ruhige Kurve nicht mehr als Stillstand.
- **Bremsen:** Der Strahl weicht bei 0,5 g noch 2,6° ab statt 6,3° (simuliert).
- **Störungen:** Hängt der Sensor oder das Programm, startet es selbst neu.
- **Rückmeldung:** Nicken oder Kopfschütteln zeigt, ob die Kalibrierung gut ist.

## Eckdaten

| | Wert | Herkunft |
|---|---|---|
| Helligkeit | 2100 Lumen, 115 Lux | Angabe von Lupine |
| Reaktion | 20° in rund 70 ms, 60° in rund 155 ms | simuliert |
| Bereich | 60° links und rechts, 5° hoch, 25° runter | im Programm begrenzt |
| Leuchtdauer | 1:15 h bei 20 W, 2:30 h bei 10 W, mit Servos rund 1:10 und 2:15 h | Angabe von Lupine, Servos gerechnet |
| Gewicht | 200 g mit Piko und Garmin-Fuss, ohne Akku | aus dem CAD |

## Halterungen

![Wechselfüsse von unten](docs/bilder/05_halterungen.png)

| Fuss | Datei | Passung |
|---|---|---|
| Garmin | `P12` | Masse aus der Bastlerszene |
| Wahoo | `P13` | Annahme, zuerst die Passproben `T01` drucken |
| Hammerhead | `P14` | Annahme, ersetzt den HMS-Einsatz der Halterung |
| Lenker 31,8 und 35 mm | `P15`, `P16`, `P17` | eigene Konstruktion |
| Vorbau, auf dem Steuersatzdeckel | `P18` | eigene Konstruktion |

Alle Füsse werden mit vier Schrauben von unten befestigt. Das Gehäuse bleibt dabei zu.

## Schaltplan

![Schaltplan der Lampe](docs/schaltplan_lampe.svg)

Die Nummern gehören zur Lötliste in der Bauanleitung. Der [Schaltplan des Helmsensors](docs/schaltplan_helm.svg) ist eine eigene Datei. Der Aufbau ist noch nicht getestet.

## Ordner

| Ordner | Inhalt |
|---|---|
| [`docs`](docs) | Bauanleitung mit Einkaufsliste und Lötliste, Schaltpläne, Bilder, erste Skizze (veraltet) |
| [`stl`](stl) | 22 Druckteile und eine Passprobe, schon in Drucklage |
| [`cad`](cad) | STEP-Modell und die Python-Skripte, die es in Fusion bauen und prüfen |
| [`berechnung`](berechnung) | Nachrechnung von Kräften, Strom, Dichtungen, Schrauben und Verzögerung |
| [`firmware/helm`](firmware/helm) | Programm für den Sensor am Helm |
| [`firmware/lampe`](firmware/lampe) | Programm für die Lampe |
| [`firmware/test`](firmware/test) | Tests des Rechenkerns auf dem PC |

## Loslegen

1. Lade das Projekt herunter und öffne `docs/anleitung.html` im Browser. GitHub zeigt bei dieser Datei nur den Quelltext.
2. Miss deine Piko nach und trage die Masse oben in `cad/mtb_lampe_fusion.py` ein.
3. Drucke zuerst `P05`, `P09` und deinen Fuss und prüfe, ob sie passen.
4. Teste das leere Gehäuse unter der Dusche, bevor die Elektronik hineinkommt.

## Tests

```bash
clang++ -std=c++17 -O2 firmware/test/test.cpp -o firmware/test/test && ./firmware/test/test
```

```bash
python3 berechnung/rechnen.py
```

Beides läuft bei jedem Hochladen automatisch auf GitHub. Dort werden auch beide Programme für den XIAO nRF52840 Sense kompiliert.

`cad/pruefen.py` prüft in Fusion Kollisionen, Drehbereiche, Dichtflächen und den Montageweg.

`blick.h`, `imu.h` und `funk.h` liegen in `helm` und `lampe` doppelt, weil die Arduino IDE nur Dateien im Ordner des Sketches findet. Ändere sie immer an beiden Orten gleich.

## Sicherheit

Nie in die Lampe schauen. Den Abgang zur Elektronik mit 3 A absichern. Eine Ersatzlampe mitnehmen. Für die Strasse braucht es ein normales Velolicht. Mehr dazu steht in der Bauanleitung.

Privates Projekt ohne Verbindung zu Lupine, Garmin, Wahoo oder Hammerhead. Version 1 mit eigenem LED-Kopf steckt im Commit `deef16e`.
