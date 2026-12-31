# MTB-Lampe mit Blicksteuerung

Eine Lupine Piko auf einem kleinen Zwei-Achsen-Gimbal am Lenker. Ein Sensor am Helm misst die Kopfrichtung, zwei Servos drehen die Lampe dorthin. Der Akku sitzt separat am Rahmen.

![Version 2 auf einer Garmin-Halterung](docs/bilder/01_lampe_vorne.png)

> **Stand: Version 2, Entwurf.** Noch nicht gedruckt, nicht auf Wasserdichtheit getestet und nicht für den XIAO kompiliert.

## Neu in Version 2

- **Licht:** Lupine Piko BT mit 2100 Lumen statt selbst gebautem LED-Kopf
- **Wasserschutz:** Gehäuse ohne Naht nach oben, TPU-Dichtungen, Tropfkante, gedichtete Lager, vergossene Kabel
- **Halterungen:** fünf wechselbare Füsse für Garmin, Wahoo, Hammerhead, Lenker und Vorbau
- **Form:** rundum abgerundet, auch der Helmsensor
- **Korrektur:** Die Laschen am Garmin-Fuss der Version 1 lagen um 90° falsch. Bitte nicht mehr drucken.

## Eckdaten

| | Wert | Herkunft |
|---|---|---|
| Helligkeit | 2100 Lumen, 115 Lux | Angabe von Lupine |
| Reaktion | 20° in rund 70 ms, 60° in rund 155 ms | simuliert |
| Bereich | 60° links und rechts, 5° hoch, 25° runter | im Programm begrenzt |
| Leuchtdauer | 1:15 h bei 20 W, 2:30 h bei 10 W, etwas weniger mit Servos | Angabe von Lupine |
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

`cad/pruefen.py` prüft in Fusion Kollisionen, Drehbereiche, Dichtflächen und den Montageweg.

`blick.h`, `imu.h` und `funk.h` liegen in `helm` und `lampe` doppelt, weil die Arduino IDE nur Dateien im Ordner des Sketches findet. Ändere sie immer an beiden Orten gleich.

## Sicherheit

Nie in die Lampe schauen. Den Abgang zur Elektronik mit 3 A absichern. Eine Ersatzlampe mitnehmen. Für die Strasse braucht es ein normales Velolicht. Mehr dazu steht in der Bauanleitung.

Privates Projekt ohne Verbindung zu Lupine, Garmin, Wahoo oder Hammerhead. Version 1 mit eigenem LED-Kopf steckt im Commit `deef16e`.
