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

## Wenn etwas ausfällt

Grundregel: Ist etwas unklar, zeigt die Lampe geradeaus und leicht nach unten. Das Licht hängt nicht von der Steuerung ab und bleibt an, solange der Akku Strom liefert.

| Störung | Reaktion |
|---|---|
| Helmsignal weg oder unsinnig | nach 0,3 s geradeaus, folgt danach sanft wieder |
| Verbindung hängt | wird alle 5 s neu aufgebaut |
| Lagesensor fällt aus oder misst Unsinn | geradeaus, Sensor startet neu, danach neu kalibrieren |
| Programm hängt | Neustart nach rund 2 s, dann geradeaus |
| Kopfrichtung unmöglich weit hinten | nach 2 s geradeaus, bis neu kalibriert |
| Akku leer oder Messleitung unterbrochen | geradeaus |
| Taster klemmt oder ist nass | keine Kalibrierung während der Fahrt |
| Bike steht, Lagesensor defekt | bleibt an, weil unklar ist, ob es fährt |

Der Ausfalltest lässt die echten Programme am PC gegen einen nachgebildeten XIAO laufen und spielt diese Störungen ein. Auf echter Hardware ist das noch nicht geprüft.

## Zuletzt verbessert

- **Abschaltung:** Stehen Bike und Helm 30 Minuten still, trennt ein kleiner Schalter (Pololu 2810) die Servos vom Akku. Ein Druck auf den Taster weckt die Lampe. Ein voller 3,5-Ah-Akku hält so gerechnet rund 11 Wochen statt 3 Tage. Im STEP-Modell und auf den Bildern fehlt der Schalter noch.
- **Stärkere Servos:** KST X08 Plus statt X08. Der alte hält bei einem Schlag von 40 g nur das 0,7-Fache der nötigen Kraft, der neue das 1,4-Fache.
- **Ausgewogen:** Drei Stahlstifte in der Gabel gleichen das Gewicht des Neigeservos aus.
- **Ruhiger beim Rütteln:** Das Programm mittelt die Schwerkraft, statt jeder Messung zu glauben. In der simulierten Abfahrt mit 40-g-Schlägen weicht die Richtung höchstens 4,3° ab statt 8,2°.
- **Helm laden:** Die USB-Öffnung war zu eng für normale Stecker. Sie ist jetzt grösser und hat einen eigenen Stopfen mit Lasche.

## Servos in der Abfahrt

Im Enduro-Rennen wurden am Lenker bis 3,4 g Effektivwert und Spitzen um 15 g gemessen ([Kirkwood u. a. 2019](https://www.jsc-journal.com/index.php/JSC/article/download/426/532/2344), für die Hände gefiltert). Gerechnet wird mit 8 g dauernd und Schlägen mit 40 g. Beides sind Annahmen mit Reserve. Am Garmin-Fuss ist die Reserve bei 40 g klein (1,2-fach), für den Bikepark besser Lenkerklemme oder Vorbau nehmen.

## Akkus

| | Lampe und Servos | Helmsensor |
|---|---|---|
| Akku | Lupine 7,2 V, 6,9 Ah (3,5 Ah geht auch) | LiPo 150 mAh |
| Laden | Akku abziehen, nur mit dem Lupine-Ladegerät | USB-C am Sensor, **Schalter auf Ein**, rund 4 h |
| Reicht für | rund 2:15 h bei 20 W, 4:10 h bei 10 W (3,5 Ah: 1:10 und 2:05 h) | rund 13 h, geschätzt |

**Empfohlen ist der Lupine-Akku mit 6,9 Ah für alles.** Im schlimmsten Fall zieht alles zusammen rund 4,9 A. Lupine betreibt mit diesem Akku auch die Betty R mit 45 W, das sind 6 bis 7 A. Den Abschaltstrom veröffentlicht Lupine nicht, darum zuerst auf der Werkbank testen. Reicht es nicht, bekommt der Gimbal einen eigenen Akku.

Zwei Punkte sind offen: Servospitzen können die Akkuwarnung der Piko zu früh auslösen, und der Abzweig im Kabel kann die Garantie betreffen.

**Eigener Gimbal-Akku für mindestens 3 Stunden Trail:** Der Gimbal braucht gerechnet rund 2 W. Mit Reserve für Kälte und Alterung sind das mindestens 1500 mAh bei 2S (7,4 V). Empfohlen ist ein 2S-Li-Ion-Pack mit 2600 mAh und Schutzschaltung: 8,2 h neu und warm, 5,2 h kalt und gealtert.

**Licht für 3 Stunden:** Bei Kälte reicht der 3,5-Ah-Akku nur bis 6,7 W im Mittel, mit dem Gimbal am selben Akku bis 4,7 W. Mit dem 6,9-Ah-Akku von Lupine sind es 13,3 und 11,3 W.

## Eckdaten

| | Wert | Herkunft |
|---|---|---|
| Helligkeit | 2100 Lumen, 115 Lux | Angabe von Lupine |
| Reaktion | 20° in rund 70 ms, 60° in rund 155 ms | simuliert |
| Bereich | 60° links und rechts, 5° hoch, 25° runter | im Programm begrenzt |
| Leuchtdauer mit 3,5 Ah | 1:15 h bei 20 W, 2:30 h bei 10 W, mit Servos rund 1:10 und 2:05 h | Angabe von Lupine, Servos gerechnet |
| Gewicht | 214 g mit Piko und Garmin-Fuss, ohne Akku | aus dem CAD |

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
| [`stl`](stl) | 23 Druckteile und eine Passprobe, schon in Drucklage |
| [`cad`](cad) | STEP-Modell und die Python-Skripte, die es in Fusion bauen und prüfen |
| [`berechnung`](berechnung) | Nachrechnung von Kräften, Strom, Dichtungen, Schrauben und Verzögerung |
| [`firmware/helm`](firmware/helm) | Programm für den Sensor am Helm |
| [`firmware/lampe`](firmware/lampe) | Programm für die Lampe |
| [`firmware/test`](firmware/test) | Tests des Rechenkerns und Ausfalltest mit nachgebildetem XIAO |

## Loslegen

1. Lade das Projekt herunter und öffne `docs/anleitung.html` im Browser. GitHub zeigt bei dieser Datei nur den Quelltext. Du kannst sie auch drucken, rund 28 Seiten.
2. Halte die Reihenfolge der Anleitung ein: wählen, einkaufen, drucken, programmieren, bauen, testen. Jeder Abschnitt beim Bauen endet mit einer Kontrolle.
3. Drucke zuerst `P05`, `P09` und deinen Fuss und prüfe, ob sie passen.

## Als Nächstes

Das bringt am meisten, in dieser Reihenfolge:

1. Piko und Servohorn nachmessen und die Probeteile drucken.
2. Mit Lupine klären, ob der Abzweig im Kabel erlaubt ist. Sonst bekommt der Gimbal einen eigenen Akku.
3. Die Elektronik auf der Werkbank aufbauen und Strom, Spannungseinbruch und Servosignal messen. Das Signal hat mit 3,3 V keine Reserve, ein Pegelwandler auf 5 V wäre sicherer.
4. Den Ruhestrom nach dem Abschalten messen. Gerechnet sind 1,9 mA, angenommen ist dabei der XIAO.
5. Wassertest mit leerem Gehäuse, dann Testfahrt bei Tag.
6. Die Masse für Wahoo und Hammerhead an echten Halterungen prüfen.

## Tests

```bash
clang++ -std=c++17 -O2 firmware/test/test.cpp -o firmware/test/test && ./firmware/test/test
```

```bash
cd firmware/test && for p in lampe helm; do clang++ -std=c++17 -O2 -I sim ausfall_$p.cpp -o ausfall_$p && ./ausfall_$p; done
```

```bash
python3 berechnung/rechnen.py
```

Alles läuft bei jedem Hochladen automatisch auf GitHub. Dort werden auch beide Programme für den XIAO nRF52840 Sense kompiliert.

`cad/pruefen.py` prüft in Fusion Kollisionen, Drehbereiche, Dichtflächen und den Montageweg.

`blick.h`, `imu.h` und `funk.h` liegen in `helm` und `lampe` doppelt, weil die Arduino IDE nur Dateien im Ordner des Sketches findet. Ändere sie immer an beiden Orten gleich.

## Sicherheit

Nie in die Lampe schauen. Den Abgang zur Elektronik mit 3 A absichern. Eine Ersatzlampe mitnehmen. Für die Strasse braucht es ein normales Velolicht. Mehr dazu steht in der Bauanleitung.

Privates Projekt ohne Verbindung zu Lupine, Garmin, Wahoo oder Hammerhead. Version 1 mit eigenem LED-Kopf steckt im Commit `deef16e`.
