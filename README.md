# MTB-Lampe mit Blicksteuerung

Eine Lampe für die Garmin-Halterung am Lenker. Ein Sensor am Helm misst die Kopfrichtung, zwei Servos drehen die Lampe dorthin. Der Akku sitzt separat am Rahmen.

![Lampe auf einer Garmin-Halterung](docs/bilder/01_lampe_vorne.png)

> **Stand: erster Entwurf.** Noch nicht gedruckt, nicht für den XIAO kompiliert und nicht an echter Hardware getestet.

## Eckdaten

| | Wert | Herkunft |
|---|---|---|
| Helligkeit | rund 1700 Lumen, etwa 80 Lux auf 10 m | gerechnet |
| Reaktion | 20° in rund 70 ms, 60° in rund 135 ms | simuliert |
| Bereich | 60° links und rechts, 5° hoch, 25° runter | im Programm begrenzt |
| Laufzeit | 2 h bei vollem Licht, 4,7 h sparsam | gerechnet |
| Gewicht | Lampe 182 g, Akku separat | aus dem CAD |

## Ordner

| Ordner | Inhalt |
|---|---|
| [`docs`](docs) | Bauanleitung mit Einkaufsliste und Verdrahtung, erste Skizze, Bilder |
| [`stl`](stl) | 13 Druckteile, schon in Drucklage |
| [`cad`](cad) | STEP-Modell und die Python-Skripte, die es in Fusion bauen und prüfen |
| [`firmware/helm`](firmware/helm) | Programm für den Sensor am Helm |
| [`firmware/lampe`](firmware/lampe) | Programm für die Lampe |
| [`firmware/test`](firmware/test) | Tests des Rechenkerns auf dem PC |

## Loslegen

1. Lade das Projekt herunter und öffne `docs/anleitung.html` im Browser. GitHub zeigt bei dieser Datei nur den Quelltext.
2. Drucke zuerst nur `P01_Garmin_Fuss` und `P05_Klemmscheibe` und prüfe, ob sie passen.
3. Bestelle erst danach die restlichen Teile.

Die Skizze zeigt noch das erste Konzept mit zwei Akkuzellen. Gültig ist die Bauanleitung mit drei Zellen.

## Tests

```bash
clang++ -std=c++17 -O2 firmware/test/test.cpp -o firmware/test/test && ./firmware/test/test
```

`blick.h`, `imu.h` und `funk.h` liegen in `helm` und `lampe` doppelt, weil die Arduino IDE nur Dateien im Ordner des Sketches findet. Ändere sie immer an beiden Orten gleich.

## Sicherheit

Akku nur mit Schutzschaltung und 5-A-Sicherung betreiben. Nie direkt in die LEDs schauen. Auf den ersten Fahrten eine zweite Lampe mitnehmen. Für die Strasse braucht es ein normales Velolicht. Mehr dazu steht in der Bauanleitung.
