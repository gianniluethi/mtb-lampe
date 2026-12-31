#!/usr/bin/env python3
"""Rechnet die Auslegung der MTB-Lampe nach. Nur Python-Standardbibliothek:  python3 berechnung/rechnen.py
Jeder Eingabewert traegt seine Herkunft: [D] Datenblatt, [C] aus dem CAD-Modell, [A] Annahme.
Annahmen sind Schaetzungen. Sie ersetzen keine Messung."""
import math, sys
G = 9.81
fehler = 0
def titel(t): print('\n## ' + t)
def zeile(name, wert, einheit='', ok=None, soll=''):
    global fehler
    if ok is False: fehler += 1
    print('  %-58s %8s %-7s %s %s' % (name, wert, einheit, {None: '', True: 'ok', False: 'ZU KNAPP'}[ok], soll))
f1, f2 = (lambda x: '%.1f' % x), (lambda x: '%.2f' % x)

# ---- Eingaben ---------------------------------------------------------------------------------
SERVO = {3.8: (1.40, .18), 6.0: (2.20, .15), 8.4: (2.80, .09)}   # [D] KST X08 V6.0: Volt -> (kgf.cm, s/60 Grad)
SERVO_I_BLOCK_6V, SERVO_DAUER = .43, .62                         # [D] Diagramm: A bei 2.2 kgf.cm; kgf.cm dauernd erlaubt
M_GES, H_SP = .200, .0408      # [C] kg, Schwerpunkt ueber der Gehaeuse-Unterkante in m
J_SCHWENK, M_SCHWENK, R_SCHWENK = 5.90e-5, .120, .0042           # [C] kg m2, kg, Abstand Schwerpunkt-Achse in m
J_NEIG, M_NEIG, R_NEIG = 1.00e-5, .068, .0023                    # [C]
STOSS = 15.0                   # [A] kurze Stossspitze am Lenker in g, keine Messung gefunden
AKKU_AH, AKKU_V = 3.5, 7.2     # [D] Lupine
TPU = {'85A': 12.0, '95A': 50.0}                                 # [D] Zugmodul MPa, 95A je nach Hersteller 9 bis 67
S_PETG, S_PETG_Z = 38., 19.    # [D] MPa, laengs und quer zu den Schichten (UltiMaker)
E_PETG = 1900.                 # [A] MPa, Steifigkeit von gedrucktem PETG
F_M25, F_M2 = 200., 100.       # [A] N je Schraube, von Hand angezogen in Kunststoff

def servo(u):
    """Blockiermoment in N m und Leerlauftempo in Grad/s, zwischen den Datenblattwerten interpoliert"""
    v = sorted(SERVO); a, b = (v[0], v[1]) if u < v[1] else (v[1], v[2]); k = (u-a)/(b-a)
    t = lambda x: (SERVO[x][0]*.0980665, 60/SERVO[x][1])
    return t(a)[0]+k*(t(b)[0]-t(a)[0]), t(a)[1]+k*(t(b)[1]-t(a)[1])

titel('Servos')
for u in (6.3, 7.2, 8.4):
    m, w = servo(u); zeile('Leerlauftempo bei %.1f V' % u, '%.0f' % w, 'Grad/s', w >= 420 if u < 7 else None, 'TEMPO_MAX 420' if u < 7 else '')
m63, w63 = servo(6.3)
for n, J, M, R in (('Schwenken', J_SCHWENK, M_SCHWENK, R_SCHWENK), ('Neigen', J_NEIG, M_NEIG, R_NEIG)):
    ruhe = M*G*R; st = ruhe*STOSS
    zeile(n+': Haltemoment in Ruhe, falls Achse liegt', f1(ruhe*1e3), 'mN m', ruhe < SERVO_DAUER*.0980665, 'dauernd erlaubt %.0f' % (SERVO_DAUER*98.0665))
    zeile(n+': Moment beim Stoss mit %.0f g' % STOSS, f1(st*1e3), 'mN m', st < m63/2, 'Blockiermoment %.0f, Reserve %.1f-fach' % (m63*1e3, m63/st))
    v = t = x = 0.; dt = 1e-4; wmax = math.radians(w63)              # Drehmoment faellt linear mit dem Tempo
    while v < .9*math.radians(420) and t < 1: v += m63*max(0, 1-v/wmax)/J*dt; x += v*dt; t += dt
    zeile(n+': Zeit bis 90 % von 420 Grad/s', f1(t*1e3), 'ms', t < .04, 'ohne Getriebetraegheit')

titel('Strom und Sicherung')
i84 = SERVO_I_BLOCK_6V*8.4/6
zeile('ein Servo blockiert bei 8.4 V', f2(i84), 'A')
zeile('Abgang im schlimmsten Fall (beide blockiert + Rechner)', f2(2*i84+.05), 'A', 2*i84+.05 < 3*.75, 'Sicherung 3 A, hoechstens 75 % davon')
zeile('Akku im schlimmsten Fall bei 7.2 V und 20 W Licht', f2(20/7.2+2*i84+.05), 'A', None, 'Grenze des Akkus nicht veroeffentlicht')
r = .0175*2*1.0/.5; zeile('Spannungsverlust, 1 m Kabel 2 x 0.5 mm2', f2(r*(2*i84+.05)), 'V', r*(2*i84+.05) < .2)
c = 470e-6; zeile('Elko 470 uF: Einbruch nach 1 ms bei 1.2 A ohne Akku', f1(1.2*1e-3/c), 'V', None, 'puffert nur kurze Spitzen')
wh = AKKU_AH*AKKU_V
for p in (20, 10, 6):
    a, b = wh/p, wh/(p+.15/.9+.8)                                    # [A] 0.15 W Rechner, 0.8 W Servos im Mittel
    zeile('Leuchtdauer bei %d W, ohne / mit Servos' % p, '%d:%02d / %d:%02d' % (a, a % 1*60, b, b % 1*60), 'h')
zeile('Stehen gelassen, Akku leer nach rund', '%.0f' % (AKKU_AH/.05), 'h', None, '[A] 50 mA Ruhestrom')

titel('Messschaltung')
t = 27/127
zeile('A5 bei 8.4 V', f2(8.4*t), 'V', 8.4*t < 3.0, 'Messbereich 3.0 V')
zeile('Aufloesung am Akku', f1(3000/4096/t), 'mV'); zeile('Fehler mit 1-%-Widerstaenden bei 6.3 V', '%.0f' % (6300*.02*(1-t)), 'mV', 6300*.02*(1-t) < 200, 'Abstand der Schwellen 400 mV')

titel('Dichtungen: Kraft zum Zusammendruecken')
# flach: ganze Flaeche 0.2 mm zusammengedrueckt; Raupe: 0.5 mm breit, 0.6 mm hoch
def raupe(E, eps): return E*((1/(1-eps)**2)-(1-eps))/3               # Gummielastizitaet, Druckspannung auf Ausgangsflaeche
for name, l_, fl, n, F, dick, press in (('Boden P03', 286, 500, 6, F_M25, 1.0, .2), ('Servokappe P08', 87, 560, 6, F_M2, .8, .2), ('Helm P20', 140, 290, 4, F_M2, .8, .1)):   # [C]
    for h in ('95A', '85A'):
        alt = TPU[h]*.2/dick*fl; neu = raupe(TPU[h], press/.6)*.5*l_
        zeile('%s, TPU %s: flach / mit Dichtraupe' % (name, h), '%.0f / %.0f' % (alt, neu), 'N', neu < n*F if h == '85A' else None, 'verfuegbar rund %.0f N' % (n*F))
q = raupe(TPU['85A'], 1/3)*.5; L = 26.4; I = 8*3.2**3/12
d = q*L**4/(384*E_PETG*I); zeile('Boden biegt sich zwischen zwei Schrauben durch', '%.3f' % d, 'mm', d < .1, 'Pressung 0.2 mm')
zeile('Unterdruck beim Abkuehlen von 40 auf 5 Grad ohne Membran', '%.0f' % (1013*(1-278/313)), 'hPa', None, 'saugt Wasser an, darum die Membran')

titel('Vierteldreh-Fuss (P12), Stoss nach vorne')
h = H_SP+.0075                                                       # bis zu den Laschen
def fuss(a):
    M = M_GES*G*a*h; F = M/.0145/2                                   # kippt ueber den Rand der Halterung, 14.5 mm vor der Mitte [A]
    return F, F*1.0*6/(11*1.6**2), F/(11*1.6), M
F, sb, ta, M = fuss(STOSS)
zeile('Kippmoment bei %.0f g' % STOSS, f2(M), 'N m'); zeile('Kraft je Lasche', '%.0f' % F, 'N')
zeile('Biegespannung in der Lasche', f1(sb), 'MPa', sb < S_PETG/2, 'PETG %.0f, Reserve %.1f-fach' % (S_PETG, S_PETG/sb))
zeile('Lasche bricht rechnerisch ab', '%.0f' % (STOSS*S_PETG/sb), 'g')
zp = M/(math.pi*24.9**3/32*1e-9)/1e6; zeile('Zug zwischen den Schichten im Zapfen', f1(zp), 'MPa', zp < S_PETG_Z/2, 'PETG quer %.0f' % S_PETG_Z)
Fs = M/(2*.013)/2; zeile('Zug je M3-Schraube am Fuss', '%.0f' % Fs, 'N', Fs < 200)

titel('Lager und Klemmungen')
M = M_SCHWENK*G*STOSS*(.0587-.033); zeile('Kippmoment am Lager 6705 beim Stoss', f2(M), 'N m'); zeile('daraus Kraft auf die Kugeln', '%.0f' % (4.37*M/.0285), 'N', 4.37*M/.0285 < 400, '[A] statisch zulaessig rund 800 N')
F = M/.0125/2; zeile('Zug je M2.5-Schraube der Klemmscheibe', '%.0f' % F, 'N', F < F_M25)
Fk = 2*.5*150; zeile('Piko in der Schelle: Reibung haelt', '%.0f' % Fk, 'N', Fk > .055*G*STOSS*2, 'Stoss %.0f N, [A] 150 N Schraubenkraft, Reibwert 0.5' % (.055*G*STOSS))
F = M_GES*G*STOSS*(H_SP+.0242)/.0176; Fr = 4*400*.3; zeile('Lenkerklemme: Umfangskraft beim Stoss', '%.0f' % F, 'N', Fr*2 > F*1.5, 'Reibung haelt %.0f N, [A] 400 N je M4, Reibwert 0.3' % (Fr*2))

titel('Schrauben: Eingriff im Material und Luft bis zum Lochgrund (Masse aus dem CAD)')
# Name, Laenge, Sitz des Kopfes, Beginn des Gewindes, Ende des Gewindes, Lochgrund, noetiger Eingriff (alles in Schraubrichtung, mm)
for n, l_, kopf, a, e, grund, soll in (
    ('Fuss M3x10 in Einpressmutter 5.7', 10, -4.0, 0, 5.7, 7.7, 3.0), ('Boden M2.5x10 in Einpressmutter', 10, 0, 4.2, 9.9, 11.5, 2.5),
    ('Haltering M2x6', 6, 0, 1.5, 7.0, 7.0, 4.0), ('Klemmscheibe M2.5x8', 8, 0, 2.9, 10.9, 10.9, 5.0),
    ('Schwenkservo M2x6', 6, 0, 1.0, 6.55, 6.55, 4.0), ('Neigeservo M2x5', 5, 0, .9, 5.75, 5.75, 4.0),
    ('Servokappe M2x6', 6, 0, 2.8, 7.25, 7.25, 3.0), ('Neigeachse M3x10 in Einpressmutter 4', 10, 0, 6.9, 10.9, 11.1, 3.0),
    ('Helm M2x8', 8, 0, 2.4, 9.6, 9.6, 4.0)):
    ein, luft = min(kopf+l_, e)-a, grund-(kopf+l_)
    zeile(n, f1(ein), 'mm', ein >= soll and luft >= 0, 'soll %.1f, Luft %.1f' % (soll, luft))

titel('Blickwinkel, Beispiel Augenhoehe 1.65 m, Lampe 1.05 m, 0.38 m davor')
for w in (-3, -6, -9.4, -15, -30):
    d = 1.65/math.tan(math.radians(-w))-.38; l_ = -math.degrees(math.atan(1.05/d))
    zeile('Auge %5.1f Grad, Bodenpunkt %.1f m vor dem Fahrer' % (w, d+.38), f1(l_), 'Grad', None, 'begrenzt auf -25' if l_ < -25 else '')

titel('Verzoegerung vom Kopf bis zum Servo')
teile = (('Sensor 208 Hz, im Mittel', 2.4), ('jedes 2. Paket', 2.4), ('Funk alle 7.5 ms, im Mittel', 3.8), ('Rechnen auf der Lampe', 2.4), ('Servosignal 333 Hz', 3.0))
s = sum(t for _, t in teile); zeile('Summe', f1(s), 'ms', s < 20, 'das Programm rechnet 20 ms voraus')

print('\n%s' % ('ALLES IM GRUENEN BEREICH' if not fehler else '%d WERTE ZU KNAPP' % fehler)); sys.exit(fehler != 0)
