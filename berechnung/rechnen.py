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
SERVOS = {   # [D] Volt -> (kgf.cm, s/60 Grad); dauernd erlaubtes Moment in kgf.cm; Strom blockiert (A, bei Volt); Gramm; Gehaeuse
    'KST X08 Plus V6': ({3.8: (2.40, .18), 6.0: (3.85, .15), 7.4: (4.84, .12), 8.4: (5.30, .09)}, 1.2, (.89, 7.4), 9, '23.5 x 8 x 27.1'),
    'KST X08 V6 (bisher)': ({3.8: (1.40, .18), 6.0: (2.20, .15), 7.4: (2.70, .12), 8.4: (2.80, .09)}, .62, (.43, 6.0), 8, '23.5 x 8 x 21.3'),
    'KST X12-508': ({6.0: (4.20, .09), 7.4: (5.20, .08), 8.4: (6.20, .07)}, None, None, 20, '23 x 12 x 27.5')}
GEWAEHLT = 'KST X08 Plus V6'
SERVO, SERVO_DAUER, (I_BLOCK, U_BLOCK) = SERVOS[GEWAEHLT][:3]
M_GES, H_SP = .214, .0444      # [C] kg, Schwerpunkt ueber der Gehaeuse-Unterkante in m
J_SCHWENK, M_SCHWENK, R_SCHWENK = 7.24e-5, .128, .0028           # [C] kg m2, kg, Abstand Schwerpunkt-Achse in m
J_NEIG, M_NEIG, R_NEIG = 9.6e-6, .068, .0018                     # [C]
R_TOL = .002                   # [A] so viel darf der Schwerpunkt in echt daneben liegen (Piko, Kabel, Druck)
# Am Lenker gemessen: Enduro-Rennen, Profis, 3.2 kHz (Kirkwood u. a. 2019, J Sci Cycling 8(1)): bis 33.4 m/s2 Effektivwert,
# Spitze 144 m/s2. Beides ist frequenzgewichtet (Hand-Arm), der Sensor reichte bis 16 g. Ungewichtet ist es mehr, darum:
STOSS_OFT = 144.14/G           # [D] haeufige Schlaege, rund 15 g
STOSS = 40.0                   # [A] seltener harter Schlag in g, 2.7-mal die gemessene Spitze
RUETTELN = 8.0                 # [A] Effektivwert in g, 2.4-mal der gemessene
LENKSCHLAG = 500.0             # [A] Drehbeschleunigung des Lenkers in rad/s2, entspricht 19 g am Lenkerende
AKKU_AH, AKKU_V = 3.5, 7.2     # [D] Lupine
# Den Abschaltstrom veroeffentlicht Lupine nicht. Belegt ist: Lampen, die Lupine selbst mit dem Akku verkauft, und "3C" bei Haendlern
LUPINE = (('Lupine 3.5 Ah', 25.2, 'Blika', 26., 10.5), ('Lupine 6.9 Ah', 50., 'Betty R, mit Vorgaenger 6.6 Ah', 45., None))  # [D] Wh, Lampe, W, A
ZELLE_A, ZELLEN_OHM = 10., .12 # [D] LG MJ1 hoechstens 10 A; [A] zwei Zellen, Stecker und Kabel zusammen
I_LEER = .03                   # [D] KST X08 Plus, Stromkurve bei 7.4 V: Strom ohne Last, steigt gerade bis I_BLOCK
BLICK_ALLE, BLICK_DAUER = 2.0, .080                              # [A] alle 2 s ein schneller Blickwechsel: 80 ms voller Strom, beide Servos
FAHRT_H = 3.0                  # Vorgabe: so lange muss ein eigener Gimbal-Akku auf dem Trail reichen
BIS_63, KALT, ALT = .90, .80, .80                                # [A] nutzbar bis 6.3 V; bei rund 0 Grad; nach einigen Saisons
EIGENE = (('2S LiPo 450 mAh (frueherer Vorschlag)', .45, 7.4, None), ('2S LiPo 1500 mAh', 1.5, 7.4, None), ('Ansmann 2S1P Li-Ion 2600 mAh', 2.6, 7.2, 5.0))  # [D] Ah, V, A
HELM_AH, HELM_LADEN, HELM_STROM = .150, .050, .010               # [D] Ah; [D] A, Voreinstellung des XIAO; [A] A im Betrieb
TPU = {'85A': 12.0, '95A': 50.0}                                 # [D] Zugmodul MPa, 95A je nach Hersteller 9 bis 67
S_PETG, S_PETG_Z = 38., 19.    # [D] MPa, laengs und quer zu den Schichten (UltiMaker)
E_PETG = 1900.                 # [A] MPa, Steifigkeit von gedrucktem PETG
F_M25, F_M2 = 200., 100.       # [A] N je Schraube, von Hand angezogen in Kunststoff

def servo(u, S=None):
    """Blockiermoment in N m und Leerlauftempo in Grad/s, zwischen den Datenblattwerten interpoliert"""
    S = S or SERVO; v = sorted(S); a, b = next(((a, b) for a, b in zip(v, v[1:]) if u <= b)); k = (u-a)/(b-a)
    t = lambda x: (S[x][0]*.0980665, 60/S[x][1])
    return t(a)[0]+k*(t(b)[0]-t(a)[0]), t(a)[1]+k*(t(b)[1]-t(a)[1])

titel('Servos')
for u in (6.3, 7.2, 8.4):
    m, w = servo(u); zeile('Leerlauftempo bei %.1f V' % u, '%.0f' % w, 'Grad/s', w >= 420 if u < 7 else None, 'TEMPO_MAX 420' if u < 7 else '')
m63, w63 = servo(6.3)
for n, J, M, R in (('Schwenken', J_SCHWENK, M_SCHWENK, R_SCHWENK+R_TOL), ('Neigen', J_NEIG, M_NEIG, R_NEIG+R_TOL)):
    dauer = M*G*R*RUETTELN; dreh = J*LENKSCHLAG
    zeile(n+': Dauerlast in der Abfahrt, %.0f g effektiv' % RUETTELN, f1(dauer*1e3), 'mN m', dauer < SERVO_DAUER*.0980665*.75, 'dauernd erlaubt %.0f' % (SERVO_DAUER*98.0665))
    for g_, soll in ((STOSS_OFT, 2.5), (STOSS, 1.25)):
        st = M*G*R*g_+dreh*g_/STOSS
        zeile(n+': Schlag mit %.0f g und Lenkerschlag' % g_, f1(st*1e3), 'mN m', st*soll < m63, 'haelt %.0f, Reserve %.1f-fach, verlangt %.2f' % (m63*1e3, m63/st, soll))
    v = t = x = 0.; dt = 1e-4; wmax = math.radians(w63)              # Drehmoment faellt linear mit dem Tempo
    while v < .9*math.radians(420) and t < 1: v += m63*max(0, 1-v/wmax)/J*dt; x += v*dt; t += dt
    zeile(n+': Zeit bis 90 % von 420 Grad/s', f1(t*1e3), 'ms', t < .04, 'ohne Getriebetraegheit')

titel('Servo-Vergleich, Schwenkachse bei 6.3 V (fast leerer Akku)')
def reserve(S, R, J=J_SCHWENK, M=M_SCHWENK): return servo(6.3, S)[0]/(M*G*R*STOSS+J*LENKSCHLAG)
for n, (S, dauer, _, gramm, mass) in SERVOS.items():
    zeile(n, '%.0f' % (servo(6.3, S)[0]*1e3), 'mN m', None, '%.1f-fach bei %.0f g, %.0f Grad/s, %d g, %s mm' % (reserve(S, R_SCHWENK+R_TOL), STOSS, servo(6.3, S)[1], gramm, mass))
alt = SERVOS['KST X08 V6 (bisher)']; Ra = .0042+R_TOL
zeile('Vorher: X08 V6 ohne Ausgleichsgewicht', '%.2f' % reserve(alt[0], Ra, 5.9e-5, .120), '-fach', None, 'zu schwach. Dauerlast %.0f von %.0f mN m' % (.12*G*Ra*RUETTELN*1e3, alt[1]*98.0665))

titel('Strom und Sicherung')
i84 = I_BLOCK*8.4/U_BLOCK
zeile('ein Servo blockiert bei 8.4 V', f2(i84), 'A')
zeile('Abgang im schlimmsten Fall (beide blockiert + Rechner)', f2(2*i84+.05), 'A', 2*i84+.05 < 3*.75, 'Sicherung 3 A, hoechstens 75 % davon')
ia = 20/7.2+2*i84+.05; zeile('Akku im schlimmsten Fall bei 7.2 V und 20 W Licht', f2(ia), 'A', ia < ZELLE_A*.6, 'Zellen LG MJ1: 10 A [D]')
il = 20/6.3+2*I_BLOCK*6.3/U_BLOCK+.05; zeile('dasselbe bei fast leerem Akku, 6.3 V', f2(il), 'A')
for n, e, lampe, watt, dreic in LUPINE:                              # beide Seiten bei 6.3 V verglichen
    bel = watt/6.3; zeile('  %s liefert belegt (%s, %.0f W)' % (n, lampe, watt), f2(bel), 'A', max(bel, dreic or 0) > max(il, ia), 'genug' if bel > max(il, ia) else 'erst mit der Haendlerangabe 3C = %.1f A genug, darum testen' % dreic)
zeile('Einbruch am Akku durch blockierte Servos', f2((2*i84+.05)*ZELLEN_OHM), 'V', None, 'die Piko misst unter Last: Akkuwarnung kann zu frueh kommen')
zeile('Spannung am fast leeren Akku dabei', f2(6.7-ia*ZELLEN_OHM), 'V', 6.7-ia*ZELLEN_OHM > 5.7, 'der 5-V-Regler braucht rund 5.7 V [A]')
r = .0175*2*1.0/.5; zeile('Spannungsverlust, 1 m Kabel 2 x 0.5 mm2', f2(r*(2*i84+.05)), 'V', r*(2*i84+.05) < .2)
c = 470e-6; zeile('Elko 470 uF: Einbruch nach 1 ms bei 1.2 A ohne Akku', f1(1.2*1e-3/c), 'V', None, 'puffert nur kurze Spitzen')
# Verbrauch: Dauerlast aus der Abfahrt ueber die Stromkurve. Vorsichtig, weil ein getakteter Servo beim Halten weniger zieht
def halten(M, R): return I_LEER+(I_BLOCK-I_LEER)*M*G*(R+R_TOL)*RUETTELN/servo(U_BLOCK)[0]
P_HALTEN = U_BLOCK*(halten(M_SCHWENK, R_SCHWENK)+halten(M_NEIG, R_NEIG))
P_BLICK = 2*U_BLOCK*I_BLOCK*BLICK_DAUER/BLICK_ALLE
P_GIMBAL = .15/.9+P_HALTEN+P_BLICK                                   # [A] 0.15 W Rechner und Funk, Regler 90 %
zeile('Gimbal im Mittel: Rechner + Halten + Blickwechsel', f2(P_GIMBAL), 'W', None, '%.2f + %.2f + %.2f, dauernd %.0f g' % (.15/.9, P_HALTEN, P_BLICK, RUETTELN))
wh = AKKU_AH*AKKU_V
for p in (20, 10, 6):
    a, b = wh/p, wh/(p+P_GIMBAL)
    zeile('Leuchtdauer bei %d W, ohne / mit Servos' % p, '%d:%02d / %d:%02d' % (a, a % 1*60, b, b % 1*60), 'h')
    a, b = 50/p, 50/(p+P_GIMBAL); zeile('  mit dem 6.9-Ah-Akku', '%d:%02d / %d:%02d' % (a, a % 1*60, b, b % 1*60), 'h')

titel('Abschaltung: 30 min Stillstand, dann trennt Pololu 2810 die Servos')
AUS_H, I_STEHT = .5, .050                                            # Stillstand bis zum Abschalten; [A] A, Servos halten ohne Last, Funk sucht
I_AUS = .002*5/7.2/.85+.0002+7.2/127e3                               # [A] XIAO wartet auf den Taster 2 mA an 5 V; [D] Regler 0.2 mA; Spannungsteiler
R_SCHALTER, I_SCHALTER = .026, 3.0                                   # [D] Ohm, hoechster Wert der Pololu-Tabelle; A dauernd bei 55 Grad
zeile('Ruhestrom abgeschaltet', f2(I_AUS*1e3), 'mA', None, 'davon XIAO %.2f mA [A], nicht gemessen' % (.002*5/7.2/.85*1e3))
for n, ah in (('3.5 Ah', 3.5), ('6.9 Ah', 6.9)):
    zeile('Voller Akku %s, leer ohne / mit Abschaltung nach' % n, '%.0f / %.0f' % (ah/I_STEHT/24, (ah-I_STEHT*AUS_H)/I_AUS/24), 'Tagen', (ah-I_STEHT*AUS_H)/I_AUS/24 > 30)
zeile('Schalter: beide Servos blockiert', f2(2*i84), 'A', 2*i84 < I_SCHALTER*.75, 'erlaubt %.1f A dauernd' % I_SCHALTER)
zeile('Schalter: Spannungsverlust dabei', f2(2*i84*R_SCHALTER), 'V', 2*i84*R_SCHALTER < .1)

titel('Eigener Akku nur fuer den Gimbal: mindestens %.0f h Trail' % FAHRT_H)
nutz = BIS_63*KALT*ALT
zeile('Energie fuer die Fahrt', f1(P_GIMBAL*FAHRT_H), 'Wh'); zeile('davon nutzbar: bis 6.3 V x kalt x gealtert', '%.0f' % (nutz*100), '%')
zeile('noetige Kapazitaet bei 7.4 V', '%.0f' % (P_GIMBAL*FAHRT_H/nutz/7.4*1000), 'mAh')
for n, ah, v, imax in EIGENE:
    neu, kalt = ah*v*BIS_63/P_GIMBAL, ah*v*nutz/P_GIMBAL
    zeile(n, '%.1f / %.1f' % (neu, kalt), 'h', None if 'frueherer' in n else kalt >= FAHRT_H, 'neu und warm / kalt und gealtert'+(', reicht nicht' if kalt < FAHRT_H else ''))
    if imax: zeile('  Strom im schlimmsten Fall', f2(2*i84+.05), 'A', 2*i84+.05 < imax*.75, 'erlaubt %.0f A dauernd' % imax)

titel('Licht: mindestens %.0f h, Akku kalt, aber neu' % FAHRT_H)
for n, e, *_ in LUPINE:
    zeile(n+': Licht im Mittel hoechstens, Gimbal eigener Akku', f1(e*KALT/FAHRT_H), 'W'); zeile(n+': Licht im Mittel hoechstens, Gimbal am selben Akku', f1(e*KALT/FAHRT_H-P_GIMBAL), 'W')

titel('Helmsensor: Akku und Laden')
zeile('Ladestrom im Verhaeltnis zur Kapazitaet', f2(HELM_LADEN/HELM_AH), 'C', HELM_LADEN/HELM_AH <= .5, 'schonend bis 0.5 C')
zeile('Ladezeit, leer bis voll', f1(HELM_AH/HELM_LADEN*1.25), 'h', None, '[A] 25 % Zuschlag, gegen Ende sinkt der Strom')
zeile('Laufzeit', '%.0f' % (HELM_AH*.85/HELM_STROM), 'h', HELM_AH*.85/HELM_STROM > 4, '[A] 10 mA, 85 % nutzbar. Nicht gemessen')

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

titel('Vierteldreh-Fuss (P12), Schlag nach vorne')
h = H_SP+.0075                                                       # bis zu den Laschen
def fuss(a):
    M = M_GES*G*a*h; F = M/.0145/2                                   # kippt ueber den Rand der Halterung, 14.5 mm vor der Mitte [A]
    return F, F*1.0*6/(11*1.6**2), F/(11*1.6), M
for g_, soll in ((STOSS_OFT, 2.5), (STOSS, 1.1)):
    F, sb, ta, M = fuss(g_)
    zeile('Biegespannung in der Lasche bei %.0f g' % g_, f1(sb), 'MPa', sb*soll < S_PETG, 'PETG %.0f, Reserve %.1f-fach, verlangt %.1f' % (S_PETG, S_PETG/sb, soll))
zeile('Kippmoment bei %.0f g' % STOSS, f2(M), 'N m'); zeile('Kraft je Lasche', '%.0f' % F, 'N')
zeile('Lasche bricht rechnerisch ab', '%.0f' % (STOSS*S_PETG/sb), 'g', None, 'fuer Bikepark besser Lenkerklemme oder Vorbau')
zp = M/(math.pi*24.9**3/32*1e-9)/1e6; zeile('Zug zwischen den Schichten im Zapfen', f1(zp), 'MPa', zp < S_PETG_Z/2, 'PETG quer %.0f' % S_PETG_Z)
Fs = M/(2*.013)/2; zeile('Zug je M3-Schraube am Fuss', '%.0f' % Fs, 'N', Fs < 200)

titel('Lager und Klemmungen')
M = M_SCHWENK*G*STOSS*(.0631-.038); zeile('Kippmoment am Lager 6705 beim Stoss', f2(M), 'N m'); zeile('daraus Kraft auf die Kugeln', '%.0f' % (4.37*M/.0285), 'N', 4.37*M/.0285 < 400, '[A] statisch zulaessig rund 800 N')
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
