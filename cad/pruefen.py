# Kollisions-, Bewegungs- und Gewichtspruefung (laeuft in Fusion, aendert nichts)
import math, os
import adsk.core as ac, adsk.fusion as af
def check(g):
    T = g['T'] = af.TemporaryBRepManager.get()
    L = [(n, gr, pr, [(bn, b) for bn, b, _ in bs]) for n, gr, pr, bs in g['build']()]
    def vol(a, b):
        if not a.boundingBox.intersects(b.boundingBox): return 0
        c = T.copy(a)
        try: T.booleanOperation(c, b, g['INT'])
        except RuntimeError: return 0
        return c.volume*1000 if c.faces.count else 0
    PRESS = {frozenset(x) for x in (('P03_Bodendichtung_TPU', 'P02_Gehaeuse'), ('P08_Servodichtung_TPU', 'P06_Gabel'), ('P20_Helm_Dichtung_TPU', 'P21_Helm_Gehaeuse'))}
    print('--- Ruhelage, Ueberschneidungen > 0.3 mm3')
    flat = [(n, gr, bn, b) for n, gr, _, bs in L for bn, b in bs]
    for i in range(len(flat)):
        for j in range(i+1, len(flat)):
            if flat[i][0] == flat[j][0]: continue
            gi, gj = flat[i][1], flat[j][1]
            if gi != gj and (gi in g['PLATZ'] and gj in g['PLATZ'] or 'D_' in flat[i][0]+flat[j][0] or 'P12_' in flat[i][0]+flat[j][0] and (gi+gj).count('F')): continue
            v = vol(flat[i][3], flat[j][3])
            if frozenset((flat[i][0], flat[j][0])) in PRESS: continue            # gewollte Pressung, wird unten geprueft
            if v > .3: print('  %s/%s x %s/%s: %.1f mm3' % (flat[i][0], flat[i][2], flat[j][0], flat[j][2], v))
    # Laden: Ein USB-C-Stecker mit 12.35 x 6.5 mm Griff muss bis an die Buchse kommen (Metallteil 8.3 x 2.6 x 6.6 mm)
    ub = [f for f in flat if f[2] == 'USB-C' and f[0].endswith('Helm')][0][3].boundingBox
    ux, uz = ub.maxPoint.x*10, (ub.minPoint.z+ub.maxPoint.z)*5
    griff = g['box'](ux+.3, ux+25, -6.175, 6.175, uz-3.25, uz+3.25); hg = [f for f in flat if f[0] == 'P21_Helm_Gehaeuse'][0][3]
    print('--- USB-Stecker am Helm bis 0.3 mm vor die Buchse: %.1f mm3 im Gehaeuse (muss 0 sein)' % vol(griff, hg))
    def rot(b, ax, o, deg):
        m = ac.Matrix3D.create(); m.setToRotation(math.radians(deg), ax, o); c = T.copy(b); T.transform(c, m); return c
    Z, Y = ac.Vector3D.create(0, 0, 1), ac.Vector3D.create(0, 1, 0)
    A = ac.Point3D.create(0, 0, g['TILT_Z']/10); O = ac.Point3D.create(0, 0, 0)
    skip = {frozenset(x) for x in ()}
    top = [f for f in flat if f[0]=='P09_Lampenschelle'][0][3]; plate = [f for f in flat if f[0]=='P06_Gabel'][0][3]; dk = [f for f in flat if f[0]=='P02_Gehaeuse'][0][3]
    print('--- Gegenprobe (muss > 0 sein): Kopf 20 Grad in der Gabel verdreht %.0f mm3, Gabel 5 mm abgesenkt x Deckel' % vol(rot(top, Z, A, 20), plate), end=' ')
    m5 = ac.Matrix3D.create(); m5.translation = ac.Vector3D.create(0, 0, -.5); q = T.copy(plate); T.transform(q, m5); print('%.0f mm3' % vol(q, dk))
    print('--- Neigen gegen Gabelgruppe'); worst = {}
    for t in (-8, -5, 0, 5, 10, 15, 20, 25, 28):
        for n, gr, bn, b in flat:
            if gr != 'T' or 'Servohorn' in n: continue
            r = rot(b, Y, A, t)
            for n2, g2, b2n, b2 in flat:
                if g2 == 'Y':
                    v = vol(r, b2)
                    if v > .3: print('  neigen %+d: %s x %s %.1f mm3' % (-t, n, n2, v))
    print('--- Schwenken gegen Basisgruppe (Neigung +5 und -25)')
    for y in (-65, -60, -45, -30, -15, 15, 30, 45, 60, 65):
        for n, gr, bn, b in flat:
            if gr not in 'YT' or 'Horn' in bn: continue
            for t in ((-5, 25) if gr == 'T' else (0,)):
                r = rot(rot(b, Y, A, t), Z, O, y) if gr == 'T' else rot(b, Z, O, y)
                for n2, g2, b2n, b2 in flat:
                    if g2 == 'B':
                        v = vol(r, b2)
                        if v > .3: print('  schwenken %+d neigen %+d: %s x %s %.1f mm3' % (y, -t, n, n2, v))
    K = {f[0]: f[3] for f in flat if f[0][0] == 'P'}
    print('--- Dichtungen: Die Raupe muss auf ganzer Laenge ins Gegenstueck druecken')
    rb = g['RAUPE_B']; pi = math.pi            # erwartet: Laenge x Breite x Pressung
    for n, o, press, laenge in (('P03_Bodendichtung_TPU', 'P02_Gehaeuse', .2, 2*pi*21.4+48+6*2*pi*2.75),
                                ('P08_Servodichtung_TPU', 'P06_Gabel', .2, 2*(12.4+32.6)-8*1.5+2*pi*1.5),
                                ('P20_Helm_Dichtung_TPU', 'P21_Helm_Gehaeuse', .1, 2*(45+29)-8*4.5+2*pi*4.5)):
        print('  %s: %.0f %% von %.0f mm Raupe' % (n, 100*vol(K[n], K[o])/(laenge*rb*press), laenge))
    print('--- Dichtheit: Innenraum muss ein eigenes, abgeschlossenes Volumen sein (Lager als Scheibe, Membran zu)')
    def innen(name, block, teile):
        for t in teile: T.booleanOperation(block, t, g['CUT'])
        bb = block.boundingBox; zu = []
        for l in block.lumps:
            q = l.boundingBox
            if q.minPoint.x > bb.minPoint.x+1e-4: zu.append(l.volume*1000)
        print('  %s: %s' % (name, 'geschlossen, %.1f cm3' % (max(zu)/1000) if zu and max(zu) > 2000 else 'OFFEN')); return bool(zu and max(zu) > 2000)
    b, cz, cy = g['box'], g['cz'], g['cy']; V_ = {(f[0], f[2]): f[3] for f in flat}
    def basis(): return [K['P01_Bodenplatte'], K['P02_Gehaeuse'], K['P03_Bodendichtung_TPU'], K['P11_Tasterkappe_TPU'],
             cy(-22, -24, -17, 14, 4.19), b(-26.2, -17.8, 17, 24, 11.01, 16.99), cz(0, 0, 36, 39.9, 16.05), cz(14, 0, .5, 3, 1.3)]
    innen('Basis', b(-60, 40, -40, 40, -10, 50), basis())
    t = basis(); t[2] = b(200, 201, 0, 1, 0, 1); innen('Gegenprobe ohne Bodendichtung (muss OFFEN sein)', b(-60, 40, -40, 40, -10, 50), t)
    a = g['TILT_Z']
    innen('Servokappe', b(-30, 30, 10, 70, 10, 110), [K['P06_Gabel'], K['P07_Servokappe'], K['P08_Servodichtung_TPU'], b(-4.2, 4.2, 44, 47.6, a-25, a-20.9), cy(0, 27.3, 28.5, a, 4.2)])
    innen('Helmsensor', b(-200, -100, -40, 40, 80, 150), [K['P19_Helm_Boden'], K['P20_Helm_Dichtung_TPU'], K['P21_Helm_Gehaeuse'], K['P22_Helm_Stopfen_Schalter_TPU'], K['P23_Helm_Stopfen_USB_TPU']])
    m = {'E_Servo_Schwenken_KST_X08_Plus': 9, 'E_Servo_Neigen_KST_X08_Plus': 9, 'E_XIAO_nRF52840_Sense_Lampe': 3, 'E_Lochraster_Taster': 3, 'E_Regler_D24V5F5': 0.6, 'E_Elko_470uF_16V': 1.2, 'E_Servoschalter_Pololu_2810': 0.6,
         'E_Lager_6705_2RS_Aussenring': 4, 'E_Lager_6705_2RS_Innenring': 4, 'E_Lager_623_2RS': 1.6, 'E_Ausgleichsstifte_5x18': 8.3, 'E_Klemmschraube_M3x30': 2, 'E_Lupine_Piko_Platzhalter': 55}
    d = af.Design.cast(ac.Application.get().activeProduct)
    def com(sel):
        M = X = Yy = Zz = 0
        for n, gr, pr, bs in L:
            if gr not in sel or n.startswith('D_'): continue
            real = [o for o in d.rootComponent.occurrences if o.component.name == n][0].component.bRepBodies
            vv = sum(b.volume for b in real); mass = m.get(n, vv*1.27 if pr else vv*2)
            for b in real:
                p = b.physicalProperties.centerOfMass; w = mass*b.volume/vv
                M += w; X += w*p.x*10; Yy += w*p.y*10; Zz += w*p.z*10
        return M, X/M, Yy/M, Zz/M
    print('Lampe gesamt g, Schwerpunkt x y z: %.0f  %.1f %.1f %.1f' % com('BYT'))
    print('Schwenkteil: %.0f  %.1f %.1f %.1f' % com('YT')); print('Kopf: %.0f  %.1f %.1f %.1f' % com('T'))
    print('Fuesse g:', ', '.join('%s %.0f' % (n[:3], bs[0][1].volume*1.27) for n, gr, pr, bs in L if pr and (gr in g['PLATZ'] or n.startswith('P12'))))
    print('--- Montageweg: jedes Teil geradlinig einschieben, in der Reihenfolge der Anleitung')
    N = {}
    for n, gr, bn, b in flat: N.setdefault(n, []).append(b)
    def weg(name, teile, fest, richtung):
        wo = ''; mx = .5
        for s in (0, 1, 2, 3, 5, 8, 12, 16, 20, 30):
            mm = ac.Matrix3D.create(); mm.translation = ac.Vector3D.create(*[k*s/10 for k in richtung])
            for t in teile:
                for b_ in N[t]:
                    q = T.copy(b_); T.transform(q, mm)
                    for f in fest:
                        if s == 0 and frozenset((t, f)) in PRESS: continue     # Endlage: gewollte Pressung
                        for h in N[f]:
                            v = vol(q, h)
                            if v > mx: mx = v; wo = '%s x %s bei %g mm: %.0f mm3' % (t, f, s, v)
        print('  %-44s %s' % (name, wo and 'STOESST AN: '+wo or 'frei'))
    lag = ['E_Lager_6705_2RS_Aussenring', 'E_Lager_6705_2RS_Innenring']; ho = ['P05_Klemmscheibe', 'E_Servohorn_Schwenken']
    auf, ab, vor, li = (0, 0, 1), (0, 0, -1), (1, 0, 0), (0, 1, 0)
    weg('1 Klemmscheibe mit Horn von oben', ho, ['P02_Gehaeuse'], auf)
    weg('2 Lager von oben', lag, ['P02_Gehaeuse']+ho, auf)
    weg('3 Haltering von oben', ['P04_Haltering'], ['P02_Gehaeuse']+lag, auf)
    weg('4 Gabel von oben', ['P06_Gabel'], ['P02_Gehaeuse', 'P04_Haltering']+lag+ho, auf)
    weg('5 Schwenkservo von unten', ['E_Servo_Schwenken_KST_X08_Plus'], ['P02_Gehaeuse', 'P05_Klemmscheibe'], ab)
    weg('5b Servoschalter von unten', ['E_Servoschalter_Pololu_2810'], ['P02_Gehaeuse', 'E_Servo_Schwenken_KST_X08_Plus'], ab)
    weg('6 Boden mit Elektronik von unten', ['P01_Bodenplatte', 'P03_Bodendichtung_TPU', 'E_XIAO_nRF52840_Sense_Lampe', 'E_Lochraster_Taster', 'E_Regler_D24V5F5', 'E_Elko_470uF_16V'],
        ['P02_Gehaeuse', 'P11_Tasterkappe_TPU', 'E_Servo_Schwenken_KST_X08_Plus', 'E_Servoschalter_Pololu_2810'], ab)
    weg('7 Schelle mit Horn von vorne', ['P09_Lampenschelle', 'E_Servohorn_Neigen'], ['P06_Gabel', 'E_Lager_623_2RS'], vor)
    weg('8 Neigeservo von aussen', ['E_Servo_Neigen_KST_X08_Plus'], ['P06_Gabel', 'P09_Lampenschelle'], li)
    weg('9 Servokappe von aussen', ['P07_Servokappe', 'P08_Servodichtung_TPU'], ['P06_Gabel', 'E_Servo_Neigen_KST_X08_Plus'], li)
    weg('10 Piko von vorne', ['E_Lupine_Piko_Platzhalter'], ['P09_Lampenschelle', 'P06_Gabel'], vor)
    weg('Gegenprobe Haltering nach der Gabel', ['P04_Haltering'], ['P06_Gabel'], auf)
