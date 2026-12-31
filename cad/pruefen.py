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
    print('--- Ruhelage, Ueberschneidungen > 0.3 mm3')
    flat = [(n, gr, bn, b) for n, gr, _, bs in L for bn, b in bs]
    for i in range(len(flat)):
        for j in range(i+1, len(flat)):
            if flat[i][0] == flat[j][0]: continue
            v = vol(flat[i][3], flat[j][3])
            if v > .3: print('  %s/%s x %s/%s: %.1f mm3' % (flat[i][0], flat[i][2], flat[j][0], flat[j][2], v))
    def rot(b, ax, o, deg):
        m = ac.Matrix3D.create(); m.setToRotation(math.radians(deg), ax, o); c = T.copy(b); T.transform(c, m); return c
    Z, Y = ac.Vector3D.create(0, 0, 1), ac.Vector3D.create(0, 1, 0)
    A = ac.Point3D.create(0, 0, g['TILT_Z']/10); O = ac.Point3D.create(0, 0, 0)
    skip = {frozenset(x) for x in ()}
    top = [f for f in flat if f[0]=='P08_Lampenkopf'][0][3]; plate = [f for f in flat if f[0]=='P06_Gabel'][0][3]; dk = [f for f in flat if f[0]=='P03_Deckel'][0][3]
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
    m = {'E_Servo_Schwenken_KST_X08': 8, 'E_Servo_Neigen_KST_X08': 8, 'E_LED_Treiber_RCD24_1A2_Fern': 4.5, 'E_LED_Treiber_RCD24_1A2_Breit': 4.5,
         'E_XIAO_nRF52840_Sense_Lampe': 3, 'E_Regler_7V5_Pololu_D36V28F7': 3.3, 'E_Lochraster_Pegelwandler_5V': 4, 'E_Lager_6705_Aussenring': 4,
         'E_Lager_6705_Innenring': 4, 'E_Lager_623': 1.6, 'E_Kuehlkoerper_50x25x15': 25, 'E_LED_Linse_Fern_10193': 3.5, 'E_LED_Linse_Breit_10195': 3.5}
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
    print('Akkubox ohne Akku g: %.0f' % (sum(b.volume for n, gr, pr, bs in L if gr == 'A' and pr for _, b in bs)*1.27))
