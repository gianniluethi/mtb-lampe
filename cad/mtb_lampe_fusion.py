# MTB-Lampe mit Blicksteuerung: baut das komplette Modell in einem NEUEN Fusion-Dokument.
# Alle Masse in mm. +X = Fahrtrichtung, +Z = oben. Schwenkachse bei x=0, y=0.
import adsk.core as ac, adsk.fusion as af, math, os

# ---- Masse, die du am ehesten anpassen musst ------------------------------------
G_BOSS_D, G_TAB_D, G_TAB_T, G_TAB_W, G_NECK = 24.9, 28.3, 1.6, 11.0, 2.6   # Garmin-Fuss
FOOT_X = -8.0          # Mitte des Garmin-Fusses
HORN_L, HORN_W, HORN_T = 20.0, 5.5, 2.0      # Servohorn (am echten Horn nachmessen!)
TILT_Z = 64.0          # Hoehe der Neigeachse
YAW_LIM, TILT_UP, TILT_DN = 60.0, 5.0, 25.0  # Grad
HELM_R = 110.0         # Radius der Helmschale unter dem Sensor
# ----------------------------------------------------------------------------------

P, V = ac.Point3D.create, ac.Vector3D.create
T = None
UNI, CUT, INT = (af.BooleanTypes.UnionBooleanType, af.BooleanTypes.DifferenceBooleanType,
                 af.BooleanTypes.IntersectionBooleanType)

def box(x0, x1, y0, y1, z0, z1):
    c = P((x0+x1)/20, (y0+y1)/20, (z0+z1)/20)
    return T.createBox(ac.OrientedBoundingBox3D.create(c, V(1, 0, 0), V(0, 1, 0),
                       abs(x1-x0)/10, abs(y1-y0)/10, abs(z1-z0)/10))

def cyl(a, b, r, r2=None):
    return T.createCylinderOrCone(P(*[v/10 for v in a]), r/10, P(*[v/10 for v in b]), (r if r2 is None else r2)/10)

def cz(x, y, z0, z1, r, r2=None): return cyl((x, y, z0), (x, y, z1), r, r2)
def cx(x0, x1, y, z, r, r2=None): return cyl((x0, y, z), (x1, y, z), r, r2)
def cy(x, y0, y1, z, r, r2=None): return cyl((x, y0, z), (x, y1, z), r, r2)

def add(a, *bs):
    for b in bs: T.booleanOperation(a, b, UNI)
    return a
def cut(a, *bs):
    for b in bs: T.booleanOperation(a, b, CUT)
    return a
def inter(a, *bs):
    for b in bs: T.booleanOperation(a, b, INT)
    return a

def rz(x0, x1, y0, y1, z0, z1, r):          # Quader, senkrechte Kanten gerundet
    b = add(box(x0+r, x1-r, y0, y1, z0, z1), box(x0, x1, y0+r, y1-r, z0, z1))
    return add(b, *[cz(x, y, z0, z1, r) for x in (x0+r, x1-r) for y in (y0+r, y1-r)])
def rx(x0, x1, y0, y1, z0, z1, r):          # Quader, Kanten entlang X gerundet
    b = add(box(x0, x1, y0+r, y1-r, z0, z1), box(x0, x1, y0, y1, z0+r, z1-r))
    return add(b, *[cx(x0, x1, y, z, r) for y in (y0+r, y1-r) for z in (z0+r, z1-r)])
def hexz(x, y, z0, z1, af_):                # Sechskant, Schluesselweite af_
    out = None
    for k in range(3):
        a = math.radians(60*k)
        b = T.createBox(ac.OrientedBoundingBox3D.create(P(x/10, y/10, (z0+z1)/20),
            V(math.cos(a), math.sin(a), 0), V(-math.sin(a), math.cos(a), 0), af_/10, af_/5, (z1-z0)/10))
        out = b if out is None else inter(out, b)
    return out

def T_wedge(x0, x1, y, z0, z1):             # Pfeilspitze: Quadrat auf der Spitze, vordere Haelfte
    h = (x1-x0)/10
    b = T.createBox(ac.OrientedBoundingBox3D.create(P(x0/10, y/10, (z0+z1)/20), V(.70710678, .70710678, 0), V(-.70710678, .70710678, 0),
                    h*1.41421356/1.5, h*1.41421356/1.5, (z1-z0)/10))
    return inter(b, box(x0, x1+5, y-20, y+20, z0, z1))

BLACK, GREY, ORANGE, GREEN, BLUE, STEEL, ALU, YEL, LENS = (
    (45, 48, 52), (150, 155, 160), (240, 120, 40), (20, 120, 90), (40, 90, 170),
    (175, 180, 185), (205, 208, 212), (250, 215, 70), (190, 220, 240))

def servo_z(ztop):                          # KST X08 V6: Welle nach oben bei x=0,y=0
    b = box(-17.36, 6.14, -4, 4, ztop-16.8, ztop)
    add(b, box(-20.36, 9.14, -4, 4, ztop-6.25, ztop-5.25), cz(0, 0, ztop, ztop+3.2, 2.0))
    add(b, box(-17.0, -9.0, -3, 3, ztop-21.25, ztop-16.8))
    return cut(b, cz(7.64, 0, ztop-7, ztop-5, 1.0), cz(-18.86, 0, ztop-7, ztop-5, 1.0))

def build():
    """Liefert Liste: (Name, Gruppe, druckbar, [(Koerpername, Koerper, Farbe)])"""
    L = []
    def part(n, g, pr, *bodies): L.append((n, g, pr, bodies))
    fx = FOOT_X

    # --- Basisgruppe --------------------------------------------------------------
    foot = rz(fx-23, fx+23, -17, 17, -1, 3, 4)
    zt = -1-G_NECK-G_TAB_T
    add(foot, cz(fx, 0, zt, 0, G_BOSS_D/2))
    add(foot, inter(cz(fx, 0, zt, zt+G_TAB_T, G_TAB_D/2), box(fx-20, fx+20, -G_TAB_W/2, G_TAB_W/2, zt-1, zt+3)))
    bolts = [(fx+sx*19, sy*12) for sx in (-1, 1) for sy in (-1, 1)]
    for x, y in bolts: cut(foot, cz(x, y, -2, 4, 1.7), hexz(x, y, -1.1, 1.6, 5.7))
    cut(foot, cz(fx+20.5, 0, -2, 4, 1.5))   # Oese fuer Sicherungsschnur
    part('P01_Garmin_Fuss', 'B', True, ('Fuss', foot, ORANGE))

    base = cut(rz(-48, 22.5, -21, 21, 3, 28, 5), rz(-45.5, 20, -18.3, 18.3, 5, 28.1, 1.0))
    posts = [(17.4, 14.5), (17.4, -14.5), (-21.3, 15), (-21.3, -15)]
    for x, y in posts:
        s = 1 if y > 0 else -1
        add(base, cz(x, y, 4, 28, 3.3), box(x-3.3, x+3.3, min(y, s*19), max(y, s*19), 4, 28))
    for x, y in posts: cut(base, cz(x, y, 21, 28.1, 1.7))
    for x, y in bolts: cut(base, cz(x, y, 2.9, 5.1, 1.7), cz(x, y, 3.3, 5.05, 1.7, 3.1))
    cut(base, box(-48.1, -45.4, 4.2, 14.2, 6.0, 11.0), cyl((-48.1, -10, 21.5), (-45.4, -10, 21.5), 3.4))
    part('P02_Basis', 'B', True, ('Basis', base, BLACK))

    lid = add(rz(-48, 22.5, -21, 21, 28, 31, 5), cz(0, 0, 30, 35, 20.5))
    add(lid, box(6.5, 18.5, -4, 4, 21.75, 28.5), box(-23.5, -17.7, -4, 4, 21.75, 28.5), box(-45.2, -43.4, -8, 8, 26, 28.5))
    cut(lid, cz(0, 0, 31, 35.1, 16.05), cz(0, 0, 27.4, 31.1, 14.8))
    for x, y in posts: cut(lid, cz(x, y, 27.9, 35.1, 1.4), cz(x, y, 29.6, 35.1, 2.6))
    cut(lid, cz(7.64, 0, 21.7, 27.3, 0.8), cz(-18.86, 0, 21.7, 27.3, 0.8))
    for a in (45, 135, 225, 315):
        x, y = 18.3*math.cos(math.radians(a)), 18.3*math.sin(math.radians(a))
        cut(lid, cz(x, y, 30, 35.1, 0.8))
    cut(lid, cz(-30, -12, 27.9, 31.1, 3.5), cz(-36, 5, 27.9, 31.1, 3.6))
    part('P03_Deckel', 'B', True, ('Deckel', lid, BLACK))

    ring = cut(cz(0, 0, 35, 36.5, 20.5), cz(0, 0, 34.9, 36.6, 15.0))
    for a in (45, 135, 225, 315):
        x, y = 18.3*math.cos(math.radians(a)), 18.3*math.sin(math.radians(a))
        cut(ring, cz(x, y, 34.9, 36.6, 1.1))
    for x, y in posts: cut(ring, cz(x, y, 34.9, 36.6, 2.6))
    part('P04_Haltering', 'B', True, ('Haltering', ring, ORANGE))

    part('E_Servo_Schwenken_KST_X08', 'B', False, ('Servo', servo_z(27), STEEL))
    def race(z0, z1, ri, r1, r2, ro):
        return cut(cz(0, 0, z0, z1, r1), cz(0, 0, z0-.1, z1+.1, ri)), cut(cz(0, 0, z0, z1, ro), cz(0, 0, z0-.1, z1+.1, r2))
    ir, orr = race(31, 35, 12.5, 13.6, 15.0, 16.0)
    part('E_Lager_6705_Aussenring', 'B', False, ('Aussenring', orr, ALU))
    for s, n in ((1, 'Fern'), (-1, 'Breit')):
        y0, y1 = (5.2, 17.8) if s > 0 else (-17.8, -5.2)
        part('E_LED_Treiber_RCD24_1A2_'+n, 'B', False, ('Treiber', box(-12.0, 10.1, y0, y1, 5.5, 14.0), GREY))
    xi = add(box(-45.3, -24.7, 0.3, 18.1, 5.4, 6.6), )
    part('E_XIAO_nRF52840_Sense_Lampe', 'B', False, ('Platine', xi, GREEN),
         ('USB-C', box(-45.4, -38, 4.7, 13.7, 6.6, 9.8), STEEL), ('Funkmodul', box(-36.5, -26, 3.5, 14.5, 6.6, 8.6), ALU))
    part('E_Regler_7V5_Pololu_D36V28F7', 'B', False, ('Platine', box(-45.2, -24.9, -18.0, -0.2, 5.4, 7.0), BLUE),
         ('Spule', box(-40, -30, -14, -4, 7.0, 14.2), GREY))
    part('E_Lochraster_Pegelwandler_5V', 'B', False, ('Platine', box(-45, -25, 0, 18, 15.4, 17.0), GREEN),
         ('74AHCT125', box(-44, -28, 9, 16, 17, 21), BLACK), ('5V-Regler D24V5F5', box(-28, -25.2, 1, 14, 17, 27), BLUE),
         ('Taster', box(-39, -33, 2, 8, 17, 26.5), STEEL))
    cr = cut(cz(fx, 0, -8, -1, 17), cz(fx, 0, -6.2, -3.4, 14.7), cz(fx, 0, -3.5, -0.9, 13.2))
    arm = add(box(fx-62, fx-16.5, -8, 8, -14, -8.2), cr, box(fx-18, fx-10, -8, 8, -10, -7.5))
    barx = fx-70
    add(arm, cy(barx, -10, 10, -11, 20)); cut(arm, cy(barx, -11, 11, -11, 15.9))
    part('D_Out_Front_Halter_Dummy', 'B', False, ('Halter', arm, GREY))
    part('D_Lenker_31_8_Dummy', 'B', False, ('Lenker', cut(cy(barx, -90, 90, -11, 15.9), cy(barx, -91, 91, -11, 13.9)), BLACK))

    # --- Schwenkgruppe ------------------------------------------------------------
    part('E_Lager_6705_Innenring', 'Y', False, ('Innenring', ir, ALU))
    disc = cut(cz(0, 0, 28.2, 31, 13.3), box(-HORN_L/2-.1, HORN_L/2+.1, -HORN_W/2-.1, HORN_W/2+.1, 28.1, 28.2+HORN_T),
               cz(0, 0, 28.1, 28.2+HORN_T, 3.7), cz(0, 0, 28, 31.1, 3.0))
    for s in (1, -1): cut(disc, cz(0, s*8.6, 28, 31.1, 1.4), cz(0, s*8.6, 28.1, 29.4, 2.5, 1.4))
    part('P05_Klemmscheibe', 'Y', True, ('Klemmscheibe', disc, ORANGE))
    part('E_Servohorn_Schwenken', 'Y', False, ('Horn', cut(add(box(-HORN_L/2, HORN_L/2, -HORN_W/2, HORN_W/2, 28.2, 28.2+HORN_T),
         cz(0, 0, 28.2, 28.2+HORN_T, 3.6)), cz(0, 0, 28, 31, 2.05)), STEEL))

    a = TILT_Z
    yoke = add(cz(0, 0, 31, 36, 12.45), cz(0, 0, 35, 38, 13.4), rz(-15, 13, -37, 35.75, 37.2, 41.2, 3))
    add(yoke, box(-11, 11, 31, 35.75, 40, a+11.5), box(-9, 9, -37, -31.2, 40, a), cy(0, -37, -31.2, a, 9))
    cut(yoke, cz(0, 0, 30.9, 41.3, 3.0), cz(-10.5, 17, 37, 41.3, 3.2))
    for s in (1, -1): cut(yoke, cz(0, s*8.6, 30.9, 39, 1.05))
    cut(yoke, box(-4.25, 4.25, 30.9, 35.9, a-17.6, a+6.4))
    for z in (a+7.64, a-18.86): cut(yoke, cy(0, 31.5, 35.9, z, 0.8))
    for x in (-8, 8):
        for z in (a-14, a+4): cut(yoke, cy(x, 31.5, 35.9, z, 0.8))
    cut(yoke, cy(0, -35.2, -31.1, a, 5.05), cy(0, -37.1, -35.1, a, 3.3))
    part('P06_Gabel', 'Y', True, ('Gabel', yoke, BLACK))

    def turn(b):  # Servo von Z-Lage in Neigelage: Welle zeigt nach -Y, Achse auf Hoehe a
        m = ac.Matrix3D.create()
        m.setWithCoordinateSystem(P(0, 30.5/10, a/10), V(0, 0, 1), V(-1, 0, 0), V(0, -1, 0))
        T.transform(b, m); return b
    part('E_Servo_Neigen_KST_X08', 'Y', False, ('Servo', turn(servo_z(0)), STEEL))
    cap = add(rx(-6.9, 6.9, 35.75, 54, a-22.8, a+11.5, 2), box(-11, 11, 35.75, 38.5, a-18, a+8))
    cut(cap, box(-5.2, 5.2, 35.6, 52.3, a-20.9, a+9.7), box(-3, 3, 44, 51, a-23, a-20))
    for x in (-8.2, 8.2):
        for z in (a-14, a+4): cut(cap, cy(x*8/8.2, 35.6, 38.6, z, 1.1))
    part('P07_Servokappe', 'Y', True, ('Servokappe', cap, ORANGE))
    part('E_Lager_623', 'Y', False, ('Lager', cut(cy(0, -35.2, -31.2, a, 5.0), cy(0, -36, -31, a, 1.5)), ALU))

    # --- Kopfgruppe ---------------------------------------------------------------
    scr = [(sy*23.2, a+sz*10.6) for sy in (1, -1) for sz in (1, -1)]
    head = rx(-7, 13.3, -29, 29, a-15, a+15, 5)
    cut(head, box(-7.1, 3.3, -25.2, 25.2, a-12.7, a+12.7))
    for s in (1, -1): cut(head, cx(3.2, 12.3, s*12.5, a, 3.4, 9.4), cx(12.3, 13.4, s*12.5, a, 10.15))
    for y, z in scr: cut(head, cx(3, 13.4, y, z, 1.4))
    cut(head, box(1.2, 5.0, -3, 3, a-15.1, a-9))
    cut(head, box(-HORN_W/2-.1, HORN_W/2+.1, 29-HORN_T, 29.1, a-HORN_L/2-.1, a+HORN_L/2+.1), cy(0, 29-HORN_T, 29.1, a, 3.7))
    add(head, cy(0, -31.0, -28.5, a, 2.7))
    cut(head, cy(0, -29.2, -25.1, a, 2.0), cy(0, -31.1, -29, a, 1.6))
    part('P08_Lampenkopf', 'T', True, ('Kopf', head, BLACK))

    bez = rx(13.3, 15.5, -29, 29, a-15, a+15, 5)
    for s in (1, -1): cut(bez, cx(13.2, 15.6, s*12.5, a, 8.9, 9.3))
    for y, z in scr: cut(bez, cx(13.2, 15.6, y, z, 1.4), cx(14.0, 15.6, y, z, 1.4, 2.7))
    hood = add(box(15, 25, -24, 24, a+13, a+15), box(15, 20, -26, -24, a+6, a+15), box(15, 20, 24, 26, a+6, a+15))
    add(bez, inter(hood, rx(14, 26, -26, 26, a-15, a+15, 4)))
    for y, z in scr: cut(bez, cx(15.5, 26, y, z, 2.7))
    part('P09_Blende', 'T', True, ('Blende', bez, ORANGE))

    hs = box(-3, 1, -25, 25, a-12.5, a+12.5)
    n = 13
    for i in range(n):
        y = -24.4 + i*48.8/(n-1); add(hs, box(-14, -2.9, y-.6, y+.6, a-12.5, a+12.5))
    for y, z in scr: cut(hs, cx(-3.1, 1.1, y, z, 1.05))
    part('E_Kuehlkoerper_50x25x15', 'T', False, ('Kuehlkoerper', hs, ALU))
    for s, nm in ((1, 'Fern_10193'), (-1, 'Breit_10195')):
        y = s*12.5
        lens = cut(add(cx(3.3, 12.35, y, a, 3.2, 9.2), cx(12.35, 13.2, y, a, 10.0)), cx(3.2, 7.0, y, a, 3.1, 2.8))
        part('E_LED_Linse_'+nm, 'T', False, ('MCPCB 20 mm', cx(1.0, 2.6, y, a, 10.0), ALU),
             ('XHP50.3 HI', box(2.6, 3.3, y-2.5, y+2.5, a-2.5, a+2.5), YEL), ('Linse Carclo', lens, LENS))
    part('E_Servohorn_Neigen', 'T', False, ('Horn', cut(add(box(-HORN_W/2, HORN_W/2, 29-HORN_T, 29, a-HORN_L/2, a+HORN_L/2),
         cy(0, 29-HORN_T, 29, a, 3.6)), cy(0, 26, 30, a, 2.05)), STEEL))

    # --- Akkubox (am Rahmen) ------------------------------------------------------
    ox, oz = -190, -75
    tray = cut(rz(ox-49, ox+49, -32, 32, oz, oz+23, 5), rz(ox-46.5, ox+46.5, -29.5, 29.5, oz+2.2, oz+23.1, 3))
    for x in (ox-26, ox+26):
        add(tray, cut(box(x-15, x+15, -14, 14, oz-7, oz+.5), cyl((x-16, 0, oz-24), (x+16, 0, oz-24), 21)))
        cut(tray, box(x-13, x+13, -14.1, 14.1, oz-2.6, oz+.1))   # Durchlass fuer 25-mm-Klettband
    bp = [(ox+sx*42.6, sy*25.6) for sx in (1, -1) for sy in (1, -1)]
    for x, y in bp:
        sx, sy = (1 if x > ox else -1), (1 if y > 0 else -1)
        add(tray, inter(add(cz(x, y, oz+1, oz+23, 3.3), box(min(x, x+sx*5), max(x, x+sx*5), min(y, y+sy*5), max(y, y+sy*5), oz+1, oz+23)),
                        rz(ox-48, ox+48, -31, 31, oz, oz+23, 4.5)))
        cut(tray, cz(x, y, oz+16, oz+23.1, 1.7))
    cut(tray, cyl((ox+46, 0, oz+12), (ox+50, 0, oz+12), 3.4))
    part('P10_Akkuschale', 'A', True, ('Schale', tray, BLACK))
    al = add(rz(ox-49, ox+49, -32, 32, oz+23, oz+25.4, 5), )
    for x, y in bp: cut(al, cz(x, y, oz+22.9, oz+25.5, 1.4), cz(x, y, oz+24, oz+25.5, 1.4, 2.8))
    part('P11_Akkudeckel', 'A', True, ('Deckel', al, ORANGE))
    cells = [('Zelle %d' % (i+1), cyl((ox-38, (i-1)*18.6, oz+12.0), (ox+27, (i-1)*18.6, oz+12.0), 9.2), BLUE) for i in range(3)]
    part('E_Akku_3S1P_18650_mit_BMS', 'A', False, *cells, ('BMS', box(ox+27.5, ox+30.5, -26, 26, oz+4, oz+20), GREEN))
    part('E_Sicherung_5A', 'A', False, ('Halter', box(ox+32, ox+38, -20, 8, oz+5, oz+13), YEL))

    # --- Helmsensor ---------------------------------------------------------------
    hx, hy, hz_ = -150, 0, 110
    ub = rz(hx-23, hx+23, hy-13.5, hy+13.5, hz_-4, hz_+13, 5)
    cut(ub, rz(hx-21, hx+21, hy-11.5, hy+11.5, hz_+2, hz_+13.1, 3), cyl((hx, hy-20, hz_-HELM_R), (hx, hy+20, hz_-HELM_R), HELM_R))
    cut(ub, box(hx+20.9, hx+23.1, hy-5, hy+5, hz_+7.4, hz_+11.6), box(hx-23.1, hx-20.9, hy-4, hy+4, hz_+6, hz_+10))
    part('P12_Helm_Unterteil', 'H', True, ('Unterteil', ub, BLACK))
    ul = add(rz(hx-23, hx+23, hy-13.5, hy+13.5, hz_+13, hz_+14.6, 5), cut(rz(hx-20.8, hx+20.8, hy-11.3, hy+11.3, hz_+11.6, hz_+13.2, 2.8),
             rz(hx-19.4, hx+19.4, hy-9.9, hy+9.9, hz_+11.5, hz_+13, 2)))
    cut(ul, box(hx+17, hx+21, hy-6, hy+6, hz_+11.5, hz_+13))
    cut(ul, box(hx+4, hx+13, hy-1, hy+1, hz_+14.0, hz_+14.7), inter(cz(hx+13, hy, hz_+14.0, hz_+14.7, 5), T_wedge(hx+12, hx+18, hy, hz_+14.0, hz_+14.7)))
    part('P13_Helm_Deckel', 'H', True, ('Deckel mit Pfeil nach vorne', ul, ORANGE))
    part('E_LiPo_150mAh', 'H', False, ('LiPo', box(hx-15, hx+15, hy-10, hy+10, hz_+2.1, hz_+6.1), STEEL))
    part('E_XIAO_nRF52840_Sense_Helm', 'H', False, ('Platine', box(hx-0.1, hx+20.9, hy-8.9, hy+8.9, hz_+6.6, hz_+7.8), GREEN),
         ('USB-C', box(hx+13.6, hx+21, hy-4.5, hy+4.5, hz_+7.8, hz_+11), STEEL))
    part('E_Schiebeschalter', 'H', False, ('Schalter', box(hx-20.9, hx-16.5, hy-4, hy+4, hz_+6.5, hz_+10.5), STEEL))
    part('D_Klettpad', 'H', False, ('Pad', cut(inter(box(hx-20, hx+20, hy-11, hy+11, hz_-12, hz_+1),
         cyl((hx, hy-20, hz_-HELM_R), (hx, hy+20, hz_-HELM_R), HELM_R)), cyl((hx, hy-21, hz_-HELM_R), (hx, hy+21, hz_-HELM_R), HELM_R-3)), GREY))
    return L

_SRC = [None]
def appearance(design, rgb):
    name = 'MTB_%d_%d_%d' % rgb
    for ap in design.appearances:
        if ap.name == name: return ap
    if _SRC[0] is None:
        for want in ('plastic - matte (', 'plastic', 'paint'):
            for l in ac.Application.get().materialLibraries:
                for q in l.appearances:
                    if want in q.name.lower() and any(p.name == 'Color' for p in q.appearanceProperties):
                        _SRC[0] = q; break
                if _SRC[0]: break
            if _SRC[0]: break
    if _SRC[0] is None: return None
    ap = design.appearances.addByCopy(_SRC[0], name)
    for p in ap.appearanceProperties:
        c = ac.ColorProperty.cast(p)
        if c and p.name == 'Color': c.value = ac.Color.create(rgb[0], rgb[1], rgb[2], 255)
    return ap

def make():
    global T
    T = af.TemporaryBRepManager.get()
    parts = build()
    app = ac.Application.get()
    d = af.Design.cast(app.activeProduct)
    if not (d and d.rootComponent.attributes.itemByName('mtb', 'lampe')):   # nie in fremde Dokumente bauen
        app.documents.add(ac.DocumentTypes.FusionDesignDocumentType)
        d = af.Design.cast(app.activeProduct)
        d.rootComponent.attributes.add('mtb', 'lampe', '1')
    root = d.rootComponent
    d.designType = af.DesignTypes.ParametricDesignType
    for col in (root.asBuiltJoints, root.rigidGroups, root.occurrences, root.sketches):
        for i in range(col.count-1, -1, -1): col.item(i).deleteMe()
    groups = {}
    for name, g, pr, bodies in parts:
        occ = root.occurrences.addNewComponent(ac.Matrix3D.create())
        occ.component.name = name
        bf = occ.component.features.baseFeatures.add()
        bf.startEdit()
        for bn, b, col in bodies: occ.component.bRepBodies.add(b, bf)
        bf.finishEdit()
        for i, (bn, b, col) in enumerate(bodies):
            nb = occ.component.bRepBodies.item(i); nb.name = bn
            ap = appearance(d, col)
            if ap: nb.appearance = ap
        groups.setdefault(g, []).append(occ)
    print('Dokument:', app.activeDocument.name, '| Bauteile:', len(parts))
    for g, occs in groups.items():
        c = ac.ObjectCollection.create()
        for o in occs: c.add(o)
        root.rigidGroups.add(c, True)
    by = {o.component.name: o for o in root.occurrences}
    by['P02_Basis'].isGrounded = True
    def joint(a, b, x, y, z, direction, lo, hi, nm):
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = nm+'_Punkt'
        pt = sk.sketchPoints.add(P(x/10, y/10, z/10)); sk.isLightBulbOn = False
        inp = root.asBuiltJoints.createInput(by[a], by[b], af.JointGeometry.createByPoint(pt))
        inp.setAsRevoluteJointMotion(direction)
        j = root.asBuiltJoints.add(inp); j.name = nm
        lim = j.jointMotion.rotationLimits
        lim.isMinimumValueEnabled = lim.isMaximumValueEnabled = True
        lim.minimumValue, lim.maximumValue = math.radians(lo), math.radians(hi)
        return j
    J = af.JointDirections
    joint('P06_Gabel', 'P02_Basis', 0, 0, 33, J.ZAxisJointDirection, -YAW_LIM, YAW_LIM, 'Schwenken')
    joint('P08_Lampenkopf', 'P06_Gabel', 0, 0, TILT_Z, J.YAxisJointDirection, -TILT_UP, TILT_DN, 'Neigen')
    return d

# Drucklage: welche Modellrichtung nach unten aufs Druckbett zeigt
DOWN = {'P01_Garmin_Fuss': '+z', 'P05_Klemmscheibe': '+z', 'P07_Servokappe': '+y', 'P08_Lampenkopf': '+x',
        'P09_Blende': '-x', 'P11_Akkudeckel': '+z', 'P13_Helm_Deckel': '+z'}

def export(folder, step):
    """Schreibt alle P..-Teile als STL (mm, in Drucklage, z=0) und das Ganze als STEP."""
    import struct
    d = af.Design.cast(ac.Application.get().activeProduct); em = d.exportManager
    f = {'-z': lambda p: p, '+z': lambda p: (p[0], -p[1], -p[2]), '+y': lambda p: (p[0], p[2], -p[1]),
         '+x': lambda p: (p[2], p[1], -p[0]), '-x': lambda p: (-p[2], p[1], p[0])}
    for o in d.rootComponent.occurrences:
        n = o.component.name
        if not n.startswith('P'): continue
        calc = o.component.bRepBodies.item(0).meshManager.createMeshCalculator()
        calc.surfaceTolerance = 0.002
        m = calc.calculate(); c = m.nodeCoordinatesAsDouble; ix = m.nodeIndices
        q = [f[DOWN.get(n, '-z')]((c[i]*10, c[i+1]*10, c[i+2]*10)) for i in range(0, len(c), 3)]
        mn = [min(v[k] for v in q) for k in range(3)]
        q = [tuple(round(v[k]-mn[k], 4) for k in range(3)) for v in q]
        with open(os.path.join(folder, n+'.stl'), 'wb') as h:
            h.write(b'MTB-Lampe '.ljust(80)); h.write(struct.pack('<I', len(ix)//3))
            for t in range(0, len(ix), 3):
                h.write(struct.pack('<12fH', 0, 0, 0, *q[ix[t]], *q[ix[t+1]], *q[ix[t+2]], 0))
        print('STL', n, len(ix)//3, 'Dreiecke')
    print('STEP', em.execute(em.createSTEPExportOptions(step)))
