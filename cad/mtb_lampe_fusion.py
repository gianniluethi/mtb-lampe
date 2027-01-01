# MTB-Lampe mit Blicksteuerung: baut das komplette Modell in einem NEUEN Fusion-Dokument.
# Alle Masse in mm. +X = Fahrtrichtung, +Z = oben. Schwenkachse bei x=0, y=0.
import adsk.core as ac, adsk.fusion as af, math, os

# ---- Masse, die du am ehesten anpassen musst ------------------------------------
PIKO_W, PIKO_H, PIKO_D = 43.0, 26.0, 32.0    # Lupine Piko: Breite, Hoehe, Tiefe (Handbuch). Am echten Kopf nachmessen!
EINLAGE = 0.5                                # Gummi- oder TPU-Band zwischen Lampe und Schelle
G_BOSS_D, G_TAB_D, G_TAB_T, G_TAB_W, G_NECK = 24.9, 28.3, 1.6, 11.0, 2.6   # Garmin: Werte aus der Bastlerszene
W_BOSS_D, W_TAB_D, W_TAB_T, W_TAB_W, W_NECK = 24.9, 28.3, 2.1, 11.0, 2.6   # Wahoo: ANNAHME, keine Quelle gefunden (Passproben T01)
LENKER_D, LENKER_KLEIN = 35.0, 31.8          # Klemmdurchmesser, kleiner Wert mit Reduzierring
VORBAU_GRAD = 25.0                           # Neigung der Vorbau-Oberseite: 90 minus Lenkwinkel (65 Grad)
HORN_L, HORN_W, HORN_T = 20.0, 5.5, 2.0      # Servohorn (am echten Horn nachmessen!)
HELM_R = 110.0                               # Radius der Helmschale unter dem Sensor
YAW_LIM, TILT_UP, TILT_DN = 60.0, 5.0, 25.0  # Grad
TILT_Z = 71.0                                # Hoehe der Neigeachse
FX = -12.0                                   # Mitte der Wechselfuesse
# Dichtungen (TPU 85A): duenne Lage mit umlaufender Raupe. Gezeichnet ist der entspannte Zustand,
# die Raupe ueberschneidet das Gegenstueck darum um die Pressung. Kraefte: berechnung/rechnen.py
STIFT_D, STIFT_Z = 5.0, (47.5, 54.5, 61.5)  # Zylinderstifte 5 x 18 aus Stahl als Gegengewicht im rechten Gabelarm
RAUPE_B, RAUPE_H = 0.5, 0.6                  # Breite und Hoehe der Raupe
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

def hexy(x, y0, y1, z, af_):                 # Sechskant entlang Y
    b = hexz(0, 0, 0, y1-y0, af_); m = ac.Matrix3D.create()
    m.setWithCoordinateSystem(P(x/10, y1/10, z/10), V(1, 0, 0), V(0, 0, 1), V(0, -1, 0)); T.transform(b, m)
    return b

def T_wedge(x0, x1, y, z0, z1):             # Pfeilspitze: Quadrat auf der Spitze, vordere Haelfte
    h = (x1-x0)/10
    b = T.createBox(ac.OrientedBoundingBox3D.create(P(x0/10, y/10, (z0+z1)/20), V(.70710678, .70710678, 0), V(-.70710678, .70710678, 0),
                    h*1.41421356/1.5, h*1.41421356/1.5, (z1-z0)/10))
    return inter(b, box(x0, x1+5, y-20, y+20, z0, z1))

def torus(x, y, z, R, r):                    # createTorus beachtet den Ursprung nicht zuverlaessig, darum verschieben
    b = T.createTorus(P(0, 0, 0), V(0, 0, 1), R/10, r/10)
    m = ac.Matrix3D.create(); m.translation = V(x/10, y/10, z/10); T.transform(b, m)
    return b
def ball(x, y, z, r): return T.createSphere(P(x/10, y/10, z/10), r/10)

def rdisc(x, y, R, z0, z1, rt=0, rb=0):     # Scheibe, obere/untere Kante gerundet
    b = cz(x, y, z0+rb, z1-rt, R)
    if rt: add(b, cz(x, y, z1-rt-.5, z1, R-rt), torus(x, y, z1-rt, R-rt, rt))
    if rb: add(b, cz(x, y, z0, z0+rb+.5, R-rb), torus(x, y, z0+rb, R-rb, rb))
    return b
def slab(xa, xb, R, z0, z1, rt=0, rb=0):     # Langloch-Koerper von Mitte xa bis Mitte xb
    b = add(rdisc(xa, 0, R, z0, z1, rt, rb), rdisc(xb, 0, R, z0, z1, rt, rb), box(xa, xb, -R, R, z0+rb, z1-rt))
    if rt: add(b, box(xa, xb, -R+rt, R-rt, z1-rt-.5, z1), *[cx(xa, xb, s*(R-rt), z1-rt, rt) for s in (1, -1)])
    if rb: add(b, box(xa, xb, -R+rb, R-rb, z0, z0+rb+.5), *[cx(xa, xb, s*(R-rb), z0+rb, rb) for s in (1, -1)])
    return b
def rbox(x0, x1, y0, y1, z0, z1, r):         # Quader, alle Kanten gerundet
    X, Y, Z = (x0+r, x1-r), (y0+r, y1-r), (z0+r, z1-r)
    b = add(box(x0, x1, *Y, *Z), box(*X, y0, y1, *Z), box(*X, *Y, z0, z1))
    add(b, *[cx(*X, y, z, r) for y in Y for z in Z]); add(b, *[cy(x, *Y, z, r) for x in X for z in Z])
    add(b, *[cz(x, y, *Z, r) for x in X for y in Y])
    return add(b, *[ball(x, y, z, r) for x in X for y in Y for z in Z])
def ry(x0, x1, y0, y1, z0, z1, r):           # Quader, Kanten entlang Y gerundet
    b = add(box(x0+r, x1-r, y0, y1, z0, z1), box(x0, x1, y0, y1, z0+r, z1-r))
    return add(b, *[cy(x, y0, y1, z, r) for x in (x0+r, x1-r) for z in (z0+r, z1-r)])
def stad(x0, x1, h, r):                      # Umriss des Piko: Langloch quer, entlang X gezogen
    return add(box(x0, x1, -h, h, TILT_Z-r, TILT_Z+r), cx(x0, x1, h, TILT_Z, r), cx(x0, x1, -h, TILT_Z, r))

def torus_x(x, y, z, R, r):
    b = T.createTorus(P(0, 0, 0), V(1, 0, 0), R/10, r/10)
    m = ac.Matrix3D.create(); m.translation = V(x/10, y/10, z/10); T.transform(b, m)
    return b
def cy_rund(x, y0, y1, z, R, e):             # Scheibe quer, Aussenkante bei y0 mit Radius e
    b = T.createTorus(P(0, 0, 0), V(0, 1, 0), (R-e)/10, e/10)
    m = ac.Matrix3D.create(); m.translation = V(x/10, (y0+e)/10, z/10); T.transform(b, m)
    return add(cy(x, y0+e, y1, z, R), cy(x, y0, y0+e+.5, z, R-e), b)
def stadr(x0, x1, h, r, e):                  # wie stad, aber Vorder- und Hinterkante mit Radius e
    z = TILT_Z; b = add(stad(x0+e, x1-e, h, r), stad(x0, x1, h, r-e))
    for x in (x0+e, x1-e):
        for s in (1, -1): add(b, torus_x(x, s*h, z, r-e, e), cy(x, -h, h, z+s*(r-e), e))
    return b

BLACK, GREY, ORANGE, GREEN, BLUE, STEEL, ALU, YEL, LENS = (
    (45, 48, 52), (150, 155, 160), (240, 120, 40), (20, 120, 90), (40, 90, 170),
    (175, 180, 185), (205, 208, 212), (250, 215, 70), (190, 220, 240))
TPU, DARK = (0, 150, 165), (75, 80, 86)

def servo_z(ztop):                          # KST X08 Plus V6: Welle nach oben bei x=0,y=0 (Masse aus dem Datenblatt)
    b = box(-17.36, 6.14, -4, 4, ztop-16.8, ztop)
    add(b, box(-20.36, 9.14, -4, 4, ztop-6.25, ztop-5.25), cz(0, 0, ztop, ztop+3.2, 2.0))
    add(b, cz(-12.86, 0, ztop-27.1, ztop-16.7, 3.5))   # Motor steht 10.3 mm unten heraus
    return cut(b, cz(7.64, 0, ztop-7, ztop-5, 1.0), cz(-18.86, 0, ztop-7, ztop-5, 1.0))

# Platz der uebrigen Fuesse in der Gesamtansicht (im Skript entstehen sie an der Lampe, damit die Pruefung passt)
PLATZ = {'FW': (0, 60, 0), 'FT': (45, 125, 4), 'FH': (0, -60, 0), 'FL': (95, 50, 12), 'FV': (125, -45, 12)}
FUSSLOCH = [(sx*13.0, sy*13.0) for sx in (1, -1) for sy in (1, -1)]     # quadratisch: jeder Fuss passt auch um 90 Grad gedreht

def pad(dicke=4.0):
    """Rundes Oberteil aller Wechselfuesse, 4 x M3x10 Senkkopf von unten."""
    b = rdisc(FX, 0, 22.5, -dicke, 0, 0, 1.5)
    return b
def padholes(b, tief):
    for x, y in FUSSLOCH: cut(b, cz(FX+x, y, -4.2, .1, 1.7), cz(FX+x, y, -4.0, -2.4, 3.2, 1.7), cz(FX+x, y, tief-.1, -3.99, 3.2))
    return b
def quarter(b, x, z, bd, td, tt, tw, neck, quer):
    """Vierteldreh-Anschluss unter z. quer=True: Laschen links/rechts (Garmin Edge), False: vorne/hinten (Wahoo)."""
    zt = z-neck-tt
    add(b, cz(x, 0, zt, z+.5, bd/2))
    lim = box(x-tw/2, x+tw/2, -20, 20, zt-1, zt+tt+1) if quer else box(x-20, x+20, -tw/2, tw/2, zt-1, zt+tt+1)
    return add(b, inter(cz(x, 0, zt, zt+tt, td/2), lim))

def build():
    """Liefert Liste: (Name, Gruppe, druckbar, [(Koerpername, Koerper, Farbe)])"""
    L = []
    def part(n, g, pr, *bodies): L.append((n, g, pr, bodies))
    a = TILT_Z
    XB = -24.0                                # hintere Rundung, vordere Rundung liegt auf der Schwenkachse
    R0, RI, RP = 24.0, 20.5, 22.3             # Gehaeuse aussen, innen, Bodenplatte
    ring6 = [(0+17.2*.6428*1, sy*17.2*.766) for sy in (1, -1)] + [(-12, sy*17.2) for sy in (1, -1)] + [(XB-17.2*.6428, sy*17.2*.766) for sy in (1, -1)]
    def nach_aussen(x, y, r):                 # gleicher Pfosten, Richtung Wand verschoben
        if x == -12: return x, math.copysign(r, y)
        c = 0 if x > -12 else XB
        return c+(x-c)*r/17.2, y*r/17.2

    # --- Basis: nahtlose Haube, Naht unten, Dichtung innerhalb der Tropfkante ---------
    boden = slab(XB, 0, RP, 0, 3.2, 0, 1.2)
    for x, y in FUSSLOCH: add(boden, cz(FX+x, y, 3, 9.3, 4.0))
    for s in (1, -1): add(boden, box(-41, -22, min(s*4.5, s*6.5), max(s*4.5, s*6.5), 3, 11))
    add(boden, box(-41, -39, -5, 5, 3, 11))
    for x, y in FUSSLOCH: cut(boden, cz(FX+x, y, -.1, 7.7, 2.0))                       # Sackloch, M3-Einpressmutter
    for x, y in ring6: add(boden, cz(x, y, 3, 4.2, 2.2))                               # Anschlag: begrenzt die Pressung der Dichtung
    for x, y in ring6: cut(boden, cz(x, y, -.1, 4.3, 1.4), cz(x, y, -.05, 1.35, 2.7, 1.4))
    cut(boden, cz(14, 0, -.1, 3.3, 1.25), cz(14, 0, 2.4, 3.3, 5.0))                    # Druckausgleich, Membran innen
    part('P01_Bodenplatte', 'B', True, ('Bodenplatte', boden, ORANGE))

    haube = add(slab(XB, 0, R0, 1.6, 36, 8), cz(0, 0, 29, 40, 20.5))
    cut(haube, slab(XB, 0, 22.6, 1.5, 4.2), slab(XB, 0, RI, 4.1, 33, 5.5), slab(XB, 0, 21.7, 12, 33, 6.7))
    for x, y in ring6:
        x2, y2 = nach_aussen(x, y, 19.5)
        add(haube, cz(x, y, 4.2, 33.2, 3.6), cz(x2, y2, 4.2, 30.5, 3.2))
    add(haube, box(6.5, 18.5, -4, 4, 26.75, 33.5), box(-23.5, -17.7, -4, 4, 26.75, 33.5))
    add(haube, box(-27.5, -16.5, 16.5, 21.5, 9.8, 18.2), cy(-22, -21.5, -16.5, 14, 5.4))   # Vergusstoepfe
    cut(haube, box(-26.2, -17.8, 16.4, 21, 11, 17), box(-26.2, -17.8, 20.9, 24.1, 12.2, 15.8))
    cut(haube, cy(-22, -21, -16.4, 14, 4.2), cy(-22, -24.1, -20.9, 14, 2.6))
    cut(haube, cz(0, 0, 36, 40.1, 16.05), cz(0, 0, 32.4, 36.1, 14.8))
    for x, y in ring6: cut(haube, cz(x, y, 4.1, 11.5, 1.7))
    cut(haube, cz(7.64, 0, 26.7, 32.3, 0.8), cz(-18.86, 0, 26.7, 32.3, 0.8))
    r4 = [(18.3*math.cos(math.radians(w)), 18.3*math.sin(math.radians(w))) for w in (45, 135, 225, 315)]
    for x, y in r4: cut(haube, cz(x, y, 34.5, 40.1, 0.8))
    cut(haube, cz(-33, 0, 32.9, 36.1, 4.1), cz(-33, 0, 32.9, 34.2, 6.2))
    part('P02_Gehaeuse', 'B', True, ('Haube', haube, BLACK))

    def lappen(z0, z1):                       # Dichtungsumriss: Rand plus Lappen rund um jede Schraube
        b = cut(slab(XB, 0, RP, z0, z1), slab(XB, 0, RI, z0-.1, z1+.1))
        for x, y in ring6:
            x2, y2 = nach_aussen(x, y, 18.6); add(b, cz(x, y, z0, z1, 3.6), cz(x2, y2, z0, z1, 3.4))
        for x, y in ring6: cut(b, cz(x, y, z0-.1, z1+.1, 2.35))
        return b
    hb2 = RAUPE_B/2
    bd = lappen(3.2, 3.8)                     # Spalt 1.0, Lage 0.6 + Raupe 0.6: Pressung 0.2
    add(bd, cut(slab(XB, 0, 21.4+hb2, 3.7, 3.8+RAUPE_H), slab(XB, 0, 21.4-hb2, 3.6, 4.5)),
        *[cut(cz(x, y, 3.7, 3.8+RAUPE_H, 2.75+hb2), cz(x, y, 3.6, 4.5, 2.75-hb2)) for x, y in ring6])
    part('P03_Bodendichtung_TPU', 'B', True, ('Dichtung', bd, TPU))

    ring = cut(cz(0, 0, 40, 41.5, 20.5), cz(0, 0, 39.9, 41.6, 15.0))
    for x, y in r4: cut(ring, cz(x, y, 39.9, 41.6, 1.1))
    part('P04_Haltering', 'B', True, ('Haltering', ring, ORANGE))
    kappe = add(cz(-33, 0, 33, 34.2, 6.0), cz(-33, 0, 34, 36.6, 3.9), cz(-33, 0, 31.9, 33.1, 1.6))
    part('P11_Tasterkappe_TPU', 'B', True, ('Tasterkappe', kappe, TPU))

    part('E_Servo_Schwenken_KST_X08_Plus', 'B', False, ('Servo', servo_z(32), STEEL))
    def race(z0, z1, ri, r1, r2, ro):
        return cut(cz(0, 0, z0, z1, r1), cz(0, 0, z0-.1, z1+.1, ri)), cut(cz(0, 0, z0, z1, ro), cz(0, 0, z0-.1, z1+.1, r2))
    ir, orr = race(36, 40, 12.5, 13.6, 15.0, 16.0)
    part('E_Lager_6705_2RS_Aussenring', 'B', False, ('Aussenring', orr, ALU))
    part('E_XIAO_nRF52840_Sense_Lampe', 'B', False, ('Platine', box(-41.5, -20.5, -8.9, 8.9, 11.1, 12.3), GREEN),
         ('USB-C', box(-41.6, -34.2, -4.5, 4.5, 12.3, 15.5), STEEL), ('Funkmodul', box(-33, -22.5, -5.5, 5.5, 12.3, 14.3), ALU))
    leisten = add(box(-39.9, -22.1, 6.4, 8.9, 12.3, 18), box(-39.9, -22.1, -8.9, -6.4, 12.3, 18))   # 2 x 7-polig, tragen die Platine
    wid = box(-39.7, -37.8, -4.5, 4.5, 19.6, 21.5)
    for x in (-29.8, -27.7, -25.6): add(wid, box(x, x+1.9, -4.5, 4.5, 19.6, 21.5))
    part('E_Lochraster_Taster', 'B', False, ('Platine', box(-39.9, -22.1, -9.5, 9.5, 18, 19.6), GREEN), ('Stiftleisten', leisten, BLACK),
         ('Taster', add(box(-36, -30, -3, 3, 19.6, 23.2), cz(-33, 0, 23.1, 31.8, 1.75)), STEEL), ('Widerstaende', wid, BLUE))
    part('E_Regler_D24V5F5', 'B', False, ('Platine', box(-16.5, -3.5, 4.9, 6.4, 3.4, 13.6), GREEN), ('Drossel', box(-13, -8, 6.4, 7.9, 6, 11), DARK))
    part('E_Elko_470uF_16V', 'B', False, ('Elko', cx(-16, -4, -9, 7.6, 4.0), BLUE))
    part('E_Servoschalter_Pololu_2810', 'B', False, ('Platine', box(6.7, 8.3, -7.62, 7.62, 9.5, 24.7), GREEN),   # klebt vorne am Schwenkservo
         ('Bauteile', box(8.3, 10.8, -5, 5, 12, 22.5), DARK))                                     # Hoehe ANNAHME, Pololu nennt nur die Platine
    part('E_Silikon_Verguss', 'B', False, ('Servokabel', box(-26.1, -17.9, 16.6, 24, 12.3, 15.7), GREY), ('Akkukabel', cy(-22, -24, -16.6, 14, 2.5), GREY))

    # --- Wechselfuesse --------------------------------------------------------------
    f = quarter(pad(), FX, -4, G_BOSS_D, G_TAB_D, G_TAB_T, G_TAB_W, G_NECK, True)
    part('P12_Fuss_Garmin', 'B', True, ('Fuss Garmin', padholes(f, -4), ORANGE))
    f = quarter(pad(), FX, -4, W_BOSS_D, W_TAB_D, W_TAB_T, W_TAB_W, W_NECK, False)
    part('P13_Fuss_Wahoo', 'FW', True, ('Fuss Wahoo', padholes(f, -4), ORANGE))
    proben = box(FX-34, FX+34, -5, 5, -3, 0)  # drei Laschendicken zum Ausprobieren, 1 bis 3 Punkte
    for i, tt in enumerate((1.8, 2.1, 2.4)):
        x = FX+(i-1)*34.0
        add(proben, cz(x, 0, -3, 0, 15)); quarter(proben, x, -3, W_BOSS_D, W_TAB_D, tt, W_TAB_W, W_NECK, False)
        for k in range(i+1): cut(proben, cz(x+(k-i/2)*4, 0, -.8, .1, 1.0))
    part('T01_Wahoo_Passproben', 'FT', True, ('Passproben 1,8 / 2,1 / 2,4', proben, GREY))

    f = pad(7.0)                              # Hammerhead: ersetzt den HMS-Einsatz, Muttern im Kanal verschiebbar
    for s in (1, -1):
        cut(f, box(FX+s*5, FX+s*12, -1.7, 1.7, -7.1, .1), cz(FX+s*5, 0, -7.1, .1, 1.7), cz(FX+s*12, 0, -7.1, .1, 1.7))
        cut(f, box(min(FX+s*2.2, FX+s*15.2), max(FX+s*2.2, FX+s*15.2), -2.85, 2.85, -4.0, .1))
    part('P14_Fuss_Hammerhead', 'FH', True, ('Fuss Hammerhead', padholes(f, -7), ORANGE))

    rb = LENKER_D/2+.1; zc = -4-2.6-rb        # Lenkerklemme, 4 x M4x20
    def halb(s):                              # s=+1 obere, -1 untere Haelfte
        lo, hi = (zc+.6, zc+40) if s > 0 else (zc-40, zc-.6)
        b = inter(cy(FX, -10, 10, zc, rb+4.6), box(FX-40, FX+40, -11, 11, lo, hi))
        z0, z1 = (zc+.6, zc+8.6) if s > 0 else (zc-8.6, zc-.6)
        add(b, rz(FX-31, FX+31, -10, 10, z0, z1, 4))
        return b
    f = add(pad(), halb(1), box(FX-12, FX+12, -10, 10, zc+rb+1, -2))
    cut(f, cy(FX, -30, 30, zc, rb))
    u = cut(halb(-1), cy(FX, -30, 30, zc, rb))
    for sx in (1, -1):
        for sy in (1, -1):
            cut(f, cz(FX+sx*25.5, sy*5, zc, zc+9, 2.2), hexz(FX+sx*25.5, sy*5, zc+5.4, zc+8.7, 7.2))
            cut(u, cz(FX+sx*25.5, sy*5, zc-9, zc, 2.2), cz(FX+sx*25.5, sy*5, zc-8.7, zc-5.6, 3.8))
    part('P15_Fuss_Lenker_oben', 'FL', True, ('Klemme oben', padholes(f, -4), ORANGE))
    part('P16_Fuss_Lenker_unten', 'FL', True, ('Klemme unten', u, BLACK))
    def schale(s):
        lo, hi = (zc+.5, zc+40) if s > 0 else (zc-40, zc-.5)
        return inter(cut(cy(FX, -10, 10, zc, rb-.05), cy(FX, -11, 11, zc, LENKER_KLEIN/2+.05)), box(FX-40, FX+40, -11, 11, lo, hi))
    part('P17_Reduzierring_31_8', 'FL', True, ('Reduzierring', schale(1), TPU))
    part('D_Reduzierring_zweites_Stueck', 'FL', False, ('Reduzierring', schale(-1), TPU))

    w = math.radians(VORBAU_GRAD); cu, su = math.cos(w), math.sin(w)       # Vorbau: Keil gleicht den Lenkwinkel aus
    luft, xc = 5.0, FX-41.0
    zv = -5-luft/cu-(FX+22.5-xc)*math.tan(w)
    def auf(t): return (xc-su*t, 0, zv+cu*t)                               # Punkt auf der Gabelschaft-Achse
    def unter(t):                                                          # alles unterhalb der Ebene bei Hoehe t
        q = auf(t-60)
        return T.createBox(ac.OrientedBoundingBox3D.create(P(q[0]/10, 0, q[2]/10), V(cu, 0, su), V(0, 1, 0), 30, 12, 12))
    f = add(cz(FX, 0, zv-10, 0, 22.5), inter(slab(FX-38, FX, 17, zv-10, -12, 6), box(-200, 200, -40, 40, zv-10, 0)))
    cut(f, unter(luft))
    add(f, cyl(auf(0), auf(9), 17))
    cut(f, unter(0), cyl(auf(-5), auf(40), 3.3), cyl(auf(9), auf(60), 10.5))
    part('P18_Fuss_Vorbau', 'FV', True, ('Fuss Vorbau', padholes(f, zv-10), ORANGE))

    cr = cut(cz(FX, 0, -11, -4.2, 17), cz(FX, 0, -9.3, -6.5, 14.7), cz(FX, 0, -6.6, -4.1, 13.2))
    barx = FX-74
    arm = add(box(FX-64, FX-16.5, -8, 8, -17, -11.2), cr, box(FX-18, FX-10, -8, 8, -13, -10.5), cy(barx, -10, 10, -14, 20))
    cut(arm, cy(barx, -11, 11, -14, 15.9), cz(FX, 0, -9.3, -4.1, 13.2))
    part('D_Out_Front_Halter_Dummy', 'B', False, ('Halter', arm, GREY))
    part('D_Lenker_31_8_Dummy', 'B', False, ('Lenker', cut(cy(barx, -90, 90, -14, 15.9), cy(barx, -91, 91, -14, 13.9)), DARK))

    # --- Schwenkgruppe ------------------------------------------------------------
    part('E_Lager_6705_2RS_Innenring', 'Y', False, ('Innenring', ir, ALU))
    disc = cut(cz(0, 0, 33.2, 36, 13.3), box(-HORN_L/2-.1, HORN_L/2+.1, -HORN_W/2-.1, HORN_W/2+.1, 33.1, 33.2+HORN_T),
               cz(0, 0, 33.1, 33.2+HORN_T, 3.7), cz(0, 0, 33, 36.1, 3.0))
    for s in (1, -1): cut(disc, cz(0, s*8.6, 33, 36.1, 1.4), cz(0, s*8.6, 33.1, 34.4, 2.5, 1.4))
    part('P05_Klemmscheibe', 'Y', True, ('Klemmscheibe', disc, ORANGE))
    part('E_Servohorn_Schwenken', 'Y', False, ('Horn', cut(add(box(-HORN_L/2, HORN_L/2, -HORN_W/2, HORN_W/2, 33.2, 33.2+HORN_T),
         cz(0, 0, 33.2, 33.2+HORN_T, 3.6)), cz(0, 0, 33, 36, 2.05)), STEEL))

    yoke = rdisc(0, 0, 24, 36.8, 46.5, 3.5)
    cut(yoke, cz(0, 0, 36.7, 42.2, 21.4))                                   # Schuerze ueber dem Lager
    add(yoke, cz(0, 0, 36, 41, 12.45), cz(0, 0, 40, 43, 13.4))
    add(yoke, rbox(-11, 11, -37, 33.75, 42.2, 46.5, 2), ry(-11, 11, 27.3, 33.75, 42.2, a+13.5, 8),
        cut(rbox(-10, 10, -37, -25, 42.2, a+3, 3), box(-20, 20, -29.1, -20, 50, 95)), cy_rund(0, -37, -29.1, a, 10, 3))
    add(yoke, cut(box(-11, 11, 21.3, 27.5, 46.3, 52.5), cx(-12, 12, 21.3, 52.5, 6)), cut(box(-10, 10, -29.3, -23.1, 46.3, 52.5), cx(-12, 12, -23.1, 52.5, 6)))
    cut(yoke, cz(0, 0, 35.9, 46.6, 3.3))
    for s in (1, -1): cut(yoke, cz(0, s*8.6, 35.9, 44, 1.05))
    cut(yoke, box(-4.25, 4.25, 28.5, 33.85, a-17.6, a+6.4), cy(0, 27.2, 28.6, a, 4.2))
    for z in (a+7.64, a-18.86): cut(yoke, cy(0, 29, 33.85, z, 0.8))
    kap = [(sx*8.5, z) for sx in (1, -1) for z in (a-18.5, a-6, a+7)]
    for x, z in kap: cut(yoke, cy(x, 29.3, 33.85, z, 0.8))
    cut(yoke, cy(0, -33.1, -29.0, a, 5.05), cy(0, -37.1, -33.0, a, 3.3))
    for z in STIFT_Z: cut(yoke, cx(-10.1, 8.6, -33.05, z, STIFT_D/2+.05))          # Stahlstifte gleichen den Neigeservo aus
    part('P06_Gabel', 'Y', True, ('Gabel', yoke, BLACK))
    part('E_Ausgleichsstifte_5x18', 'Y', False, *[('Stift %d' % (i+1), cx(-9.4, 8.6, -33.05, z, STIFT_D/2), STEEL) for i, z in enumerate(STIFT_Z)])

    def turn(b):  # Servo von Z-Lage in Neigelage: Welle zeigt nach -Y, Achse auf Hoehe a
        m = ac.Matrix3D.create()
        m.setWithCoordinateSystem(P(0, 28.5/10, a/10), V(0, 0, 1), V(-1, 0, 0), V(0, -1, 0))
        T.transform(b, m); return b
    part('E_Servo_Neigen_KST_X08_Plus', 'Y', False, ('Servo', turn(servo_z(0)), STEEL))
    y0 = 34.55
    cap = add(cut(add(rbox(-7.8, 7.8, 24, 48.8, a-24, a+12.5, 5), rbox(-7.8, 7.8, 24, 59.2, a-24, a-4.8, 5)), box(-20, 20, 0, y0, 0, 120)), ry(-11, 11, y0, y0+2.8, a-25, a+13.5, 8))
    cut(cap, box(-5.2, 5.2, y0-.1, 46.6, a-20.9, a+9.7), box(-5.2, 5.2, 46.5, 57.0, a-20.9, a-7.9), box(-4.2, 4.2, 44.0, 47.6, a-26, a-20.8))
    for x, z in kap: cut(cap, cy(x, y0-.1, y0+2.9, z, 1.1), cy(x, y0+2.0, 60, z, 2.1))
    part('P07_Servokappe', 'Y', True, ('Servokappe', cap, ORANGE))
    sd = ry(-11, 11, y0-.4, y0, a-25, a+13.5, 8)                            # Spalt 0.8, Lage 0.4 + Raupe 0.6 zur Gabel: Pressung 0.2
    for x, z in kap: add(sd, cy(x, 33.75, y0, z, 1.9))                      # Augen in voller Dicke als Anschlag
    add(sd, cut(ry(-6.2-hb2, 6.2+hb2, y0-.4-RAUPE_H, y0-.3, a-21.9-hb2, a+10.7+hb2, 1.5+hb2), ry(-6.2+hb2, 6.2-hb2, 33, 35, a-21.9+hb2, a+10.7-hb2, 1.5-hb2)))
    cut(sd, box(-5.2, 5.2, 33.4, 34.7, a-20.9, a+9.7))
    for x, z in kap: cut(sd, cy(x, 33.6, 34.7, z, 1.1))
    part('P08_Servodichtung_TPU', 'Y', True, ('Dichtung', sd, TPU))
    part('E_Lager_623_2RS', 'Y', False, ('Lager', cut(cy(0, -33.1, -29.1, a, 5.0), cy(0, -34, -29, a, 1.5)), ALU))
    part('P10_Stopfen_TPU', 'Y', True, ('Stopfen Gabelmitte', add(cz(0, 0, 44.5, 46.6, 3.3), rdisc(0, 0, 5, 46.5, 47.6, .5)), TPU))
    part('D_Stopfen_zweites_Stueck', 'Y', False, ('Stopfen Neigeachse', add(cy(0, -37.1, -35, a, 3.3), cy(0, -38.1, -37, a, 5)), TPU))

    # --- Kopf: Klemmschelle fuer die Lupine Piko ------------------------------------
    h, r = (PIKO_W-PIKO_H)/2, PIKO_H/2; ri, ro = r+EINLAGE, r+EINLAGE+3.2
    yi = h+ri; yo = 26.9
    sch = add(stadr(4, 14, h, ro, 2.5), cy(0, yi-3, yo, a, 12.5), cy(0, -yo, -yi+3, a, 9.0))
    for s in (1, -1): add(sch, rx(0, 14, min(s*(yi-3), s*yo), max(s*(yi-3), s*yo), a-9, a+9, 3.5))
    for s in (1, -1): add(sch, box(5, 13, min(s*7.5, s*12.5), max(s*7.5, s*12.5), a+ri, a+18.5), cy(9, min(s*7.5, s*12.5), max(s*7.5, s*12.5), a+18.5, 4))
    cut(sch, stad(-20, 20, h, ri), box(3, 15, -7.5, 7.5, a+8, a+30), cy(9, -13, 13, a+18.5, 1.65), cy(9, 12.5, 18, a+18.5, 3.4), cy(9, -18, -12.5, a+18.5, 3.4))
    cut(sch, box(-HORN_W/2-.1, HORN_W/2+.1, yo-HORN_T, yo+.1, a-HORN_L/2-.1, a+HORN_L/2+.1), cy(0, yo-HORN_T, yo+.1, a, 3.7))
    add(sch, cy(0, -28.9, -yo+.2, a, 2.7))
    cut(sch, cy(0, -26.2, -yi+.1, a, 2.0), cy(0, -29, -26.1, a, 1.6))
    part('P09_Lampenschelle', 'T', True, ('Schelle', sch, ORANGE))
    part('E_Klemmschraube_M3x30', 'T', False, ('Schraube', add(cy(9, -17.5, 14.1, a+18.5, 1.5), cy(9, 12.5, 15.5, a+18.5, 2.75), hexy(9, -16.5, -12.5, a+18.5, 5.5)), STEEL))
    part('E_Einlage_Gummiband', 'T', False, ('Einlage', cut(stad(4, 14, h, ri), stad(3, 15, h, r), box(3, 15, -7.5, 7.5, a+8, a+30)), GREY))
    v = PIKO_D/2                              # vereinfachter Platzhalter, keine Lupine-Konstruktionsdaten
    piko = add(stadr(2, v, h, r, 1.5), stad(-v+3, 2.5, h-1.5, r-1.0), stad(-v, -v+3.5, h-1.5, r-3.0), box(-10, 0, -5.5, 5.5, a+r-2, a+r+.6))
    cut(piko, stad(v-1.2, v+.1, h, r-2.2))
    for x in (-10.5, -7.5, -4.5): cut(piko, cut(stad(x-.7, x+.7, h, r+3), stad(x-1, x+1, h-1.5, r-3.0), box(x-1, x+1, -6.5, 6.5, a, a+r+4)))
    lin = [cx(v-1.2, v-.5, s*h, a, 8.6) for s in (1, -1)]
    part('E_Lupine_Piko_Platzhalter', 'T', False, ('Lampenkopf', piko, DARK), ('Linse links', lin[0], LENS), ('Linse rechts', lin[1], LENS),
         ('Kabel', cyl((-v+1, 0, a-7), (-v-9, 0, a-10), 2.2), DARK))
    part('E_Servohorn_Neigen', 'T', False, ('Horn', cut(add(box(-HORN_W/2, HORN_W/2, yo-HORN_T, yo, a-HORN_L/2, a+HORN_L/2),
         cy(0, yo-HORN_T, yo, a, 3.6)), cy(0, 20, 30, a, 2.05)), STEEL))

    # --- Helmsensor ---------------------------------------------------------------
    hx, hz_ = -150, 110
    hp = [(hx+sx*18.4, sy*11.4) for sx in (1, -1) for sy in (1, -1)]
    hb = cut(rz(hx-24, hx+24, -16, 16, hz_-4, hz_+2, 6), cyl((hx, -20, hz_-HELM_R), (hx, 20, hz_-HELM_R), HELM_R))
    for x, y in hp: cut(hb, cz(x, y, hz_-5, hz_+2.1, 1.1), cz(x, y, hz_-5, hz_+.4, 2.1))
    part('P19_Helm_Boden', 'H', True, ('Boden', hb, ORANGE))
    hs = 2.9                                  # Spalt 0.9, Lage 0.4 + Raupe 0.6: Pressung 0.1 (nur vier M2-Schrauben)
    hd = cut(rz(hx-24, hx+24, -16, 16, hz_+2, hz_+2.4, 6), rz(hx-21, hx+21, -13, 13, hz_+1.9, hz_+2.9, 3))
    for x, y in hp: add(hd, cz(x, y, hz_+2, hz_+hs, 2.4))                   # Augen in voller Dicke: Anschlag und Abdichtung der Schrauben
    add(hd, cut(rz(hx-22.5-hb2, hx+22.5+hb2, -14.5-hb2, 14.5+hb2, hz_+2.3, hz_+2.4+RAUPE_H, 4.5+hb2),
                rz(hx-22.5+hb2, hx+22.5-hb2, -14.5+hb2, 14.5-hb2, hz_+2.2, hz_+3.1, 4.5-hb2)))
    for x, y in hp: cut(hd, cz(x, y, hz_+1.9, hz_+3, 1.1))
    part('P20_Helm_Dichtung_TPU', 'H', True, ('Dichtung', hd, TPU))
    hg = cut(rbox(hx-24, hx+24, -16, 16, hz_-12, hz_+17, 6), box(hx-30, hx+30, -20, 20, hz_-20, hz_+hs), rz(hx-21, hx+21, -13, 13, hz_+2, hz_+14.5, 3))
    for x, y in hp: add(hg, cz(x, y, hz_+hs, hz_+14.6, 2.4))
    for x, y in hp: cut(hg, cz(x, y, hz_+2.7, hz_+10, 0.8))
    # Hinten Schalter, vorne USB. Die Buchse liegt 3 mm hinter der Aussenwand: Der ganze Stecker (bis 13 x 7 mm) muss durch
    # die Wand passen, sonst rastet er nicht ein und der Akku laedt nicht.
    OEFF = {-1: (5.2, 7.0, 11.8, 7.0, 5.4, 13.4, 22.8), 1: (6.6, 5.9, 13.0, 8.2, 4.5, 14.2, 22.6)}   # Loch y, z, z; Rand y, z, z, x
    def oeffnung(s, x0, x1, rand):
        y, a0, a1, yr, b0, b1, xr = OEFF[s]
        if rand: y, a0, a1 = yr, b0, b1
        return rx(hx+min(s*x0, s*x1), hx+max(s*x0, s*x1), -y, y, hz_+a0, hz_+a1, 2.5 if rand else 1.2)
    for s in (1, -1): cut(hg, oeffnung(s, 20.9, 24.1, False), oeffnung(s, OEFF[s][6], 24.1, True))
    cut(hg, box(hx-9, hx+4, -1, 1, hz_+16.4, hz_+17.1), T_wedge(hx+3, hx+9, 0, hz_+16.4, hz_+17.1))
    part('P21_Helm_Gehaeuse', 'H', True, ('Gehaeuse mit Pfeil nach vorne', hg, BLACK))
    def hst(s): return add(oeffnung(s, 21.4, 23, False), inter(oeffnung(s, OEFF[s][6], 24, True), rbox(hx-24, hx+24, -16, 16, hz_-12, hz_+17, 6)))
    part('P22_Helm_Stopfen_Schalter_TPU', 'H', True, ('Stopfen Schalter', hst(-1), TPU))
    part('P23_Helm_Stopfen_USB_TPU', 'H', True, ('Stopfen USB mit Zuglasche', add(hst(1), rx(hx+23, hx+27.5, -4, 4, hz_+8.6, hz_+10.4, .8)), TPU))
    part('E_LiPo_150mAh', 'H', False, ('LiPo', box(hx-15, hx+15, -10, 10, hz_+2.1, hz_+6.1), STEEL))
    part('E_XIAO_nRF52840_Sense_Helm', 'H', False, ('Platine', box(hx-0.1, hx+20.8, -8.9, 8.9, hz_+6.6, hz_+7.8), GREEN),
         ('USB-C', box(hx+13.6, hx+20.9, -4.5, 4.5, hz_+7.8, hz_+11), STEEL))
    part('E_Schiebeschalter', 'H', False, ('Schalter', box(hx-20.9, hx-16.5, -4, 4, hz_+7.4, hz_+11.4), STEEL))
    part('D_Klettpad', 'H', False, ('Pad', cut(inter(box(hx-15, hx+15, -11, 11, hz_-12, hz_+1),
         cyl((hx, -20, hz_-HELM_R), (hx, 20, hz_-HELM_R), HELM_R)), cyl((hx, -21, hz_-HELM_R), (hx, 21, hz_-HELM_R), HELM_R-3)), GREY))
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
        if g in PLATZ:                             # Wechselfuesse neben der Lampe zeigen
            m = ac.Matrix3D.create(); m.translation = V(*[v/10 for v in PLATZ[g]])
            for _, b, _ in bodies: T.transform(b, m)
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
        if c.count > 1: root.rigidGroups.add(c, True)
    by = {o.component.name: o for o in root.occurrences}
    by['P02_Gehaeuse'].isGrounded = True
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
    joint('P06_Gabel', 'P02_Gehaeuse', 0, 0, 38, J.ZAxisJointDirection, -YAW_LIM, YAW_LIM, 'Schwenken')
    joint('P09_Lampenschelle', 'P06_Gabel', 0, 0, TILT_Z, J.YAxisJointDirection, -TILT_UP, TILT_DN, 'Neigen')
    return d

# Drucklage: welche Modellrichtung nach unten aufs Druckbett zeigt
DOWN = {'P01_Bodenplatte': '-z', 'P02_Gehaeuse': '+z', 'P05_Klemmscheibe': '+z', 'P07_Servokappe': '-y', 'P08_Servodichtung_TPU': '+y',
        'P09_Lampenschelle': '+x', 'P10_Stopfen_TPU': '+z', 'P11_Tasterkappe_TPU': '+z', 'P12_Fuss_Garmin': '+z', 'P13_Fuss_Wahoo': '+z', 'P14_Fuss_Hammerhead': '+z',
        'P15_Fuss_Lenker_oben': '+z', 'P16_Fuss_Lenker_unten': '+z', 'P17_Reduzierring_31_8': '+y', 'P18_Fuss_Vorbau': '+z', 'P19_Helm_Boden': '+z', 'P21_Helm_Gehaeuse': '+z',
        'P22_Helm_Stopfen_Schalter_TPU': '-x', 'P23_Helm_Stopfen_USB_TPU': '-x', 'T01_Wahoo_Passproben': '+z'}

def export(folder, step):
    """Schreibt alle P..- und T..-Teile als STL (mm, in Drucklage, z=0) und das Ganze als STEP."""
    import struct
    d = af.Design.cast(ac.Application.get().activeProduct); em = d.exportManager
    f = {'-z': lambda p: p, '+z': lambda p: (p[0], -p[1], -p[2]), '+y': lambda p: (p[0], p[2], -p[1]), '-y': lambda p: (p[0], -p[2], p[1]),
         '+x': lambda p: (p[2], p[1], -p[0]), '-x': lambda p: (-p[2], p[1], p[0])}
    for o in d.rootComponent.occurrences:
        n = o.component.name
        if n[0] not in 'PT': continue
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
