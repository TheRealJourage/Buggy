"""Relay box, control side: printable PETG trays ("Wannen") that fill the channel, with an air gap underneath.

Frame = viewer/relaisbox.html: x driving direction (+ front), y left (+), z up, origin = tub outer bottom centre, mm.
Control side channel (stainless 1.5, Vault Buggy/Relaisbox.md): y from the angle wall (-25) to the side wall (-213.5),
x between the end walls (+-248.5), floor top z = 1.5.

Concept (User 2026-11-25: trays fill the channel, no heat sinks, but an air gap):
- Trays stand in a row between the end walls and lock each other lengthwise. Width <= opening (165), so each tray
  drops in vertically; the 25 mm strip under the outer flange stays open as the cold down-draft along the side wall.
- Each tray stands on runners (air gap GAP) so air circulates: up at the parts, along under the lid, down at the rear
  end and along the cold outer wall, forward through the gap, up through the fan chamber at the front.
- Hold-down: one M5 stud per tray, welded in by the user (option offered 2026-11-25); slot in the tray allows +-SLOT.
- Expansion: the universal tray U fills whatever length is left (nut grid); a new part = a new tray, U gets shorter.

Run:  ~/.venvs/cad/bin/python -I tools/relaisbox_inner.py
Out:  viewer/downloads/relaisbox-innen/*.stl|*.step + layout.json (read by viewer/relaisbox.html)
"""
import json
import math
from pathlib import Path

from build123d import Axis, Box, Cylinder, Pos, export_step, export_stl, Polygon, extrude

OUT = Path(__file__).resolve().parent.parent / 'viewer' / 'downloads' / 'relaisbox-innen'

# --- tub (Vault Relaisbox.md, Maßblatt / Biegemuster; stainless result ~499.5 x 429.5 x 105.4) -------------
T_SHEET = 1.5
TUB_L, TUB_W, TUB_H = 500.0, 430.0, 105.4
FLANGE, WEB = 25.0, 50.0
NOTCH_X = (-150.0, 0.0, 150.0)  # cable notches 80 x 40 at the bottom of the angle wall
RIVNUT_SHANK = 10.0             # hypothesis: M5 rivet nut body below flange / web
FLOOR = T_SHEET
CH_X = TUB_L / 2 - T_SHEET                      # 248.5
CH_Y_IN = -(WEB / 2)                            # angle wall face on the control side
CH_Y_OUT = -(TUB_W / 2 - T_SHEET)               # -213.5
OPEN_Y_OUT = -(TUB_W / 2 - FLANGE)              # -190, flange edge
UNDER_FLANGE = TUB_H - T_SHEET
LID_UNDER = TUB_H + 3.0                         # lid underside, gasket squeezed to 3

# --- trays -------------------------------------------------------------------------------------------------
CLR_END = 1.0                   # to each end wall; measure the welded tub and adjust
CLR_JOINT = 0.5                 # between trays
TY1 = CH_Y_IN - 1.5             # inner edge (angle wall side)
TY0 = OPEN_Y_OUT + 2.0          # outer edge stays inside the opening -> vertical drop-in
GAP = 8.0                       # air gap under the trays (runners)
FT = 4.0                        # tray floor (4 mm: room for M3 nut traps)
WT = 2.4                        # wall thickness (6 perimeters at 0.4)
WH = 12.0                       # wall height above the tray floor
RUNNER_W = 3.0
CHAMF = 4.0                     # corners towards the end walls (weld seam, relief hole)
STUD = dict(y=-176.0, d=5.6, slot=10.0, boss=12.0, boss_h=4.0)   # M5 stud, welded by the user (option)
NUT_GRID = dict(pitch=20.0, hole=3.4, hex=6.4, depth=2.5)          # M3 nut trap underneath (6.4 across corners ~ 5.5 AF)
FAN = dict(size=40.0, depth=10.0, hole=38.0, pitch=32.0, screw=3.4, chamber=30.0, wall_top=100.0)
FLOOR_Z = FLOOR + GAP           # tray floor underside
MOUNT_Z = FLOOR + GAP + FT      # tray floor top

# --- parts (sources: .research-relaisbox-mech.md, scan 2026-11-21, Vault Relaisbox.md) -------------------------
# u/v = part frame, rot = angle of u in the box frame, env = (u0, u1, v0, v1, z0, z1) above the standoff top.
MEGA_HOLES = [(13.47, 31.74), (14.74, 80.00), (65.54, 36.82), (65.54, 64.76), (89.67, 80.00), (96.02, 31.74)]
CN7_C, CN7_HOLE = (-26.5, -18.2), (27.45, 37.95)
PARTS = {
    'speeduino': dict(
        name='Speeduino v0.4.3d auf Arduino Mega 2560 (Plan User: Richtung Heck)', rot=-90,
        holes=[(hx - 50, hy - 50) for hx, hy in MEGA_HOLES], boss_d=7.0, pilot=2.6, standoff=6.0,
        screw='6 x M3 x 10 Kunststoffschraube in die Mega-Loecher (D3.2); Shield hat keine eigenen Loecher',
        env=[(-50.53, 51.07, -20.8, 32.54, 0, 1.6), (-56.84, -41.09, 11.4, 23.2, 1.6, 12.6),
             (-50.0, 50.0, -50.0, 50.0, 12.6, 14.2), (-50.0, 50.0, -50.0, 50.0, 14.2, 39.0)],
        vent=True, note='IDC J4 + USB-B zur Winkelwand: Kabel entlang der Wand, USB von oben erreichbar'),
    'nucleo': dict(
        name='Nucleo-F446RE-Stapel (CN7-Platine 6 x 8, CN10-Streifen, Nucleo 70 x 82.5)', rot=90,
        holes=[(CN7_C[0] + sx * CN7_HOLE[0], CN7_C[1] + sy * CN7_HOLE[1]) for sx in (-1, 1) for sy in (-1, 1)],
        boss_d=6.0, pilot=1.7, standoff=20.0, screw='4 x M2 x 8 in die Eckbohrungen der CN7-Platine (~D2, Scan)',
        env=[(CN7_C[0] - 30, CN7_C[0] + 30, CN7_C[1] - 40, CN7_C[1] + 40, 0, 1.6), (-61.0, -56.5, -25.0, 5.0, 0, 8.0),
             (22.5, 39.5, -39.5, 11.5, 0, 12.0), (CN7_C[0] - 30, -35.0, CN7_C[1] - 40, CN7_C[1] - 15, 1.6, 21.6),
             (-35.0, 35.0, -41.25, 41.25, 10.9, 12.5), (-35.0, 35.0, -41.25, 41.25, 12.5, 23.5),
             (4.0, 12.0, 41.25, 72.0, 10.9, 19.0)],
        vent=False, note='Kabel der CN7-Platine nach unten -> 20 mm Domen; USB (ST-LINK) zeigt nach hinten'),
    'uln': dict(
        name='ULN2003-Treiberplatine (gebaut 2026-11-07, ca. 65 x 30 x 10, Loecher unbekannt)', rot=0,
        holes=[], boss_d=0, pilot=0, standoff=3.0, screw='Randfuehrung + 2 Kabelbinder',
        edges=[(0, 17.0, 69.0, 2.0, 8.0), (0, -17.0, 69.0, 2.0, 8.0), (-34.5, 0, 2.0, 36.0, 8.0), (34.5, 0, 2.0, 36.0, 8.0),
               (0, 8.0, 60.0, 2.0, 3.0), (0, -8.0, 60.0, 2.0, 3.0)],
        ties=[(-28.0, 0), (28.0, 0)], env=[(-32.5, 32.5, -15.0, 15.0, 0, 11.0)],
        vent=True, note='am mittleren Wandausschnitt (x = 0): kurze Buendel A/B/C zum Relaistraeger; NTC hier'),
    'kleinrelais': dict(
        name='Kleinrelais-Platine Parkmodus + Servo X1/7 (noch nicht gebaut, Flaeche 60 x 40)', rot=0,
        holes=[(-26, -16), (26, -16), (-26, 16), (26, 16)], boss_d=6.0, pilot=2.6, standoff=6.0,
        screw='4 x M3 (Annahme Lochraster D3)', env=[(-30, 30, -20, 20, 0, 20.0)], vent=False, note='Vorschlag'),
    'dioden': dict(
        name='Bremslicht-Dioden-ODER, Klemmleiste (festgelegt 2026-10-24)', rot=0,
        holes=[(-18, 0), (18, 0)], boss_d=7.0, pilot=2.6, standoff=4.0, screw='2 x M3',
        env=[(-22, 22, -9, 9, 0, 16.0)], vent=False, note='Vorschlag'),
    'masse': dict(
        name='Zentraler Massepunkt (festgelegt 2026-11-06), Schiene/Bolzen, Ausfuehrung offen', rot=0,
        holes=[(-20, 0), (20, 0)], boss_d=9.0, pilot=4.0, standoff=8.0, screw='2 x M4 Einschmelzmutter (Loch D4)',
        env=[(-28, 28, -6, 6, 0, 14.0)], vent=False, note='Vorschlag'),
}

# tray order from the rear; 'parts' = (part key, x offset from the tray centre, absolute y). U = filler (length None)
TRAYS = [
    dict(key='S', name='Wanne Speeduino', length=110.0, comb=12.0,
         parts=[('speeduino', 0.0, -88.0)], free=[]),
    dict(key='N', name='Wanne Nucleo + ULN', length=139.0,
         parts=[('nucleo', 7.0, -104.0), ('uln', 31.0, -44.5)], free=[]),
    dict(key='K', name='Wanne Kleinrelais / Dioden / Masse', length=69.0,
         parts=[('kleinrelais', 0.0, -140.0), ('dioden', 0.0, -62.0), ('masse', 0.0, -38.0)], free=[]),
    dict(key='U', name='Universalwanne (fuellt den Rest, Mutterraster M3) + Luefterkammer vorn', length=None, fan=True,
         parts=[], free=[('ZL180 45 x 45 x 45 (in der Box oder aussen: offen)', -45.0, -140.0, 50, 50),
                         ('Kleiner 5-V-Wandler XW1224 (Masse nicht gemessen)', -45.0, -70.0, 50, 60),
                         ('Erweiterung', 20.0, -100.0, 50, 130)]),
]


def box(w, d, h, x, y, z):
    return Pos(x, y, z + h / 2) * Box(w, d, h)


def cyl(dia, h, x, y, z):
    return Pos(x, y, z + h / 2) * Cylinder(dia / 2, h)


def to_box(part, u, v):
    a = math.radians(part['rot'])
    return (part['x'] + u * math.cos(a) - v * math.sin(a), part['y'] + u * math.sin(a) + v * math.cos(a))


def footprint(part):
    xs, ys = [], []
    for u0, u1, v0, v1, *_ in part['env']:
        for u, v in ((u0, v0), (u1, v1)):
            x, y = to_box(part, u, v)
            xs.append(x), ys.append(y)
    return min(xs), max(xs), min(ys), max(ys)


def top(part):
    return MOUNT_Z + part['standoff'] + max(e[5] for e in part['env'])


def envelope(part):
    z = MOUNT_Z + part['standoff']
    out = []
    for u0, u1, v0, v1, z0, z1 in part['env']:
        (xa, ya), (xb, yb) = to_box(part, u0, v0), to_box(part, u1, v1)
        out.append(box(abs(xb - xa), abs(yb - ya), z1 - z0, (xa + xb) / 2, (ya + yb) / 2, z + z0))
    return out


def layout():
    """Place trays from the rear end wall; U takes the remaining length. Returns trays with x0/x1, parts placed."""
    x = -CH_X + CLR_END
    fixed = sum(t['length'] + t.get('comb', 0) for t in TRAYS if t['length'])
    rest = 2 * CH_X - 2 * CLR_END - fixed - CLR_JOINT * (len(TRAYS) - 1)
    out = []
    for t in TRAYS:
        t = dict(t)
        t['x0'] = x
        t['x1'] = x + (t['length'] or rest) + t.get('comb', 0)
        t['body0'] = t['x0'] + t.get('comb', 0)                      # rear comb = open floor (down-draft)
        t['body1'] = t['x1'] - (FAN['chamber'] + 3 if t.get('fan') else 0)
        cx = (t['body0'] + t['body1']) / 2
        t['placed'] = []
        for key, dx, y in t['parts']:
            p = dict(PARTS[key], key=key, x=cx + dx, y=y)
            t['placed'].append(p)
        t['stud'] = (cx, STUD['y'])
        out.append(t)
        x = t['x1'] + CLR_JOINT
    return out


def tie_slots(x, y):
    """Slot pair across y for a cable tie; groove underneath is not needed (air gap below)."""
    return [box(4.5, 2.0, FT + 2, x, y + s, FLOOR_Z - 1) for s in (-5.0, 5.0)]


def build_tray(t):
    x0, x1, b0, b1 = t['x0'], t['x1'], t['body0'], t['body1']
    c0 = CHAMF if x0 <= -CH_X + CLR_END + 1e-6 else 0.0
    c1 = CHAMF if x1 >= CH_X - CLR_END - 1e-6 else 0.0
    outline = Polygon((x0 + c0, TY0), (x1 - c1, TY0), (x1, TY0 + c1), (x1, TY1 - c1), (x1 - c1, TY1), (x0 + c0, TY1),
                      (x0, TY1 - c0), (x0, TY0 + c0), align=None)
    shell = Pos(0, 0, FLOOR_Z) * extrude(outline, FT + WH)
    inner = Polygon((x0 + WT, TY0 + WT), (x1 - WT, TY0 + WT), (x1 - WT, TY1 - WT), (x0 + WT, TY1 - WT), align=None)
    tray = shell - Pos(0, 0, FLOOR_Z + FT) * extrude(inner, WH + 1)
    cuts, adds = [], []
    # open floor in the rear comb and in the fan chamber (air turns there); ribs keep the frame stiff
    for a, b in ((x0 + WT, b0), (b1, x1 - WT)):
        if b - a > 1:
            for y0, y1 in ((TY0 + WT, -120.0), (-114.0, TY1 - WT)):
                cuts.append(box(b - a, y1 - y0, FT + 2, (a + b) / 2, (y0 + y1) / 2, FLOOR_Z - 1))
    # runners underneath, along x (air flows lengthwise)
    for y in (TY0 + 6, -140.0, -80.0, TY1 - 6):
        adds.append(box(x1 - x0 - 2 * CHAMF, RUNNER_W, GAP, (x0 + x1) / 2, y, FLOOR))
    # cable notches: inner wall at each angle-wall notch inside the tray, both end walls in the middle
    for nx in NOTCH_X:
        if x0 + 15 < nx < x1 - 15:
            cuts.append(box(60.0, WT + 2, WH, nx, TY1 - WT / 2, MOUNT_Z + 2))
    for ex in (x0 + WT / 2, x1 - WT / 2):
        cuts.append(box(WT + 2, 50.0, WH, ex, -110.0, MOUNT_Z + 3))
    # stud slot + boss (nut on top)
    sx, sy = t['stud']
    adds.append(Pos(sx, sy, MOUNT_Z) * extrude(Polygon(*slot_pts(0, 0, STUD['boss'] / 2, STUD['slot']), align=None), STUD['boss_h']))
    cuts.append(Pos(sx, sy, FLOOR_Z - 1) * extrude(Polygon(*slot_pts(0, 0, STUD['d'] / 2, STUD['slot']), align=None), FT + STUD['boss_h'] + 2))
    # parts
    for p in t['placed']:
        for hx, hy in p['holes']:
            x, y = to_box(p, hx, hy)
            adds.append(cyl(p['boss_d'], p['standoff'], x, y, MOUNT_Z))
            cuts.append(cyl(p['pilot'], p['standoff'] + 2, x, y, MOUNT_Z - 1.5))
        for e in p.get('edges', []):
            x, y = to_box(p, e[0], e[1])
            w, d = (e[2], e[3]) if p['rot'] in (0, 180) else (e[3], e[2])
            adds.append(box(w, d, e[4], x, y, MOUNT_Z))
        for u, v in p.get('ties', []):
            x, y = to_box(p, u, v)
            cuts += tie_slots(x, y)
        if p.get('vent'):
            cuts += vents(p)
    # free zones: M3 nut grid (trap underneath) + tie slots
    for name, dx, y, w, d in t['free']:
        cx = (b0 + b1) / 2 + dx
        nx, ny = int(w // NUT_GRID['pitch']), int(d // NUT_GRID['pitch'])
        for i in range(nx):
            for j in range(ny):
                gx = cx - (nx - 1) * NUT_GRID['pitch'] / 2 + i * NUT_GRID['pitch']
                gy = y - (ny - 1) * NUT_GRID['pitch'] / 2 + j * NUT_GRID['pitch']
                cuts.append(cyl(NUT_GRID['hole'], FT + 2, gx, gy, FLOOR_Z - 1))
                cuts.append(hexagon(gx, gy, FLOOR_Z - 1, NUT_GRID['depth'] + 1))
    if t.get('fan'):
        a, c = fan_wall(t)
        adds += a
        cuts += c
    for a in adds:
        tray += a
    for c in cuts:
        tray -= c
    return tray


def hexagon(x, y, z, h):
    r = NUT_GRID['hex'] / 2
    pts = [(x + r * math.cos(math.radians(30 + 60 * k)), y + r * math.sin(math.radians(30 + 60 * k))) for k in range(6)]
    return Pos(0, 0, z) * extrude(Polygon(*pts, align=None), h)


def slot_pts(x, y, r, length, n=10):
    pts = []
    for k in range(n + 1):
        a = -math.pi / 2 + math.pi * k / n
        pts.append((x + length / 2 + r * math.cos(a), y + r * math.sin(a)))
    for k in range(n + 1):
        a = math.pi / 2 + math.pi * k / n
        pts.append((x - length / 2 + r * math.cos(a), y + r * math.sin(a)))
    return pts


def vents(p):
    """Floor slots under a warm part, clear of its standoffs."""
    x0, x1, y0, y1 = footprint(p)
    out = []
    for yy in frange(y0 + 10, y1 - 10, 8.0):
        for xx in frange(x0 + 14, x1 - 14, 26.0):
            if all(math.dist((xx, yy), to_box(p, hx, hy)) > p.get('boss_d', 0) / 2 + 14 for hx, hy in p['holes']):
                out.append(box(20.0, 3.0, FT + 2, xx, yy, FLOOR_Z - 1))
    return out


def frange(a, b, step):
    n = int((b - a) // step)
    return [a + (b - a - n * step) / 2 + k * step for k in range(n + 1)]


def fan_wall(t):
    """Wall across the tray in front of the electronics; the fan sits on its front face and blows rearwards over the
    parts. Below the tray floor the gap is open, so the chamber in front of the wall collects the returning air."""
    xw = t['body1']
    h = FAN['wall_top'] - MOUNT_Z
    adds = [box(3.0, TY1 - TY0 - 2 * WT, h, xw + 1.5, (TY0 + TY1) / 2, MOUNT_Z)]
    fz, fy = FAN['wall_top'] - 6 - FAN['size'] / 2, -100.0
    cuts = [fan_hole(xw + 1.5, fy, fz)]
    for sy in (-1, 1):
        for sz in (-1, 1):
            cuts.append(fan_hole(xw + 1.5, fy + sy * FAN['pitch'] / 2, fz + sz * FAN['pitch'] / 2, FAN['screw']))
    t['fan_pos'] = (xw + 3.0 + FAN['depth'] / 2, fy, fz)
    t['baffle_x'] = xw + 1.5
    return adds, cuts


def baffle(x):
    """Separate L-shaped baffle under the outer flange in line with the fan wall: stops the fan from short-circuiting
    through the open strip along the side wall. Insert before tray U (slide it out under the flange), foot on the floor."""
    y0, y1 = CH_Y_OUT + 1.0, TY0 - 0.5
    h = UNDER_FLANGE - RIVNUT_SHANK - 2.0 - FLOOR
    return box(3.0, y1 - y0, h, x, (y0 + y1) / 2, FLOOR) + box(20.0, y1 - y0, 3.0, x + 8.5, (y0 + y1) / 2, FLOOR)


def fan_hole(x, y, z, d=None):
    c = Cylinder((d or FAN['hole']) / 2, 8).rotate(Axis.Y, 90)
    return Pos(x, y, z) * c


# --- checks -----------------------------------------------------------------------------------------------
def checks(trays, solids):
    res, ok = [], True

    def rep(flag, text):
        nonlocal ok
        ok &= bool(flag)
        res.append(('OK  ' if flag else 'FAIL') + ' ' + text)

    rep(TY1 - TY0 <= (CH_Y_IN - OPEN_Y_OUT) - 3, f'Wannenbreite {TY1 - TY0:.1f} mm < Oeffnung {CH_Y_IN - OPEN_Y_OUT:.0f} mm: senkrecht einsetzbar')
    rep(abs(trays[-1]['x1'] - (CH_X - CLR_END)) < 0.05, f'Reihe fuellt den Kanal: letzte Wanne endet bei {trays[-1]["x1"]:.1f} (Stirnwand {CH_X:.1f} - {CLR_END})')
    for t in trays:
        bb = solids[t['key']].bounding_box()
        rep(bb.size.X <= 300 and bb.size.Y <= 280, f'Wanne {t["key"]}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, Bett 310 x 290')
        rep(bb.size.X <= 250, f'Wanne {t["key"]}: Laenge {bb.size.X:.0f} mm < 255 (Luecke zwischen den Sitzquerbalken)')
        inner = (t['body0'] + WT, t['body1'] - WT, TY0 + WT, TY1 - WT)
        boxes = [(p['key'], footprint(p)) for p in t['placed']]
        for key, (fx0, fx1, fy0, fy1) in boxes:
            p = next(q for q in t['placed'] if q['key'] == key)
            rep(inner[0] - 0.01 <= fx0 and fx1 <= inner[1] + 0.01 and inner[2] - 0.01 <= fy0 and fy1 <= inner[3] + 0.01,
                f'{t["key"]}/{key}: Grundriss x {fx0:.0f}..{fx1:.0f}, y {fy0:.0f}..{fy1:.0f} innerhalb der Wanne')
            tz = top(p)
            rep(tz <= LID_UNDER - 15, f'{t["key"]}/{key}: Oberkante {tz:.1f}, Luftweg bis Deckel {LID_UNDER - tz:.0f} mm (min. 15)')
            sx, sy = t['stud']
            rep(not (fx0 - 8 < sx < fx1 + 8 and fy0 - 8 < sy < fy1 + 8), f'{t["key"]}/{key}: Bolzen frei')
        for i, (a, fa) in enumerate(boxes):
            for b, fb in boxes[i + 1:]:
                rep(fa[1] <= fb[0] or fb[1] <= fa[0] or fa[3] <= fb[2] or fb[3] <= fa[2], f'{t["key"]}: {a} / {b} ueberschneiden sich nicht')
        if t.get('fan'):
            fx, fy, fz = t['fan_pos']
            rep(fx + FAN['depth'] / 2 <= t['x1'] - WT and fz + FAN['size'] / 2 <= FAN['wall_top'],
                f'Luefter 40 x 40 x 10 in der Kammer, Mitte z {fz:.0f}, vor der Stirnwand {t["x1"] - WT - fx - FAN["depth"] / 2:.0f} mm frei')
    rep(OPEN_Y_OUT < STUD['y'] - STUD['boss'] / 2, f'Bolzen bei y {STUD["y"]:.0f}: Mutter von oben erreichbar (nicht unter dem Flansch)')
    return ok, res


def layout_json(trays, solids):
    out = []
    for t in trays:
        bb = solids[t['key']].bounding_box()
        out.append(dict(key=t['key'], name=t['name'], x0=round(t['x0'], 1), x1=round(t['x1'], 1),
                        size=[round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)], stud=[round(v, 1) for v in t['stud']],
                        fan=[round(v, 1) for v in t['fan_pos']] if t.get('fan') else None,
                        parts=[dict(key=p['key'], name=p['name'], screw=p['screw'], note=p.get('note', ''), standoff=p['standoff'],
                                    top=round(top(p), 1)) for p in t['placed']],
                        free=[dict(name=f[0], x=round((t['body0'] + t['body1']) / 2 + f[1], 1), y=f[2]) for f in t['free']]))
    return dict(floor=FLOOR, gap=GAP, ft=FT, lid=LID_UNDER, ty=[TY0, TY1], trays=out)


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    for old in list(OUT.glob('platte-*')) + list(OUT.glob('huelle-*')):
        old.unlink()
    trays = layout()
    solids = {t['key']: build_tray(t) for t in trays}
    ok, res = checks(trays, solids)
    print('\n'.join(res))
    for t in trays:
        export_stl(solids[t['key']], str(OUT / f'wanne-{t["key"]}.stl'))
        export_step(solids[t['key']], str(OUT / f'wanne-{t["key"]}.step'))
        for p in t['placed']:
            env = envelope(p)
            export_stl(sum(env[1:], env[0]), str(OUT / f'huelle-{p["key"]}.stl'))
        if t.get('fan'):
            fx, fy, fz = t['fan_pos']
            export_stl(box(FAN['depth'], FAN['size'], FAN['size'], fx, fy, fz - FAN['size'] / 2), str(OUT / 'huelle-luefter.stl'))
            bf = baffle(t['baffle_x'])
            export_stl(bf, str(OUT / 'schott.stl'))
            export_step(bf, str(OUT / 'schott.step'))
    (OUT / 'layout.json').write_text(json.dumps(layout_json(trays, solids), indent=1, ensure_ascii=False))
    print('ALLE PRUEFUNGEN OK' if ok else 'PRUEFUNG FEHLGESCHLAGEN')
    raise SystemExit(0 if ok else 1)
