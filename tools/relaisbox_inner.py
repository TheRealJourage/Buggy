"""Relay box, control side: printable filler plate (2 segments, PETG) with mounts, plus envelope models.

Frame = viewer/relaisbox.html: x driving direction (+ front), y left (+), z up, origin = tub outer bottom centre, mm.
Control side channel (stainless 1.5, Vault Buggy/Relaisbox.md): y from the angle wall (-25) to the side wall (-213.5),
x between the end walls (+-248.5), floor top z = 1.5. The plate fills the channel (form fit, Plan User 2026-11-25),
optional M5 studs welded in by the user. All numbers that are not measured are marked in LAYOUT / PARTS below.

Run:  ~/.venvs/cad/bin/python -I tools/relaisbox_inner.py
Out:  viewer/downloads/relaisbox-innen/*.stl|*.step + layout.json (read by viewer/relaisbox.html)
"""
import json
import math
from pathlib import Path

from build123d import Box, Cylinder, Pos, Rot, export_step, export_stl, Polygon, extrude

OUT = Path(__file__).resolve().parent.parent / 'viewer' / 'downloads' / 'relaisbox-innen'

# --- tub (Vault Relaisbox.md, Maßblatt / Biegemuster; stainless result ~499.5 x 429.5 x 105.4) -------------
T_SHEET = 1.5
TUB_L, TUB_W, TUB_H = 500.0, 430.0, 105.4
FLANGE, WEB = 25.0, 50.0
WALL_LEG_FREE = 13.5            # angle wall hangs free above the floor top (relaisbox.html: wz0 - t)
NOTCH_X, NOTCH_W, NOTCH_H = (-150.0, 0.0, 150.0), 80.0, 40.0
RIVNUT_SHANK = 10.0             # hypothesis: M5 rivet nut body below flange / web
FLOOR = T_SHEET
CH_X = TUB_L / 2 - T_SHEET                      # 248.5
CH_Y_IN = -(WEB / 2)                            # angle wall face on the control side
CH_Y_OUT = -(TUB_W / 2 - T_SHEET)               # -213.5
OPEN_Y_OUT = -(TUB_W / 2 - FLANGE)              # -190, flange edge
UNDER_FLANGE = TUB_H - T_SHEET                  # flange underside above outer bottom
CLEAR_TOP = UNDER_FLANGE - FLOOR                # free height floor top -> flange underside

# --- plate -------------------------------------------------------------------------------------------------
CLR = 1.5                       # per side; measure the welded tub and adjust (weld distortion)
PT = 5.0                        # plate thickness (PETG)
CHAMF = 4.0                     # vertical corners (weld seam / relief hole) and bottom edges (bend radius)
PX0, PX1 = -CH_X + CLR, CH_X - CLR
PY0, PY1 = CH_Y_OUT + CLR, CH_Y_IN - CLR
SPLIT_X = 0.0                   # two segments, each < 310 x 290 print bed (user printer, 2026-11-25)
DOVE = dict(w0=16.0, w1=24.0, d=12.0, gap=0.25, y=(-75.0, -165.0))
STUD_D = 5.6                    # M5 stud clearance; studs = option, user welds them (2026-11-25)
STUDS = [(-210.0, -40.0), (-210.0, -185.0), (232.0, -40.0), (185.0, -185.0)]
TIE = dict(l=4.5, w=2.0, pitch=10.0, groove_w=5.0, groove_d=2.0)  # slot pair + groove underneath, ties up to 3.6 x 1.2 mm

# --- parts on the plate (envelopes; source in each entry) --------------------------------------------------
# Sources: .research-relaisbox-mech.md (Speeduino v0.4.3d .kicad_pcb, Mega 2560 .brd, UM1724) and the 600 dpi scan
# Vault Buggy/Dokumente/Scans/2026-11-21-platinen-nucleo-heck-600dpi.jpg (bottom view, mirrored here, +-2 mm).
# u/v = part frame (mm, origin = part reference), rot = angle of u in the box frame. env = (u0, u1, v0, v1, z0, z1)
# above the standoff top. Heights marked H? are hypotheses.
SHIELD = 100.0
MEGA_HOLES = [(13.47, 31.74), (14.74, 80.00), (65.54, 36.82), (65.54, 64.76), (89.67, 80.00), (96.02, 31.74)]
CN7_C, CN7_HOLE = (-26.5, -18.2), (27.45, 37.95)   # scan: board 59.7 x 80, holes ~D2 at 54.9 x 75.9
PARTS = {
    'speeduino': dict(
        name='Speeduino v0.4.3d auf Arduino Mega 2560 (Plan User: Richtung Heck)', x=-185.0, y=-111.0, rot=-90,
        holes=[(hx - 50, hy - 50) for hx, hy in MEGA_HOLES], boss_d=7.0, pilot=2.6, standoff=6.0,
        screw='6 x M3 x 10 Kunststoffschraube (Mega-Loecher D3.2, .brd)',
        env=[(-50.53, 51.07, -20.8, 32.54, 0, 1.6),            # Mega PCB (shield frame - 50)
             (-56.84, -41.09, 11.4, 23.2, 1.6, 12.6),          # USB-B, height H? 11
             (-50.0, 50.0, -50.0, 50.0, 12.6, 14.2),           # shield PCB, gap Mega -> shield H? 11
             (-50.0, 50.0, -50.0, 50.0, 14.2, 39.0)],          # parts + IDC plug + ribbon bend, H? 25
        note='IDC J4 und USB-B an der Kante u-, zeigt zur Winkelwand (Kabel entlang der Wand, USB von oben erreichbar)'),
    'nucleo': dict(
        name='Nucleo-F446RE-Stapel (CN7-Platine 6 x 8, CN10-Streifen, Nucleo 70 x 82.5)', x=52.0, y=-122.0, rot=90,
        holes=[(CN7_C[0] + sx * CN7_HOLE[0], CN7_C[1] + sy * CN7_HOLE[1]) for sx in (-1, 1) for sy in (-1, 1)],
        boss_d=6.0, pilot=1.7, standoff=20.0, screw='4 x M2 x 8 (Lochrasterbohrung ~D2 aus dem Scan)',
        env=[(CN7_C[0] - 30, CN7_C[0] + 30, CN7_C[1] - 40, CN7_C[1] + 40, 0, 1.6),
             (-61.0, -56.5, -25.0, 5.0, 0, 8.0),                # JST J1/J3 at the CN7 edge (scan)
             (22.5, 39.5, -39.5, 11.5, 0, 12.0),                # CN10 strip, parts H?
             (CN7_C[0] - 30, -35.0, CN7_C[1] - 40, CN7_C[1] - 15, 1.6, 21.6),  # standing modules (CAN, level shifter) H?
             (-35.0, 35.0, -41.25, 41.25, 10.9, 12.5),          # Nucleo PCB, 9.3 mm above CN7 board (User 2026-11-20)
             (-35.0, 35.0, -41.25, 41.25, 12.5, 23.5),          # headers / parts on top H? 11
             (4.0, 12.0, 41.25, 72.0, 10.9, 19.0)],             # Mini-USB plug + cable bend, ST-LINK end (v+)
        note='Kabel der CN7-Platine gehen nach unten -> 20 mm Abstand; ST-LINK/USB zeigt nach hinten in den freien Bereich'),
    'uln': dict(
        name='ULN2003-Treiberplatine 3 Chips (gebaut 2026-11-07, ca. 65 x 30 x 10; Loecher unbekannt)', x=-50.0, y=-45.0, rot=0,
        holes=[], boss_d=0, pilot=0, standoff=3.0, screw='2 Kabelbinder quer ueber die Platinenenden',
        edges=[(0, 17.0, 69.0, 2.0, 8.0), (0, -17.0, 69.0, 2.0, 8.0), (-34.5, 0, 2.0, 36.0, 8.0), (34.5, 0, 2.0, 36.0, 8.0),
               (0, 8.0, 60.0, 2.0, 3.0), (0, -8.0, 60.0, 2.0, 3.0)],
        ties=[(-28.0, 0, 'y'), (28.0, 0, 'y')],
        env=[(-32.5, 32.5, -15.0, 15.0, 0, 11.0)],
        note='am mittleren Wandausschnitt (x=0): kurze Buendel A/B/C zum Relaistraeger'),
    'kleinrelais': dict(
        name='Kleinrelais-Platine Parkmodus + Servo X1/7 (noch nicht gebaut; Flaeche 60 x 40 freigehalten)', x=155.0, y=-150.0,
        rot=0, holes=[(-26, -16), (26, -16), (-26, 16), (26, 16)], boss_d=6.0, pilot=2.6, standoff=6.0,
        screw='4 x M3 (Lochraster mit D3-Loechern, Annahme)', env=[(-30, 30, -20, 20, 0, 20.0)], note='Vorschlag'),
    'dioden': dict(
        name='Bremslicht-Dioden-ODER (Klemmleiste, festgelegt 2026-10-24)', x=155.0, y=-60.0, rot=0,
        holes=[(-18, 0), (18, 0)], boss_d=7.0, pilot=2.6, standoff=4.0, screw='2 x M3', env=[(-22, 22, -9, 9, 0, 16.0)],
        note='Vorschlag'),
    'masse': dict(
        name='Zentraler Massepunkt (festgelegt 2026-11-06): Schiene/Bolzen auf 2 Domen, Ausfuehrung offen', x=150.0, y=-36.0,
        rot=0, holes=[(-20, 0), (20, 0)], boss_d=9.0, pilot=4.0, standoff=8.0, screw='2 x M4 Einschmelzmutter (Loch D4)',
        env=[(-28, 28, -6, 6, 0, 14.0)], note='am vorderen Wandausschnitt x=150, von beiden Seiten erreichbar'),
}
FREE_ZONES = [  # kept free, cable-tie grid only
    dict(name='ZL180 (45 x 45 x 45) - in der Box oder aussen: offen (User 2026-11-25)', x0=195, x1=245, y0=-205, y1=-140),
    dict(name='Kleiner 5-V-Wandler XW1224 2 A (Masse nicht gemessen)', x0=195, x1=245, y0=-125, y1=-55),
    dict(name='Platz Umluftluefter 40 mm (nur falls Messung > 50 C am ULN)', x0=-115, x1=-85, y0=-70, y1=-30),
]
WALL_TIES_X = [-235, -175, -115, 20, 60, 100, 190]   # tie slots along the angle wall (y = -33)


def box(w, d, h, x, y, z):
    return Pos(x, y, z + h / 2) * Box(w, d, h)


def cyl(dia, h, x, y, z):
    return Pos(x, y, z + h / 2) * Cylinder(dia / 2, h)


def outline(x0, x1, y0, y1, c):
    return Polygon((x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c), (x1 - c, y1), (x0 + c, y1),
                   (x0, y1 - c), (x0, y0 + c), align=None)


def segment(x0, x1, male_right):
    """Plate segment from x0 to x1; the dovetail sits on the split edge (tail on the rear segment)."""
    cl, cr = (CHAMF if x0 <= PX0 + 1e-6 else 0.0), (CHAMF if x1 >= PX1 - 1e-6 else 0.0)
    pts = [(x0 + cl, PY0), (x1 - cr, PY0), (x1, PY0 + cr), (x1, PY1 - cr), (x1 - cr, PY1), (x0 + cl, PY1),
           (x0, PY1 - cl), (x0, PY0 + cl)]
    seg = extrude(Polygon(*pts, align=None), PT)
    d = DOVE
    for yc in d['y']:
        tail = Polygon((SPLIT_X, yc - d['w0'] / 2), (SPLIT_X + d['d'], yc - d['w1'] / 2),
                       (SPLIT_X + d['d'], yc + d['w1'] / 2), (SPLIT_X, yc + d['w0'] / 2), align=None)
        if male_right:
            seg += extrude(tail, PT)
        else:
            sock = Polygon((SPLIT_X - 0.01, yc - d['w0'] / 2 - d['gap']), (SPLIT_X + d['d'] + d['gap'], yc - d['w1'] / 2 - d['gap']),
                           (SPLIT_X + d['d'] + d['gap'], yc + d['w1'] / 2 + d['gap']), (SPLIT_X - 0.01, yc + d['w0'] / 2 + d['gap']), align=None)
            seg -= extrude(sock, PT)
    return seg


def tie_slots(x, y, along_x=True):
    """Pair of slots for a cable tie through the plate; ties run under the plate between the slots."""
    o = TIE['pitch'] / 2
    sx, sy = (TIE['w'], TIE['l']) if along_x else (TIE['l'], TIE['w'])
    pts = [(x - o, y), (x + o, y)] if along_x else [(x, y - o), (x, y + o)]
    groove = box(TIE['pitch'] + TIE['w'], TIE['groove_w'], TIE['groove_d'] + 1, x, y, -1) if along_x else \
        box(TIE['groove_w'], TIE['pitch'] + TIE['w'], TIE['groove_d'] + 1, x, y, -1)   # tie passes under the plate
    return [box(sx, sy, PT + 2, px, py, -1) for px, py in pts] + [groove]


def mount(part):
    """Standoffs (+ pilot holes) and keep-out pocket for one part; positions in box frame."""
    add, cut = [], []
    for hx, hy in part['holes']:
        x, y = to_box(part, hx, hy)
        add.append(cyl(part['boss_d'], part['standoff'], x, y, PT))
        cut.append(cyl(part['pilot'], part['standoff'] + PT, x, y, 1.2))  # 1.2 mm closed floor under the plate
    for e in part.get('edges', []):                                      # edge guides for boards without holes
        x, y = to_box(part, e[0], e[1])
        w, d = (e[2], e[3]) if part['rot'] in (0, 180) else (e[3], e[2])
        add.append(box(w, d, e[4], x, y, PT))
    for t in part.get('ties', []):
        x, y = to_box(part, t[0], t[1])
        cut += tie_slots(x, y, (t[2] == 'x') == (part['rot'] in (0, 180)))
    return add, cut


def to_box(part, u, v):
    a = math.radians(part['rot'])
    return (part['x'] + u * math.cos(a) - v * math.sin(a), part['y'] + u * math.sin(a) + v * math.cos(a))


def envelope(part):
    """Envelope solids of the part itself (not printed), in the box frame, standing on its standoffs."""
    z = FLOOR + PT + part['standoff']
    out = []
    for u0, u1, v0, v1, z0, z1 in part['env']:
        (xa, ya), (xb, yb) = to_box(part, u0, v0), to_box(part, u1, v1)
        out.append(box(abs(xb - xa), abs(yb - ya), z1 - z0, (xa + xb) / 2, (ya + yb) / 2, z + z0))
    return out


def footprint(part):
    """Axis-aligned footprint (x0, x1, y0, y1) of all envelope boxes in the box frame."""
    xs, ys = [], []
    for u0, u1, v0, v1, *_ in part['env']:
        for u, v in ((u0, v0), (u1, v1)):
            x, y = to_box(part, u, v)
            xs.append(x), ys.append(y)
    return min(xs), max(xs), min(ys), max(ys)


def top(part):
    return FLOOR + PT + part['standoff'] + max(e[5] for e in part['env'])



def build():
    segs = {'A': segment(PX0, SPLIT_X, True), 'B': segment(SPLIT_X, PX1, False)}
    adds, cuts = [], []
    for part in PARTS.values():
        a, c = mount(part)
        adds += a
        cuts += c
    for x, y in STUDS:
        cuts.append(cyl(STUD_D, PT + 2, x, y, -1))
    for x in WALL_TIES_X:
        cuts += tie_slots(x, -33.0, True)
    for z in FREE_ZONES:
        for x in (z['x0'] + 8, z['x1'] - 8):
            for y in (z['y0'] + 8, z['y1'] - 8):
                cuts += tie_slots(x, y, False)
    for k, seg in segs.items():
        lo, hi = (PX0 - 1, SPLIT_X) if k == 'A' else (SPLIT_X, PX1 + 1)
        for a in adds:
            c = a.center()
            if lo <= c.X <= hi:
                seg += a
        for c_ in cuts:
            seg -= c_
        segs[k] = seg
    return segs


# --- checks -----------------------------------------------------------------------------------------------
def checks(segs):
    res, ok = [], True

    def rep(flag, text):
        nonlocal ok
        ok &= flag
        res.append(('OK  ' if flag else 'FAIL') + ' ' + text)

    for k, seg in segs.items():
        bb = seg.bounding_box()
        rep(bb.size.X <= 300 and bb.size.Y <= 280, f'Segment {k}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm passt aufs Bett 310 x 290 (10 mm Rand)')
    lid = TUB_H + 3.0                                   # lid underside with gasket squeezed to 3
    for key, part in PARTS.items():
        x0, x1, y0, y1 = footprint(part)
        t = top(part)
        inside = PX0 <= x0 and x1 <= PX1 and PY0 <= y0 and y1 <= CH_Y_IN
        rep(inside, f'{key}: Grundriss x {x0:.0f}..{x1:.0f}, y {y0:.0f}..{y1:.0f} liegt im Kanal')
        under = y0 < OPEN_Y_OUT
        limit = UNDER_FLANGE - RIVNUT_SHANK if under else lid
        rep(t <= limit, f'{key}: Oberkante {t:.1f} mm, frei bis {"Flansch/Einnietmutter" if under else "Deckel"} {limit - t:.1f} mm')
    keys = list(PARTS)
    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            ax0, ax1, ay0, ay1 = footprint(PARTS[a])
            bx0, bx1, by0, by1 = footprint(PARTS[b])
            rep(ax1 <= bx0 or bx1 <= ax0 or ay1 <= by0 or by1 <= ay0, f'{a} / {b}: Grundrisse ueberschneiden sich nicht')
    for x, y in STUDS:
        hit = [k for k, p in PARTS.items() if (lambda f: f[0] - 6 < x < f[1] + 6 and f[2] - 6 < y < f[3] + 6)(footprint(p))]
        rep(not hit and y > OPEN_Y_OUT, f'Bolzen ({x:.0f}, {y:.0f}): frei von Teilen {hit or ""}, Mutter von oben erreichbar (nicht unter dem Flansch)')
    rep(insertion_ok(), f'Einbau je Segment (Winkel {getattr(insertion_ok, "angle", "-")} Grad): schraeg einsetzen, Aussenkante unter den Flansch schieben, Innenkante absenken (2D-Sweep)')
    return ok, res


def insertion_ok():
    """2D sweep in the y-z plane. Plate held at angle th, lower outer corner enters the opening, slides out under
    the flange to the side wall, then rotates down to the floor. Printed features only (boards go in afterwards)."""
    W = PY1 - PY0
    feats = [(0.0, 0.0), (0.0, PT), (W, PT), (W, 0.0)]       # (r from outer edge, height above plate bottom)
    for part in PARTS.values():
        for hx, hy in part['holes']:
            _, y = to_box(part, hx, hy)
            feats.append((y - PY0, PT + part['standoff']))
    obst_y, obst_z = OPEN_Y_OUT, UNDER_FLANGE - RIVNUT_SHANK

    def clear(th, piv_y):
        piv_y = max(piv_y, CH_Y_OUT + PT * math.sin(th) + 0.1)   # tilted plate: top outer corner touches the wall first
        for r, h in feats:
            y = piv_y + r * math.cos(th) - h * math.sin(th)
            z = FLOOR + r * math.sin(th) + h * math.cos(th)
            if y > CH_Y_IN or y < CH_Y_OUT - 1e-6:
                return False
            if y < obst_y and z > obst_z:
                return False
        return True

    for deg in range(80, 20, -1):                     # find a usable insertion angle
        th = math.radians(deg)
        slide = all(clear(th, OPEN_Y_OUT - s * (OPEN_Y_OUT - PY0) / 20) for s in range(21))
        rotate = all(clear(math.radians(d), PY0) for d in range(deg, -1, -1))
        if slide and rotate:
            insertion_ok.angle = deg
            return True
    return False


def layout_json(segs):
    parts = []
    for key, part in PARTS.items():
        x0, x1, y0, y1 = footprint(part)
        parts.append(dict(key=key, name=part['name'], screw=part['screw'], note=part.get('note', ''), standoff=part['standoff'],
                          x0=x0, x1=x1, y0=y0, y1=y1, top=round(top(part), 1)))
    return dict(floor=FLOOR, plate=PT, clr=CLR, split=SPLIT_X, studs=STUDS, free=FREE_ZONES, parts=parts,
                segments={k: dict(size=[round(v, 1) for v in (s.bounding_box().size.X, s.bounding_box().size.Y, s.bounding_box().size.Z)])
                          for k, s in segs.items()})


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    segs = build()
    ok, res = checks(segs)
    print('\n'.join(res))
    for k, seg in segs.items():
        export_stl(seg, str(OUT / f'platte-{k}.stl'))
        export_step(seg, str(OUT / f'platte-{k}.step'))
        # print orientation = as modelled (plate bottom on the bed, standoffs up)
    for key, part in PARTS.items():
        env = envelope(part)
        export_stl(sum(env[1:], env[0]), str(OUT / f'huelle-{key}.stl'))
    (OUT / 'layout.json').write_text(json.dumps(layout_json(segs), indent=1, ensure_ascii=False))
    print('ALLE PRUEFUNGEN OK' if ok else 'PRUEFUNG FEHLGESCHLAGEN')
    raise SystemExit(0 if ok else 1)
