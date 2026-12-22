"""Relay box, control side: printable PETG trays ("Wannen") that fill the channel, with an air gap underneath.

Frame = viewer/relaisbox.html: x driving direction (+ front), y left (+), z up, origin = tub outer bottom centre, mm.
Control side channel as built (measured by the user 2026-12-22, Vault Buggy/Relaisbox.md "Ist-Maße Stahlbox"): sheet 2.1,
centre is a T (web 55 on top, wall below), opening 160 between flange edge (-187.5) and web edge (-27.5), mid wall face
about -3 at the floor, side wall -210, x between the end walls (+-246.9), floor top z = 2.1, 106 to the flange underside.

Concept (User 2026-11-25: trays fill the channel, no heat sinks, but an air gap):
- Trays stand in a row between the end walls and lock each other lengthwise. Width <= opening (160) - 3, so each tray
  drops in vertically, then slides about 24 mm under the web against the mid wall (foam). Two bolts (Riegel, A2, User
  2026-12-22) under the tray floor are then pushed out to the side wall and clamped with one M3 screw each from above;
  the strip along the side wall stays open as the cold down-draft.
- Each tray stands on runners (air gap GAP) so air circulates: up at the parts, along under the lid, down at the rear
  end and along the cold outer wall, forward through the gap, up through the fan chamber at the front.
- Hold-down: one M5 stud per tray, welded in by the user (option offered 2026-11-25); slot in the tray allows +-SLOT.
- Expansion: the universal tray U fills whatever length is left (nut grid); a new part = a new tray, U gets shorter.

Run:  ~/.venvs/cad/bin/python -I tools/relaisbox_inner.py
Out:  viewer/downloads/relaisbox-innen/*.stl|*.step + layout.json (read by viewer/relaisbox.html)
"""
import json
import math
import sys
from pathlib import Path

from build123d import Axis, Box, Cone, Cylinder, Plane, Pos, export_step, export_stl, Polygon, extrude

OUT = Path(__file__).resolve().parent.parent / 'viewer' / 'downloads' / 'relaisbox-innen'

# --- tub (Vault Relaisbox.md, Maßblatt / Biegemuster; stainless result ~499.5 x 429.5 x 105.4) -------------
T_SHEET = 2.1                   # measured 2026-12-22 (plan 1.5)
TUB_L = 498.0                   # outside length, measured 2026-12-22
FLANGE, WEB, OPEN_W = 22.5, 55.0, 160.0   # as built 2026-12-22: T centre piece, opening 160 on both sides
CTRL_W = 207.0                  # control side at the floor, side wall -> mid wall, measured 2026-12-22
H_IN = 106.0                    # floor -> flange underside at the edges (middle ~115, floor bulges down), 2026-12-22
NOTCH_X = (-150.0, 0.0, 150.0)  # cable notches 80 x 40 at the bottom of the angle wall
NOTCH_CUT = 70.0                # cut in the tray's inner wall at each notch (was 60; ULN plugs need 62 at x = 0)
RIVNUT_SHANK = 10.0             # hypothesis: M5 rivet nut body below flange / web
FLOOR = T_SHEET
CH_X = TUB_L / 2 - T_SHEET                      # 246.9
OPEN_Y_IN = -(WEB / 2)                          # -27.5, web edge
OPEN_Y_OUT = OPEN_Y_IN - OPEN_W                 # -187.5, flange edge
CH_Y_OUT = OPEN_Y_OUT - FLANGE                  # -210, side wall face
CH_Y_IN = CH_Y_OUT + CTRL_W                     # -3, mid wall face at the floor (wall not exactly centred, User 2026-12-22)
UNDER_FLANGE = T_SHEET + H_IN                  # 108.1 (z of the flange / web underside)
TUB_H = UNDER_FLANGE + T_SHEET
LID_UNDER = TUB_H + 3.0                         # lid underside, gasket squeezed to 3

# --- trays -------------------------------------------------------------------------------------------------
# User 2026-12-22: parts sit firmly on the tray (screws/clips), the tray itself sits loosely in the box and is
# clamped by foam rubber (Moosgummi) glued to its edges -> gaps sized for foam, not for a press fit.
FOAM = dict(t=3.0, gap=2.0)     # foam thickness / gap it fills (squeezed 3 -> 2); thickness = Vorschlag Claude
CLR_END = FOAM['gap']           # row ends to the end walls (foam)
CLR_JOINT = 0.5                 # between trays
TY1 = CH_Y_IN - FOAM['gap']     # inner edge: foam against the mid wall (tray slid under the web)
TY0 = TY1 - (OPEN_W - 3.0)      # 157 wide: drops vertically through the 160 opening
YS = TY1 - (-27.0)              # shift of all part / feature y values against the plan layout (inner edge was -27)
SLIDE = TY1 - (OPEN_Y_IN - 1.5)  # tray drops in 1.5 from the web edge, then slides this far under the web
# bolts (Riegel, option A2, User 2026-12-22) as quarter-turn levers under the tray floor, in the air gap. Pivot = one M3
# screw from above in a fixed hole right inside the tray's outer wall (only there it is not under a module); nut captive
# in the lever (pocket on top). The lever goes in AFTER the tray (2026-12-22, so the floor edge keeps its runner for
# printing): laid on the box floor through the open strip along the side wall, round head pushed under the tray edge
# below the screw hole, screw in loosely, swing the lever out against the side wall (foam on the tip) by hand, tighten.
# Under the tray only the head and the arm root need room (from LEVER_START degrees on). Sizes = Vorschlag Claude,
# clamp by friction = Hypothese.
NOSE = dict(w=11.0, inset=15.0)  # lever width (name kept for the viewer)
RIEGEL = dict(h=7.0, screw=3.4, nut_af=5.5, nut_h=2.4, scr_in=3.5, back=6.0, access=3.5, start=30.0, pocket=(8.0, 22.0))   # access = radius kept free above the screw (Allen key, head O 5.5)
NUTS = {'M2': dict(d=2.4, af=4.0, h=1.6, boss=7.0), 'M3': dict(d=3.4, af=5.5, h=2.4, boss=9.0)}
NUT_CEIL = 2.5                  # boss material between nut slot and PCB
PIN_KEEP = dict(r=1.4, h=2.5)   # relief in a boss top around a through-hole pin of the board above (pin + solder, Hypothese)
SCREWS = (6, 8, 10, 12, 16, 20, 25)
# User 2026-12-22: the Speeduino stays on the Mega. The Mega only sits on printed pegs in its 6 holes (not screwed);
# the Speeduino shield is screwed at its own holes. Peg diameter vs. hole 3.2 = Hypothese, check on the probe.
PEG = dict(d=2.8, h=2.6, chamfer=0.6)
SHIELD_STACK = 12.5             # Mega PCB bottom -> shield PCB bottom, measured by the user 2026-12-22
# Shield screw points = component tab holes from v0.4.3d.kicad_pcb (shield frame), free towards the tray (User 2026-12-22,
# marked on the scan): Q2 TO-220 tab, MAP sensor U5 right lug, regulator U8 tab. Q4 (1 mm from the Mega edge) and the
# left MAP lug (above the Mega USB-B) are blocked. Screw goes through the part's tab + PCB into a nut in the post.
SHIELD_HOLES = [dict(name='Q2', u=6.34, v=6.80, d=3.5), dict(name='MAP rechts', u=3.00, v=87.98, d=4.1, boss=8.0),
                dict(name='U8', u=52.16, v=90.26, d=3.5)]
SHIELD_LUG = 1.3                # TO-220 tab / MAP lug under the screw head, Hypothese
SHIELD_SCREW = dict(pilot=2.5, bite=6.0, depth=12.0)  # 3-mm screw into PETG: pilot 2.5, >= 6 mm thread (Kenntnisstand)
MEGA_OUT = (-0.53, 101.07, 29.19, 82.53)   # Mega outline in the shield frame (.research-relaisbox-mech.md 1.3)
MEGA_JACKS = [(-6.84, 8.91, 61.40, 73.20), (-2.30, 11.18, 32.50, 41.49)]  # USB-B, DC jack (shield frame)
GAP = 8.0                       # air gap under the trays (runners)
FT = 4.0                        # tray floor (4 mm: room for M3 nut traps)
WT = 2.4                        # wall thickness (6 perimeters at 0.4)
WH = 12.0                       # wall height above the tray floor
RUNNER_W = 3.0
CHAMF = 4.0                     # corners towards the end walls (weld seam, relief hole)
STUD = dict(enabled=False, y=-176.0 + YS, d=5.6, slot=10.0, boss=12.0, boss_h=4.0)   # M5 stud, welded by the user (option)
NUT_GRID = dict(pitch=20.0, hole=3.4, hex=6.4, depth=2.5)          # M3 nut trap underneath (6.4 across corners ~ 5.5 AF)
FAN = dict(size=40.0, depth=10.0, hole=38.0, pitch=32.0, screw=3.4, chamber=30.0, wall_top=96.0)
FLOOR_Z = FLOOR + GAP           # tray floor underside
MOUNT_Z = FLOOR + GAP + FT      # tray floor top

# --- parts (sources: .research-relaisbox-mech.md, scan 2026-11-21, Vault Relaisbox.md) -------------------------
# u/v = part frame, rot = angle of u in the box frame, env = (u0, u1, v0, v1, z0, z1) above the standoff top.
MEGA_HOLES = [(13.47, 31.74), (14.74, 80.00), (65.54, 36.82), (65.54, 64.76), (89.67, 80.00), (96.02, 31.74)]
# Mega header pins next to holes (Mega frame -> shield frame x - 0.5, y + 29.2): SCL (18.796, 50.8) primary in
# .research-relaisbox-mech.md; D21 (86.36, 50.8) and A6 (66.04, 2.54) from the standard header pitch = Hypothese
MEGA_PINS = [(18.796 - 0.5, 50.8 + 29.2), (86.36 - 0.5, 50.8 + 29.2), (66.04 - 0.5, 2.54 + 29.2)]
CN7_C = (-26.5, -18.2)
CN7_HOLE = (27.5, 37.6)         # 6 x 8 perfboard corner holes 55.0 x 75.2, D2.9 unplated (blank board in scan 2026-11-21)
# Nucleo-64 MB1136: frame u = x - 35, v = y - 41.25 (UM1724); 3 holes at the Arduino-Uno pattern, confirmed by the KiCad
# template STM32_Nucleo-64_Morpho (MountingHole 3.2 = template choice, ST gives no diameter -> Hypothese). Only the hole
# in the lower tab is free towards the tray (upper left sits above the CN7 board, upper right next to the CN10 strip).
NUCLEO_OUT = (-35.0, 35.0, -41.25, 41.25)
NUCLEO_STACK = 10.9             # CN7 board bottom -> Nucleo bottom = 9.3 free height (User 2026-11-20) + 1.6 PCB
SCREW25 = dict(d=2.5, pilot=2.0, boss=6.0, bite=5.0)   # 2.5 mm screw into PETG, pilot = Kenntnisstand
# ULN board: no holes (User 2026-12-22) -> snap-in holder. Measured by the user 2026-12-22: 62.4 long, 29.4..28.8 wide
# (cut askew), 34.0..33.8 with the white JST plugs. Plugs are right-angled, opening sideways, on the long side towards the
# angle wall (+v); that side stays free. Clamp left/right at the short ends inside the 12-mm strip measured from the
# other long side (resistor half, -v). 3.9 mm free at the corner of the plug side next to the white COM wire (+u end).
# Frame u along the board (+u = chip B end), v across (+v = plug side). Under-board gap = Hypothese.
ULN = dict(l=62.4, w=29.4, w_min=28.8, t=1.6, under=4.0, clr=0.3, plug_out=4.6, plug_in=5.2, plug_h=6.0,
           band=12.0, corner=3.9, edge=1.8, slot_clr=0.2)   # edge: board edge swollen to 1.8 (User 2026-12-22, probe print)
CLIP = dict(arm=1.6, lip=0.8, w=10.0, shelf=0.8)  # snap hooks: arm, lip overhang, width; shelf under the edges (Hypothese PETG)
# chips on the built board (centre u, from the plug-free 3.9 mm at the B end: JST B housing ends 3.9 mm before the
# board end, XH housing = pins + 2 x 2.45). Chip v and heights = Hypothese.
ULN_CHIPS = {'C': -19.6, 'A': 0.72, 'B': 21.04}
ULN_CHIP_V = 3.0
# Relay socket from the sister project relais-box (User 2026-12-22: "nutze das"): same parameters, read from its
# cad/params.py (pure dataclasses). Its pin pattern is ASSUMED there and differs from the TE VF4 Mini-ISO drawing by
# 1-2 mm (Vault Relaisbox.md) -> test with socket print + one Hella relay first.
RELAIS_BOX_CAD = Path('/srv/data/projects/relais-box/cad')
sys.path.insert(0, str(RELAIS_BOX_CAD))
import params as rb   # noqa: E402  (relais-box)
sys.path.pop(0)
_ro = rb.RELAY.body_x / 2 + rb.RELAY.wall
SOCK2 = dict(u1=_ro, v1=2 * _ro, h=rb.RELAY.height, wall=rb.RELAY.wall, ear=10.0, ear_t=4.0, lift=16.0, relay_h=30.0)
SOCK2['hole_u'] = _ro + SOCK2['ear'] / 2
SOCK2['hole_v'] = _ro
PARTS = {
    'speeduino': dict(
        name='Speeduino v0.4.3d auf Arduino Mega 2560 (Plan User: Richtung Heck)', rot=-90,
        holes=[(hx - 50, hy - 50) for hx, hy in MEGA_HOLES], peg=True, pcb=1.6, standoff=6.0,
        shield=[dict(h, u=h['u'] - 50, v=h['v'] - 50) for h in SHIELD_HOLES],
        pins=[(px - 50, py - 50) for px, py in MEGA_PINS], stack=SHIELD_STACK, lug=SHIELD_LUG,
        upper=dict(SHIELD_SCREW, d=3.0),
        lower_rects=[(b[0] - 50, b[1] - 50, b[2] - 50, b[3] - 50) for b in (MEGA_OUT, *MEGA_JACKS)],
        screw='Mega auf 6 gedruckte Stifte gesteckt (nicht geschraubt, Speeduino bleibt drauf); Speeduino an seinen eigenen Loechern geschraubt (Lage noch offen)',
        env=[(-50.53, 51.07, -20.8, 32.54, 0, 1.6), (-56.84, -41.09, 11.4, 23.2, 1.6, 12.5),
             (-50.0, 50.0, -50.0, 50.0, 12.5, 14.1), (-50.0, 50.0, -50.0, 50.0, 14.1, 38.9)],
        fence=dict(t=2.4, clr=0.5, shelf=1.5, above=2.0),
        vent=True, note='IDC J4 + USB-B zur Winkelwand; seit 2026-12-22 27 mm Richtung Aussenwand (Platz fuer USB-Stecker + Bogen), Seitenwaende mit Kante an 3 Seiten'),
    'nucleo': dict(
        name='Nucleo-F446RE-Stapel (CN7-Platine 6 x 8, CN10-Streifen, Nucleo 70 x 82.5)', rot=90,
        holes=[(CN7_C[0] + sx * CN7_HOLE[0], CN7_C[1] + sy * CN7_HOLE[1]) for sx in (-1, 1) for sy in (-1, 1)],
        screw25=SCREW25, peg_d=2.5, pcb=1.6, standoff=20.0,
        shield=[dict(name='Nucleo-Lappen', u=8.89, v=-38.75, d=3.2, boss=7.0)], stack=NUCLEO_STACK,
        upper=dict(d=3.0, pilot=2.5, bite=6.0, depth=10.0), lug=0.0,
        lower_rects=[(CN7_C[0] - 30, CN7_C[0] + 30, CN7_C[1] - 40, CN7_C[1] + 40), (22.5, 39.5, -39.5, 11.5)],
        screw='CN7-Platine: 2,5-mm-Schrauben ins Kernloch an den 3 Ecken neben dem Nucleo, Ecke unter dem Nucleo auf Stift; Nucleo am Lappenloch geschraubt',
        env=[(CN7_C[0] - 30, CN7_C[0] + 30, CN7_C[1] - 40, CN7_C[1] + 40, 0, 1.6), (-61.0, -56.5, -25.0, 5.0, 0, 8.0),
             (22.5, 39.5, -39.5, 11.5, 0, 12.0), (CN7_C[0] - 30, -35.0, CN7_C[1] - 40, CN7_C[1] - 15, 1.6, 21.6),
             (-35.0, 35.0, -41.25, 41.25, 10.9, 12.5), (-35.0, 35.0, -41.25, 41.25, 12.5, 23.5),
             (4.0, 12.0, 41.25, 72.0, 10.9, 19.0)],
        corners=dict(pts=[(-35.0, 41.25), (35.0, 41.25)], shelf=3.0, t=1.6, clr=0.4, above=1.5, post=7.0),
        # CN10 strip (22.5..39.5 x -39.5..11.5, same level as the CN7 board): wires soldered on top and led out sideways /
        # towards the tab end, underside only solder joints (User 2026-12-22) -> pad with foam pressing it up onto the pins
        pad=dict(rect=(23.5, 38.5, -38.5, 10.5), foam=3.0, squeeze=0.5, wall=2.0),
        vent=False, note='Kabel der CN7-Platine nach unten -> 20 mm Domen; USB (ST-LINK) zeigt nach hinten; Nucleo-Ecken oben auf 2 Eckstuetzen (User 2026-12-22)'),
    'uln': dict(
        name='ULN2003-Treiberplatine (gebaut, 62,4 x 29,4, gemessen 2026-12-22, keine Loecher)', rot=0,
        holes=[], standoff=ULN['under'], clip=ULN,
        screw='eingeklickt: 2 Rasthaken an den Stirnseiten im 12-mm-Streifen der Widerstandsseite, Ecke mit Lippe an der Steckerseite (3,9 mm frei), Leiste unter den Steckern (User 2026-12-22)',
        env=[(-31.2, 31.2, -14.7, 14.7, 0, 1.6), (-31.2, 31.2, -14.7, 14.7 - 5.2, 1.6, 10.1),
             (-31.2, 31.2, 14.7 - 5.2, 14.7 + 4.6, 1.6, 7.6)],
        vent=True, note='Stecker vor dem mittleren Wandausschnitt (x = 0), seitlich heraus durch die Winkelwand zum Relaistraeger'),
    'kleinrelais': dict(
        name='Doppelsockel Hilfsrelais Zuendschalter + Parkmodus-Relais (Hella 4RD wie am Traeger, Sockel aus relais-box)', rot=0,
        holes=[(su * SOCK2['hole_u'], sv * SOCK2['hole_v']) for su in (-1, 1) for sv in (-1, 1)], nut='M3',
        pcb=SOCK2['ear_t'], standoff=SOCK2['lift'],
        screw='4 x M3 durch die Laschen des gedruckten Doppelsockels (Flachsteckhuelsen 6,3 von unten eingerastet)',
        env=[(-SOCK2['hole_u'] - 5, SOCK2['hole_u'] + 5, -SOCK2['v1'], SOCK2['v1'], 0, SOCK2['ear_t']),
             (-SOCK2['u1'], SOCK2['u1'], -SOCK2['v1'], SOCK2['v1'], 0, SOCK2['h']),
             (-14.0, 14.0, -SOCK2['v1'] + SOCK2['wall'], SOCK2['v1'] - SOCK2['wall'], SOCK2['h'], SOCK2['h'] + SOCK2['relay_h'])],
        vent=False, note='Festgelegt User 2026-12-22: 2 Zusatzrelais in gedruckten Sockeln; Adern der Hueslen gehen unten in den Freiraum (Hoehe = Dom)'),
    'dioden': dict(
        name='Bremslicht-Dioden-ODER, Klemmleiste (festgelegt 2026-10-24)', rot=0,
        holes=[(-18, 0), (18, 0)], nut='M3', pcb=1.6, standoff=6.0, screw='M3',
        env=[(-22, 22, -9, 9, 0, 16.0)], vent=False, note='Vorschlag'),
    'masse': dict(
        name='Zentraler Massepunkt (festgelegt 2026-11-06), Schiene/Bolzen, Ausfuehrung offen', rot=0,
        holes=[(-20, 0), (20, 0)], boss_d=9.0, pilot=4.0, standoff=8.0, screw='2 x M4 Einschmelzmutter (Loch D4)',
        env=[(-28, 28, -6, 6, 0, 14.0)], vent=False, note='Vorschlag'),
}

PARTS['nucleo']['peg_idx'] = tuple(i for i, (u, v) in enumerate(PARTS['nucleo']['holes'])
                                   if NUCLEO_OUT[0] < u < NUCLEO_OUT[1] and NUCLEO_OUT[2] < v < NUCLEO_OUT[3])

# tray order from the rear; 'parts' = (part key, x offset from the tray centre, absolute y). U = filler (length None)
TRAYS = [
    dict(key='S', name='Wanne Speeduino', length=110.0, comb=12.0,
         parts=[('speeduino', 0.0, -120.0 + YS)], free=[], stud=False, nose_dx=(-25.0,)),   # one lever, clear of the shield side walls; -88 -> -131, no M5 stud (User 2026-12-22: room for the shielded USB cable)
    dict(key='N', name='Wanne Nucleo + ULN', length=161.0,   # 139 -> 161 (2026-12-22): ULN plugs in front of the notch at x = 0
         parts=[('nucleo', -4.0, -111.0 + YS), ('uln', 43.5, -46.5 + YS)], free=[], nose_dx=(-62.0, -3.0)),   # Nucleo 7 mm further from the ULN (2026-12-22, 9 cm wires; bolt screw needs the outer strip)
    dict(key='K', name='Wanne Kleinrelais / Dioden / Masse', length=69.0,
         parts=[('kleinrelais', 0.0, -100.0), ('dioden', 0.0, -62.0 + YS), ('masse', 0.0, -38.0 + YS)], free=[], nose_dx=(-16.0,)),
    dict(key='U', name='Universalwanne (fuellt den Rest, Mutterraster M3) + Luefterkammer vorn', length=None, fan=True, nose_dx=(-33.5, 25.5),
         parts=[], free=[('Kleiner 5-V-Wandler XW1224 (Masse nicht gemessen)', -25.0, -70.0 + YS, 50, 60),
                         ('Erweiterung', 0.0, -125.0 + YS, 100, 80)]),   # ZL180 -> load side (Plan User 2026-11-25)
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
        t['stud'] = (cx, STUD['y']) if t.get('stud', True) and STUD['enabled'] else None   # off since 2026-12-22 (slide 24 mm, slot would run under the modules)
        t['noses'] = (tuple(cx + d for d in t['nose_dx']) if t.get('nose_dx') else
                      (t['x0'] + NOSE['inset'], (t['body1'] if t.get('fan') else t['x1']) - NOSE['inset']))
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
    for a, b in ((x0 + WT, b0), (b1 + 3.0, x1 - WT)):   # +3: the fan wall stands on floor, not over the opening
        if b - a > 1:
            # floor stays along the outer wall over the lever band, so runner pieces and the lever stop hang on it
            for y0, y1 in ((riegel_geo()['y1'] + 4.0, -120.0 + YS), (-114.0 + YS, TY1 - WT)):
                cuts.append(box(b - a, y1 - y0, FT + 2, (a + b) / 2, (y0 + y1) / 2, FLOOR_Z - 1))
    # runners underneath, along x (air flows lengthwise)
    for y in (TY0 + 6, -140.0 + YS, -110.0 + YS, -80.0 + YS, -57.0 + YS, TY1 - 6):   # -110/-57: floor bridges <= 30 mm (2026-12-22)
        adds.append(box(x1 - x0 - 2 * CHAMF, RUNNER_W, GAP, (x0 + x1) / 2, y, FLOOR))
    # levers (Riegel) under the floor: fixed screw hole, runner cut only around the head and arm root (lever laid in
    # after the tray, swung out from RIEGEL['start'] degrees to 90; the rest of the arm lies outside the tray)
    r = riegel_geo()
    for nx in t['noses']:
        cuts.append(cyl(RIEGEL['screw'], FT + 2, nx, r['scr'], FLOOR_Z - 1))
        x_a, x_b = nx - RIEGEL['pocket'][0], nx + RIEGEL['pocket'][1]
        cuts.append(box(x_b - x_a, r['y1'] - TY0 + 2.0, GAP - 0.01, (x_a + x_b) / 2, (TY0 - 1 + r['y1'] + 1.0) / 2, FLOOR - 0.5))
    # cable notches: inner wall at each angle-wall notch inside the tray, both end walls in the middle
    for nx in NOTCH_X:
        if x0 + 15 < nx < x1 - 15:
            cuts.append(box(NOTCH_CUT, WT + 2, WH, nx, TY1 - WT / 2, MOUNT_Z + 2))
    for ex in (x0 + WT / 2, x1 - WT / 2):
        cuts.append(box(WT + 2, 50.0, WH, ex, -110.0 + YS, MOUNT_Z + 3))
    # stud slot + boss (nut on top); slot also runs SLIDE towards +y: the tray drops in further out, then slides in
    if t['stud']:
        sx, sy = t['stud']
        for yy in (sy, sy + SLIDE):
            adds.append(Pos(sx, yy, MOUNT_Z) * extrude(Polygon(*slot_pts(0, 0, STUD['boss'] / 2, STUD['slot']), align=None), STUD['boss_h']))
            cuts.append(Pos(sx, yy, FLOOR_Z - 1) * extrude(Polygon(*slot_pts(0, 0, STUD['d'] / 2, STUD['slot']), align=None), FT + STUD['boss_h'] + 2))
        adds.append(box(STUD['slot'] + STUD['boss'], SLIDE, STUD['boss_h'], sx, sy + SLIDE / 2, MOUNT_Z))
        cuts.append(box(STUD['slot'] + STUD['d'], SLIDE, FT + STUD['boss_h'] + 2, sx, sy + SLIDE / 2, FLOOR_Z - 1))
    # parts
    for p in t['placed']:
        a, c = bosses(p, MOUNT_Z)
        adds += a
        cuts += c
        if p.get('fence'):
            adds += fence(p, MOUNT_Z)
        if p.get('corners'):
            adds += corner_posts(p, MOUNT_Z)
        if p.get('pad'):
            adds += foam_pad(p, MOUNT_Z)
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


def boss_d(p):
    return NUTS[p['nut']]['boss'] if p.get('nut') else p.get('boss_d', 0)


def bosses(p, z0):
    """Standoffs for a board. Per hole: printed peg (board only plugged on), 2.5 mm screw into a pilot hole, nut slot
    (open towards the board centre, nut goes in before the board) or plain pilot. Relief around through-hole pins of the
    board above. Posts up to the upper board of a stack (Speeduino shield, Nucleo) with a pilot hole, no nut."""
    adds, cuts = [], []
    top = z0 + p['standoff']
    if p['holes']:
        cu = sum(h[0] for h in p['holes']) / len(p['holes'])
        cv = sum(h[1] for h in p['holes']) / len(p['holes'])
    for i, (hx, hy) in enumerate(p['holes']):
        x, y = to_box(p, hx, hy)
        if p.get('peg') or i in p.get('peg_idx', ()):
            d = p.get('peg_d', PEG['d'])
            adds.append(cyl(7.0, p['standoff'], x, y, z0))
            adds.append(cyl(d, PEG['h'] - PEG['chamfer'], x, y, top))
            adds.append(Pos(x, y, top + PEG['h'] - PEG['chamfer'] / 2) * Cone(d / 2, d / 2 - PEG['chamfer'], PEG['chamfer']))
        elif p.get('screw25'):
            sc = p['screw25']
            adds.append(cyl(sc['boss'], p['standoff'], x, y, z0))
            cuts.append(cyl(sc['pilot'], p['standoff'] + 1, x, y, top - p['standoff'] + 1))
        elif p.get('nut'):
            n = NUTS[p['nut']]
            adds.append(cyl(n['boss'], p['standoff'], x, y, z0))
            cuts.append(cyl(n['d'], p['standoff'] + 2, x, y, z0 - 1))
            mx, my = to_box(p, cu, cv)
            ang = math.degrees(math.atan2(my - y, mx - x))
            sh = n['h'] + 0.3
            slot = Box(n['boss'], n['af'] + 0.3, sh).rotate(Axis.Z, ang)
            r = n['boss'] / 2
            cuts.append(Pos(x + r * math.cos(math.radians(ang)), y + r * math.sin(math.radians(ang)),
                            top - NUT_CEIL - sh / 2) * slot)
            cuts.append(Pos(x, y, top - NUT_CEIL - sh) * extrude(hex_poly(n['af'] + 0.3), sh).rotate(Axis.Z, ang + 60))
        else:
            adds.append(cyl(p['boss_d'], p['standoff'], x, y, z0))
            cuts.append(cyl(p['pilot'], p['standoff'] + 2, x, y, z0 - 1.5))
    for u, v in p.get('pins', []):
        x, y = to_box(p, u, v)
        cuts.append(cyl(2 * PIN_KEEP['r'], PIN_KEEP['h'] + 1, x, y, top - PIN_KEEP['h']))
    for h in p.get('shield', []):
        st = top + p['stack']
        x, y = to_box(p, h['u'], h['v'])
        up = p['upper']
        adds.append(cyl(h.get('boss', NUTS['M3']['boss']), st - z0, x, y, z0))
        cuts.append(cyl(up['pilot'], up['depth'] + 1, x, y, st - up['depth']))
    if p.get('clip'):
        a, c = clip(p, z0)
        adds += a
        cuts += c
    return adds, cuts


def clip(p, z0):
    """Snap-in holder for the ULN board (no holes), User 2026-12-22. Plug side (+v) stays free above the board:
    - 2 snap hooks at the short ends, inside the 12-mm strip from the resistor side (-v), each with a shelf underneath,
    - rail along the resistor side: shelf under the edge + wall up to the board top (stop when plugs are pushed in),
    - ledge under the overhanging plugs, top flush with the board top (plugs rest on it, side stop for the board),
    - corner at the +u end of the plug side (3.9 mm free): post with a lip over the board edge,
    - corner at the -u end (JST C flush with the board end): rigid wall from the hook round the corner into the ledge,
      only up to the board top (User 2026-12-22), no lip."""
    b, c = p['clip'], CLIP
    l2, w2 = b['l'] / 2, b['w'] / 2
    zb = z0 + b['under']                   # board bottom
    zt = zb + b['t']                       # board top
    zs = zb + b['edge'] + b['slot_clr']     # lip underside: slot fits the swollen edge (User 2026-12-22)
    local = []
    vb = -w2 + b['band'] / 2               # hook centre in the clamp strip
    for su in (-1, 1):
        e = l2 + b['clr']
        pts = [(e, z0), (e + c['arm'], z0), (e + c['arm'], zs + 1.6), (e, zs + 1.6), (e - c['lip'], zs + 0.6),
               (e - c['lip'], zs), (e, zs), (e, zb), (e - c['shelf'] - b['clr'], zb), (e - c['shelf'] - b['clr'], z0)]
        if su < 0:
            pts = [(-a, zz) for a, zz in pts][::-1]
        local.append(Pos(0, vb, 0) * extrude(Plane.XZ * Polygon(*pts, align=None), amount=c['w'] / 2, both=True))
    # rail along the resistor side (-v), between the hooks
    ru = l2 - 2.0
    v_out = -w2 - b['clr'] - c['arm']
    local.append(box(2 * ru, c['arm'], zt - z0, 0, v_out + c['arm'] / 2, z0))
    local.append(box(2 * ru, c['shelf'] + b['clr'] + 0.01, b['under'], 0, -w2 - b['clr'] + (c['shelf'] + b['clr']) / 2, z0))
    # ledge under the plugs (+v), flush with the board top, 0.6 short of the plug front
    lw = b['plug_out'] - 0.6
    local.append(box(2 * l2, lw, zt - z0, 0, w2 + b['clr'] + lw / 2, z0))
    # corner at the +u end of the plug side: post outside the end, lip over the board edge (only within the 3.9 mm)
    cw = b['corner'] - 0.4
    e = l2 + b['clr']
    local.append(box(c['arm'], cw + b['clr'] + lw, zs + 1.6 - z0, e + c['arm'] / 2, w2 - cw + (cw + b['clr'] + lw) / 2, z0))
    local.append(box(c['lip'] + 0.01, cw, 1.0, e - c['lip'] / 2, w2 - cw / 2, zs))
    # corner at the -u end: wall 1 mm away from the hook (hook must still flex), round the corner to the ledge front
    v0, v1 = vb + c['w'] / 2 + 1.0, w2 + b['clr'] + lw
    local.append(box(c['arm'], v1 - v0, zt - z0, -e - c['arm'] / 2, (v0 + v1) / 2, z0))
    local.append(box(c['arm'] + b['clr'] + 0.01, lw, zt - z0, -e - (c['arm'] - b['clr']) / 2, w2 + b['clr'] + lw / 2, z0))
    x, y = p['x'], p['y']
    return [Pos(x, y, 0) * s.rotate(Axis.Z, p['rot']) for s in local], []


def uln_model(z0):
    """Built ULN board for the viewer, in the part frame (board bottom at z0): board, sockets + chips, JST housings,
    white COM wires. Positions from the measurements of 2026-12-22, heights = Hypothese."""
    b = ULN
    zb, zt = z0, z0 + b['t']
    board = box(b['l'], b['w'], b['t'], 0, 0, zb)
    chips = []
    for name, cu in ULN_CHIPS.items():
        chips.append(box(20.3, 10.1, 4.2, cu, ULN_CHIP_V, zt))
        chips.append(box(19.3, 6.4, 3.3, cu, ULN_CHIP_V, zt + 4.2))
    jst = []
    for name, cu in ULN_CHIPS.items():
        u0, u1 = cu - 8.89 - 2.45, cu + 3.81 + 2.45
        jst.append(box(u1 - u0, b['plug_in'] + b['plug_out'], b['plug_h'], (u0 + u1) / 2, b['w'] / 2 + (b['plug_out'] - b['plug_in']) / 2, zt))
    wires = []
    for cu in ULN_CHIPS.values():
        x9 = cu + 8.89
        wires.append(Pos(x9, b['w'] / 2 - 2, zt + 0.8) * Cylinder(0.8, 4.0).rotate(Axis.X, 90))
    return dict(board=board, chips=sum(chips[1:], chips[0]), jst=sum(jst[1:], jst[0]), wires=sum(wires[1:], wires[0]))


def fence(p, z0):
    """Side walls around the Speeduino shield (User 2026-12-22: not only the 3 screws carry the load). Walls on the
    two shield edges v = +-50 with a shelf under the shield edge (Mega is narrower there) and on the outer edge u = +50
    (Mega reaches the edge there: wall only, no shelf). The cable side (u = -50: USB-B, DC, IDC J4) stays open."""
    f = p['fence']
    st = z0 + p['standoff'] + p['stack']          # shield bottom
    zt = st + 1.6 + f['above']
    h = zt - z0
    uo = MEGA_OUT[1] - 50 + f['clr']              # outer edge: past the Mega (51.07)
    local = []
    for sv in (-1, 1):
        vw = sv * (50 + f['clr'] + f['t'] / 2)
        local.append(box(50 + uo, f['t'], h, (uo - 50) / 2, vw, z0))
        vs = sv * (50 + f['clr'] - (f['shelf'] + f['clr']) / 2)
        local.append(box(100, f['shelf'] + f['clr'], st - z0, 0, vs, z0))
    local.append(box(f['t'], 100 + 2 * (f['clr'] + f['t']), h, uo + f['t'] / 2, 0, z0))
    return [Pos(p['x'], p['y'], 0) * s.rotate(Axis.Z, p['rot']) for s in local]


def corner_posts(p, z0):
    """Corner supports for the Nucleo (User 2026-12-22: probe holes fit, support it at the corners where there is room).
    Only the two corners at the ST-LINK end are free underneath (CN7 board below the lower left, CN10 strip below the
    lower right; the lower tab already has its screw post). Each: post from the tray up to the Nucleo bottom with a
    3 mm shelf under the corner, L-fence up to 1.5 mm above the Nucleo top. Nucleo underside free there = Hypothese."""
    c = p['corners']
    zb = z0 + p['standoff'] + p['stack']       # Nucleo bottom
    local = []
    for cu, cv in c['pts']:
        su, sv = (1 if cu > 0 else -1), (1 if cv > 0 else -1)
        o = c['clr'] + c['t']
        # post under the corner: shelf part inside the outline + outer part
        u0, u1 = sorted((cu - su * c['shelf'], cu + su * o))
        v0, v1 = sorted((cv - sv * c['shelf'], cv + sv * o))
        pu0, pu1 = sorted((cu + su * o, cu + su * o - su * c['post']))
        pv0, pv1 = sorted((cv + sv * o, cv + sv * o - sv * c['post']))
        local.append(box(pu1 - pu0, pv1 - pv0, zb - z0 - 0.01, (pu0 + pu1) / 2, (pv0 + pv1) / 2, z0))
        # L-fence above the shelf, outside the outline
        h = 1.6 + c['above']
        fu = cu + su * (c['clr'] + c['t'] / 2)
        fv = cv + sv * (c['clr'] + c['t'] / 2)
        local.append(box(c['t'], c['post'], h + 0.5, fu, cv + sv * o - sv * c['post'] / 2, zb - 0.5))   # 0.5 into the post (was only touching)
        local.append(box(c['post'], c['t'], h + 0.5, cu + su * o - su * c['post'] / 2, fv, zb - 0.5))
    return [Pos(p['x'], p['y'], 0) * s.rotate(Axis.Z, p['rot']) for s in local]


def foam_pad(p, z0):
    """Pad under the CN10 strip: hollow block (top plate + walls) up to strip bottom - foam + squeeze; the foam (3 mm
    Moosgummi, Vorschlag) presses the strip gently up onto the Nucleo pins. Inset 1 mm from the strip edges."""
    d = p['pad']
    u0, u1, v0, v1 = d['rect']
    h = p['standoff'] - d['foam'] + d['squeeze']
    w, l = u1 - u0, v1 - v0
    cu, cv = (u0 + u1) / 2, (v0 + v1) / 2
    solid = box(w, l, h, cu, cv, z0) - box(w - 2 * d['wall'], l - 2 * d['wall'], h - d['wall'], cu, cv, z0 - 0.01)
    return [Pos(p['x'], p['y'], 0) * solid.rotate(Axis.Z, p['rot'])]


def upper_screw(p):
    up = p['upper']
    need = p.get('lug', 0.0) + 1.6 + up['bite']
    return next(L for L in SCREWS if L >= need), need


def lower_screw(p):
    need = p['pcb'] + p['screw25']['bite']
    return next(L for L in SCREWS if L >= need), need


def hex_poly(af):
    r = af / math.sqrt(3)
    return Polygon(*[(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k))) for k in range(6)], align=None)


def screw_len(p):
    """Shortest standard screw: PCB + ceiling + nut, tip at least flush with the nut."""
    need = p['pcb'] + NUT_CEIL + 0.3 + NUTS[p['nut']]['h']
    return next(L for L in SCREWS if L >= need + 1.0), need


def probe(key, t=2.0, bar=7.0):
    """Quick test print: only the standoffs of one part on a thin ladder of bars (hole pattern, nut slots, pin
    relief, screw length checked on the real board before printing the whole tray)."""
    p = dict(PARTS[key], key=key, x=0.0, y=0.0, rot=0)
    if p.get('clip'):
        b = p['clip']
        ext = b['plug_out'] - 0.6
        wy = b['w'] + 2 * b['clr'] + CLIP['arm'] + ext + 4
        cy = (ext - CLIP['arm']) / 2
        solid = Pos(0, cy, t / 2) * Box(b['l'] + 2 * (b['clr'] + CLIP['arm']) + 4, wy, t)
        solid -= Pos(0, 0, t / 2) * Box(b['l'] - 16, b['w'] - 12, t + 1)
        for a in clip(p, t)[0]:
            solid += a
        return solid
    pts = p['holes'] + [(h['u'], h['v']) for h in p.get('shield', [])]
    cu, cv = sum(h[0] for h in pts) / len(pts), sum(h[1] for h in pts) / len(pts)
    if p.get('corners'):   # ladder also reaches the corner posts
        c = p['corners']
        pts = pts + [(u + (1 if u > 0 else -1) * (c['clr'] + c['t'] - c['post'] / 2), v + (c['clr'] + c['t'] - c['post'] / 2)) for u, v in c['pts']]
    ring = sorted(pts, key=lambda h: math.atan2(h[1] - cv, h[0] - cu))
    solid = None
    for a, b in zip(ring, ring[1:] + ring[:1]):
        ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        seg = Pos((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, t / 2) * Box(math.dist(a, b), bar, t).rotate(Axis.Z, ang)
        solid = seg if solid is None else solid + seg
    adds, cuts = bosses(p, t)
    if p.get('corners'):
        adds += corner_posts(p, t)
    if p.get('pad'):
        adds += foam_pad(p, t)
        u0, u1, v0, v1 = p['pad']['rect']
        adds.append(box(bar, v1 - v0, t, (u0 + u1) / 2, (v0 + v1) / 2, 0))   # foot on the ladder
    for a in adds:
        solid += a
    for c in cuts:
        solid -= c
    return solid


def riegel_geo():
    """Lever: pivot at y scr (fixed screw), tip extended at the side wall (+ foam), arm = pivot -> tip."""
    r = RIEGEL
    scr = TY0 + WT + r['scr_in']
    tip_ext = CH_Y_OUT + FOAM['gap']
    arm = scr - tip_ext
    return dict(scr=scr, tip_ext=tip_ext, arm=arm, L=arm + r['back'], y0=scr - NOSE['w'] / 2, y1=scr + NOSE['w'] / 2)


def riegel_solid(x=0.0, y=0.0, ang=0.0):
    """One lever, lying flat (print as is): pivot at (x, y), arm along +x rotated by ang; through hole for the M3
    screw and a hex pocket for the nut in the top face (nut turns with the lever; trapped by the 1 mm gap to the floor).
    M3 x 10: floor 4 + gap 1 + nut 2.4 + 2.6 into the hole, end 2 mm above the lever bottom."""
    r, g = RIEGEL, riegel_geo()
    w = NOSE['w']
    s = box(g['arm'], w, r['h'], g['arm'] / 2, 0, 0) + cyl(w, r['h'], 0, 0, 0)   # arm overlaps the round head (was only tangent)
    s -= cyl(r['screw'], r['h'] + 2, 0, 0, -1)
    rr = r['nut_af'] / math.sqrt(3) + 0.15
    pts = [(rr * math.cos(math.radians(30 + 60 * k)), rr * math.sin(math.radians(30 + 60 * k))) for k in range(6)]
    s -= Pos(0, 0, r['h'] - r['nut_h'] - 0.3) * extrude(Polygon(*pts, align=None), r['nut_h'] + 0.31)
    return Pos(x, y, 0) * s.rotate(Axis.Z, ang)


def socket2():
    """Printed double socket for 2 Mini-ISO relays: two relais-box socket blocks side by side along v (contacts click
    in from below, relay plugs in from above), ears along u with M3 holes. Port of relais-box cad/socket_geo.py
    (socket_block / pin_cuts) to build123d, numbers from its params.py."""
    spec, rc = rb.RELAY, rb.RELAY.receptacle
    c = spec.clearance
    z_top = spec.height - spec.stop
    w, t = rc.width + 2 * c, rc.thickness + 2 * c
    bw, bt = rc.blade_width + 2 * c, rc.blade_thickness + 2 * c
    lw, ld = rc.lance_width + 2 * c, rc.lance_depth + c
    zs = z_top - rc.lance_from_top
    k = SOCK2
    solid = box(2 * k['u1'], 2 * k['v1'], k['h'], 0, 0, 0)
    for su in (-1, 1):
        solid += box(k['ear'], 2 * k['v1'], k['ear_t'], su * (k['u1'] + k['ear'] / 2), 0, 0)
    for sv in (-1, 1):
        cv = sv * k['u1']
        for pin in spec.pins:
            x, y, s = pin.x, cv + pin.y, pin.lance_side
            if pin.along_x:
                cuts = [(x, y, w, t, 0, z_top), (x, y, bw, bt, z_top, spec.height), (x, y + s * (t / 2 + ld / 2), lw, ld, zs, zs + rb.POCKET_HEIGHT)]
            else:
                cuts = [(x, y, t, w, 0, z_top), (x, y, bt, bw, z_top, spec.height), (x + s * (t / 2 + ld / 2), y, ld, lw, zs, zs + rb.POCKET_HEIGHT)]
            for cx, cy, sx, sy, z0, z1 in cuts:
                solid -= box(sx, sy, z1 - z0 + (0.02 if z0 == 0 or z1 == spec.height else 0), cx, cy, z0 - (0.01 if z0 == 0 else 0))
    for su in (-1, 1):
        for sv in (-1, 1):
            solid -= cyl(NUTS['M3']['d'], k['ear_t'] + 2, su * k['hole_u'], sv * k['hole_v'], -1)
    return solid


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
            pts = p['holes'] + [(h['u'], h['v']) for h in p.get('shield', [])]
            if all(math.dist((xx, yy), to_box(p, hx, hy)) > boss_d(p) / 2 + 14 for hx, hy in pts):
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
    fz, fy = FAN['wall_top'] - 6 - FAN['size'] / 2, -100.0 + YS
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

    rep(TY1 - TY0 <= OPEN_W - 3, f'Wannenbreite {TY1 - TY0:.1f} mm < Oeffnung {OPEN_W:.0f} mm - 3: senkrecht einsetzbar')
    rep(TY1 - SLIDE - 1.4 >= OPEN_Y_IN - 3 and TY0 - SLIDE >= OPEN_Y_OUT + 1.0,
        f'Einsetzen: Wanne faellt bei y {TY0 - SLIDE:.1f}..{TY1 - SLIDE:.1f} durch die Oeffnung {OPEN_Y_OUT:.1f}..{OPEN_Y_IN:.1f}, dann {SLIDE:.1f} mm unter den Steg')
    web_under = UNDER_FLANGE - RIVNUT_SHANK
    hi = max(max(top(p) for p in t['placed']) if t['placed'] else MOUNT_Z + WH for t in trays)
    rep(max(hi, FAN['wall_top']) <= web_under - 2, f'Unter den Steg schiebbar: hoechster Punkt {max(hi, FAN["wall_top"]):.1f} < Steg unten {web_under:.1f} (Nietmutter, Hypothese) - 2')
    rg = riegel_geo()
    # lever swing under the tray: arm (width w) from RIEGEL['start'] to 90 deg must stay inside the pocket wherever it is
    # still under the tray (y > TY0); sample the arm outline
    w = NOSE['w']
    worst = 0.0
    for k in range(int(RIEGEL['start']), 91):
        a = math.radians(k)
        for rr in [i * 0.5 for i in range(0, int(rg['arm'] * 2) + 1)]:
            for off in (-w / 2, 0.0, w / 2):
                px = rr * math.cos(a) + off * math.sin(a)
                py = rg['scr'] - rr * math.sin(a) + off * math.cos(a)
                if py > TY0:
                    worst = max(worst, px, -px if px < 0 else 0)
    ok_pocket = all(rr <= RIEGEL['pocket'][1] for rr in [worst]) and w / 2 <= RIEGEL['pocket'][0]
    rep(ok_pocket, f'Drehriegel ab {RIEGEL["start"]:.0f} Grad: unter der Wanne hoechstens {worst:.1f} mm neben dem Drehpunkt (Aussparung -{RIEGEL["pocket"][0]:.0f}/+{RIEGEL["pocket"][1]:.0f})')
    tip_start = (rg['arm'] * math.cos(math.radians(RIEGEL['start'])), rg['scr'] - rg['arm'] * math.sin(math.radians(RIEGEL['start'])))
    rep(tip_start[1] < OPEN_Y_OUT + 10, f'Drehriegel einlegen: Spitze bei {RIEGEL["start"]:.0f} Grad bei y {tip_start[1]:.1f} (Flanschkante {OPEN_Y_OUT:.1f}), Kopf unter der Wannenkante')
    rep(RIEGEL['h'] <= GAP - 0.8 and RIEGEL['nut_h'] + 0.3 + 2.0 <= RIEGEL['h'],
        f'Drehriegel {NOSE["w"]:.0f} breit, Arm {rg["arm"]:.1f} mm (Schraube y {rg["scr"]:.1f} -> Spitze {rg["tip_ext"]:.1f} + Moosgummi), {RIEGEL["h"]:.0f} hoch im Luftspalt {GAP:.0f}')
    for t in trays:
        xs = sorted(t['noses'])
        lo = t['x0'] if t.get('comb') else t['body0']
        hi = t['x1'] - WT
        reach = rg['arm'] * math.cos(math.radians(RIEGEL['start'])) + NOSE['w'] / 2   # x reach while laid in
        fit = all(nx - RIEGEL['pocket'][0] >= lo + WT - 0.01 and nx + RIEGEL['pocket'][1] <= hi + 0.01 and nx + reach <= t['x1'] + 0.01 for nx in xs)
        fit &= all(b - a >= reach + NOSE['w'] / 2 + 3 for a, b in zip(xs, xs[1:]))
        rep(fit, f'Wanne {t["key"]}: {len(xs)} Drehriegel bei x {", ".join(f"{v:.0f}" for v in xs)}: Aussparung in der Wanne, Arme beim Einlegen frei voneinander')
    for t in trays:
        bb = solids[t['key']].bounding_box()
        rep(bb.size.X <= 300 and bb.size.Y <= 280, f'Wanne {t["key"]}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, Bett 310 x 290')
        rep(bb.size.X <= 250, f'Wanne {t["key"]}: Laenge {bb.size.X:.0f} mm < 255 (Luecke zwischen den Sitzquerbalken)')
        inner = (t['body0'] + WT, t['body1'] - WT, TY0 + WT, TY1 - WT)
        boxes = [(p['key'], footprint(p)) for p in t['placed']]
        for key, (fx0, fx1, fy0, fy1) in boxes:
            p = next(q for q in t['placed'] if q['key'] == key)
            ymax = TY1 if p.get('clip') else inner[3]   # ULN plugs reach into the wall cut (checked below)
            rep(inner[0] - 0.01 <= fx0 and fx1 <= inner[1] + 0.01 and inner[2] - 0.01 <= fy0 and fy1 <= ymax + 0.01,
                f'{t["key"]}/{key}: Grundriss x {fx0:.0f}..{fx1:.0f}, y {fy0:.0f}..{fy1:.0f} innerhalb der Wanne')
            tz = top(p)
            rep(tz <= LID_UNDER - 15, f'{t["key"]}/{key}: Oberkante {tz:.1f}, Luftweg bis Deckel {LID_UNDER - tz:.0f} mm (min. 15)')
            if t['stud']:
                sx, sy = t['stud']
                rep(not (fx0 - 8 < sx < fx1 + 8 and fy0 - 8 < sy + SLIDE and sy < fy1 + 8), f'{t["key"]}/{key}: Bolzen + Langloch frei')
            ac = RIEGEL['access']
            for nx in t['noses']:   # screwdriver from above onto the bolt screw: no part over the screw
                rep(not (fx0 - ac < nx < fx1 + ac and fy0 - ac < rg['scr'] < fy1 + ac),
                    f'{t["key"]}/{key}: Riegelschraube x {nx:.0f} von oben erreichbar')
        for i, (a, fa) in enumerate(boxes):
            for b, fb in boxes[i + 1:]:
                rep(fa[1] <= fb[0] or fb[1] <= fa[0] or fa[3] <= fb[2] or fb[3] <= fa[2], f'{t["key"]}: {a} / {b} ueberschneiden sich nicht')
        if t.get('fan'):
            fx, fy, fz = t['fan_pos']
            rep(fx + FAN['depth'] / 2 <= t['x1'] - WT and fz + FAN['size'] / 2 <= FAN['wall_top'],
                f'Luefter 40 x 40 x 10 in der Kammer, Mitte z {fz:.0f}, vor der Stirnwand {t["x1"] - WT - fx - FAN["depth"] / 2:.0f} mm frei')
    # foam concept (User 2026-12-22): tray loose in the box, foam at the ends, the mid wall and on the bolt tips
    for t in trays:
        segs = [(t['x0'], t['x1'])]
        for nx in NOTCH_X:
            segs = [s for a, b in segs for s in ((a, min(b, nx - 40)), (max(a, nx + 40), b)) if s[1] - s[0] > 0]
        contact = sum(b - a for a, b in segs)
        rep(contact >= 20, f'Wanne {t["key"]}: Moosgummi an der Mittelwand liegt auf {contact:.0f} mm an (Ausschnitte 80 mm abgezogen, min. 20)')
        for nx in t['noses']:   # nothing printed above the bolt screw (bosses, fences, posts)
            probe_cyl = cyl(2 * RIEGEL['access'], 60, nx, rg['scr'], MOUNT_Z + 0.3)
            v = (solids[t['key']] & probe_cyl).volume
            rep(v < 1.0, f'Wanne {t["key"]}: ueber der Riegelschraube x {nx:.0f} nichts gedruckt (O {2 * RIEGEL["access"]:.0f}, {v:.1f} mm3)')
        if t.get('fan'):
            bx = t['baffle_x']
            rep(all(abs(nx - (bx + 8.5)) > NOSE['w'] / 2 + 10 + 1 for nx in t['noses']), f'Wanne {t["key"]}: Riegel frei vom Schott')
        for p in t['placed']:
            if p.get('nut'):
                n = NUTS[p['nut']]
                rep(p['standoff'] >= NUT_CEIL + n['h'] + 0.3 + 0.8, f'{t["key"]}/{p["key"]}: Mutterschlitz {p["nut"]} passt in den {p["standoff"]:.0f}-mm-Dom')
                L, need = screw_len(p)
                rep(True, f'{t["key"]}/{p["key"]}: Schraube {p["nut"]} x {L} (noetig {need:.1f} mm), {len(p["holes"])} Stueck + Muttern')
            for h in p.get('shield', []):
                su, sv = h['u'], h['v']
                r = h.get('boss', NUTS['M3']['boss']) / 2
                gaps = [max(su - r - b[1], b[0] - su - r, sv - r - b[3], b[2] - sv - r) for b in p['lower_rects']]
                rep(min(gaps) >= 1.0, f'{t["key"]}/{p["key"]}: Dom {h["name"]} (O {2 * r:.0f}) frei von der unteren Platine und ihren Teilen: {min(gaps):.1f} mm')
                x, y = to_box(p, h['u'], h['v'])
                inner = (t['body0'] + WT, t['body1'] - WT, TY0 + WT, TY1 - WT)
                rep(inner[0] + r <= x <= inner[1] - r and inner[2] + r <= y <= inner[3] - r, f'{t["key"]}/{p["key"]}: Dom {h["name"]} innerhalb der Wanne')
            if p.get('shield'):
                L, need = upper_screw(p)
                rep(True, f'{t["key"]}/{p["key"]}: obere Platine {len(p["shield"])} x {p["upper"]["d"]:.0f} x {L} ins Kernloch (noetig {need:.1f} mm, Lasche {p.get("lug", 0)}), Domhoehe {p["standoff"] + p["stack"]:.1f}')
            if p.get('screw25'):
                L, need = lower_screw(p)
                n = len(p['holes']) - len(p.get('peg_idx', ()))
                rep(True, f'{t["key"]}/{p["key"]}: untere Platine {n} x 2,5 x {L} ins Kernloch, {len(p.get("peg_idx", ()))} Ecke(n) auf Stift')
            if p.get('clip'):
                b = p['clip']
                y_in = to_box(p, 0, -(b['w'] / 2 + b['clr'] + CLIP['arm']))[1]
                y_plug = to_box(p, 0, b['w'] / 2 + b['plug_out'])[1]
                xs = [to_box(p, su * (b['l'] / 2 + b['clr'] + CLIP['arm']), 0)[0] for su in (-1, 1)]
                rep(min(xs) >= t['body0'] + WT + 1 and max(xs) <= t['body1'] - WT - 1, f'{t["key"]}/{p["key"]}: Rasthaken frei von den Wannenwaenden (x {min(xs):.0f}..{max(xs):.0f})')
                rep(y_in >= TY0 + WT, f'{t["key"]}/{p["key"]}: Schiene Widerstandsseite innerhalb der Wanne (y {y_in:.1f})')
                rep(y_plug <= TY1 + 0.5, f'{t["key"]}/{p["key"]}: Steckerfront y {y_plug:.1f} bis Wannenkante {TY1:.1f} (Gegenstecker kommt durch den Ausschnitt)')
                cut = [nx for nx in NOTCH_X if t['body0'] < nx < t['body1']]
                pu = [to_box(p, su * b['l'] / 2, 0)[0] for su in (-1, 1)]
                rep(any(nx - NOTCH_CUT / 2 <= min(pu) and max(pu) <= nx + NOTCH_CUT / 2 for nx in cut),
                    f'{t["key"]}/{p["key"]}: Platine mit Steckern x {min(pu):.1f}..{max(pu):.1f} liegt im Wandschnitt ({NOTCH_CUT:.0f}) und im Ausschnitt der Winkelwand (80)')
            if p.get('corners'):
                c = p['corners']
                for cu, cv in c['pts']:
                    su, sv = (1 if cu > 0 else -1), (1 if cv > 0 else -1)
                    o = c['clr'] + c['t']
                    pu = sorted((cu + su * o, cu + su * o - su * c['post'])); pv = sorted((cv + sv * o, cv + sv * o - sv * c['post']))
                    gaps = [max(pu[0] - b[1], b[0] - pu[1], pv[0] - b[3], b[2] - pv[1]) for b in p['lower_rects']]
                    rep(min(gaps) >= 1.0, f'{t["key"]}/{p["key"]}: Eckstuetze Nucleo ({cu:.0f}, {cv:.0f}) frei von CN7-Platine und CN10-Streifen: {min(gaps):.1f} mm')
            if p.get('fence'):
                fb = None
                for w in fence(p, MOUNT_Z):
                    bb = w.bounding_box()
                    fb = [bb.min.X, bb.max.X, bb.min.Y, bb.max.Y] if fb is None else [min(fb[0], bb.min.X), max(fb[1], bb.max.X), min(fb[2], bb.min.Y), max(fb[3], bb.max.Y)]
                rep(fb[0] >= t['body0'] - 0.5 and fb[1] <= t['body1'] + 0.5 and fb[2] >= TY0 + WT - 0.01,
                    f'{t["key"]}/{p["key"]}: Seitenwaende x {fb[0]:.1f}..{fb[1]:.1f}, y {fb[2]:.1f}..{fb[3]:.1f} in der Wanne (an den Stirnwaenden angeschmolzen)')
                if t['stud']:
                    sx, sy = t['stud']
                    rep(sy + STUD['boss'] / 2 + 1.0 <= fb[2] or sy - STUD['boss'] / 2 - 1.0 >= fb[3], f'{t["key"]}/{p["key"]}: Bolzen-Dom (y {sy:.0f}) {fb[2] - sy - STUD["boss"] / 2:.1f} mm neben der Aussenwand des Speeduino')
                usb = max(to_box(p, u, v)[1] for u in (MEGA_JACKS[0][0] - 50,) for v in (MEGA_JACKS[0][2] - 50, MEGA_JACKS[0][3] - 50))
                rep(TY1 - WT - usb >= 25, f'{t["key"]}/{p["key"]}: vor der USB-B-Buchse {TY1 - WT - usb:.1f} mm bis zur Wannenwand, {CH_Y_IN - usb:.1f} mm bis zur Mittelwand (Biegeradius des Kabels = Hypothese)')
            for u, v in p.get('pins', []):
                dmin = min(math.dist((u, v), h) for h in p['holes'])
                d = NUTS[p['nut']]['d'] if p.get('nut') else (PEG['d'] if p.get('peg') else p.get('pilot', 3.0))
                rep(dmin - PIN_KEEP['r'] >= d / 2 + 0.4, f'{t["key"]}/{p["key"]}: Freistich fuer Stift bei ({u:.1f}, {v:.1f}) laesst {dmin - PIN_KEEP["r"] - d / 2:.2f} mm zum Loch bzw. Stift')
    rep(OPEN_Y_OUT < STUD['y'] - STUD['boss'] / 2, f'Bolzen bei y {STUD["y"]:.0f}: Mutter von oben erreichbar (nicht unter dem Flansch)')
    return ok, res


def probe_info(q, solid):
    """Texts for the viewer (wannen.html): rows (label, value, hypothesis?), checklist, labels in the probe frame."""
    bb = solid.bounding_box()
    r1 = lambda v: round(v, 2)
    if q['key'] == 'nucleo':
        L1, _ = lower_screw(q)
        L2, _ = upper_screw(q)
        pegs = q['peg_idx']
        labels = [dict(t='CN7-Ecke Stift' if i in pegs else 'CN7-Ecke Schraube', u=r1(u), v=r1(v), z=2 + q['standoff'] + 3,
                       c='#9fd4ff') for i, (u, v) in enumerate(q['holes'])]
        labels += [dict(t='Nucleo-Lappen', u=r1(h['u']), v=r1(h['v']), z=2 + q['standoff'] + q['stack'] + 3, c='#7fd17f')
                   for h in q['shield']]
        return dict(key='probe-nucleo', title='Probe Nucleo-Stapel', file='probe-nucleo', hull='huelle-probe-nucleo.stl',
                    size=[round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)], volume_cm3=round(solid.volume / 1000, 1),
                    text='Dome für den Nucleo-Stapel: die CN7-Platine wird an 3 Ecken geschraubt, die Ecke unter dem Nucleo '
                         'steckt auf einem Stift; der Nucleo wird zusätzlich am Lappenloch auf einen eigenen Dom geschraubt. '
                         'Keine Muttern.',
                    rows=[['Eckbohrungen CN7-Platine (Scan leere Platine 2026-11-21)', 'Ø 2,9 · 55,0 × 75,2 mm', False],
                          [f'CN7-Platine: Schrauben 2,5 × {L1} ins Kernloch Ø {SCREW25["pilot"]:.1f}'.replace('.', ','), f'{len(q["holes"]) - len(pegs)} Stück', False],
                          [f'Stift Ø {q["peg_d"]:.1f} in der Ecke unter dem Nucleo'.replace('.', ','), 'Hypothese', True],
                          [f'Nucleo: Schraube 3 × {L2} ins Kernloch Ø 2,5, Loch Ø 3,2 (KiCad-Vorlage, ST nennt keinen Ø)', 'Hypothese', True],
                          ['Domhöhe unter der CN7-Platine (Kabel und Lötstellen nach unten)', f'{q["standoff"]:.0f} mm, Hypothese', True],
                          ['Unterseite CN7-Platine → Unterseite Nucleo (9,3 frei, User 2026-11-20, + 1,6)', '10,9 mm', False],
                          ['Lage Nucleo zur CN7-Platine aus dem Scan', '± 2 mm, Hypothese', True],
                          ['Eckstützen an den 2 Nucleo-Ecken der ST-LINK-Seite (User 2026-12-22): 3 mm Auflage, Rand 1,5 mm über dem Nucleo; Unterseite dort frei', 'Hypothese', True],
                          ['Podest unter dem CN10-Streifen (User 2026-12-22), 1 mm kleiner als der Streifen, Oberkante 17,5 mm, 3 mm Moosgummi drauf, 0,5 mm gedrückt; Lage aus dem Scan ± 2 mm', 'Hypothese', True]],
                    checks=['3 Schrauben treffen die Eckbohrungen der CN7-Platine und ziehen fest',
                            'Ecke unter dem Nucleo sitzt auf dem Stift',
                            'Kabel und Lötstellen unter der CN7-Platine stoßen nicht auf (20-mm-Dome)',
                            'Nucleo-Lappenloch trifft seinen Dom, Schraube zieht fest',
                            'Nucleo wird weder hochgedrückt noch heruntergezogen',
                            'Die 2 Eckstützen an der ST-LINK-Seite tragen die Nucleo-Ecken, unter den Ecken stößt nichts auf (3-mm-Auflage)',
                            'CN10-Streifen: 3 mm Moosgummi auf dem Podest drückt ihn leicht nach oben, Lötstellen liegen auf, keine Ader eingeklemmt'],
                    labels=labels)
    b = q['clip']
    return dict(key='probe-uln', title='Probe ULN-Klickhalter', file='probe-uln', hull='huelle-probe-uln.stl',
                size=[round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)], volume_cm3=round(solid.volume / 1000, 1),
                text='Die ULN-Platine hat keine Löcher. Halter nach den Maßen und Vorgaben des Users (2026-12-22): '
                     '2 Rasthaken an den Stirnseiten im 12-mm-Streifen der Widerstandsseite, Schiene an der Widerstandsseite '
                     '(Anschlag beim Einstecken), Leiste unter den seitlich herausstehenden Steckern (bündig mit der '
                     'Platinenoberseite), Ecke mit Lippe in den 3,9 mm neben dem weißen COM-Kabel, am anderen Ende (Chip C, Stecker '
                     'bündig) eine feste Wand vom Haken um die Ecke bis zur Leiste, nur bis Oberkante Platine. Einsetzen: Steckerecke '
                     'schräg unter die Lippe, dann die Widerstandsseite in die Haken drücken. „Platine einblenden“ zeigt die '
                     'gebaute Platine mit Chips, JST-Steckern und COM-Adern.',
                rows=[['Platine (gemessen User 2026-12-22)', f'{b["l"]:.1f} × {b["w"]:.1f}–{b["w_min"]:.1f} × {b["t"]:.1f} mm, schief geschnitten'.replace('.', ','), False],
                      ['Mit Steckern (gemessen)', '34,0–33,8 mm → Stecker stehen ca. 4,6 mm über', False],
                      ['Klemmstreifen ab der Widerstandsseite (User)', f'{b["band"]:.0f} mm, Haken {CLIP["w"]:.0f} mm breit darin', False],
                      ['Frei an der Steckerecke neben COM (User)', f'{b["corner"]:.1f} mm, Ecke {b["corner"] - 0.4:.1f} mm breit'.replace('.', ','), False],
                      ['Schlitz an den Haken (Kante gemessen 1,8 mm, User)', f'{b["edge"] + b["slot_clr"]:.1f} mm'.replace('.', ','), False],
                      ['Spiel je Seite', f'{b["clr"]:.1f} mm, bei 28,8 mm Breite 0,6 mm mehr'.replace('.', ','), False],
                      ['Luft unter der Platine (Lötstellen)', f'{b["under"]:.0f} mm, Hypothese', True],
                      [f'Auflage unter den Kanten {CLIP["shelf"]:.1f} mm, Rasthaken {CLIP["arm"]:.1f} dick, Nase {CLIP["lip"]:.1f}'.replace('.', ','), 'Hypothese', True],
                      ['Lage der Chips auf der Platine, Höhe der JST-Gehäuse (6 mm)', 'aus den Maßen abgeleitet / Hypothese', True]],
                checks=['Steckerecke geht unter die Lippe, die Lippe drückt kein Kabel',
                        'Widerstandsseite rastet in beide Haken, Platine klappert nicht',
                        'Stecker liegen auf der Leiste auf, Gegenstecker lassen sich voll einstecken',
                        'Lötstellen unten stoßen nicht auf (4 mm Luft, Auflage nur 0,8 mm unter den Kanten)',
                        'Ecke am Chip-C-Ende: Platine liegt an, Stecker C steht frei darüber',
                        'Platine lässt sich durch Aufbiegen eines Hakens wieder lösen'],
                labels=[dict(t='Rasthaken', u=su * (b['l'] / 2 + 1), v=-b['w'] / 2 + b['band'] / 2, z=2 + b['under'] + 6, c='#9fd4ff') for su in (-1, 1)]
                       + [dict(t='Ecke mit Lippe', u=b['l'] / 2 + 1, v=b['w'] / 2, z=2 + b['under'] + 8, c='#9fd4ff'),
                          dict(t='Neue Ecke (nur Platinenhöhe)', u=-b['l'] / 2 - 1, v=b['w'] / 2, z=2 + b['under'] + 8, c='#ffd27f'),
                          dict(t='Leiste unter den Steckern', u=-10, v=b['w'] / 2 + 3, z=2 + b['under'] + 2, c='#9fd4ff'),
                          dict(t='Schiene Widerstandsseite', u=0, v=-b['w'] / 2 - 2, z=2 + b['under'] + 2, c='#9fd4ff')])


def layout_json(trays, solids):
    out = []
    for t in trays:
        bb = solids[t['key']].bounding_box()
        out.append(dict(key=t['key'], name=t['name'], x0=round(t['x0'], 1), x1=round(t['x1'], 1),
                        size=[round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)], stud=[round(v, 1) for v in t['stud']] if t['stud'] else None,
                        fan=[round(v, 1) for v in t['fan_pos']] if t.get('fan') else None,
                        noses=[round(v, 1) for v in t['noses']],
                        parts=[dict(key=p['key'], name=p['name'], screw=p['screw'], note=p.get('note', ''), standoff=p['standoff'],
                                    top=round(top(p), 1), nut=p.get('nut'), n=len(p['holes']),
                                    screw_len=screw_len(p)[0] if p.get('nut') else None) for p in t['placed']],
                        free=[dict(name=f[0], x=round((t['body0'] + t['body1']) / 2 + f[1], 1), y=f[2]) for f in t['free']]))
    rg = riegel_geo()
    return dict(floor=FLOOR, gap=GAP, ft=FT, wh=WH, lid=LID_UNDER, ty=[TY0, TY1], ch=[CH_X, CH_Y_IN, CH_Y_OUT, OPEN_Y_OUT],
                open_in=OPEN_Y_IN, under_flange=UNDER_FLANGE, slide=round(SLIDE, 1),
                riegel=dict(w=NOSE['w'], h=RIEGEL['h'], arm=round(rg['arm'], 1), tip_ext=round(rg['tip_ext'], 1),
                            scr=round(rg['scr'], 1), file='riegel'),
                foam=FOAM, nose=NOSE, nut_ceil=NUT_CEIL, notches=NOTCH_X, trays=out)


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    for old in list(OUT.glob('platte-*')) + list(OUT.glob('huelle-*')) + list(OUT.glob('uln-modell-*')):
        old.unlink()
    trays = layout()
    solids = {t['key']: build_tray(t) for t in trays}
    ok, res = checks(trays, solids)
    print('\n'.join(res))
    for t in trays:
        ns = len(solids[t['key']].solids())
        print(f'Wanne {t["key"]}: {ns} Koerper')
        if ns != 1:
            raise SystemExit(f'Wanne {t["key"]} besteht aus {ns} Koerpern')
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
    s2 = socket2()
    export_stl(s2, str(OUT / 'relaissockel-2fach.stl'))
    export_step(s2, str(OUT / 'relaissockel-2fach.step'))
    bs = s2.bounding_box()
    print(f'Relaissockel 2-fach: {bs.size.X:.1f} x {bs.size.Y:.1f} x {bs.size.Z:.1f} mm, Volumen {s2.volume / 1000:.1f} cm3')
    rs = riegel_solid()
    n_rs = len(rs.solids())
    print(f'Drehriegel: {n_rs} Koerper, {rs.bounding_box().size.X:.1f} x {rs.bounding_box().size.Y:.1f} mm, Volumen {rs.volume / 1000:.2f} cm3')
    if n_rs != 1:
        raise SystemExit('Drehriegel besteht nicht aus einem Koerper')
    n_s2 = len(s2.solids())
    if n_s2 != 1:
        raise SystemExit(f'Relaissockel besteht aus {n_s2} Koerpern')
    export_stl(rs, str(OUT / 'riegel.stl'))
    export_step(rs, str(OUT / 'riegel.step'))
    pr = probe('speeduino')
    export_stl(pr, str(OUT / 'probe-speeduino.stl'))
    export_step(pr, str(OUT / 'probe-speeduino.step'))
    bb = pr.bounding_box()
    print(f'Probe Speeduino: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, Volumen {pr.volume / 1000:.1f} cm3')
    sp = dict(PARTS['speeduino'], key='speeduino', x=0.0, y=0.0, rot=0)
    env = envelope(sp)
    export_stl(Pos(0, 0, 2.0 - MOUNT_Z) * sum(env[1:], env[0]), str(OUT / 'huelle-probe-speeduino.stl'))
    lj = layout_json(trays, solids)
    lj['probe'] = dict(file='probe-speeduino', size=[round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)],
                       volume_cm3=round(pr.volume / 1000, 1), plate=2.0, standoff=sp['standoff'], peg=PEG,
                       n=len(sp['holes']), shield_holes=SHIELD_HOLES, shield_stack=SHIELD_STACK, shield_lug=SHIELD_LUG,
                       shield_screw=upper_screw(sp)[0], shield=[[round(h['u'], 2), round(h['v'], 2)] for h in sp['shield']],
                       holes=[[round(u, 2), round(v, 2)] for u, v in sp['holes']],
                       pins=[[round(u, 2), round(v, 2)] for u, v in sp['pins']])
    lj['probes'] = []
    for key in ('nucleo', 'uln'):
        q = dict(PARTS[key], key=key, x=0.0, y=0.0, rot=0)
        pq = probe(key)
        if len(pq.solids()) != 1:
            raise SystemExit(f'Probe {key} besteht aus {len(pq.solids())} Koerpern')
        export_stl(pq, str(OUT / f'probe-{key}.stl'))
        export_step(pq, str(OUT / f'probe-{key}.step'))
        env = envelope(q)
        export_stl(Pos(0, 0, 2.0 - MOUNT_Z) * sum(env[1:], env[0]), str(OUT / f'huelle-probe-{key}.stl'))
        bq = pq.bounding_box()
        print(f'Probe {key}: {bq.size.X:.1f} x {bq.size.Y:.1f} x {bq.size.Z:.1f} mm, Volumen {pq.volume / 1000:.1f} cm3')
        info = probe_info(q, pq)
        if key == 'uln':
            # built board for the viewer: in the probe and at its place in tray N
            n = next(p for t in trays for p in t['placed'] if p['key'] == 'uln')
            info['model'] = []
            for name, solid in uln_model(2.0 + ULN['under']).items():
                export_stl(solid, str(OUT / f'uln-modell-probe-{name}.stl'))
                export_stl(Pos(n['x'], n['y'], 0) * uln_model(MOUNT_Z + ULN['under'])[name], str(OUT / f'uln-modell-{name}.stl'))
                info['model'].append(name)
            lj['uln_model'] = info['model']
        lj['probes'].append(info)
    (OUT / 'layout.json').write_text(json.dumps(lj, indent=1, ensure_ascii=False))
    print('ALLE PRUEFUNGEN OK' if ok else 'PRUEFUNG FEHLGESCHLAGEN')
    raise SystemExit(0 if ok else 1)
