"""Relay box, load side: the existing relay carrier plus ZL180, 6-way fuse box and MIDI holders, with layout checks.

Frame = viewer/relaisbox.html and tools/relaisbox_inner.py: x driving direction (+ front), y left (+), z up, origin = tub
outer bottom centre, mm. The load side is y > 0 (left in driving direction, Festgelegt User 2026-10-29).
Box constants come from relaisbox_inner.py (as built, measured by the user 2026-12-22). Carrier and part sizes:
Vault Buggy/Relaisbox.md "Ist-Maße Lastseite" (user 2026-12-23) and Teile-Bestand.md (6-way box from the product page).

The carrier is fixed by the measurements; the extra parts (ZL180, 6-way box, MIDI holders) are proposals (Vorschlag
Claude) in VARIANTS, the user decides. Every check runs for every variant; FAIL = rule broken, HINW = known consequence.

Run:  tools/run_watchdog.sh 300 120 <log> -- ~/.venvs/cad/bin/python -I tools/relaisbox_load.py
Out:  viewer/downloads/relaisbox-last/layout.json + traeger.stl + variante-<key>.stl (read by viewer/relaisbox.html)
"""
import json
import math
import sys
from pathlib import Path

from build123d import Box, Compound, Cylinder, Pos, export_stl

sys.path.insert(0, str(Path(__file__).resolve().parent))
import relaisbox_inner as ri   # noqa: E402  (box as built, single source)
sys.path.pop(0)

OUT = Path(__file__).resolve().parent.parent / 'viewer' / 'downloads' / 'relaisbox-last'

# --- box, load side ------------------------------------------------------------------------------------------
Z0 = ri.FLOOR                                   # 2.1 floor top
Z_FLANGE = ri.UNDER_FLANGE                      # 108.1 flange / web underside (106 above the floor at the edges)
Z_UNDER = Z_FLANGE - ri.RIVNUT_SHANK            # 98.1: highest point under flange / web (rivet nut body, Hypothese)
LID = ri.LID_UNDER
LY_IN = ri.CH_Y_IN + ri.T_SHEET                 # -0.9 mid wall face, load side, at the floor
LOAD_W = 215.0                                  # measured once at the floor (2026-12-22)
LY_OUT_MEAS = LY_IN + LOAD_W                    # 214.1
LY_OUT = min(LY_OUT_MEAS, -ri.CH_Y_OUT)         # 210: flange 22.5 + opening 160 + half web 27.5; the smaller value counts
OPEN_Y = (ri.WEB / 2, ri.WEB / 2 + ri.OPEN_W)  # 27.5 .. 187.5
X_IN = ri.CH_X                                  # 246.9 end wall faces
OPEN_X = ri.TUB_L / 2 - ri.FLANGE               # 226.5: the end flanges are 22.5 deep as well
WALL_BOTTOM = ri.TUB_H - 92.0                   # mid wall lower edge, plan leg 92 (as built not measured)
NOTCH = dict(w=80.0, h=40.0, x=ri.NOTCH_X)
BEAMS = [(-ri.TUB_L / 2 + 105, -ri.TUB_L / 2 + 135), (-ri.TUB_L / 2 + 390, -ri.TUB_L / 2 + 420)]  # seat beams, 2026-10-30
BEAM_MARGIN = 15.0

# --- rules (Vorschlag Claude; numbers without a standard behind them are marked Hypothese) ----------------------
CLR_STEEL = 10.0     # Hypothese: bare Kl. 30 / Kl. 15 metal (bolt, ring lug) to the steel box (= ground). No standard
                     # found for 12 V in a vehicle box; 10 mm keeps a slipping lug or a vibrating cable off the wall.
                     # Rubber caps on all bolts are part of the proposal.
WRENCH_R = 10.0      # Kenntnisstand: socket for an M5/M6 nut (AF 8/10) is about 13-17 mm across -> radius 10 kept free
FUSE_MARGIN = 5.0    # Hypothese: a blade fuse needs its centre >= 5 mm inside the opening to be pulled straight up
PART_GAP = 2.0       # between parts
REAR_FREE = 30.0     # Hypothese: depth kept free in front of the rear wall for the gland nuts / cable bends
GLAND_SUM = 120.0    # Hypothese: free width at the rear wall for 6 glands of the load side (X1B, X3, Batterie, X2, Kl. 50, Motor)
NOTCH_FREE = 20.0    # Hypothese: free strip along the mid wall in front of a notch (cable bundle)

# --- relay carrier (Ist-Maße Lastseite, user 2026-12-23) ---------------------------------------------------
CARRIER = dict(w=150.0, h=90.0, strip_l=305.0, strip_w=35.0, total=490.0, slots=10,
               fuse=(140.0, 30.0, 45.0), fuse_gap=10.0, fuse_n=10, fuse_end=7.0,  # fuse_end: 1st fuse centre from the box end, Hypothese
               fuse_top=80.0,               # Hypothese: fuse boxes end at socket height (carrier 80 without relays)
               bus=(180.0, 50.0, 40.0),     # plastic base
               bus_metal=dict(inset=10.0, w=30.0, h=12.0),   # Hypothese: metal bar on the base, 10 from the ends
               clamps=dict(big=25.0, small=160.0))           # Hypothese: clamp centres from the bus's outer end; battery at the rear
                                                            # wall end, small clamp (ZL180 feed) at the strip end so the chain runs forward
CY = (OPEN_Y[0] + OPEN_Y[1]) / 2                # 107.5: carrier centred under the opening (only +-5 play)

# --- parts (local u along the first size, v along the second, origin = footprint centre, z from the part bottom) ---
# bolts: (u, v, z_top, thread, potential, lug radius); fuses = (u0, u1, v0, v1) = area of the fuse centres on top
LIB = {
    'zl180': dict(size=(51.0, 51.0, 92.0), color='zl', short='ZL180',
                  name='ZL180 200 A (45 x 45 x 45, mit Kontakten max. 90), Kontakte nach oben in gedruckter Schale '
                       '(Vorschlag Claude): Lasche mit Loch O 7 unten in einem Schlitz, Schale 2 mm Boden',
                  boxes=[(0, 0, 0, 51.0, 51.0, 19.0, 'Schale (PETG, Vorschlag)'), (0, 0, 19.0, 45.0, 45.0, 45.0, 'Gehäuse 45')],
                  bolts=[(-15.0, 0.0, 92.0, 'M6 (vermutlich)', '30', 8.0), (15.0, 0.0, 92.0, 'M6 (vermutlich)', '15', 8.0)],
                  tabs=[(0.0, 14.0, 'Flachstecker 85/86')]),
    'midi': dict(size=(53.0, 28.0, 25.0), color='midi', short='MIDI',
                 name='MIDI-Halter 53 x 28 x 25 (PA66), Löcher 45 diagonal',
                 boxes=[(0, 0, 0, 53.0, 28.0, 25.0, '')],
                 bolts=[(-16.5, 0.0, 33.0, 'M5 (vermutlich)', None, 8.0), (16.5, 0.0, 33.0, 'M5 (vermutlich)', None, 8.0)]),
    'fuse6': dict(size=(85.0, 63.0, 36.0), color='fuse6', short='6-fach',
                  name='6-fach-Flachsicherungskasten 85 x 63 x 36 (Produktseite), flach, Eingangsbolzen #10-32',
                  boxes=[(0, 0, 0, 85.0, 63.0, 36.0, '')],
                  bolts=[(-34.0, 0.0, 44.0, '#10-32 (ca. M5)', '15', 6.0)],     # bolt position on the box = Hypothese
                  fuses=(-15.0, 30.0, -10.0, 10.0)),     # fuse centres, 2 rows of 3 = Hypothese (box not measured yet)
    'fk': dict(size=(60.0, 40.0, 35.0), color='ph', short='FK-Block',
               name='FK-Block FK1-FK5 + FZ (Teil offen, Platzhalter 60 x 40 x 35)',
               boxes=[(0, 0, 0, 60.0, 40.0, 35.0, '')], bolts=[], fuses=(-24.0, 24.0, -12.0, 12.0)),
    'fa': dict(size=(53.0, 28.0, 25.0), color='ph', short='FA',
               name='FA Anlasser (Wert offen; Platzhalter in MIDI-Größe)',
               boxes=[(0, 0, 0, 53.0, 28.0, 25.0, '')],
               bolts=[(-16.5, 0.0, 33.0, 'M5 (vermutlich)', '30', 6.0), (16.5, 0.0, 33.0, 'M5 (vermutlich)', '30', 6.0)]),
    'anl': dict(size=(33.0, 33.0, 60.0), color='ph', short='Anlasser-Relais',
                name='Anlasser-Relais Hella 4RD im gedruckten Sockel (Platzhalter 33 x 33 x 60, Hypothese)',
                boxes=[(0, 0, 0, 33.0, 33.0, 60.0, '')], bolts=[]),
}


def P(lib, key, label, x, y, rot=0, pot=None, z0=Z0):
    """Place a library part: centre x/y, rot 0 = u along +x, 90 = u along +y, 180 = u along -x. pot overrides bolt potentials."""
    d = LIB[lib]
    return dict(lib=lib, key=key, label=label, x=x, y=y, rot=rot, pot=pot, z0=z0)


# Variants (Vorschlag Claude 2026-12-23). end: where the bus sits ('hinten' = rear, Festgelegt User 2026-12-18; 'vorn'
# only to answer the user's open question). Pockets beside the bus: inner (mid wall side, y < 82.5) and outer (y > 132.5).
VARIANTS = [
    # Rule behind A: FZL protects every 16 mm2 piece behind it, so 16 mm2 may cross the bus; the only thin wire without
    # its own fuse (ZL180 87 -> 6-way box, 2.5 mm2, Festgelegt User 2026-12-21: short) sits directly next to the 87 bolt.
    dict(key='A', end='hinten', title='A: ZL180 + 6-fach außen, MIDI-Reihe innen',
         why='Schiene kleine Klemme -> FZL (innen, vorn an der Klemme) -> 16 mm2 vorn um die Schiene -> ZL180 30. '
             'ZL180 87 -> 6-fach direkt daneben (2,5 mm2 ungesichert, ca. 30 mm Weg) und -> 16 mm2 vorn um die Schiene zur '
             'MIDI-Reihe F15c -> F15f -> F30 (Brücken 16 mm2, durch FZL geschützt). F30 hinten an der Rückwand (X2).',
         parts=[P('midi', 'f30', 'F30 80 A -> X2', -202.5, 54.0, rot=90, pot='15'),
                P('midi', 'f15f', 'F15f EPB (4. MIDI fehlt)', -172.5, 54.0, rot=90, pot='15'),
                P('midi', 'f15c', 'F15c Lüfter (nur Lüfter-Variante A)', -142.5, 54.0, rot=90, pot='15'),
                P('midi', 'fzl', 'FZL vor ZL180', -89.5, 54.0, rot=90, pot='30'),
                P('fuse6', 'fuse6', '6-fach Kl. 15', -174.0, 166.0, rot=180),
                P('zl180', 'zl180', 'ZL180', -104.0, 160.0, rot=180)]),
    dict(key='C', end='vorn', title='C: Schiene vorn (offene Frage), sonst wie A',
         why='Nur zum Vergleich: ZL180/F30 vorn, die 16 mm2 F30 -> X2 und die Batterieleitung laufen dann über die ganze Länge zur Rückwand.',
         mirror='A', compare=True),
]
# Kl. 30 parts that do not fit next to the bus together with the Kl. 15 group: they stay on the control side (tray U,
# Vorschlag Claude 2026-12-21, not yet decided). Listed in layout.json, sizes = placeholders.
ELSEWHERE = ['fk', 'fa', 'anl']


# --- geometry helpers ----------------------------------------------------------------------------------------
def carrier(end):
    """Carrier parts as AABBs. end = 'hinten': bus at the rear wall, strips in front of it."""
    c = CARRIER
    s = -1 if end == 'hinten' else 1          # side of the bus
    slack = 2 * X_IN - c['total']
    bus_out = s * (X_IN - slack / 2)          # outer end of the bus base
    bus_in = bus_out - s * c['bus'][0]
    strip_in = bus_in - s * (c['total'] - c['strip_l'] - c['bus'][0])
    strip_out = strip_in - s * c['strip_l']
    fuse_in = bus_in - s * c['fuse_gap']
    items = []

    def add(key, name, x0, x1, y0, y1, z0, z1, color, **kw):
        items.append(dict(key=key, name=name, aabb=[min(x0, x1), max(x0, x1), y0, y1, z0, z1], color=color, **kw))

    sw = c['strip_w']
    for side, (y0, y1) in (('innen', (CY - c['w'] / 2, CY - c['w'] / 2 + sw)), ('außen', (CY + c['w'] / 2 - sw, CY + c['w'] / 2))):
        pitch = c['strip_l'] / c['slots']
        for i in range(c['slots']):
            a = strip_in - s * i * pitch
            add(f'strip-{side}-{i + 1}', f'Relaisleiste {side} (vorhanden, 10 Sockel, 305 lang, 35 breit), Platz {i + 1} ab Schiene: '
                f'Hella 4RD, Höhe mit Relais 90 (gemessen 2026-12-23)', a, a - s * (pitch - 1.0), y0, y1, Z0, Z0 + c['h'], 'strip')
    fl, fw, fh = c['fuse']
    fuses = []
    for k in range(2):
        a = fuse_in - s * k * fl
        b = a - s * fl
        add(f'fusebox-{k + 1}', f'Sicherungskasten {k + 1} (vorhanden, 10 Plätze in einer Spalte, 140 x 30 x 45; '
            f'Oberkante 80 = Hypothese)', a, b, CY - fw / 2, CY + fw / 2, Z0 + c['fuse_top'] - fh, Z0 + c['fuse_top'], 'fusebox')
        pitch = (fl - 2 * c['fuse_end']) / (c['fuse_n'] - 1)
        for i in range(c['fuse_n']):
            fuses.append(dict(name=f'Sicherung {k * 10 + i + 1}', x=a - s * (c['fuse_end'] + i * pitch), y=CY))
    bl, bw, bh = c['bus']
    add('bus', 'Kl.-30-Schiene: Kunststoffbasis 180 x 50 x 40 (gemessen), Adern geklemmt, kein Bolzen', bus_out, bus_in,
        CY - bw / 2, CY + bw / 2, Z0, Z0 + bh, 'busbase')
    m = c['bus_metal']
    add('bus-metal', 'Schiene Kl. 30, Metall (Lage und Höhe auf der Basis geschätzt, Hypothese)', bus_out - s * m['inset'],
        bus_in + s * m['inset'], CY - m['w'] / 2, CY + m['w'] / 2, Z0 + bh, Z0 + bh + m['h'], 'busmetal', live='30')
    clamps = [dict(name=f'Schiene {dict(big='große', small='kleine')[k]} Klemme (Lage Hypothese)', x=bus_out - s * c['clamps'][k], y=CY, z=Z0 + bh + m['h'],
                   kind=k) for k in ('big', 'small')]
    return dict(items=items, fuses=fuses, clamps=clamps, bus_out=bus_out, bus_in=bus_in, strip=(strip_in, strip_out), s=s)


def place(p):
    d = LIB[p['lib']]
    cs, sn = {0: (1, 0), 90: (0, 1), 180: (-1, 0)}[p['rot']]

    def tf(u, v):
        return p['x'] + u * cs - v * sn, p['y'] + u * sn + v * cs
    boxes = []
    for (u, v, z, a, b, h, sub) in d['boxes']:
        cx, cy = tf(u, v)
        ax, by = (b, a) if p['rot'] == 90 else (a, b)
        boxes.append(dict(aabb=[cx - ax / 2, cx + ax / 2, cy - by / 2, cy + by / 2, p['z0'] + z, p['z0'] + z + h], sub=sub))
    a, b, h = d['size']
    ax, by = (b, a) if p['rot'] == 90 else (a, b)
    env = [p['x'] - ax / 2, p['x'] + ax / 2, p['y'] - by / 2, p['y'] + by / 2, p['z0'], p['z0'] + h]
    bolts = []
    for (u, v, zt, th, pot, lug) in d['bolts']:
        bx, byy = tf(u, v)
        bolts.append(dict(x=bx, y=byy, z=p['z0'] + zt, thread=th, pot=p['pot'] or pot or '15', lug=lug))
    fuses = None
    if d.get('fuses'):
        u0, u1, v0, v1 = d['fuses']
        (x0, y0), (x1, y1) = tf(u0, v0), tf(u1, v1)
        fuses = [min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)]
    return dict(p, name=f'{p["label"]}: {d["name"]}', short=d['short'], color=d['color'], env=env, boxes=boxes, bolts=bolts,
                fuse_field=fuses)


def resolve(v):
    if not v.get('mirror'):
        return v
    src = next(w for w in VARIANTS if w['key'] == v['mirror'])
    flip = {0: 180, 180: 0, 90: 90}
    return dict(v, parts=[dict(p, x=-p['x'], rot=flip[p['rot']]) for p in src['parts']])


# --- checks --------------------------------------------------------------------------------------------------
def overlap(a, b, gap=0.0):
    return a[0] < b[1] + gap and b[0] < a[1] + gap and a[2] < b[3] + gap and b[2] < a[3] + gap and a[4] < b[5] and b[4] < a[5]


def under_steel(a):
    """True if the AABB reaches under flange / web / end flange (then it must stay below Z_UNDER)."""
    return a[2] < OPEN_Y[0] or a[3] > OPEN_Y[1] or a[0] < -OPEN_X or a[1] > OPEN_X


def steel_dist(x, y, z):
    """Shortest distance from a point to the steel: end walls, side wall, mid wall (above its lower edge), floor,
    flange / web underside outside the opening."""
    d = [X_IN - abs(x), LY_OUT - y, z - Z0]
    d.append(math.hypot(y - LY_IN, max(0.0, WALL_BOTTOM - z)))   # mid wall plate (notches ignored = safe side)
    dz = Z_FLANGE - z
    edge = min(y - OPEN_Y[0], OPEN_Y[1] - y, OPEN_X - abs(x))   # > 0: under the opening, distance to its edge
    d.append(math.hypot(dz, edge) if edge > 0 else dz)
    return min(d)


def in_beam(x):
    return any(b0 - BEAM_MARGIN < x < b1 + BEAM_MARGIN for b0, b1 in BEAMS)


def check_variant(v, car):
    res = []

    def rep(flag, text, level='FAIL'):
        res.append(dict(ok=bool(flag), level='OK' if flag else level, text=text))

    parts = [place(p) for p in v['parts']]
    c = CARRIER
    # carrier
    rep(c['w'] <= ri.OPEN_W - 2 * 2.0, f'Träger {c["w"]:.0f} breit geht senkrecht durch die Öffnung {ri.OPEN_W:.0f} (je Seite {(ri.OPEN_W - c["w"]) / 2:.0f} Luft)')
    pieces = max(c['strip_l'], c['bus'][0])
    rep(pieces <= 2 * OPEN_X, f'Längstes starres Stück {pieces:.0f} (Leisten) < Öffnung längs {2 * OPEN_X:.0f}: Leisten und Schiene einzeln einlegen, '
        f'gesamt {c["total"]:.0f} liegt je Ende ca. {(c["total"] - 2 * OPEN_X) / 2:.0f} unter dem Stirnflansch')
    rep(c['total'] <= 2 * X_IN, f'Träger + Schiene {c["total"]:.0f} in Innenlänge {2 * X_IN:.1f} (Luft {2 * X_IN - c["total"]:.1f})')
    rep(CY - c['w'] / 2 >= OPEN_Y[0] and CY + c['w'] / 2 <= OPEN_Y[1],
        f'Träger mittig unter der Öffnung (y {CY - c["w"] / 2:.1f}..{CY + c["w"] / 2:.1f}): alle Relais von oben, '
        f'frei zur Mittelwand {CY - c["w"] / 2 - LY_IN:.0f}, zur Außenwand {LY_OUT - CY - c["w"] / 2:.0f}')
    # relays at the very ends under the end flange
    under = [it for it in car['items'] if it['key'].startswith('strip') and (it['aabb'][0] < -OPEN_X or it['aabb'][1] > OPEN_X)]
    rep(not under, f'Relais an den Enden von oben ziehbar ({len(under)} Plätze reichen unter den Stirnflansch, '
        f'Relais-Oberkante {Z0 + c["h"]:.0f}, Flansch unten {Z_FLANGE:.0f}: dort Träger anheben)', 'HINW')
    worst = min(OPEN_X - abs(f['x']) for f in car['fuses'])
    rep(worst >= FUSE_MARGIN, f'Sicherungen 1-20 von oben ziehbar: äußerste {worst:.1f} mm innerhalb der Öffnung (min. {FUSE_MARGIN:.0f}, Hypothese)')
    for cl in car['clamps']:
        m = OPEN_X - abs(cl['x'])
        rep(m >= FUSE_MARGIN, f'{cl["name"]} von oben erreichbar: {m:.1f} mm innerhalb der Öffnung')
    for cl in car['clamps']:
        dd = steel_dist(cl['x'], cl['y'], cl['z']) - 8.0
        rep(dd >= CLR_STEEL, f'{cl["name"]}, Kabelschuh R 8 bis Stahl {dd:.0f} mm (min. {CLR_STEEL:.0f}, Hypothese)')
    bm = next(it for it in car['items'] if it['key'] == 'bus-metal')['aabb']
    dd = X_IN - max(abs(bm[0]), abs(bm[1]))
    rep(dd >= CLR_STEEL, f'Schienen-Metall bis Stirnwand {dd:.1f} mm (min. {CLR_STEEL:.0f}, Hypothese; Metalllage auf der Basis messen)')
    # parts: inside, height, collisions
    allb = [dict(name=it['name'], aabb=it['aabb']) for it in car['items'] if it['key'] != 'bus-metal']
    for p in parts:
        e = p['env']
        inside = -X_IN <= e[0] and e[1] <= X_IN and LY_IN <= e[2] and e[3] <= LY_OUT and e[5] <= Z_FLANGE
        rep(inside, f'{p["label"]}: in {2 * X_IN:.0f} x {LY_OUT - LY_IN:.0f} und unter {Z_FLANGE - Z0:.0f} (Oberkante {e[5] - Z0:.0f} über Boden)')
        if under_steel(e):
            rep(e[5] <= Z_UNDER, f'{p["label"]}: reicht unter Flansch/Steg, Oberkante {e[5]:.0f} <= {Z_UNDER:.0f} (Nietmutter, Hypothese)')
        for q in allb:
            if overlap(e, q['aabb'], PART_GAP):
                rep(False, f'{p["label"]} kollidiert mit {q["name"].split(":")[0]} (Abstand < {PART_GAP:.0f})')
        allb.append(dict(name=p['label'], aabb=e))
    # bolts: wrench from above, clearance to steel, seat beams
    for p in parts:
        for i, b in enumerate(p['bolts']):
            tag = f'{p["label"]} Bolzen {i + 1} ({b["thread"]}, Kl. {b["pot"]})'
            ok_y = OPEN_Y[0] + WRENCH_R <= b['y'] <= OPEN_Y[1] - WRENCH_R and abs(b['x']) <= OPEN_X - WRENCH_R
            above = [q['label'] for q in parts if q is not p and q['env'][5] > b['z'] - 1 and
                     q['env'][0] - WRENCH_R < b['x'] < q['env'][1] + WRENCH_R and q['env'][2] - WRENCH_R < b['y'] < q['env'][3] + WRENCH_R]
            above += [it['name'].split(' (')[0] for it in car['items'] if it['aabb'][5] > b['z'] - 1 and
                      it['aabb'][0] - WRENCH_R < b['x'] < it['aabb'][1] + WRENCH_R and it['aabb'][2] - WRENCH_R < b['y'] < it['aabb'][3] + WRENCH_R]
            rep(ok_y and not above, f'{tag}: Schlüssel von oben (R {WRENCH_R:.0f} frei bis zur Öffnung)'
                + ('' if ok_y else ' - liegt am Rand/unter Flansch oder Steg') + (f' - verdeckt durch {", ".join(sorted(set(above)))}' if above else ''))
            dd = steel_dist(b['x'], b['y'], b['z']) - b['lug']
            rep(dd >= CLR_STEEL, f'{tag}: Kabelschuh R {b["lug"]:.0f} bis Stahlgehäuse {dd:.0f} mm (min. {CLR_STEEL:.0f}, Hypothese)')
            if in_beam(b['x']):
                rep(False, f'{tag}: liegt unter einem Sitzquerbalken (x {b["x"]:.0f}); Luft Balken <-> Box nicht gemessen', 'HINW')
        if p['fuse_field']:
            f = p['fuse_field']
            m = min(f[2] - OPEN_Y[0], OPEN_Y[1] - f[3], OPEN_X - max(abs(f[0]), abs(f[1])))
            rep(m >= FUSE_MARGIN - 0.01, f'{p["label"]}: Sicherungsfeld von oben erreichbar ({m:.1f} mm innerhalb der Öffnung)')
    # cable paths
    boxes = [q['aabb'] for q in allb]
    for nx in NOTCH['x']:
        corr = [nx - NOTCH['w'] / 2, nx + NOTCH['w'] / 2, LY_IN, LY_IN + NOTCH_FREE, Z0, WALL_BOTTOM + NOTCH['h']]
        hit = [q['name'].split(':')[0] for q in allb if overlap(corr, q['aabb'])]
        rep(not hit, f'Ausschnitt x {nx:+.0f}: Streifen {NOTCH_FREE:.0f} mm vor der Mittelwand frei' + (f' - belegt: {", ".join(hit)}' if hit else ''))
    rear = -X_IN
    ys = sorted((max(LY_IN, q['aabb'][2]), min(LY_OUT, q['aabb'][3])) for q in allb if q['aabb'][0] < rear + REAR_FREE)
    free, y = [], LY_IN
    for a, b in ys:
        if a > y:
            free.append((y, a))
        y = max(y, b)
    if y < LY_OUT:
        free.append((y, LY_OUT))
    tot = sum(b - a for a, b in free)
    rep(tot >= GLAND_SUM, f'Rückwand: {REAR_FREE:.0f} mm tief frei auf {tot:.0f} mm Breite ({", ".join(f"y {a:.0f}..{b:.0f}" for a, b in free)}; '
        f'min. {GLAND_SUM:.0f} für 6 Kabelverschraubungen, Hypothese)')
    return parts, res, free


def routes(v, parts, car, rear_free):
    """Rough cable lengths (Hypothese): path through the listed points, Manhattan per leg, + 2 x 100 mm allowance (formula
    of the plan). Cables to the other pocket go round the strip end of the bus (gap bus <-> fuse boxes)."""
    pp = {p['key']: p for p in parts}
    out = []

    def bolt(key, i):
        b = pp[key]['bolts'][i]
        return b['x'], b['y']

    def add(name, pts, qmm):
        d = sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in zip(pts, pts[1:]))
        out.append(dict(name=name, mm2=qmm, way=round(d), len=round(d + 200, -1)))
    small = next(c for c in car['clamps'] if c['kind'] == 'small')
    rear_y = max(rear_free, key=lambda r: r[1] - r[0])
    rear = (-X_IN, (rear_y[0] + rear_y[1]) / 2)
    notch = (-150.0 if car['s'] < 0 else 150.0, LY_IN)
    xr = car['bus_in'] - car['s'] * 5.0             # round the bus at its strip end

    def cross(a, b):
        return [a, (xr, a[1]), (xr, b[1]), b] if (a[1] - CY) * (b[1] - CY) < 0 else [a, b]
    zl30, zl87 = bolt('zl180', 0), bolt('zl180', 1)
    add('Schiene kleine Klemme -> FZL', cross((small['x'], small['y']), bolt('fzl', 1)), 16)
    add('FZL -> ZL180 30 (gesichert durch FZL)', cross(bolt('fzl', 0), zl30), 16)
    add('ZL180 87 -> 6-fach (ohne Sicherung, Festgelegt User 2026-12-21: kurz)', cross(zl87, bolt('fuse6', 0)), 2.5)
    add('ZL180 87 -> F15c (gesichert durch FZL)', cross(zl87, bolt('f15c', 1)), 16)
    add('Brücke F15c -> F15f', [bolt('f15c', 1), bolt('f15f', 1)], 16)
    add('Brücke F15f -> F30', [bolt('f15f', 1), bolt('f30', 1)], 16)
    add('F30 -> X2 (Rückwand)', [bolt('f30', 0), rear], 16)
    add('ZL180 Spule -> Steuerseite (Ausschnitt)', [(pp['zl180']['x'], pp['zl180']['y']), notch], 0.5)
    add('6-fach -> Steuerseite F15a/F15b (Ausschnitt)', cross((pp['fuse6']['x'], pp['fuse6']['y']), notch), 1.0)
    add('Batterie (Rückwand) -> Schiene große Klemme', [rear, next((c['x'], c['y']) for c in car['clamps'] if c['kind'] == 'big')], 25)
    return out


# --- solids --------------------------------------------------------------------------------------------------
def solid_box(a):
    return Pos((a[0] + a[1]) / 2, (a[2] + a[3]) / 2, (a[4] + a[5]) / 2) * Box(a[1] - a[0], a[3] - a[2], a[5] - a[4])


def solid_bolt(b, h=10.0, r=None):
    r = r or (3.0 if 'M6' in b['thread'] else 2.5)
    return Pos(b['x'], b['y'], b['z'] - h / 2) * Cylinder(r, h)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    out = dict(source='tools/relaisbox_load.py', note='Vorschlag Claude 2026-12-23, Träger nach Ist-Massen User 2026-12-23',
               box=dict(z0=Z0, z_flange=Z_FLANGE, z_under=Z_UNDER, lid=LID, y_in=LY_IN, y_out=LY_OUT, y_out_meas=LY_OUT_MEAS,
                        open_y=OPEN_Y, open_x=OPEN_X, x_in=X_IN, wall_bottom=WALL_BOTTOM, notch=NOTCH, beams=BEAMS),
               rules=dict(clr_steel=CLR_STEEL, wrench_r=WRENCH_R, fuse_margin=FUSE_MARGIN, rear_free=REAR_FREE),
               carrier=CARRIER, variants=[],
               elsewhere=[dict(key=k, name=LIB[k]['name'], size=LIB[k]['size'],
                               where='Steuerseite Wanne U (Vorschlag Claude 2026-12-21): neben der Schiene kein Platz mehr') for k in ELSEWHERE])
    all_ok = True
    lines = []
    for v in VARIANTS:
        v = resolve(v)
        car = carrier(v['end'])
        parts, res, free = check_variant(v, car)
        fails = [r for r in res if r['level'] == 'FAIL']
        all_ok &= not fails or v.get('compare', False)
        lines.append(f'== Variante {v["key"]} ({v["title"]}): {len(fails)} FAIL, {sum(r["level"] == "HINW" for r in res)} HINW')
        lines += [f'{r["level"]:4} {r["text"]}' for r in res]
        rt = routes(v, parts, car, free)
        lines += [f'     Leitung {r["name"]}: {r["mm2"] or "?"} mm2, Weg {r["way"]}, Länge ca. {r["len"]:.0f} (Hypothese)' for r in rt]
        solids = [solid_box(it['aabb']) for it in car['items']]
        export_stl(Compound(solids), str(OUT / f'traeger-{v["end"]}.stl'))
        ps = []
        for p in parts:
            ps += [solid_box(b['aabb']) for b in p['boxes']] + [solid_bolt(b) for b in p['bolts']]
        export_stl(Compound(ps), str(OUT / f'variante-{v["key"]}.stl'))
        out['variants'].append(dict(
            key=v['key'], end=v['end'], title=v['title'], why=v['why'], fails=len(fails), compare=v.get('compare', False),
            carrier=dict(items=car['items'], fuses=car['fuses'], clamps=car['clamps'], stl=f'traeger-{v["end"]}.stl'),
            parts=[dict(key=p['key'], label=p['label'], name=p['name'], short=p['short'], color=p['color'],
                        env=[round(a, 1) for a in p['env']],
                        boxes=[dict(aabb=[round(a, 1) for a in b['aabb']], sub=b['sub']) for b in p['boxes']],
                        bolts=[dict(b, x=round(b['x'], 1), y=round(b['y'], 1), z=round(b['z'], 1)) for b in p['bolts']],
                        fuse_field=p['fuse_field']) for p in parts],
            checks=res, routes=rt, stl=f'variante-{v["key"]}.stl'))
    (OUT / 'layout.json').write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print('\n'.join(lines))
    print('ALLE PRUEFUNGEN OK (C ist nur Vergleich)' if all_ok else 'PRUEFUNG FEHLGESCHLAGEN (Details oben, Viewer zeigt sie je Variante)')
    raise SystemExit(0 if all_ok else 1)


if __name__ == '__main__':
    main()
