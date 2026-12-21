"""One-time migration (2026-12-21, does not run again): Box.harness coil side without Steuerstecker.

Plan User 2026-12-21: JST XH plugs on the ULN driver board (per chip OUT1-6 on a 6-pin plug, the three OUT7
on a 3-pin plug), violet-white 0.5 mm2 crimped straight into the XH contacts (tested by the User), one wire
per coil from the plug to relay pin 85. The two Steuerstecker at the carrier are removed:
  - Relais nn/85 -> Steuerstecker -> ULN  becomes  Relais nn/85 -> JST pin
  - Motor-Relais 19: 85 -> Speeduino Pin 31 and X7/5 -> 86 as single wires
  - grey Spulen-Plus wire of each Leiste joins the FK1 red wire in a splice (Vorschlag Claude)
Lengths: Vorschlag Claude 2026-12-21 (Vault Relaisbox.md, Hypothese).
Writes WiringDiagram/harness.design/Box.harness and the copy in viewer/downloads/.
"""
import json
import os
import random
import re
import string

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'WiringDiagram', 'harness.design', 'Box.harness')
COPY = os.path.join(ROOT, 'viewer', 'downloads', 'Box.harness')

doc = json.load(open(SRC, encoding='utf-8'))
used = {c['id'] for c in doc['connectors']} | {w['id'] for w in doc['wires']} | {s['id'] for s in doc.get('splices', [])}
for c in doc['connectors']:
    used |= {cv['id'] for cv in c.get('cavities', [])}


def new_id():
    while True:
        i = ''.join(random.choice(string.ascii_letters + string.digits + '_-') for _ in range(6))
        if i not in used:
            used.add(i)
            return i


def conn(prefix):
    hits = [c for c in doc['connectors'] if c['label'].startswith(prefix)]
    assert len(hits) == 1, (prefix, len(hits))
    return hits[0]


def wire(pattern):
    hits = [w for w in doc['wires'] if re.search(pattern, w['identLabel'])]
    assert len(hits) == 1, (pattern, len(hits))
    return hits[0]


def cav(c, idx):
    return c['cavities'][idx - 1]['id']


assert not any(c['label'].startswith('Treiberplatine JST') for c in doc['connectors']), 'already migrated'
uln = conn('Treiberplatine ULN2003 Ausgaenge')
st_in, st_out = conn('Steuerstecker Leiste innen'), conn('Steuerstecker Leiste aussen')
x = uln['schematicPosition']['x'] + 400
y0 = uln['schematicPosition']['y']

# JST plugs on the driver board
jst = {}
for k, (name, pins) in enumerate([('A', 6), ('B', 6), ('C', 6), ('OUT7', 3)]):
    if name == 'OUT7':
        label = 'Treiberplatine JST XH OUT7 (3-pol, Stiftleiste auf der Platine, Plan User 2026-12-21)'
        sig = ['1 A OUT7 (Pin 10, kurze Ader auf der Platine)', '2 B OUT7 (Pin 10, kurze Ader auf der Platine)', '3 C OUT7 (Pin 10, kurze Ader auf der Platine)']
    else:
        label = f'Treiberplatine JST XH {name} (6-pol, Stiftleiste auf der Platine, Plan User 2026-12-21)'
        sig = [f'{i} {name} OUT{i} (Pin {17 - i})' for i in range(1, 7)]
    c = {'id': new_id(), 'label': label, 'schematicPosition': {'x': x, 'y': y0 + k * 300},
         'cavities': [{'id': new_id(), 'signal': s} for s in sig]}
    doc['connectors'].append(c)
    jst[name] = c


def jst_pin(out):  # 'A OUT3' -> (connector, pin)
    chip, n = out.split(' OUT')
    n = int(n)
    return (jst['OUT7'], 'ABC'.index(chip) + 1) if n == 7 else (jst[chip], n)


def length(row):
    return 680 + 30 * row  # Relaisbox.md 2026-12-21: row 1 = 710 mm, +30 mm per row (Hypothese)


m_cm = lambda mm: f'{mm / 1000:.2f}'.replace('.', ',')
removed = []

# coil minus of the ULN relays
for n in range(1, 21):
    if n == 19:
        continue
    relay = conn(f'Relais {n:02d} ')
    row = int(re.search(r'Reihe (\d+)', relay['label']).group(1))
    w_rel = wire(rf'Relais {n:02d}/85 -> Steuerstecker Pin \d+$')
    st = st_in if n % 2 else st_out
    st_end = w_rel['target'] if w_rel['target']['id'] == st['id'] else w_rel['source']
    pin = next(i for i, cv in enumerate(st['cavities']) if cv['id'] == st_end['handle']) + 1
    cands = [w for w in doc['wires'] if st['id'] in (w['source']['id'], w['target']['id'])
             and st_end['handle'] in (w['source']['handle'], w['target']['handle']) and w is not w_rel]
    assert len(cands) == 1, (n, len(cands))
    w_uln = cands[0]
    out = re.search(r'ULN ([ABC] OUT\d)', w_uln['identLabel']).group(1)
    c, p = jst_pin(out)
    rel_end = 'source' if w_rel['source']['id'] == relay['id'] else 'target'
    other = 'target' if rel_end == 'source' else 'source'
    w_rel[other] = {'id': c['id'], 'handle': cav(c, p)}
    short = 'OUT7' if c is jst['OUT7'] else c['label'].split()[3]
    w_rel['identLabel'] = f'[Plan User] 0,5 mm2 Relais {n:02d}/85 -> JST {short}/{p} (ULN {out}), ca. {m_cm(length(row))} m Zuschnitt (Hypothese)'
    doc['wires'].remove(w_uln)
    removed.append(w_uln['id'])

# Parkmodus-Relais 85 (Steuerseite): from ULN A OUT7 to the 3-pin plug pin 1
wp = wire(r'Parkmodus.*ULN A OUT7|ULN A OUT7.*Parkmodus')
e = 'source' if wp['source']['id'] == uln['id'] else 'target'
assert wp[e]['handle'] == cav(uln, 7)
wp[e] = {'id': jst['OUT7']['id'], 'handle': cav(jst['OUT7'], 1)}
wp['identLabel'] = '[Vorschlag] 0,5 mm2 Parkmodus 85 -> JST OUT7/1 (ULN A OUT7), ca. 0,72 m Zuschnitt (Hypothese)'

# Motor-Relais 19: single wires to Speeduino Pin 31 and from X7/5
w85 = wire(r'Motor-Relais 19/85 -> Steuerstecker innen Pin 10')
w31 = wire(r'Steuerstecker Pin 10 -> Speeduino Pin 31')
end31 = w31['target'] if w31['target']['id'] != st_in['id'] else w31['source']
end85 = 'target' if w85['target']['id'] == st_in['id'] else 'source'
w85[end85] = end31
w85['identLabel'] = '[Vorschlag] 0,5 mm2 Motor-Relais 19/85 -> Speeduino Pin 31 (Pumpenausgang, Zuordnung festgelegt 2026-11-01), ca. 1,07 m Zuschnitt (Hypothese)'
doc['wires'].remove(w31)
removed.append(w31['id'])
wx7 = wire(r'X7/5 Motor-Schalter -> Steuerstecker innen Pin 12')
w86 = wire(r'Steuerstecker Pin 12 -> Motor-Relais 19/86')
end86 = w86['target'] if w86['target']['id'] != st_in['id'] else w86['source']
endx = 'target' if wx7['target']['id'] == st_in['id'] else 'source'
wx7[endx] = end86
wx7['identLabel'] = '[Vorschlag] 0,5 mm2 X7/5 Motor-Schalter -> Motor-Relais 19/86 (Leitung festgelegt 2026-11-01; Schleife 17 -> 19 darf nicht existieren: pruefen), ca. 1,00 m Zuschnitt (Hypothese)'
doc['wires'].remove(w86)
removed.append(w86['id'])

# Spulen-Plus: grey + FK1 red joined in one splice per Leiste
for st, side_de in [(st_in, 'innen'), (st_out, 'aussen')]:
    on11 = [w for w in doc['wires'] if st['id'] in (w['source']['id'], w['target']['id'])
            and cav(st, 11) in (w['source']['handle'], w['target']['handle'])]
    assert len(on11) == 2, (side_de, len(on11))
    sp = {'id': new_id(), 'schematicPosition': {'x': st['schematicPosition']['x'], 'y': st['schematicPosition']['y'] - 200}}
    doc.setdefault('splices', []).append(sp)
    for w in on11:
        e = 'source' if w['source']['id'] == st['id'] else 'target'
        w[e] = {'id': sp['id']}
        if w['color'] == 'Gray':
            w['identLabel'] = f'[gebaut] Schleife {side_de}: graues Kabel -> Relais {"01" if side_de == "innen" else "02"}/86 (Querschnitt messen; Ende am Spleiß Spulen-Plus {side_de}, Vorschlag Claude 2026-12-21)'
        else:
            w['identLabel'] = f'[Vorschlag] 1,0 mm2 FK1 +12V_STEUER -> Spleiß Spulen-Plus {side_de} (mit dem grauen Kabel, ersetzt Steuerstecker Pin 11)'

# nothing may still end at the Steuerstecker; then remove them
for st in (st_in, st_out):
    left = [w['identLabel'] for w in doc['wires'] if st['id'] in (w['source']['id'], w['target']['id'])]
    assert not left, left
    doc['connectors'].remove(st)

text = json.dumps(doc, indent=2, ensure_ascii=False) + '\n'
for path in (SRC, COPY):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    os.replace(tmp, path)
print('removed wires', len(removed), 'wires now', len(doc['wires']), 'connectors', len(doc['connectors']))
