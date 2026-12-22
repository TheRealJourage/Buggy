"""One-time migration (2026-12-22, does not run again): Kl.-15-Verteiler -> 6-way fuse box at the ZL180 + bolt outlets.

Festgelegt User 2026-12-21 (Relaisbox.md "Kl. 15"): 6-way blade fuse box as close as possible to the ZL180 on the load
side; feed ZL180 bolt -> box 2.5 mm2 without its own fuse, short, in protective sleeve; in the box F15a Speeduino,
F15b measurement, F15d one 12 V socket, F15e valve box, 2 spare. Directly at the ZL180 output bolt: F30 80 A -> X2,
F15f EPB (own wire), F15c fan (variant A/B open). Wire colour of the 2.5 mm2 feed = Vorschlag Claude (blue like the
built 2.5 mm2 relay -> fuse wires).
"""
import json
import os
import random
import string

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'WiringDiagram', 'harness.design', 'Box.harness')
COPY = os.path.join(ROOT, 'viewer', 'downloads', 'Box.harness')

doc = json.load(open(SRC, encoding='utf-8'))
used = {c['id'] for c in doc['connectors']} | {x['id'] for c in doc['connectors'] for x in c['cavities']} | {w['id'] for w in doc['wires']} | {s['id'] for s in doc['splices']}
rnd = random.Random(20261222)


def nid():
    while True:
        s = ''.join(rnd.choice(string.ascii_letters + string.digits + '_-') for _ in range(6))
        if s not in used:
            used.add(s)
            return s


def one(pred, items, what):
    hits = [x for x in items if pred(x)]
    assert len(hits) == 1, (what, len(hits))
    return hits[0]


old = one(lambda c: c['label'] == 'Kl.-15-Verteiler (Vorschlag)', doc['connectors'], 'Verteiler')
zl = one(lambda c: c['label'] == 'ZL180 Kl.-15-Relais (200 A)', doc['connectors'], 'ZL180')
zl_out = zl['cavities'][1]
assert zl_out['signal'].startswith('2 Bolzen Ausgang Kl. 15')
ocav = {x['signal'].split()[0]: x['id'] for x in old['cavities']}


def conn(label, x, y, signals):
    c = {'id': nid(), 'label': label, 'schematicPosition': {'x': x, 'y': y}, 'cavities': [{'id': nid(), 'signal': s} for s in signals]}
    doc['connectors'].append(c)
    return c


kasten = conn('Kl.-15-Sicherungskasten 6-fach am ZL180 (gekauft 2026-12-21, Lage Vorschlag)', 3600, 3000, [
    '1 Eingang Bolzen: 2,5 mm2 vom ZL180-Ausgang (ohne eigene Sicherung)',
    '2 F15a aus: Speeduino',
    '3 F15b aus: Kl.-15-Messung J6/3 + Luefter-Pull-up J1/1',
    '4 F15d aus: 12-V-Dose an der Box (1 Stueck)',
    '5 F15e aus: Ventilbox 12 V Steuerung',
    '6 Platz 5 Reserve',
    '7 Platz 6 Reserve',
])
f30 = conn('Sicherung F30 80 A am ZL180-Bolzen (X2, Halter offen)', 4500, 3000, ['1 ein ZL180-Ausgang', '2 aus -> X2'])
f15c = conn('Sicherung F15c Luefter am ZL180-Bolzen (Variante A/B offen)', 4500, 3300, ['1 ein ZL180-Ausgang', '2 aus -> Luefter-Leistung (offen)'])
f15f = conn('Sicherung F15f EPB am ZL180-Bolzen (eigene Leitung, Wert offen)', 4500, 3600, ['1 ein ZL180-Ausgang', '2 aus -> Ventilbox EPB'])


def end(c, n):
    return {'id': c['id'], 'handle': c['cavities'][n - 1]['id']}


# re-point the wires of the old distributor
MOVE = {'1': end(kasten, 1), '2': end(f30, 2), '3': end(kasten, 2), '4': end(kasten, 3), '7': end(kasten, 5), '8': end(f15f, 2)}
moved = 0
for w in doc['wires']:
    for e in ('source', 'target'):
        if w[e]['id'] == old['id']:
            num = next(k for k, v in ocav.items() if v == w[e]['handle'])
            w[e] = MOVE[num]
            moved += 1
assert moved == 7, moved

feed = one(lambda w: w['identLabel'].startswith('[Vorschlag] 16 mm2 ZL180 Ausgang -> Kl.-15-Verteiler'), doc['wires'], 'feed')
feed['identLabel'] = '[festgelegt] 2,5 mm2 ZL180-Bolzen -> 6-fach-Kasten Eingang (ohne eigene Sicherung, kurz, Schutzschlauch; Festgelegt User 2026-12-21; Farbe blau = Vorschlag wie gebaute 2,5 mm2 Relais -> Sicherung)'
feed['color'] = 'Blue'
feed.pop('stripeColor', None)
x2 = one(lambda w: w['identLabel'].startswith('[festgelegt] 16 mm2 rot F30 80 A -> X2'), doc['wires'], 'X2')
x2['identLabel'] = '[festgelegt] 16 mm2 rot F30 80 A -> X2 nach vorn (festgelegt 2026-10-19; F30 direkt am ZL180-Bolzen, Festgelegt User 2026-12-21)'
epb = one(lambda w: w['identLabel'].startswith('[offen] F15f -> Ventilbox 12 V EPB'), doc['wires'], 'EPB')
epb['identLabel'] = '[offen] F15f -> Ventilbox 12 V EPB (eigene Leitung ab ZL180-Bolzen, Festgelegt User 2026-12-21; EPB-Strom messen, Querschnitt offen)'

for c, label, color in [
    (f30, '[Vorschlag] 16 mm2 rot ZL180-Bolzen -> F30 ein (Halter direkt am Bolzen, so kurz wie moeglich; rot wie X2)', 'Red'),
    (f15c, '[offen] ZL180-Bolzen -> F15c ein (nur Variante A der Strombilanz; Querschnitt und Wert offen)', 'Blue'),
    (f15f, '[offen] ZL180-Bolzen -> F15f ein (Querschnitt und Wert offen)', 'Blue'),
]:
    w = {'id': nid(), 'color': color, 'source': {'id': zl['id'], 'handle': zl_out['id']}, 'target': end(c, 1), 'identLabel': label}
    if color == 'Blue':
        w['stripeColor'] = 'White'
    doc['wires'].append(w)

doc['connectors'].remove(old)
assert not any(w[e]['id'] == old['id'] for w in doc['wires'] for e in ('source', 'target'))
n_out = sum(1 for w in doc['wires'] for e in ('source', 'target') if w[e].get('handle') == zl_out['id'])
assert n_out == 4, n_out

text = json.dumps(doc, indent=2, ensure_ascii=False) + '\n'
for path in (SRC, COPY):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    os.replace(tmp, path)
print('Kl.-15-Verteiler replaced: 7 wires moved, 3 bolt wires added, ZL180 output carries', n_out)
