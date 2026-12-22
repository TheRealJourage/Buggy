"""One-time migration (2026-12-22, does not run again): OUT7 plug off the driver board.

Festgelegt (User 2026-12-22): the driver board is a stripboard with strips running straight down from the chip pins;
JST A/B/C sit directly below pins 16-11 of their own chip. Pin 10 (OUT7) of each chip gets a single wire to an
external 3-pin plug that does not sit on the board. Renames the OUT7 part in Box.harness (+ copy) and relaisbox-plan.json.
"""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'WiringDiagram', 'harness.design', 'Box.harness')
COPY = os.path.join(ROOT, 'viewer', 'downloads', 'Box.harness')
PLAN = os.path.join(ROOT, 'viewer', 'relaisbox-plan.json')
OLD = 'Treiberplatine JST XH OUT7 (3-pol, Stiftleiste auf der Platine, Plan User 2026-12-21)'
NEW = 'Treiberplatine JST XH OUT7 (3-pol, externer Stecker an Einzeladern von Pin 10, nicht auf der Platine, Festgelegt User 2026-12-22)'


def write(path, obj, indent):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(json.dumps(obj, indent=indent, ensure_ascii=False) + '\n')
    os.replace(tmp, path)


doc = json.load(open(SRC, encoding='utf-8'))
hits = [c for c in doc['connectors'] if c['label'] == OLD]
assert len(hits) == 1, 'already migrated?'
c = hits[0]
c['label'] = NEW
for i, chip in enumerate('ABC'):
    old = f'{i + 1} {chip} OUT7 (Pin 10, kurze Ader auf der Platine)'
    assert c['cavities'][i]['signal'] == old, c['cavities'][i]['signal']
    c['cavities'][i]['signal'] = f'{i + 1} {chip} OUT7 (Pin 10, Einzelader von der Platine)'
write(SRC, doc, 2)
write(COPY, doc, 2)

plan = json.load(open(PLAN, encoding='utf-8'))
n = 0


def walk(o):
    global n
    if isinstance(o, dict):
        for k, v in o.items():
            if v == OLD:
                o[k] = NEW; n += 1
            elif v == 'JST OUT7: kurze Adern auf der Platine':
                o[k] = 'OUT7: Einzeladern von Pin 10 zum externen Stecker (nicht auf der Platine)'; n += 1
            else:
                walk(v)
    elif isinstance(o, list):
        for i, v in enumerate(o):
            if v == OLD:
                o[i] = NEW; n += 1
            else:
                walk(v)


walk(plan)
assert n == 2, n
write(PLAN, plan, 1)
print('migrated, plan entries', n)
