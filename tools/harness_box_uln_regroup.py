"""One-time migration (2026-12-21, does not run again): ULN channels grouped by Leiste (User 2026-12-21).

JST A = relays 1, 3, 5, 7, 9, 11 (innen, rows 1-6) on A OUT1-6; JST B = relays 2..12 (aussen, rows 1-6) on B OUT1-6;
JST C = relays 13..18 (rows 7-9) on C OUT1-6; JST OUT7: A7 Parkmodus (unchanged), B7 relay 20 (Servo), C7 free.
Only the plug end of each 85 wire moves; colours, cross-sections and cut lengths stay.
"""
import json
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'WiringDiagram', 'harness.design', 'Box.harness')
COPY = os.path.join(ROOT, 'viewer', 'downloads', 'Box.harness')

NEW = {**{n: ('A', i + 1) for i, n in enumerate([1, 3, 5, 7, 9, 11])},
       **{n: ('B', i + 1) for i, n in enumerate([2, 4, 6, 8, 10, 12])},
       **{n: ('C', i + 1) for i, n in enumerate([13, 14, 15, 16, 17, 18])},
       20: ('OUT7', 2)}

doc = json.load(open(SRC, encoding='utf-8'))
jst = {}
for c in doc['connectors']:
    m = re.match(r'Treiberplatine JST XH (\S+) ', c['label'])
    if m:
        jst[m.group(1)] = c
assert sorted(jst) == ['A', 'B', 'C', 'OUT7'], sorted(jst)
ids = {c['id'] for c in jst.values()}

for n, (plug, pin) in NEW.items():
    hits = [w for w in doc['wires'] if re.match(rf'\[Plan User\] 0,5 mm2 Relais {n:02d}/85 -> JST ', w['identLabel'])]
    assert len(hits) == 1, (n, len(hits))
    w = hits[0]
    end = 'source' if w['source']['id'] in ids else 'target'
    assert w[end]['id'] in ids
    c = jst[plug]
    w[end] = {'id': c['id'], 'handle': c['cavities'][pin - 1]['id']}
    out = f'{"ABC"[pin - 1]} OUT7' if plug == 'OUT7' else f'{plug} OUT{pin}'
    w['identLabel'] = re.sub(r'-> JST \S+ \(ULN [ABC] OUT\d\)', f'-> JST {plug}/{pin} (ULN {out})', w['identLabel'])
    assert f'JST {plug}/{pin} (ULN {out})' in w['identLabel'], w['identLabel']

# every JST pin carries at most one wire
for c in jst.values():
    for cv in c['cavities']:
        k = sum(1 for w in doc['wires'] for e in ('source', 'target') if w[e]['id'] == c['id'] and w[e].get('handle') == cv['id'])
        assert k <= 1, (c['label'], cv['signal'], k)

text = json.dumps(doc, indent=2, ensure_ascii=False) + '\n'
for path in (SRC, COPY):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    os.replace(tmp, path)
print('regrouped', len(NEW), 'wires')
