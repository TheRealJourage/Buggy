"""One-time migration (2026-12-21, does not run again): cut length of the 85 wires to the outer row (even relays)
+150 mm for crossing the carrier (width 12-15 cm, 15 cm taken; User 2026-12-21: "Ja"). Hypothese, not measured."""
import json
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'WiringDiagram', 'harness.design', 'Box.harness')
COPY = os.path.join(ROOT, 'viewer', 'downloads', 'Box.harness')

doc = json.load(open(SRC, encoding='utf-8'))
done = 0
for w in doc['wires']:
    m = re.match(r'\[Plan User\] 0,5 mm2 Relais (\d+)/85 -> JST ', w['identLabel'])
    if not m or int(m.group(1)) % 2:
        continue
    n = int(m.group(1))
    lm = re.search(r'ca\. (\d),(\d\d) m Zuschnitt \(Hypothese\)', w['identLabel'])
    old = int(lm.group(1)) * 1000 + int(lm.group(2)) * 10
    row = (n + 1) // 2
    assert old == 680 + 30 * row, (n, old, 'already migrated?')
    new = old + 150
    w['identLabel'] = w['identLabel'].replace(lm.group(0), f'ca. {new // 1000},{new % 1000 // 10:02d} m Zuschnitt (Hypothese, außen +150 mm Querung)')
    done += 1
assert done == 10, done

text = json.dumps(doc, indent=2, ensure_ascii=False) + '\n'
for path in (SRC, COPY):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    os.replace(tmp, path)
print('outer row +150 mm:', done, 'wires')
