import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { parseHarness, parseLabel } from '../strang.js';

const load = (f) => JSON.parse(readFileSync(new URL(`../../WiringDiagram/harness.design/${f}.harness`, import.meta.url), 'utf8'));

test('parseLabel reads cross-section and length', () => {
  assert.deepEqual(parseLabel('X7/1, 0,5 mm2, ca. 2,4 m'), { mm2: 0.5, lengthM: 2.4, colorOpen: false });
  assert.deepEqual(parseLabel('1,0 mm2, Farbe offen'), { mm2: 1, lengthM: null, colorOpen: true });
  assert.deepEqual(parseLabel(''), { mm2: null, lengthM: null, colorOpen: false });
});

test('Strang: 32 wires, X1B/9+10 branch to the middle, X1B/12 reserve runs through', () => {
  const d = parseHarness(load('Strang'));
  assert.equal(d.wires.length, 32);
  assert.equal(d.groups.length, 5);
  const mid = d.wires.filter((w) => w.to.compLabel.startsWith('Abzweig Mitte'));
  assert.deepEqual(mid.map((w) => w.from.pin).sort(), [10, 9]);
  assert.ok(mid.every((w) => w.lengthM == null && w.mm2 != null));
  const rest = d.wires.filter((w) => !mid.includes(w));
  assert.ok(rest.every((w) => w.from.pin && w.from.pin === w.to.pin && w.lengthM != null));
  const res = d.wires.find((w) => w.label.startsWith('X1B/12'));
  assert.equal(res.colorName, 'blau-weiß');
});

test('Strang cut list matches the order (grey 0.5 = 6 wires, white 1.5 = 1)', () => {
  const cut = parseHarness(load('Strang')).cutList;
  const find = (c, mm) => cut.find((e) => e.colorName === c && e.mm2 === mm);
  assert.equal(find('grau', 0.5).count, 6);
  assert.equal(find('weiß', 1.5).count, 1);
  assert.equal(find('rot', 1).count, 1);
  assert.equal(find('schwarz', 0.5).count, 1);
});

test('all harness files parse without unresolved endpoints', () => {
  for (const f of ['Front', 'Heck', 'Box', 'Lenkbox']) {
    const d = parseHarness(load(f));
    assert.ok(d.wires.length > 0, f);
    assert.ok(d.wires.every((w) => !w.from.compLabel.startsWith('?') && !w.to.compLabel.startsWith('?')), f);
  }
});

test('leading pin number is stripped from the cavity signal', () => {
  const w = parseHarness(load('Strang')).wires.find((x) => x.label.startsWith('X7/3'));
  assert.equal(w.from.signal, '+5 V kleine Schiene -> Front-Nucleo E5V');
});
