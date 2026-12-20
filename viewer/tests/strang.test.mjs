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

test('Strang: 34 wires (incl. reserves X1B/12, X3/1, X3/12), pins resolved', () => {
  const d = parseHarness(load('Strang'));
  assert.equal(d.wires.length, 34);
  const blueWhite = d.cutList.find((e) => e.colorName === 'blau-weiß' && e.mm2 === 1);
  assert.equal(blueWhite.count, 3);
  assert.equal(blueWhite.totalM, 5.2);
  assert.ok(d.wires.every((w) => w.from.pin && w.to.pin));
  assert.ok(d.wires.every((w) => w.mm2 != null));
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

test('Strang bundles: one harness Box -> Front with X1B/9+10 as mid-way branches', async () => {
  const { bundleWires, STRANG_BUNDLES } = await import('../strang.js');
  const b = bundleWires(parseHarness(load('Strang')).wires, STRANG_BUNDLES);
  assert.deepEqual(b.map((x) => x.name), ['Kabelbaum Box ↔ Front', 'Verlängerung Box ↔ Heck']);
  assert.equal(b[0].sections.length, 3);
  const x1 = b[0].sections[0];
  assert.match(x1.to, /^X1 Front/);
  assert.deepEqual(x1.wires.filter((w) => w.branch).map((w) => w.from.pin), [9, 10]);
  assert.equal(b[0].sections.reduce((n, s) => n + s.wires.length, 0), 22);
});

test('every Strang connector names its own part, gender and counterpart', async () => {
  const { parseConnector } = await import('../strang.js');
  const doc = load('Strang');
  for (const c of doc.connectors) {
    const p = parseConnector(c.label);
    assert.ok(p.own && p.mate && p.status, c.label);
  }
  const x1 = parseConnector(doc.connectors.find((c) => c.label.startsWith('X1 Front')).label);
  assert.equal(x1.ownGender, 'Buchse');
  assert.equal(x1.mateGender, 'Stift');
  for (const c of doc.connectors.filter((c) => /^(X1B|X7|CAN) /.test(c.label))) {
    const p = parseConnector(c.label);
    assert.notEqual(p.ownGender, p.mateGender, `${c.label}: Buchse must meet Stift`);
  }
});

test('reserve X1B/12: blue-white 1.0 mm2 through to X1/12', () => {
  const w = parseHarness(load('Strang')).wires.find((x) => x.label.startsWith('X1B/12'));
  assert.equal(w.colorName, 'blau-weiß');
  assert.equal(w.mm2, 1);
  assert.equal(w.to.pin, 12);
});
