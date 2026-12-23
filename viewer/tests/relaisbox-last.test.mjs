import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, existsSync } from 'node:fs';

const dir = new URL('..', import.meta.url);
const L = JSON.parse(readFileSync(new URL('downloads/relaisbox-last/layout.json', dir)));
const html = readFileSync(new URL('relaisbox.html', dir), 'utf8');

test('load side layout: proposal variants pass, every referenced STL exists', () => {
  assert.ok(L.variants.length >= 2);
  for (const v of L.variants) {
    if (!v.compare) assert.equal(v.checks.filter((c) => c.level === 'FAIL').length, 0, `variant ${v.key} has FAIL checks`);
    for (const f of [v.stl, v.carrier.stl]) assert.ok(existsSync(new URL(`downloads/relaisbox-last/${f}`, dir)), f);
  }
});

test('load side layout: parts stay inside the load channel and do not overlap', () => {
  const { x_in, y_in, y_out, z0, z_flange } = L.box;
  for (const v of L.variants) {
    const boxes = [...v.carrier.items.filter((i) => i.key !== 'bus-metal').map((i) => i.aabb), ...v.parts.map((p) => p.env)];
    for (const a of boxes) assert.ok(a[0] >= -x_in - 1e-6 && a[1] <= x_in + 1e-6 && a[2] >= y_in - 1e-6 && a[3] <= y_out + 1e-6 && a[4] >= z0 - 1e-6 && a[5] <= z_flange + 1e-6, `${v.key} outside`);
    for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
      const a = boxes[i], b = boxes[j];
      const apart = a[1] <= b[0] || b[1] <= a[0] || a[3] <= b[2] || b[3] <= a[2] || a[5] <= b[4] || b[5] <= a[4];
      assert.ok(apart, `${v.key}: boxes ${i} and ${j} overlap`);
    }
  }
});

test('relaisbox.html draws the load side from layout.json, old placeholders gone', () => {
  assert.match(html, /downloads\/relaisbox-last\//);
  assert.doesNotMatch(html, /Steuerleitungs-Stecker/);
  assert.doesNotMatch(html, /CARRIER_W = 120/);
  for (const v of L.variants) assert.match(html, new RegExp(`data-var="${v.key}"`));
});
