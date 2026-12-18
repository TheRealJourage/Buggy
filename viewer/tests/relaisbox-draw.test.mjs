import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel } from '../relaisbox-plan.js';
import { layoutOf } from '../relaisbox-route.js';
import { placePlugs, lanePoints } from '../relaisbox-draw.js';

const dir = new URL('..', import.meta.url);
const side = JSON.parse(readFileSync(new URL('relaisbox-plan.json', dir)));
const files = Object.fromEntries(side.files.map((f) => [f, JSON.parse(readFileSync(new URL(`downloads/${f}.harness`, dir)))]));
const model = buildModel(files, side);

test('placePlugs: every layout component fits its parts inside the rect without overlap', () => {
  for (const lay of side.components) {
    const comps = [...model.comps.values()].filter((c) => layoutOf(side, c) === lay);
    if (!comps.length) continue;
    const pl = placePlugs(lay.rect, comps);
    assert.ok(pl, `${lay.id} does not fit`);
    const boxes = [...pl.values()];
    const [x0, y0, x1, y1] = lay.rect;
    for (const b of boxes) assert.ok(b.x >= x0 && b.y >= y0 && b.x + b.w <= x1 + 1e-6 && b.y + b.h <= y1 + 1e-6, lay.id);
    for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
      const a = boxes[i], b = boxes[j];
      assert.ok(a.x + a.w <= b.x + 1e-6 || b.x + b.w <= a.x + 1e-6 || a.y + a.h <= b.y + 1e-6 || b.y + b.h <= a.y + 1e-6, `${lay.id} overlap`);
    }
  }
});

test('placePlugs: returns null when nothing fits', () => {
  assert.equal(placePlugs([0, 0, 5, 5], [{ pins: new Array(40).fill(0).map((_, i) => ({ idx: i + 1 })) }]), null);
});

test('lanePoints: lanes sit symmetric around the segment, normal of the a->b direction', () => {
  const pts = [[0, 0], [10, 0]];
  assert.deepEqual(lanePoints(pts, 1, 3), [[0, 0], [10, 0]]);
  const l0 = lanePoints(pts, 0, 3);
  assert.ok(Math.abs(l0[0][1] + 0.7) < 1e-9 && Math.abs(l0[1][1] + 0.7) < 1e-9);
  const v = lanePoints([[0, 0], [0, 10]], 2, 3);
  assert.ok(Math.abs(v[0][0] + 0.7) < 1e-9);
});
