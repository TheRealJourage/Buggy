import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel } from '../relaisbox-plan.js';
import { buildGraph, shortestPath, routeWires, segPoints, polyLength, layoutOf } from '../relaisbox-route.js';

const dir = new URL('..', import.meta.url);
const side = JSON.parse(readFileSync(new URL('relaisbox-plan.json', dir)));
const files = Object.fromEntries(side.files.map((f) => [f, JSON.parse(readFileSync(new URL(`downloads/${f}.harness`, dir)))]));
const model = buildModel(files, side);

const square = {
  components: [],
  nodes: [{ id: 'a', x: 0, y: 0 }, { id: 'b', x: 10, y: 0 }, { id: 'c', x: 10, y: 10 }, { id: 'd', x: 0, y: 10 }, { id: 'e', x: 99, y: 99 }],
  segments: [
    { id: 'ab', a: 'a', b: 'b' }, { id: 'bc', a: 'b', b: 'c' },
    { id: 'ad', a: 'a', b: 'd', via: [[-50, 0], [-50, 10]] }, { id: 'dc', a: 'd', b: 'c' },
  ],
};

test('segment length follows via points', () => {
  const g = buildGraph(square);
  assert.equal(g.segs.get('ad').len, 110);
  assert.equal(polyLength(segPoints(g.segs.get('ab'), g.nodes)), 10);
});

test('shortestPath picks the shorter branch, segments in travel order, null when unreachable', () => {
  const g = buildGraph(square);
  const p = shortestPath(g, 'a', 'c');
  assert.deepEqual(p.segs, ['ab', 'bc']);
  assert.deepEqual(p.nodes, ['a', 'b', 'c']);
  assert.equal(p.len, 20);
  assert.deepEqual(shortestPath(g, 'c', 'a').segs, ['bc', 'ab']);
  assert.equal(shortestPath(g, 'a', 'e'), null);
  assert.equal(shortestPath(g, 'a', 'nope'), null);
});

test('buildGraph reports segments with missing nodes and missing anchors', () => {
  const g = buildGraph({ ...square, segments: [...square.segments, { id: 'x', a: 'a', b: 'zz' }], components: [{ id: 'k', anchor: 'qq' }] });
  assert.equal(g.problems.length, 2);
});

test('real data: every Box wire is routed, no problems', () => {
  const r = routeWires(model, side);
  assert.deepEqual(r.problems, []);
  const box = model.wires.filter((w) => w.file === 'Box');
  assert.equal(r.routes.size, box.length);
  for (const w of box) {
    const rt = r.routes.get(w.id);
    if (!rt.intern) assert.ok(rt.segs.length >= 1, w.label);
  }
});

test('real data: lengths are multiples of 10 and at least the anchor distance plus allowance', () => {
  const r = routeWires(model, side);
  const allow = side.rules.wireAllowanceMm;
  for (const [id, rt] of r.routes) {
    assert.equal(rt.lengthMm % 10, 0, id);
    if (rt.intern) { assert.equal(rt.lengthMm, 2 * allow); continue; }
    const a = r.graph.nodes.get(side.components.find((c) => c.id === rt.from).anchor);
    const b = r.graph.nodes.get(side.components.find((c) => c.id === rt.to).anchor);
    assert.ok(rt.lengthMm + 5 >= Math.hypot(a.x - b.x, a.y - b.y) + 2 * allow, id);
  }
});

test('real data: bundle contents match the routes', () => {
  const r = routeWires(model, side);
  const fromRoutes = [...r.routes.values()].reduce((s, rt) => s + rt.segs.length, 0);
  const fromBundles = [...r.bundles.values()].reduce((s, ws) => s + ws.length, 0);
  assert.equal(fromBundles, fromRoutes);
});

test('every component with harness parts has an anchor node; every mapped Box part has a layout', () => {
  const ids = new Set(side.nodes.map((n) => n.id));
  for (const c of side.components) if ((c.harness ?? []).length) assert.ok(ids.has(c.anchor), c.id);
  for (const c of model.comps.values()) if (c.file === 'Box' && model.wires.some((w) => model.pins.get(w.a).comp === c || model.pins.get(w.b).comp === c)) assert.ok(layoutOf(side, c), c.label);
});

test('geometry: segments are axis-parallel, avoid component interiors, cross the divider only at a notch', () => {
  const g = buildGraph(side);
  const [s0, s1] = side.box.stegU;
  for (const seg of g.segs.values()) {
    const pts = segPoints(seg, g.nodes);
    for (let i = 0; i < pts.length - 1; i++) {
      const [[x1, y1], [x2, y2]] = [pts[i], pts[i + 1]];
      assert.ok(x1 === x2 || y1 === y2, `${seg.id} not axis-parallel`);
      for (const c of side.components) {
        const [rx0, ry0, rx1, ry1] = c.rect.map((v, k) => v + (k < 2 ? 0.5 : -0.5));
        const hit = x1 === x2
          ? x1 > rx0 && x1 < rx1 && Math.max(y1, y2) > ry0 && Math.min(y1, y2) < ry1
          : y1 > ry0 && y1 < ry1 && Math.max(x1, x2) > rx0 && Math.min(x1, x2) < rx1;
        assert.ok(!hit, `${seg.id} crosses ${c.id}`);
      }
      const inSteg = Math.max(x1, x2) > s0 && Math.min(x1, x2) < s1;
      if (inSteg) assert.ok(y1 === y2 && side.box.notchesV.some((v) => Math.abs(y1 - v) <= 40), `${seg.id} crosses the divider outside a notch`);
    }
  }
});
