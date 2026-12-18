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

test('real data: worst-case lengths (path + far corners + allowance), intern = w+h+allowance, outside = null', () => {
  const r = routeWires(model, side);
  const allow = side.rules.wireAllowanceMm;
  const comp = (id) => side.components.find((c) => c.id === id);
  const far = (c) => {
    const a = r.graph.nodes.get(c.anchor), [x0, y0, x1, y1] = c.rect;
    return Math.max(...[[x0, y0], [x1, y0], [x0, y1], [x1, y1]].map(([x, y]) => Math.abs(x - a.x) + Math.abs(y - a.y)));
  };
  let outside = 0, routed = 0, inside = 0;
  for (const [id, rt] of r.routes) {
    assert.equal(typeof rt.outside, 'boolean', id);
    const c = comp(rt.from);
    if (rt.intern) {
      if (c.side === 'aus') { outside++; assert.equal(rt.outside, true, id); assert.equal(rt.lengthMm, null, id); continue; }
      inside++;
      assert.equal(rt.outside, false, id);
      assert.equal(rt.lengthMm, Math.round((c.rect[2] - c.rect[0] + c.rect[3] - c.rect[1] + 2 * allow) / 10) * 10, id);
      continue;
    }
    routed++;
    assert.equal(rt.outside, false, id);
    assert.equal(rt.lengthMm % 10, 0, id);
    assert.ok(Math.abs(rt.lengthMm - (rt.pathMm + far(c) + far(comp(rt.to)) + 2 * allow)) <= 5, id);
  }
  assert.ok(outside > 0 && routed > 0 && inside > 0, `${outside}/${routed}/${inside}`);
});

test('real data: Masseband and CAN onward wires are outside the box', () => {
  const r = routeWires(model, side);
  const outs = [...r.routes].filter(([, rt]) => rt.outside);
  assert.ok(outs.length >= 1);
  assert.ok(outs.some(([, rt]) => rt.from === 'd_can'), 'd_can');
  const mass = model.wires.filter((w) => w.file === 'Box' && /Masseband/.test(model.pins.get(w.a).comp.label + model.pins.get(w.b).comp.label));
  assert.ok(mass.length);
  for (const w of mass) {
    const rt = r.routes.get(w.id);
    assert.equal(rt.outside, rt.intern && side.components.find((c) => c.id === rt.from).side === 'aus', w.label);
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
