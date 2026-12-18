# Relaisbox-Verkabelungsplan Neudesign – Bauabschnitt 1 (Viewer) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `viewer/relaisbox-plan.html` becomes a zoomable mm drawing of the relay box with bundles, branches, plugs (Stift/Buchse), single wires in real colours, a crimp list per plug and a wire list with lengths, driven by the existing `.harness` files.

**Architecture:** The sidecar `relaisbox-plan.json` gets a small graph (nodes in mm, segments between them, one anchor node per layout component). A pure module `relaisbox-route.js` routes every Box wire on the shortest path between the anchors of its two components and derives bundle contents and lengths. A DOM module `relaisbox-draw.js` renders the SVG with pan/zoom and three detail levels. `relaisbox-plan.js` keeps model/trace/checks and gains the new checks (no route, plug without gender, thin wire module ↔ fixed without plug, permanent plus on Stift). The HTML page wires it together.

**Tech Stack:** Plain ES modules in the browser (no libraries), `node --test` for tests, Playwright (Python venv `~/.venvs/pw`) for screenshots.

**Spec:** `docs/superpowers/specs/2026-12-18-relaisbox-plan-redesign-design.md`

## Global Constraints

- Code, identifiers, comments, commit messages: English. UI text: German.
- No external libraries; no build step. Files served as-is from `viewer/` at http://dev.home/v/buggy/relaisbox-plan.html.
- Sources stay: `.harness` files are the wire/pin source; `viewer/downloads/*.harness` must equal `WiringDiagram/harness.design/*.harness` (existing test). This plan does **not** change any `.harness` file.
- Every new length is a hypothesis: `rules.wireAllowanceMm` = 100, shown as „Hypothese“.
- Status colours unchanged: gebaut `#4caf50`, festgelegt `#2f8fe0`, Plan User `#b48ce8`, Vorschlag `#e8a33d`, offen `#e05555`.
- Detail levels: level 1 zoom < 1.8, level 2 1.8 ≤ zoom < 4, level 3 zoom ≥ 4.
- Removable modules (spec Teil 2): `nucleo`, `uln`, `klein`, `bremsoder`, `wandler`.
- Rule 1 errors that exist today (35, all "Ohne Stecker …") are expected until Bauabschnitt 2; the test pins their count.
- Git: `git -c safe.directory=/srv/data/projects/buggy …`, commit directly on `main`, end messages with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. core cannot push.
- Tests run from `viewer/`: `cd /srv/data/projects/buggy/viewer && node --test`.

## File Structure

| File | Responsibility |
|---|---|
| `viewer/relaisbox-plan.json` (modify) | + `nodes`, `segments`, `components[].anchor/removable/buildNote`, `rules.wireAllowanceMm/wireAllowanceNote/plugPattern/railPattern` |
| `viewer/relaisbox-route.js` (create) | graph, shortest path, `routeWires()` → routes, bundles, lengths; `layoutOf()` |
| `viewer/relaisbox-plan.js` (modify) | + `IEC`, `iecCode()`, `genderOf()`, `isPlug()`, `plusNets()`, new checks |
| `viewer/relaisbox-draw.js` (create) | `placePlugs()`, `lanePoints()`, `createDrawing()` (SVG, pan/zoom, levels, clicks) |
| `viewer/relaisbox-plan.html` (rewrite) | layout, detail panel (Bauteil / Crimpliste / Aderliste), trace, relay table, checks, print CSS |
| `viewer/tests/relaisbox-route.test.mjs` (create) | routing unit + real-data tests, geometry tests |
| `viewer/tests/relaisbox-draw.test.mjs` (create) | `placePlugs`, `lanePoints` |
| `viewer/tests/relaisbox-plan.test.mjs` (modify) | gender, rule 1, rule 4, adjusted "no error" test |

---

### Task 1: Graph in the sidecar + routing module

**Files:**
- Modify: `viewer/relaisbox-plan.json`
- Create: `viewer/relaisbox-route.js`
- Test: `viewer/tests/relaisbox-route.test.mjs`

**Interfaces:**
- Produces:
  - `layoutOf(side, comp) -> layoutComponent | null` (only `comp.file === 'Box'`, first `side.components[]` whose `harness` regex matches `comp.label`)
  - `segPoints(seg, nodeById) -> [[x,y],…]`, `polyLength(pts) -> number`
  - `buildGraph(side) -> { nodes: Map<id,node>, segs: Map<id,{id,a,b,via?,len}>, adj: Map<id,[{seg,to,len}]>, problems: string[] }`
  - `shortestPath(graph, from, to) -> { segs: string[], nodes: string[], len: number } | null`
  - `routeWires(model, side, graph?) -> { routes: Map<wireId,{from,to,segs,nodes,pathMm,lengthMm,intern}>, bundles: Map<segId, wire[]>, problems: string[], graph }`

- [ ] **Step 1: Write the failing tests**

Create `viewer/tests/relaisbox-route.test.mjs`:

```js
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
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd /srv/data/projects/buggy/viewer && node --test tests/relaisbox-route.test.mjs`
Expected: FAIL – `Cannot find module '…/relaisbox-route.js'`.

- [ ] **Step 3: Create `viewer/relaisbox-route.js`**

```js
// Bundle routing for the relay box drawing (pure, no DOM): sidecar nodes/segments -> graph,
// one shortest path per Box wire between the anchors of its two layout components, bundle contents, lengths.

export function layoutOf(side, comp) {
  if (comp.file !== 'Box') return null;
  return side.components.find((c) => (c.harness ?? []).some((r) => new RegExp(r).test(comp.label))) ?? null;
}

export function segPoints(seg, nodeById) {
  const a = nodeById.get(seg.a), b = nodeById.get(seg.b);
  return [[a.x, a.y], ...(seg.via ?? []), [b.x, b.y]];
}

export const polyLength = (pts) => pts.slice(1).reduce((s, p, i) => s + Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]), 0);

export function buildGraph(side) {
  const nodes = new Map((side.nodes ?? []).map((n) => [n.id, n]));
  const segs = new Map();
  const adj = new Map([...nodes.keys()].map((k) => [k, []]));
  const problems = [];
  for (const s of side.segments ?? []) {
    if (!nodes.has(s.a) || !nodes.has(s.b)) { problems.push(`Segment ${s.id}: Knoten fehlt (${s.a} / ${s.b})`); continue; }
    const len = polyLength(segPoints(s, nodes));
    segs.set(s.id, { ...s, len });
    adj.get(s.a).push({ seg: s.id, to: s.b, len });
    adj.get(s.b).push({ seg: s.id, to: s.a, len });
  }
  for (const c of side.components ?? []) {
    if (c.anchor && !nodes.has(c.anchor)) problems.push(`Bauteil ${c.id}: Anker ${c.anchor} fehlt`);
  }
  return { nodes, segs, adj, problems };
}

// Dijkstra; the graph is small (< 100 nodes), a linear scan for the minimum is enough.
export function shortestPath(graph, from, to) {
  if (!graph.nodes.has(from) || !graph.nodes.has(to)) return null;
  const dist = new Map([[from, 0]]), prev = new Map(), done = new Set();
  for (;;) {
    let cur = null;
    for (const [k, d] of dist) if (!done.has(k) && (cur === null || d < dist.get(cur))) cur = k;
    if (cur === null) return null;
    if (cur === to) break;
    done.add(cur);
    for (const e of graph.adj.get(cur)) {
      const d = dist.get(cur) + e.len;
      if (!dist.has(e.to) || d < dist.get(e.to)) { dist.set(e.to, d); prev.set(e.to, { node: cur, seg: e.seg }); }
    }
  }
  const segs = [], nodes = [to];
  for (let k = to; k !== from; k = prev.get(k).node) { segs.unshift(prev.get(k).seg); nodes.unshift(prev.get(k).node); }
  return { segs, nodes, len: dist.get(to) };
}

const round10 = (x) => Math.round(x / 10) * 10;

export function routeWires(model, side, graph = buildGraph(side)) {
  const allow = side.rules?.wireAllowanceMm ?? 100;
  const routes = new Map(), bundles = new Map([...graph.segs.keys()].map((k) => [k, []]));
  const problems = [...graph.problems];
  for (const w of model.wires) {
    if (w.file !== 'Box') continue;
    const la = layoutOf(side, model.pins.get(w.a).comp), lb = layoutOf(side, model.pins.get(w.b).comp);
    if (!la || !lb) { problems.push(`Ader ohne Bauteil in der Zeichnung: ${w.label}`); continue; }
    if (la === lb) { routes.set(w.id, { from: la.id, to: lb.id, segs: [], nodes: [], pathMm: 0, lengthMm: round10(2 * allow), intern: true }); continue; }
    const p = shortestPath(graph, la.anchor, lb.anchor);
    if (!p) { problems.push(`Ader ohne Weg (${la.id} → ${lb.id}): ${w.label}`); continue; }
    routes.set(w.id, { from: la.id, to: lb.id, segs: p.segs, nodes: p.nodes, pathMm: p.len, lengthMm: round10(p.len + 2 * allow), intern: false });
    for (const s of p.segs) bundles.get(s).push(w);
  }
  return { routes, bundles, problems, graph };
}
```

- [ ] **Step 4: Add the graph to `viewer/relaisbox-plan.json`**

Write this one-off script to `/tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/merge-graph.mjs` (not committed) and run it with `node <path>`. It writes via temp file + rename.

```js
import { readFileSync, writeFileSync, renameSync } from 'node:fs';
const p = '/srv/data/projects/buggy/viewer/relaisbox-plan.json';
const d = JSON.parse(readFileSync(p, 'utf8'));
const N = [
  ['a_speeduino', 160, 63, 'bauteil'], ['a_nucleo', 115, 190, 'bauteil'], ['a_uln', 168, 215, 'bauteil'], ['a_klein', 60, 330, 'bauteil'],
  ['a_bremsoder', 132, 300, 'bauteil'], ['a_masse', 170, 330, 'bauteil'], ['a_wandler', 50, 340, 'bauteil'], ['a_kl15', 180, 367, 'bauteil'],
  ['a_fk', 180, 427, 'bauteil'], ['a_anlasser', 50, 410, 'bauteil'], ['a_d_sig', 31, -2, 'durchfuehrung'], ['a_d_x7', 147, -2, 'durchfuehrung'],
  ['a_d_can', 174, -2, 'durchfuehrung'], ['c_sig', 31, 3, 'abzweig'], ['c_x7', 147, 3, 'abzweig'], ['c_can', 174, 3, 'abzweig'],
  ['c_top', 187, 3, 'abzweig'], ['c_sp', 187, 63, 'abzweig'], ['c_100', 187, 100, 'abzweig'], ['c_nu', 168, 190, 'abzweig'],
  ['c_190', 187, 190, 'abzweig'], ['c_250', 187, 250, 'abzweig'], ['c_klein', 60, 335, 'abzweig'], ['c_wandler', 50, 335, 'abzweig'],
  ['c_brems', 132, 335, 'abzweig'], ['c_masse', 170, 335, 'abzweig'], ['c_335', 187, 335, 'abzweig'], ['c_367', 187, 367, 'abzweig'],
  ['c_anl', 50, 403, 'abzweig'], ['c_403', 187, 403, 'abzweig'], ['c_427', 187, 427, 'abzweig'], ['l_100', 245, 100, 'abzweig'],
  ['l_250', 245, 250, 'abzweig'], ['l_403', 245, 403, 'abzweig'], ['l_top', 245, 3, 'abzweig'], ['l_56', 245, 56, 'abzweig'],
  ['l_193', 245, 193, 'abzweig'], ['a_zl180', 335, 52, 'bauteil'], ['m_56', 335, 56, 'abzweig'], ['r_56', 419, 56, 'abzweig'],
  ['a_schiene', 375, 125, 'bauteil'], ['r_125', 419, 125, 'abzweig'], ['r_193', 419, 193, 'abzweig'], ['m_193', 335, 193, 'abzweig'],
  ['a_traeger', 335, 195, 'bauteil'], ['t_mot', 252, 3, 'abzweig'], ['t_kl50', 278, 3, 'abzweig'], ['t_x2', 311, 3, 'abzweig'],
  ['t_bat', 344, 3, 'abzweig'], ['t_x3', 377, 3, 'abzweig'], ['t_x1b', 410, 3, 'abzweig'], ['t_r', 419, 3, 'abzweig'],
  ['a_d_mot', 252, -28, 'durchfuehrung'], ['a_d_kl50', 278, -2, 'durchfuehrung'], ['a_d_x2', 311, -2, 'durchfuehrung'],
  ['a_d_bat', 344, -2, 'durchfuehrung'], ['a_d_x3', 377, -2, 'durchfuehrung'], ['a_d_x1b', 410, -2, 'durchfuehrung'],
];
const S = [
  ['a_d_sig', 'c_sig'], ['a_d_x7', 'c_x7'], ['a_d_can', 'c_can'], ['c_sig', 'c_x7'], ['c_x7', 'c_can'], ['c_can', 'c_top'], ['c_top', 'c_sp'],
  ['a_speeduino', 'c_sp'], ['c_sp', 'c_100'], ['c_100', 'c_190'], ['a_nucleo', 'c_nu'], ['c_nu', 'a_uln'], ['c_nu', 'c_190'], ['c_190', 'c_250'],
  ['c_250', 'c_335'], ['a_klein', 'c_klein'], ['a_wandler', 'c_wandler'], ['c_wandler', 'c_klein'], ['c_klein', 'c_brems'], ['a_bremsoder', 'c_brems'],
  ['c_brems', 'c_masse'], ['a_masse', 'c_masse'], ['c_masse', 'c_335'], ['c_335', 'c_367'], ['a_kl15', 'c_367'], ['c_367', 'c_403'],
  ['a_anlasser', 'c_anl'], ['c_anl', 'c_403'], ['c_403', 'c_427'], ['a_fk', 'c_427'], ['c_100', 'l_100'], ['c_250', 'l_250'], ['c_403', 'l_403'],
  ['l_top', 'l_56'], ['l_56', 'l_100'], ['l_100', 'l_193'], ['l_193', 'l_250'], ['l_250', 'l_403'], ['l_56', 'm_56'], ['a_zl180', 'm_56'],
  ['m_56', 'r_56'], ['r_56', 'r_125'], ['a_schiene', 'r_125'], ['r_125', 'r_193'], ['l_193', 'm_193'], ['m_193', 'r_193'], ['a_traeger', 'm_193'],
  ['l_top', 't_mot'], ['t_mot', 't_kl50'], ['t_kl50', 't_x2'], ['t_x2', 't_bat'], ['t_bat', 't_x3'], ['t_x3', 't_x1b'], ['t_x1b', 't_r'],
  ['t_r', 'r_56'], ['a_d_mot', 't_mot'], ['a_d_kl50', 't_kl50'], ['a_d_x2', 't_x2'], ['a_d_bat', 't_bat'], ['a_d_x3', 't_x3'], ['a_d_x1b', 't_x1b'],
];
const ANCHOR = { schiene: 'a_schiene', zl180: 'a_zl180', traeger: 'a_traeger', speeduino: 'a_speeduino', nucleo: 'a_nucleo', uln: 'a_uln',
  klein: 'a_klein', bremsoder: 'a_bremsoder', masse: 'a_masse', wandler: 'a_wandler', kl15: 'a_kl15', fk: 'a_fk', anlasser: 'a_anlasser',
  d_x1b: 'a_d_x1b', d_x3: 'a_d_x3', d_bat: 'a_d_bat', d_x2: 'a_d_x2', d_kl50: 'a_d_kl50', d_mot: 'a_d_mot', d_x7: 'a_d_x7', d_can: 'a_d_can', d_sig: 'a_d_sig' };
const REMOVABLE = new Set(['nucleo', 'uln', 'klein', 'bremsoder', 'wandler']);
for (const c of d.components) {
  if (ANCHOR[c.id]) c.anchor = ANCHOR[c.id];
  if (REMOVABLE.has(c.id)) c.removable = true;
  if (c.id === 'masse') c.buildNote = 'Massebolzen vor dem Lackieren an die Box schweißen (Plan User 2026-12-18).';
}
d.nodes = N.map(([id, x, y, kind]) => ({ id, x, y, kind }));
d.segments = S.map(([a, b], i) => ({ id: `S${i + 1}`, a, b }));
Object.assign(d.rules, {
  wireAllowanceMm: 100,
  wireAllowanceNote: 'Zugabe je Aderende für Abisolieren, Bogen und Reserve: Hypothese Claude 2026-12-18, am ersten Strang nachmessen.',
  plugPattern: '^((X1B|X3|X7|CAN) Pigtail|Steuerstecker|Relaisbox-Nucleo J\\d)',
  railPattern: '^Kl\\.-30-Verteilerschiene',
});
writeFileSync(p + '.tmp', JSON.stringify(d, null, 1) + '\n');
renameSync(p + '.tmp', p);
```

Run: `node /tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/merge-graph.mjs && git -c safe.directory=/srv/data/projects/buggy diff --stat viewer/relaisbox-plan.json`
Expected: only `relaisbox-plan.json` changed, roughly +400 lines (key order of `maxFuseForMm2` may move; harmless).

- [ ] **Step 5: Run tests to verify they pass**

Run: `cd /srv/data/projects/buggy/viewer && node --test`
Expected: all pass (19 old + 8 new).

- [ ] **Step 6: Commit**

```bash
cd /srv/data/projects/buggy
git -c safe.directory=$PWD add viewer/relaisbox-route.js viewer/relaisbox-plan.json viewer/tests/relaisbox-route.test.mjs
git -c safe.directory=$PWD commit -m "Relay box plan: bundle graph in the sidecar, wire routing and lengths

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 2: Plug gender, IEC codes and the new checks

**Files:**
- Modify: `viewer/relaisbox-plan.js` (imports at top; new exports after `pinName`; additions at the end of `checks()`)
- Modify: `viewer/tests/relaisbox-plan.test.mjs`

**Interfaces:**
- Consumes: `routeWires`, `layoutOf` from Task 1; `parseConnector` from `strang.js` (existing export).
- Produces: `IEC` (object), `iecCode(wire) -> 'BU/WH'`, `genderOf(label) -> 'Stift'|'Buchse'|'offen'`, `isPlug(side, comp) -> boolean`, `plusNets(model, side) -> Set<netId>`; `checks()` additionally emits `fehler 'Ohne Stecker (Modul): …'`, `offen 'Stecker ohne Stift/Buchse: …'`, `warnung 'Dauerplus auf Stift: <label> · <pin>'`, plus routing problems as `fehler`.

- [ ] **Step 1: Write the failing tests**

In `viewer/tests/relaisbox-plan.test.mjs` change the import line to:

```js
import { buildModel, trace, checks, nets, pinName, genderOf, isPlug, iecCode } from '../relaisbox-plan.js';
```

Replace the test `'no check reports an error (open items are allowed)'` with:

```js
// Rule 1 errors are expected until the plugs at the divider exist (Bauabschnitt 2); then set KNOWN_RULE1 to 0.
const KNOWN_RULE1 = 35;
test('no check reports an error except the known missing plugs (open items are allowed)', () => {
  const errs = checks(model, side).filter((c) => c.level === 'fehler');
  assert.deepEqual(errs.filter((c) => !c.text.startsWith('Ohne Stecker')), []);
  assert.equal(errs.length, KNOWN_RULE1);
});
```

Append at the end of the file:

```js
test('genderOf: convention first, then Stift/Buchse/DT04/DT06 in the name, else offen', () => {
  assert.equal(genderOf('X1B Box DT12 (DT06-12S Buchse) ↔ Box-Pigtail DT04-12P Stift [Vorschlag]'), 'Buchse');
  assert.equal(genderOf('X1B Pigtail Box DT04-12P Stift (-> Strang X1B)'), 'Stift');
  assert.equal(genderOf('Stecker DT06-4S'), 'Buchse');
  assert.equal(genderOf('Steuerstecker Leiste innen (Foto links, Relais ungerade)'), 'offen');
});

test('isPlug and iecCode', () => {
  assert.ok(isPlug(side, box('X7 Pigtail')));
  assert.ok(isPlug(side, box('Relaisbox-Nucleo J6')));
  assert.ok(!isPlug(side, relay(1)));
  assert.equal(iecCode({ color: 'Blue', stripeColor: 'White' }), 'BU/WH');
  assert.equal(iecCode({ color: 'Black' }), 'BK');
});

test('rule 4: permanent plus on a Stift plug warns (X1B/8 Kl. 30 vorn), not after making the plug a Buchse', () => {
  const warn = (m) => checks(m, side).filter((c) => c.text.startsWith('Dauerplus auf Stift')).map((c) => c.text);
  assert.ok(warn(model).some((t) => t.startsWith('Dauerplus auf Stift: X1B Pigtail') && t.endsWith(' · 8')));
  const f = clone();
  const x1b = f.Box.connectors.find((c) => c.label.startsWith('X1B Pigtail'));
  x1b.label = 'X1B Pigtail Box DT06-12S Buchse (-> Strang X1B)';
  assert.ok(!warn(rebuilt(f)).some((t) => t.includes('X1B Pigtail')));
});

test('rule 1: a coil wire from the driver board straight to a relay (no plug) is an error', () => {
  const f = clone();
  const w = wireBy(f, /Steuerstecker Pin 1 -> ULN A OUT1/);
  const r1 = f.Box.connectors.find((c) => c.label.startsWith('Relais 01 '));
  const uln = f.Box.connectors.find((c) => c.label.startsWith('Treiberplatine ULN2003 Ausgaenge'));
  const end = w.source.id === uln.id ? 'target' : 'source';
  w[end] = { id: r1.id, handle: r1.cavities[3].id };
  const errs = checks(rebuilt(f), side).filter((c) => c.level === 'fehler' && c.text.startsWith('Ohne Stecker'));
  assert.equal(errs.length, KNOWN_RULE1 + 1);
  assert.ok(errs.some((c) => c.text.includes('ULN A OUT1')));
});

test('plugs without gender are listed as offen', () => {
  const open = checks(model, side).filter((c) => c.level === 'offen' && c.text.startsWith('Stecker ohne Stift/Buchse'));
  assert.ok(open.some((c) => c.text.includes('Steuerstecker Leiste innen')));
});
```

Note: `clone`, `rebuilt`, `wireBy`, `box`, `relay` already exist in this file; the appended tests must come after their definitions (end of file).

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd /srv/data/projects/buggy/viewer && node --test tests/relaisbox-plan.test.mjs`
Expected: FAIL – `genderOf` is not exported (SyntaxError on import).

- [ ] **Step 3: Implement in `viewer/relaisbox-plan.js`**

Replace the import line at the top with:

```js
import { colorName, parseLabel, parseConnector } from './strang.js';
import { routeWires, layoutOf } from './relaisbox-route.js';
```

Insert after the `pinName` function:

```js
// IEC 60757 letter codes for the wire colours used in the .harness files
export const IEC = { Black: 'BK', Brown: 'BN', Red: 'RD', Orange: 'OG', Yellow: 'YE', Green: 'GN', Blue: 'BU', Violet: 'VT', Gray: 'GY', White: 'WH', Pink: 'PK', Tan: 'TN' };
export const iecCode = (w) => (w.color ? `${IEC[w.color] ?? '?'}${w.stripeColor ? '/' + (IEC[w.stripeColor] ?? '?') : ''}` : '?');

// Contact gender of the part itself: label convention of strang.js first, then words in the name.
export function genderOf(label = '') {
  const p = parseConnector(label);
  if (p.ownGender) return p.ownGender;
  if (/Buchse|DT06/.test(label)) return 'Buchse';
  if (/Stift|DT04/.test(label)) return 'Stift';
  return 'offen';
}

export const isPlug = (side, comp) => comp.file === 'Box' && new RegExp(side.rules.plugPattern).test(comp.label);

// Nets carrying permanent plus: the Kl.-30 rail and everything behind fuses only (no relay, no switch).
export function plusNets(model, side) {
  const { netOf, groups } = model._nets ?? (model._nets = nets(model));
  const rail = [...model.comps.values()].find((c) => c.file === 'Box' && new RegExp(side.rules.railPattern).test(c.label));
  if (!rail) return new Set();
  const start = netOf.get(rail.pins[0].key), out = new Set([start]), queue = [start];
  while (queue.length) {
    const n = queue.shift();
    for (const k of groups.get(n)) for (const l of model.pins.get(k).links) {
      if (l.kind !== 'sicherung') continue;
      const o = netOf.get(l.a === k ? l.b : l.a);
      if (!out.has(o)) { out.add(o); queue.push(o); }
    }
  }
  return out;
}
```

In `checks()`, directly before the final `return out;`, insert:

```js
  // spec rule 1: thin wire between a removable module and anything else needs a plug at one end
  if (side.segments) {
    for (const p of routeWires(model, side).problems) push('fehler', p);
    const removable = new Set(side.components.filter((c) => c.removable).map((c) => c.id));
    for (const w of box) {
      const ca = model.pins.get(w.a).comp, cb = model.pins.get(w.b).comp;
      const la = layoutOf(side, ca), lb = layoutOf(side, cb);
      if (!la || !lb || la === lb) continue;
      const thin = w.mm2 == null || w.mm2 <= 1.0;
      if (thin && (removable.has(la.id) || removable.has(lb.id)) && !isPlug(side, ca) && !isPlug(side, cb))
        push('fehler', `Ohne Stecker (Modul): ${w.label}`);
    }
  }
  // spec rule 4: the side carrying permanent plus gets the Buchse
  if (side.rules.plugPattern) {
    const plus = plusNets(model, side);
    for (const c of model.comps.values()) {
      if (!isPlug(side, c)) continue;
      const g = genderOf(c.label);
      if (g === 'offen') { push('offen', `Stecker ohne Stift/Buchse: ${c.label}`); continue; }
      if (g === 'Stift') for (const p of c.pins) if (plus.has(netOf.get(p.key))) push('warnung', `Dauerplus auf Stift: ${c.label} · ${p.idx}`);
    }
  }
```

(`box`, `push`, `netOf` are already defined earlier in `checks()`.)

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd /srv/data/projects/buggy/viewer && node --test`
Expected: all pass. If `KNOWN_RULE1` differs from 35, print the list (`node -e` with `checks()` filtered by `Ohne Stecker`) and check each entry is a real module ↔ other wire without plug before adjusting the number; report the difference.

- [ ] **Step 5: Commit**

```bash
cd /srv/data/projects/buggy
git -c safe.directory=$PWD add viewer/relaisbox-plan.js viewer/tests/relaisbox-plan.test.mjs
git -c safe.directory=$PWD commit -m "Relay box checks: plug gender, IEC colour codes, missing plugs at modules, permanent plus on pins

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 3: Drawing module

**Files:**
- Create: `viewer/relaisbox-draw.js`
- Test: `viewer/tests/relaisbox-draw.test.mjs`

**Interfaces:**
- Consumes: `layoutOf`, `segPoints` (Task 1); `genderOf`, `isPlug` (Task 2); `COLOR_CSS` (`strang.js`); `routing` = result of `routeWires()`.
- Produces:
  - `LEVELS = { mid: 1.8, near: 4 }`, `ST_CSS` (status → colour)
  - `placePlugs(rect, comps, opts?) -> Map<comp,{x,y,w,h,pitch,head}> | null`
  - `lanePoints(pts, i, n) -> [[x,y],…]`
  - `createDrawing(svg, { side, model, routing, onSelect, onView }) -> { fit(), zoomBy(f), zoomTo(rect), setSelection(sel, segIds?), get level }`; `onSelect({ kind: 'comp'|'plug'|'seg'|'pin', id })`, `onView({ zoom, level })`. Plug id = `${file}:${id}` (same key as `model.comps`), pin id = pin key.

- [ ] **Step 1: Write the failing tests**

Create `viewer/tests/relaisbox-draw.test.mjs`:

```js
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
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd /srv/data/projects/buggy/viewer && node --test tests/relaisbox-draw.test.mjs`
Expected: FAIL – module `relaisbox-draw.js` not found.

- [ ] **Step 3: Create `viewer/relaisbox-draw.js`**

```js
// Zoomable SVG drawing of the relay box (top view, mm): components, bundles, plugs with pins, single wires.
// The detail level follows the zoom factor; clicks are reported as { kind: 'comp'|'plug'|'seg'|'pin', id }.
import { COLOR_CSS } from './strang.js';
import { genderOf, isPlug } from './relaisbox-plan.js';
import { layoutOf, segPoints } from './relaisbox-route.js';

export const LEVELS = { mid: 1.8, near: 4 };
export const ST_CSS = { gebaut: '#4caf50', festgelegt: '#2f8fe0', 'Plan User': '#b48ce8', Vorschlag: '#e8a33d', offen: '#e05555' };
const LANE = 0.7;
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const r2 = (x) => Math.round(x * 100) / 100;

// Flow the parts of one layout component into its rect (rows left to right); shrink the pin pitch until it fits.
export function placePlugs(rect, comps, { w = 14, gap = 3, maxPitch = 2.2, minPitch = 0.6 } = {}) {
  const [x0, y0, x1, y1] = rect;
  for (let p = maxPitch; p >= minPitch - 1e-9; p -= 0.1) {
    const s = p / maxPitch, bw = w * s, g = gap * s, head = 3 * s;
    const out = new Map();
    let x = x0 + g, y = y0 + g, rowH = 0, ok = true;
    for (const c of comps) {
      const h = head + Math.max(1, c.pins.length) * p;
      if (x + bw > x1 - g + 1e-9) { x = x0 + g; y += rowH + g; rowH = 0; }
      if (y + h > y1 - g + 1e-9 || x + bw > x1 - g + 1e-9) { ok = false; break; }
      out.set(c, { x, y, w: bw, h, pitch: p, head });
      x += bw + g;
      rowH = Math.max(rowH, h);
    }
    if (ok) return out;
  }
  return null;
}

// Offset the points of one segment for lane i of n, using the normal of the segment's own a->b direction.
export function lanePoints(pts, i, n) {
  const off = (i - (n - 1) / 2) * LANE;
  const out = [];
  for (let k = 0; k < pts.length - 1; k++) {
    const [ax, ay] = pts[k], [bx, by] = pts[k + 1];
    const L = Math.hypot(bx - ax, by - ay) || 1, nx = (-(by - ay) / L) * off, ny = ((bx - ax) / L) * off;
    out.push([ax + nx + 0, ay + ny + 0], [bx + nx + 0, by + ny + 0]); // + 0 turns -0 into 0
  }
  return out;
}

export function createDrawing(svg, { side, model, routing, onSelect, onView }) {
  const B = side.box;
  const base = { x: -20, y: -70, w: B.width + 40, h: B.length + 110 };
  let view = { ...base }, level = 0, sel = null, hiSegs = new Set();
  const nodes = routing.graph.nodes;

  const place = new Map(), pinXY = new Map();
  for (const lay of side.components) {
    const comps = [...model.comps.values()].filter((c) => layoutOf(side, c) === lay);
    const pl = comps.length ? placePlugs(lay.rect, comps) : null;
    if (!pl) continue;
    const a = lay.anchor ? nodes.get(lay.anchor) : null;
    for (const [c, b] of pl) {
      const right = a ? a.x >= b.x + b.w / 2 : true;
      place.set(c, { ...b, lay, right });
      for (const p of c.pins) pinXY.set(p.key, [right ? b.x + b.w : b.x, b.y + b.head + (p.idx - 0.5) * b.pitch]);
    }
  }
  const lane = new Map([...routing.bundles].map(([id, ws]) => [id, new Map(ws.map((w, i) => [w.id, i]))]));

  const zoom = () => base.w / view.w;
  const levelOf = (z) => (z >= LEVELS.near ? 3 : z >= LEVELS.mid ? 2 : 1);

  function frame() {
    let s = `<rect x="0" y="0" width="${B.width}" height="${B.length}" fill="#1e2226" stroke="#889" stroke-width="1.5"/>`;
    s += `<rect x="${B.stegU[0]}" y="0" width="${B.stegU[1] - B.stegU[0]}" height="${B.length}" fill="#2a2f35" stroke="#556" stroke-width=".6"/>`;
    for (const v of B.notchesV) s += `<rect x="${B.stegU[0] - 2}" y="${v - 40}" width="${B.stegU[1] - B.stegU[0] + 4}" height="80" fill="#00bbff12" stroke="#0bf" stroke-width=".5" stroke-dasharray="2 2"/>`;
    for (const [a, b] of B.beamsV) s += `<rect x="-8" y="${a}" width="${B.width + 16}" height="${b - a}" fill="#ffffff08" stroke="#ffffff30" stroke-width=".5" stroke-dasharray="3 3"/>`;
    s += `<text x="${B.width / 2}" y="-58" fill="#aaa" font-size="9" text-anchor="middle">▲ Heck – Durchführungen in der hinteren Wand (Vorschlag)</text>`;
    s += `<text x="95" y="${B.length + 14}" fill="#aaa" font-size="9" text-anchor="middle">Steuerseite (rechts i. F.)</text>`;
    s += `<text x="335" y="${B.length + 14}" fill="#aaa" font-size="9" text-anchor="middle">Lastseite (links i. F.)</text>`;
    s += `<text x="${B.width / 2}" y="${B.length + 28}" fill="#aaa" font-size="9" text-anchor="middle">▼ vorn (Fahrer)</text>`;
    return s;
  }

  function wrapText(t, x0, y0, w, fs) {
    const maxc = Math.max(4, Math.floor(w / (fs * 0.55))), lines = [];
    let cur = '';
    for (const wd of t.split(' ')) { if ((cur + ' ' + wd).trim().length > maxc) { lines.push(cur); cur = wd; } else cur = (cur + ' ' + wd).trim(); }
    lines.push(cur);
    return lines.slice(0, 4).map((l, i) => `<text x="${x0 + w / 2}" y="${y0 + fs + 1 + i * (fs + 1)}" fill="#fff" font-size="${fs}" text-anchor="middle">${esc(l)}</text>`).join('');
  }

  function components() {
    let s = '';
    for (const c of side.components) {
      const [x0, y0, x1, y1] = c.rect, col = ST_CSS[c.status] ?? '#777';
      const on = sel?.kind === 'comp' && sel.id === c.id;
      s += `<g data-kind="comp" data-id="${esc(c.id)}" class="hit"><title>${esc(c.name)}</title>`;
      s += `<rect x="${x0}" y="${y0}" width="${x1 - x0}" height="${y1 - y0}" rx="2" fill="${col}${level === 1 ? '33' : '14'}" stroke="${on ? '#fff' : col}" stroke-width="${on ? 1.6 : 0.8}"/>`;
      if (level === 1) s += wrapText(c.name, x0, y0, x1 - x0, c.side === 'aus' ? 6 : 8);
      else s += `<text x="${x0 + 1}" y="${y0 - 1}" fill="${col}" font-size="${level === 2 ? 3.2 : 1.8}">${esc(c.name)}</text>`;
      s += '</g>';
    }
    return s;
  }

  const pieceLen = ([p, q]) => Math.hypot(q[0] - p[0], q[1] - p[1]);
  function mm2Summary(ws) {
    const m = new Map();
    for (const w of ws) { const k = w.mm2 == null ? '?' : String(w.mm2).replace('.', ','); m.set(k, (m.get(k) ?? 0) + 1); }
    return [...m].map(([k, n]) => `${n}×${k}`).join(' ');
  }

  function bundles() {
    let s = '';
    for (const [id, seg] of routing.graph.segs) {
      const ws = routing.bundles.get(id) ?? [], n = ws.length;
      const pts = segPoints(seg, nodes), on = hiSegs.has(id) || (sel?.kind === 'seg' && sel.id === id);
      const width = level === 3 ? Math.max(1, n * LANE + 0.6) : Math.min(1.2 + Math.sqrt(n) * 1.1, 10);
      const op = level === 3 ? (on ? 0.35 : 0.12) : n ? 0.6 : 0.2;
      s += `<polyline data-kind="seg" data-id="${esc(id)}" class="hit" points="${pts.map((p) => p.join(',')).join(' ')}" fill="none" stroke="${on ? '#fc6' : '#8a9bb0'}" stroke-opacity="${op}" stroke-width="${r2(width)}" stroke-linejoin="round"><title>${esc(id)} · ${n} Adern</title></polyline>`;
      if (!n) continue;
      const [p, q] = pts.slice(1).map((pt, i) => [pts[i], pt]).sort((a, b) => pieceLen(b) - pieceLen(a))[0];
      const mx = (p[0] + q[0]) / 2, my = (p[1] + q[1]) / 2, vert = Math.abs(q[1] - p[1]) > Math.abs(q[0] - p[0]);
      const fs = level === 1 ? 5 : level === 2 ? 3 : 1.6;
      const txt = level === 1 ? `${id} · ${n}` : `${id} · ${n} Adern · ${mm2Summary(ws)} mm²`;
      s += `<text x="${mx}" y="${r2(my - width / 2 - 0.8)}" fill="#dde" font-size="${fs}" text-anchor="middle"${vert ? ` transform="rotate(-90 ${mx} ${my})"` : ''}>${esc(txt)}</text>`;
    }
    for (const [id, nd] of nodes) {
      if (nd.kind === 'abzweig' && routing.graph.adj.get(id).length >= 3) s += `<circle cx="${nd.x}" cy="${nd.y}" r="${level === 3 ? 0.6 : 1.4}" fill="#8a9bb0"/>`;
    }
    return s;
  }

  function plugs() {
    let s = '';
    for (const [c, b] of place) {
      const plug = isPlug(side, c), g = plug ? genderOf(c.label) : null, key = `${c.file}:${c.id}`;
      const on = sel?.kind === 'plug' && sel.id === key, fs = b.pitch * 0.75;
      s += `<g data-kind="plug" data-id="${esc(key)}" class="hit"><title>${esc(c.label)}</title>`;
      s += `<rect x="${r2(b.x)}" y="${r2(b.y)}" width="${r2(b.w)}" height="${r2(b.h)}" rx=".5" fill="${plug ? '#2b2b45' : '#222'}" stroke="${on ? '#fff' : plug ? '#aab' : '#555'}" stroke-width="${on ? 0.5 : 0.25}"/>`;
      const mark = g ? ` ${g === 'Stift' ? '▶' : g === 'Buchse' ? '◀' : '?'}` : '';
      s += `<text x="${r2(b.x + 0.4)}" y="${r2(b.y + b.head * 0.75)}" fill="#ddd" font-size="${r2(b.head * 0.55)}">${esc(c.label.replace(/\s*\(.*$/, '').slice(0, 26))}${mark}</text></g>`;
      for (const p of c.pins) {
        const [x, y] = pinXY.get(p.key), pon = sel?.kind === 'pin' && sel.id === p.key;
        s += `<circle data-kind="pin" data-id="${esc(p.key)}" class="hit" cx="${r2(x)}" cy="${r2(y)}" r="${r2(b.pitch * (pon ? 0.45 : 0.28))}" fill="${pon ? '#fc6' : '#9cf'}"><title>${esc(`${p.idx} ${p.signal}`)}</title></circle>`;
        const tx = b.right ? x - 0.5 : x + 0.5;
        s += `<text x="${r2(tx)}" y="${r2(y + fs * 0.35)}" fill="#bbb" font-size="${r2(fs)}" text-anchor="${b.right ? 'end' : 'start'}">${p.idx}${level === 3 && p.signal ? ' ' + esc(p.signal.slice(0, 22)) : ''}</text>`;
      }
    }
    return s;
  }

  function wirePath(w) {
    const a = pinXY.get(w.a), b = pinXY.get(w.b), r = routing.routes.get(w.id);
    if (!a || !b) return null;
    if (!r || r.intern) return [a, b];
    const pts = [a];
    r.segs.forEach((id, i) => {
      const seg = routing.graph.segs.get(id);
      const lp = lanePoints(segPoints(seg, nodes), lane.get(id).get(w.id), routing.bundles.get(id).length);
      pts.push(...(seg.a === r.nodes[i] ? lp : lp.reverse()));
    });
    pts.push(b);
    return pts;
  }

  function wires() {
    let s = '';
    for (const w of model.wires) {
      if (w.file !== 'Box') continue;
      const pts = wirePath(w);
      if (!pts) continue;
      const P = pts.map((p) => `${r2(p[0])},${r2(p[1])}`).join(' ');
      s += `<polyline data-kind="pin" data-id="${esc(w.a)}" class="hit" points="${P}" fill="none" stroke="${COLOR_CSS[w.color] ?? '#666'}" stroke-width=".45" stroke-linejoin="round"><title>${esc(`${w.colorName}${w.mm2 ? ` ${w.mm2} mm²` : ''} – ${w.label}`)}</title></polyline>`;
      if (w.stripeColor) s += `<polyline points="${P}" fill="none" stroke="${COLOR_CSS[w.stripeColor] ?? '#666'}" stroke-width=".45" stroke-dasharray="1 1" pointer-events="none"/>`;
    }
    return s;
  }

  function render() {
    let s = frame() + bundles() + components();
    if (level >= 2) s += plugs();
    if (level === 3) s += wires();
    svg.innerHTML = s;
  }

  function applyView(force = false) {
    svg.setAttribute('viewBox', `${r2(view.x)} ${r2(view.y)} ${r2(view.w)} ${r2(view.h)}`);
    const l = levelOf(zoom());
    if (force || l !== level) { level = l; render(); }
    onView?.({ zoom: zoom(), level });
  }

  function zoomAt(px, py, f) {
    const nw = Math.min(Math.max(view.w * f, base.w / 40), base.w * 1.2), k = nw / view.w;
    view = { x: px - (px - view.x) * k, y: py - (py - view.y) * k, w: nw, h: view.h * k };
    applyView();
  }

  const toSvg = (e) => new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());

  svg.addEventListener('wheel', (e) => {
    e.preventDefault();
    const p = toSvg(e);
    zoomAt(p.x, p.y, Math.exp(e.deltaY * 0.0015));
  }, { passive: false });

  let drag = null;
  svg.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    drag = { sx: e.clientX, sy: e.clientY, v: { ...view }, k: 1 / svg.getScreenCTM().a, moved: false };
    svg.setPointerCapture(e.pointerId);
  });
  svg.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.sx, dy = e.clientY - drag.sy;
    if (!drag.moved && Math.hypot(dx, dy) < 4) return;
    drag.moved = true;
    view = { ...drag.v, x: drag.v.x - dx * drag.k, y: drag.v.y - dy * drag.k };
    applyView();
  });
  svg.addEventListener('pointerup', (e) => {
    const d = drag;
    drag = null;
    if (!d || d.moved) return;
    const t = document.elementFromPoint(e.clientX, e.clientY)?.closest('[data-kind]');
    if (t) onSelect?.({ kind: t.dataset.kind, id: t.dataset.id });
  });

  applyView(true);

  return {
    fit() { view = { ...base }; applyView(); },
    zoomBy(f) { zoomAt(view.x + view.w / 2, view.y + view.h / 2, f); },
    zoomTo([x0, y0, x1, y1]) {
      const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, ratio = base.h / base.w;
      const w = Math.max((x1 - x0) * 1.25, ((y1 - y0) * 1.25) / ratio, base.w / 40);
      view = { x: cx - w / 2, y: cy - (w * ratio) / 2, w, h: w * ratio };
      applyView();
    },
    setSelection(s, segs = new Set()) { sel = s; hiSegs = segs; render(); },
    get level() { return level; },
  };
}
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd /srv/data/projects/buggy/viewer && node --test`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
cd /srv/data/projects/buggy
git -c safe.directory=$PWD add viewer/relaisbox-draw.js viewer/tests/relaisbox-draw.test.mjs
git -c safe.directory=$PWD commit -m "Relay box plan: zoomable SVG drawing module (bundles, plugs, single wires)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 4: Page rewrite

**Files:**
- Rewrite: `viewer/relaisbox-plan.html` (keep `<title>`, header links)

**Interfaces:**
- Consumes: everything above; `window.relaisboxDrawing` is set for the screenshot script in Task 5.
- Hash: `#c=<layoutId>`, `#k=<plugKey>`, `#s=<segId>`, `#p=<pinKey>`.

- [ ] **Step 1: Replace the file with**

```html
<!doctype html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Buggy – Relaisbox: Verkabelungsplan</title>
<style>
  :root { --bg: #111; --card: #1a1a1c; --line: #2c2c30; --fg: #eee; --dim: #999; --acc: #8cf; }
  body { font-family: system-ui, sans-serif; margin: 0; background: var(--bg); color: var(--fg); font-size: 15px; line-height: 1.4; }
  header { padding: 8px 14px; border-bottom: 1px solid var(--line); }
  h1 { font-size: 19px; margin: 0 0 4px; }
  h2 { font-size: 17px; margin: 0; color: var(--acc); }
  a { color: var(--acc); }
  main { display: grid; grid-template-columns: minmax(0, 7fr) minmax(340px, 3fr); gap: 12px; padding: 10px 14px; align-items: start; }
  section { background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 10px 12px; margin-bottom: 12px; }
  #draw { width: 100%; height: calc(100vh - 150px); display: block; background: #15181b; border-radius: 6px; cursor: grab; touch-action: none; user-select: none; }
  #draw text { font-family: system-ui, sans-serif; pointer-events: none; }
  #draw .hit { cursor: pointer; }
  #sidecol { position: sticky; top: 8px; max-height: calc(100vh - 16px); overflow: auto; }
  #rest { padding: 0 14px 14px; }
  .toolbar { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; margin-bottom: 6px; }
  .row { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }
  .hint { color: var(--dim); font-size: 13px; }
  .must { color: #fc6; }
  .legend span { display: inline-flex; align-items: center; gap: 4px; margin-right: 10px; font-size: 13px; }
  .dot { width: 11px; height: 11px; border-radius: 3px; display: inline-block; }
  .tag { font-size: 11px; padding: 1px 6px; border-radius: 8px; color: #111; font-weight: 600; white-space: nowrap; }
  table { border-collapse: collapse; width: 100%; font-size: 13.5px; }
  th, td { text-align: left; padding: 3px 5px; border-bottom: 1px solid var(--line); vertical-align: top; overflow-wrap: anywhere; }
  th { color: var(--acc); font-weight: 600; }
  .sw { display: inline-block; width: 22px; height: 10px; border-radius: 3px; border: 1px solid #555; vertical-align: middle; margin-right: 4px; }
  .pinlink, .complink, .plink, .seglink { color: var(--acc); cursor: pointer; text-decoration: underline dotted; }
  .step { border-left: 3px solid var(--acc); padding: 5px 9px; margin: 7px 0; background: #151517; border-radius: 0 6px 6px 0; }
  .step.hub { border-left-color: #666; opacity: .8; }
  .via { font-size: 13px; color: #fc6; margin-bottom: 3px; }
  .step ul { margin: 4px 0 0 18px; padding: 0; }
  .lvl-festgelegt { color: #7fd17f; } .lvl-fehler { color: #ff7b7b; } .lvl-warnung, .lvl-entscheiden { color: #fc6; } .lvl-offen { color: #aaa; }
  button { font-size: 14px; background: #222; color: #eee; border: 1px solid #444; border-radius: 6px; padding: 4px 10px; cursor: pointer; }
  details summary { cursor: pointer; color: var(--acc); }
  @media print {
    header, #drawsec, #tracesec, #rest, .noprint { display: none !important; }
    body { background: #fff; color: #000; font-size: 11px; }
    main { display: block; padding: 0; }
    #sidecol { position: static; max-height: none; overflow: visible; }
    section { border: none; background: #fff; padding: 0; }
    th, h2 { color: #000; } th, td { border-bottom: 1px solid #999; }
    .sw, .tag { -webkit-print-color-adjust: exact; print-color-adjust: exact; border-color: #000; }
    .hint { color: #333; } .pinlink, .complink, .plink, .seglink { color: #000; text-decoration: none; }
  }
</style>
</head>
<body>
<header>
  <h1>Relaisbox – Verkabelungsplan</h1>
  <div class="legend" id="legend"></div>
  <div class="hint">Zeichnung anklicken: Bauteil → Stecker (Crimpliste) · Strang (Aderliste) · Pin (Kette bis zum Verbraucher). Quelle: <code>WiringDiagram/harness.design/Box.harness</code> + Strang/Front/Heck/Lenkbox; Lage, Stränge und Brücken in <code>relaisbox-plan.json</code>.
  Weitere Ansichten: <a href="nucleo-heck.html">Lötplan Heck-Controller</a> · <a href="relaistreiber.html">Treiberplatine</a> · <a href="strang.html">Strang Box ↔ Front/Heck</a> · <a href="relaisbox.html">Box 3D</a></div>
</header>
<main>
  <section id="drawsec">
    <div class="toolbar noprint">
      <button id="fit">Alles</button><button id="zin">+</button><button id="zout">−</button><button id="allwires">Aderliste gesamt</button>
      <span id="zinfo" class="hint"></span>
      <span class="hint">Mausrad = Zoom · Ziehen = Verschieben · ▶ Stift · ◀ Buchse · ? offen</span>
    </div>
    <svg id="draw" role="img" aria-label="Relaisbox von oben"></svg>
    <p class="hint" id="boxnote"></p>
  </section>
  <div id="sidecol">
    <section id="detailsec">
      <div class="row"><h2 id="dtitle">Details</h2><button id="print" class="noprint">Drucken</button></div>
      <div id="detail"><p class="hint">In der Zeichnung ein Bauteil, einen Stecker, einen Strang oder einen Pin anklicken.</p></div>
    </section>
    <section id="tracesec">
      <h2>Kette verfolgen</h2>
      <div id="trace"><p class="hint">Einen Pin anklicken.</p></div>
    </section>
  </div>
</main>
<div id="rest">
  <section><h2>Relais, Kanäle, Sicherungen</h2><div id="relaytable"></div></section>
  <section><h2>Prüfungen und Entscheidungen</h2><div id="checks"></div></section>
</div>
<script type="module">
import { buildModel, trace, checks, pinName, STATUS, genderOf, isPlug, iecCode } from './relaisbox-plan.js';
import { routeWires, layoutOf } from './relaisbox-route.js';
import { createDrawing, ST_CSS } from './relaisbox-draw.js';
import { COLOR_CSS } from './strang.js';

const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (x) => (x == null ? '—' : String(x).replace('.', ','));
const tag = (s) => `<span class="tag" style="background:${ST_CSS[s] ?? '#777'}">${esc(s)}</span>`;
let side, model, routing, drawing;

function swatch(w) {
  const c = COLOR_CSS[w.color] ?? '#666';
  const bg = w.stripeColor ? `linear-gradient(90deg, ${c} 0 60%, ${COLOR_CSS[w.stripeColor] ?? '#666'} 60% 100%)` : c;
  return `<span class="sw" style="background:${bg}"></span>`;
}
const wireCell = (w) => `${swatch(w)}${esc(w.colorName)} <span class="hint">${esc(iecCode(w))}</span>`;
const pinLink = (k) => `<span class="pinlink" data-pin="${esc(k)}">${esc(pinName(model, k))}</span>`;
const relayComp = (k) => [...model.comps.values()].find((c) => c.file === 'Box' && c.label.startsWith(`Relais ${String(k).padStart(2, '0')} `));
const fuseById = (id) => side.fuses.find((f) => f.id === id);

function setDetail(title, html, selection, hash, segs) {
  $('dtitle').textContent = title;
  $('detail').innerHTML = html;
  drawing.setSelection(selection, segs);
  history.replaceState(null, '', `#${hash}`);
}

function showComp(id) {
  const c = side.components.find((x) => x.id === id);
  const parts = [...model.comps.values()].filter((h) => layoutOf(side, h) === c).sort((a, b) => Number(isPlug(side, b)) - Number(isPlug(side, a)));
  let h = `<p><b>${esc(c.name)}</b> ${tag(c.status)}</p>`;
  if (c.note) h += `<p class="hint">${esc(c.note)}</p>`;
  if (c.buildNote) h += `<p class="must">⚠ ${esc(c.buildNote)}</p>`;
  if (c.removable) h += `<p class="hint">Modul: herausnehmbar, jede dünne Ader über einen Stecker (Regel 1).</p>`;
  if (c.gland) h += `<p>Durchführung: ${esc(c.gland)} <span class="hint">(Vorschlag)</span></p>`;
  if (c.link) h += `<p><a href="${esc(c.link)}">Lötplan / Detailansicht öffnen →</a></p>`;
  if (c.side === 'aus') h += `<p><a href="strang.html">Weiter außerhalb der Box: Strang-Viewer →</a></p>`;
  h += `<ul>${parts.map((x) => `<li><span class="plink" data-plug="${esc(`${x.file}:${x.id}`)}">${esc(x.label)}</span>${isPlug(side, x) ? ` <span class="hint">Stecker · ${esc(genderOf(x.label))}</span>` : ''}</li>`).join('')}</ul>`;
  setDetail('Bauteil', h, { kind: 'comp', id }, `c=${id}`);
}

function fuseLine(k) {
  const fz = fuseById('F' + k);
  return `<p>Sicherung <b>F${k}</b>: ${fz?.rating ? fmt(fz.rating) + ' A' : '<span class="lvl-offen">offen</span>'} · Last ${fmt(fz?.load)} A ${fz?.loadSrc ? `<span class="hint">(${esc(fz.loadSrc)})</span>` : ''}${fz?.why ? `<br><span class="lvl-entscheiden">${esc(fz.why)}</span>` : ''}${fz?.note ? `<br><span class="hint">${esc(fz.note)}</span>` : ''}</p>`;
}

function showPlug(key) {
  const c = model.comps.get(key);
  if (!c) return;
  const plug = isPlug(side, c), g = plug ? genderOf(c.label) : null;
  let h = `<p><b>${esc(c.label)}</b>${c.file !== 'Box' ? ` [${esc(c.file)}]` : ''}</p>`;
  if (plug) h += `<p>Kontakte in diesem Teil: <b>${esc(g)}</b>${g === 'offen' ? ' <span class="lvl-offen">(Stift/Buchse noch nicht festgelegt)</span>' : ''}</p>`;
  const rm = c.label.match(/^Relais (\d\d) /);
  if (rm) h += fuseLine(+rm[1]);
  h += `<table><tr><th>Pin</th><th>Signal</th><th>Ader</th><th>mm²</th><th>Gegenseite</th><th>Status</th></tr>`;
  for (const p of c.pins) {
    const P = model.pins.get(p.key), ws = P.wires;
    const other = [...ws.map((w) => (w.a === p.key ? w.b : w.a)), ...P.links.filter((l) => l.kind === 'mate').map((l) => (l.a === p.key ? l.b : l.a))];
    h += `<tr><td><span class="pinlink" data-pin="${esc(p.key)}">${p.idx}</span></td><td>${esc(p.signal)}</td>`
      + `<td>${ws.map(wireCell).join('<br>') || '<span class="hint">frei</span>'}</td>`
      + `<td>${ws.map((w) => fmt(w.mm2)).join('<br>')}</td>`
      + `<td>${other.map(pinLink).join('<br>') || '—'}</td>`
      + `<td>${ws.map((w) => tag(w.status)).join('<br>')}</td></tr>`;
  }
  setDetail('Crimpliste', h + '</table>', { kind: 'plug', id: key }, `k=${encodeURIComponent(key)}`);
}

function wireTable(ws) {
  let h = `<table><tr><th>#</th><th>Ader</th><th>mm²</th><th>von</th><th>bis</th><th>Länge</th><th>Status</th></tr>`;
  ws.forEach((w, i) => {
    const r = routing.routes.get(w.id);
    h += `<tr><td>${i + 1}</td><td>${wireCell(w)}</td><td>${fmt(w.mm2)}</td><td>${pinLink(w.a)}</td><td>${pinLink(w.b)}</td><td>${r ? `${r.lengthMm} mm${r.intern ? ' <span class="hint">intern</span>' : ''}` : '—'}</td><td>${tag(w.status)}</td></tr>`;
  });
  return h + `</table><p class="hint">Länge = Weg durch die Stränge + 2 × ${side.rules.wireAllowanceMm} mm Zugabe, auf 10 mm gerundet; „intern“ = beide Enden im selben Bauteil, nur Zugabe. ${esc(side.rules.wireAllowanceNote)}</p>`;
}
const byFrom = (a, b) => pinName(model, a.a).localeCompare(pinName(model, b.a), 'de');

function showSeg(id) {
  const ws = [...(routing.bundles.get(id) ?? [])].sort(byFrom);
  const h = `<p><b>Strang ${esc(id)}</b> · ${ws.length} Adern · Abschnitt ${Math.round(routing.graph.segs.get(id).len)} mm</p>` + wireTable(ws);
  setDetail('Aderliste', h, { kind: 'seg', id }, `s=${encodeURIComponent(id)}`, new Set([id]));
}

function showAllWires() {
  const ws = model.wires.filter((w) => w.file === 'Box').sort(byFrom);
  setDetail('Aderliste gesamt', `<p><b>Alle Adern der Box</b> · ${ws.length}</p>` + wireTable(ws), null, 'all');
}

function showTrace(key) {
  const steps = trace(model, key);
  const segs = new Set();
  let h = `<p>Start: <b>${esc(pinName(model, key))}</b></p>`;
  for (const st of steps) {
    for (const w of st.wires) for (const s of routing.routes.get(w.id)?.segs ?? []) segs.add(s);
    const via = st.via ? `<div class="via">↓ ${esc(st.via.link.text)}</div>` : '';
    const byComp = new Map();
    for (const k of st.pins) {
      const p = model.pins.get(k);
      const name = p.comp.label + (p.file !== 'Box' ? ` [${p.file}]` : '');
      if (!byComp.has(name)) byComp.set(name, []);
      byComp.get(name).push(p);
    }
    const list = [...byComp.entries()].map(([n, ps]) => {
      const c = ps[0].comp;
      return `<li><span class="plink" data-plug="${esc(`${c.file}:${c.id}`)}">${esc(n)}</span>: ${ps.map((p) => `<span class="pinlink" data-pin="${esc(p.key)}">${p.idx}</span>${p.signal ? ` <span class="hint">${esc(p.signal)}</span>` : ''}`).join(', ')}</li>`;
    }).join('');
    const wires = st.wires.map((w) => {
      const r = routing.routes.get(w.id);
      return `<li>${wireCell(w)}${w.mm2 ? ` ${fmt(w.mm2)} mm²` : ''}${r ? ` · ${r.lengthMm} mm` : w.lengthM ? ` · ${fmt(w.lengthM)} m` : ''} ${tag(w.status)} <span class="hint">${esc(w.text || w.label)}${w.file !== 'Box' ? ` [${w.file}]` : ''}</span></li>`;
    }).join('');
    h += `<div class="step${st.hub ? ' hub' : ''}">${via}`;
    if (st.hub) h += `<b>Sammelpunkt</b> (${st.pins.length} Pins, nicht weiter verfolgt): ${esc(pinName(model, st.pins[0]))} <span class="pinlink" data-pin="${esc(st.pins[0])}">hier weiter</span>`;
    else h += `<ul>${list}</ul>${st.blocked.map((b) => `<div class="hint">⛔ gesperrt: ${esc(b.link.text)} (Diode leitet nur in die andere Richtung)</div>`).join('')}${wires ? `<details${st.depth === 0 ? ' open' : ''}><summary>${st.wires.length} Adern in diesem Abschnitt</summary><ul>${wires}</ul></details>` : ''}`;
    h += '</div>';
  }
  $('trace').innerHTML = h;
  drawing.setSelection({ kind: 'pin', id: key }, segs);
  history.replaceState(null, '', `#p=${encodeURIComponent(key)}`);
}

function relayTable() {
  const rows = [];
  for (let k = 1; k <= 20; k++) {
    const r = relayComp(k);
    const name = r.label.replace(/^Relais \d\d \(([^)]*)\)\s*/, '');
    const leiste = r.label.match(/\(([^,]*),/)[1];
    const ch = trace(model, r.pins[3].key, { maxNets: 3 })[0]?.pins.map((q) => model.pins.get(q)).find((p) => p.comp.label.startsWith('Treiberplatine ULN2003 Ausgaenge'));
    const out = trace(model, r.pins[1].key, { maxNets: 6 }).find((st) => st.via?.link.kind === 'sicherung');
    const exits = out ? out.pins.map((q) => model.pins.get(q)).filter((p) => /Pigtail|Durchfuehrung|Dioden-ODER Brems|Nachlauf|Motor-Gruppe|Spaeter/.test(p.comp.label)).map((p) => (/Pigtail/.test(p.comp.label) ? `${p.comp.label.split(' ')[0]}/${p.idx}` : p.comp.label.replace(/\s*\(.*$/, ''))) : [];
    const fz = fuseById('F' + k);
    rows.push(`<tr><td><span class="plink" data-plug="${esc(`${r.file}:${r.id}`)}" data-zoom="traeger">${k}</span></td><td>${esc(leiste)}</td><td>${esc(name)}</td><td>${ch ? esc(ch.signal.replace(/ \(Pin.*/, '')) : k === 19 ? 'Speeduino Pin 31' : '—'}</td><td>F${k} ${fz?.rating ? fmt(fz.rating) + ' A' : '<span class="lvl-offen">offen</span>'}</td><td>${esc(exits.join(', '))}</td></tr>`);
  }
  $('relaytable').innerHTML = `<div style="overflow-x:auto"><table><tr><th>Platz</th><th>Leiste</th><th>Verbraucher</th><th>Treiber</th><th>Sich.</th><th>Ausgang</th></tr>${rows.join('')}</table></div>
  <p class="hint">Belegung, Kanäle und Sicherungswerte: Vorschlag Claude 2026-12-18. Sicherungswert = Last ≤ ${Math.round(side.rules.fuseDerating * 100)} % und ≤ Grenze der dünnsten Ader. ${esc(side.rules.maxFuseSource)}</p>`;
}

function checksView() {
  const res = checks(model, side);
  const dec = side.decisions.map((d) => `<li><b class="lvl-${d.level}">${esc(d.id)} ${esc(d.title)}</b><br><span class="hint">${esc(d.text)}</span></li>`).join('');
  const chk = res.map((c) => `<li class="lvl-${c.level}">${esc(c.level)}: ${esc(c.text)}</li>`).join('');
  const fz = side.fuses.map((f) => `<tr><td>${esc(f.id)}</td><td>${esc(f.what)}</td><td>${fmt(f.load)}</td><td>${f.minMm2 ? fmt(f.minMm2) : '—'}</td><td>${f.rating ? fmt(f.rating) + ' A' : '<span class="lvl-offen">offen</span>'}</td></tr>`).join('');
  $('checks').innerHTML = `<h3 style="font-size:15px">Befunde und offene Entscheidungen</h3><ul>${dec}</ul>
    <h3 style="font-size:15px">Automatische Prüfung</h3><ul>${chk || '<li>keine Befunde</li>'}</ul>
    <details><summary>Alle Sicherungen (${side.fuses.length})</summary><table><tr><th>Nr.</th><th>Kreis</th><th>Last A</th><th>mm²</th><th>Wert</th></tr>${fz}</table>
    <p class="hint">${esc(side.rules.fuseDeratingSource)}</p></details>`;
}

function select(s) {
  if (s.kind === 'comp') showComp(s.id);
  else if (s.kind === 'plug') showPlug(s.id);
  else if (s.kind === 'seg') showSeg(s.id);
  else if (s.kind === 'pin') showTrace(s.id);
}

document.addEventListener('click', (e) => {
  const t = e.target.closest('[data-plug],[data-pin],[data-comp],[data-seg]');
  if (!t || t.closest('svg')) return;
  if (t.dataset.zoom) drawing.zoomTo(side.components.find((c) => c.id === t.dataset.zoom).rect);
  if (t.dataset.plug) showPlug(t.dataset.plug);
  else if (t.dataset.pin) showTrace(t.dataset.pin);
  else if (t.dataset.comp) showComp(t.dataset.comp);
  else if (t.dataset.seg) showSeg(t.dataset.seg);
});

async function load() {
  side = await (await fetch('relaisbox-plan.json', { cache: 'no-store' })).json();
  const files = {};
  await Promise.all(side.files.map(async (f) => { files[f] = await (await fetch(`downloads/${f}.harness`, { cache: 'no-store' })).json(); }));
  model = buildModel(files, side);
  routing = routeWires(model, side);
  drawing = createDrawing($('draw'), {
    side, model, routing, onSelect: select,
    onView: ({ zoom, level }) => { $('zinfo').textContent = `Stufe ${level}/3 · ${zoom.toFixed(1).replace('.', ',')}×`; },
  });
  window.relaisboxDrawing = drawing;
  $('fit').onclick = () => drawing.fit();
  $('zin').onclick = () => drawing.zoomBy(1 / 1.5);
  $('zout').onclick = () => drawing.zoomBy(1.5);
  $('allwires').onclick = showAllWires;
  $('print').onclick = () => window.print();
  $('legend').innerHTML = STATUS.map((s) => `<span><i class="dot" style="background:${ST_CSS[s]}"></i>${esc(s)}</span>`).join('') + `<span class="hint">Stand ${esc(side.stand)}</span>`;
  $('boxnote').textContent = side.box.note;
  relayTable();
  checksView();
  const h = new URLSearchParams(location.hash.slice(1));
  if (h.get('c')) showComp(h.get('c'));
  if (h.get('k')) showPlug(h.get('k'));
  if (h.get('s')) showSeg(h.get('s'));
  if (h.has('all')) showAllWires();
  if (h.get('p') && model.pins.has(h.get('p'))) showTrace(h.get('p'));
}
load().catch((e) => { document.body.insertAdjacentHTML('afterbegin', `<p style="color:#f77;padding:10px">Laden fehlgeschlagen: ${esc(e.message)}</p>`); });
</script>
</body>
</html>
```

- [ ] **Step 2: Run the unit tests**

Run: `cd /srv/data/projects/buggy/viewer && node --test`
Expected: all pass (the page itself is checked in Task 5).

- [ ] **Step 3: Commit**

```bash
cd /srv/data/projects/buggy
git -c safe.directory=$PWD add viewer/relaisbox-plan.html
git -c safe.directory=$PWD commit -m "Relay box plan: new page with zoomable drawing, crimp list per plug, wire list with lengths

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 5: Browser check, fixes, documentation

**Files:**
- Create (scratch, not committed): `/tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/shots.py`
- Modify if the check finds issues: `viewer/relaisbox-draw.js`, `viewer/relaisbox-plan.html`, `viewer/relaisbox-plan.json` (node coordinates only)
- Modify: Vault `/srv/data/obsidian/vault/Buggy/Relaisbox.md`, `To-Do.md`, `DOKUMENTATION.md` (Edit tool only, after reading)

- [ ] **Step 1: Write the screenshot script**

```python
import sys
from playwright.sync_api import sync_playwright

URL = "http://dev.home/v/buggy/relaisbox-plan.html"
OUT = "/tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/shots/"
errors = []
with sync_playwright() as p:
    b = p.chromium.launch()
    pg = b.new_page(viewport={"width": 1400, "height": 900})
    pg.on("console", lambda m: m.type == "error" and errors.append(m.text))
    pg.on("pageerror", lambda e: errors.append(str(e)))
    pg.goto(URL, wait_until="networkidle")
    pg.wait_for_selector("#draw [data-kind=comp]")
    pg.screenshot(path=OUT + "1-overview.png")
    pg.evaluate("relaisboxDrawing.zoomTo([140, 180, 260, 300])")
    pg.screenshot(path=OUT + "2-mid.png")
    print("level after mid zoom:", pg.evaluate("relaisboxDrawing.level"))
    pg.evaluate("relaisboxDrawing.zoomTo([150, 210, 200, 260])")
    pg.screenshot(path=OUT + "3-near.png")
    print("level after near zoom:", pg.evaluate("relaisboxDrawing.level"))
    pg.evaluate("relaisboxDrawing.zoomTo([380, -30, 440, 30])")
    pg.locator("#draw g[data-kind=plug]").filter(has_text="X1B Pigtail").first.click(position={"x": 3, "y": 1})
    pg.screenshot(path=OUT + "4-plug.png", full_page=True)
    pg.evaluate("relaisboxDrawing.fit()")
    pg.locator("#draw polyline[data-kind=seg][data-id=S32]").click(force=True)
    pg.screenshot(path=OUT + "5-seg.png", full_page=True)
    pg.locator("#detail .pinlink").first.click()
    pg.screenshot(path=OUT + "6-trace.png", full_page=True)
    pg.emulate_media(media="print")
    pg.screenshot(path=OUT + "7-print.png", full_page=True)
    b.close()
print("errors:", errors)
sys.exit(1 if errors else 0)
```

- [ ] **Step 2: Run it**

Run: `mkdir -p /tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/shots && ~/.venvs/pw/bin/python /tmp/claude-1002/-srv-data-projects-buggy/4a68f9b9-d8ea-4d17-900b-6f0b942591ba/scratchpad/shots.py`
Expected: `level after mid zoom: 2`, `level after near zoom: 3`, `errors: []`, exit 0.

- [ ] **Step 3: Look at every screenshot (Read tool) and fix what is wrong**

Check list per image:
1. overview: box, steg, notches, all components, bundles with labels „S… · n“, branch dots; no label of a bundle hides a component name.
2. mid: plug boxes with pin numbers and ▶/◀/?; bundle labels with mm² summary.
3. near: single wires in colour along the bundles into the pins; stripes visible on blue-white wires; pin signal texts readable.
4. plug: Crimpliste of X1B with Kontakt „Stift“, 12 rows, colours and IEC codes.
5. seg: Aderliste S32 with lengths, all ≥ 200 mm.
6. trace: chain shown, bundles of the chain highlighted yellow.
7. print: only the detail table, black on white.

For each defect: fix in the responsible file, re-run `node --test` and the script, look again. Node coordinate changes must keep the geometry test green.

- [ ] **Step 4: Commit fixes (if any)**

```bash
cd /srv/data/projects/buggy
git -c safe.directory=$PWD add viewer/relaisbox-draw.js viewer/relaisbox-plan.html viewer/relaisbox-plan.json
git -c safe.directory=$PWD commit -m "Relay box plan: fixes from the browser check

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

- [ ] **Step 5: Update the Vault (Edit tool, read first)**

1. `Relaisbox.md`, section „Verkabelungsplan komplett“, after the „Viewer:“ paragraph add one paragraph:
   „**Viewer neu (2026-12-18, Bauabschnitt 1 von 2, Spezifikation `docs/superpowers/specs/2026-12-18-relaisbox-plan-redesign-design.md`):** zoombare Zeichnung in mm mit Strängen S1–S61 und Abzweigen, Stecker mit Stift ▶/Buchse ◀, Einzeladern in Echtfarbe; Klick: Stecker → Crimpliste, Strang → Aderliste mit Längen (Weg + 2 × 100 mm Zugabe = **Hypothese**), Pin → Kette. Strangwege in `relaisbox-plan.json` (`nodes`/`segments`) = Vorschlag Claude. Neue Prüfungen: 35 dünne Adern an Modulen ohne Stecker (Nucleo, Treiberplatine, Kleinrelais, Bremslicht-ODER, 5-V-Wandler) → Bauabschnitt 2 (Steg-Stecker DT, Buchse auf der Plus-Seite).“
2. `To-Do.md`, item „0. Verkabelungsplan komplett“: append „**Viewer neu ✓ 2026-12-18** (Bauabschnitt 1); offen: Bauabschnitt 2 Steg-Stecker (eigene Session), User prüft, ob die DT-Stecker eine Flanschausführung haben.“
3. `DOKUMENTATION.md`, Session-Log: one line „2026-12-18 · Relaisbox-Verkabelungsplan: Viewer neu (zoombar, Stränge, Stecker, Crimp-/Aderliste), Spezifikation + Plan in `docs/superpowers/`“.

- [ ] **Step 6: Final test run and report**

Run: `cd /srv/data/projects/buggy/viewer && node --test 2>&1 | tail -8`
Expected: `# fail 0`. Report commit ids to the user; ask for `git pull core main` + `git push origin main` on the PC.
