import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readdirSync, existsSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { ZONES, KINDS, allPages, matches, zonesOf, BOX_AREAS, BOX_PARTS, linkInfo } from '../uebersicht.js';

const dir = join(dirname(fileURLToPath(import.meta.url)), '..');

test('every viewer page is reachable from the overview', () => {
  const listed = new Set(allPages().map((p) => p.f));
  const missing = readdirSync(dir).filter((f) => f.endsWith('.html') && !f.startsWith('uebersicht') && !listed.has(f));
  assert.deepEqual(missing, [], 'add new pages to uebersicht.js');
});

test('every listed page exists and has a known kind', () => {
  for (const p of allPages()) {
    assert.ok(existsSync(join(dir, p.f)), p.f);
    assert.ok(KINDS[p.k], `${p.f}: kind ${p.k}`);
  }
});

test('zone markers sit inside their region', () => {
  for (const z of ZONES) {
    const [x0, y0, z0, x1, y1, z1] = z.region;
    const [x, y, zz] = z.at;
    assert.ok(x0 <= x && x <= x1 && y0 <= y && y <= y1 && z0 <= zz && zz <= z1, z.id);
  }
});

test('filter by kind and text', () => {
  const p = { f: 'a.html', t: 'Relaisträger', d: 'Ader für Ader', k: 'kabel' };
  assert.ok(matches(p, '', ''));
  assert.ok(matches(p, 'kabel', 'ader'));
  assert.ok(!matches(p, 'bau', ''));
  assert.ok(!matches(p, '', 'motor'));
  assert.deepEqual(zonesOf('verkabelung.html'), ['box', 'motor']);
});

test('relay box detail: every part of the wiring plan has a short label and links to existing pages', () => {
  const plan = JSON.parse(readFileSync(join(dir, 'relaisbox-plan.json'), 'utf8'));
  const ids = plan.components.map((c) => c.id);
  assert.deepEqual(ids.filter((id) => !BOX_PARTS[id]), [], 'add new relay box parts to BOX_PARTS');
  assert.deepEqual(Object.keys(BOX_PARTS).filter((id) => !ids.includes(id)), [], 'BOX_PARTS lists parts the plan no longer has');
  for (const c of plan.components) assert.ok(c.side in BOX_AREAS, `${c.id}: side ${c.side}`);
  const hrefs = [...Object.values(BOX_PARTS).flatMap((p) => p.l), ...Object.values(BOX_AREAS).flatMap((a) => a.pages)];
  for (const h of hrefs) assert.ok(existsSync(join(dir, h.split('?')[0])), h);
  assert.equal(linkInfo('strang.html?f=Box').t, 'Verkabelung: Farben, Längen, Stecker (Datei Relaisbox)');
  assert.ok(ZONES.find((z) => z.id === 'box').detail && existsSync(join(dir, 'uebersicht-relaisbox.html')));
});

test('cable routes resolve against the relay box plan; lengths are comparable to the measurements', async () => {
  const { resolveRoutes } = await import('../uebersicht.js');
  const plan = JSON.parse(readFileSync(join(dir, 'relaisbox-plan.json'), 'utf8'));
  const R = resolveRoutes(plan);
  for (const r of Object.values(R)) {
    assert.ok(r.points.length >= 2 && r.points.every((p) => p.every(Number.isFinite)), r.id);
    assert.ok(r.src, `${r.id}: every route names its source`);
  }
  assert.deepEqual(R.x3.points.at(-1), R.heck.points[0], 'X3 ends where the rear harness begins');
  assert.ok(R.offroad.at > R.fern.at, 'exit for Offroad Mitte lies further along the strand than the high beam exit');
  assert.equal(R.offroad.points[0][2] > R.fern.points[0][2], true, 'exit at 100 cm lies ahead of the exit at 40 cm');
  for (const r of Object.values(R)) for (const m of r.marks || []) assert.ok(r.points.at(m.i), `${r.id}: mark ${m.t} sits on the route`);
  for (const id of ['fern', 'offroad']) assert.ok(R[id].points[R[id].tail.from][1] - 990 <= 80, `${id}: plug to the lamp cable sits close above the floor`);
  assert.ok(R.heck.points.every((p) => p[0] <= 1790) && Math.min(...R.heck.points.slice(3).map((p) => p[0])) < 1020 && R.heck.points.at(-1)[0] < 1020, 'rear harness: middle web distributes only to the right (−X)');
  assert.ok(R.x8.points.at(-1)[1] >= 1040, 'trailer harness ends 5–10 cm above the floor');
  assert.deepEqual(R.x4.points[0].slice(0, 1), R.heck.points[2].slice(0, 1), 'camera sits at the T-point of the middle web');
});

test('every route section finds its wires in the .harness files', async () => {
  const { resolveRoutes, routeWires } = await import('../uebersicht.js');
  const { parseHarness } = await import('../strang.js');
  const plan = JSON.parse(readFileSync(join(dir, 'relaisbox-plan.json'), 'utf8'));
  const parsed = {};
  for (const f of ['Strang', 'Box', 'Front', 'Heck']) parsed[f] = parseHarness(JSON.parse(readFileSync(join(dir, 'downloads', `${f}.harness`), 'utf8')));
  const R = resolveRoutes(plan);
  for (const r of Object.values(R)) for (const s of routeWires(r, parsed)) assert.ok(s.wires.length > 0, `${r.id}: ${s.name}`);
  const front = routeWires(R.front, parsed).map((s) => s.wires.length);
  assert.deepEqual(front.slice(0, 3), [10, 6, 4], 'front strand: X1B to X1, X7, CAN');
});
