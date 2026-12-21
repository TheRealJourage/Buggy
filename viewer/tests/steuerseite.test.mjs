import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel } from '../relaisbox-plan.js';
import { layoutOf } from '../relaisbox-route.js';
import { buildControlSide, pinShortName, wireSel, pinSel, moduleSel } from '../steuerseite.js';
import { layoutControl, assignLanes } from '../steuerseite-draw.js';

const dir = new URL('..', import.meta.url);
const side = JSON.parse(readFileSync(new URL('relaisbox-plan.json', dir)));
const files = Object.fromEntries(side.files.map((f) => [f, JSON.parse(readFileSync(new URL(`downloads/${f}.harness`, dir)))]));
const model = buildModel(files, side);
const cs = buildControlSide(model, side);
const lay = layoutControl(cs, model, side);
const nm = (k) => pinShortName(model, k, cs.car);
const way = (i) => [nm(i.w.a), nm(i.w.b)].sort().join(' — ');
const ways = new Set(cs.wires.map(way));

test('control side builds without problems', () => {
  assert.deepEqual(cs.problems, []);
});

test('every Box wire touching a module of the Steuerseite appears exactly once', () => {
  const steuer = (k) => layoutOf(side, model.pins.get(k).comp)?.side === 'steuer';
  const want = model.wires.filter((w) => w.file === 'Box' && (steuer(w.a) || steuer(w.b))).map((w) => w.id).sort();
  const got = cs.wires.map((i) => i.w.id).sort();
  assert.deepEqual(got, want);
  assert.ok(got.length >= 100, `nur ${got.length} Adern`);
});

test('modules from Heck to vorn as in the plan, Speeduino first', () => {
  const ids = cs.modules.map((m) => m.id);
  assert.equal(ids[0], 'speeduino');
  for (const id of ['nucleo', 'uln', 'klein', 'bremsoder', 'masse', 'wandler', 'kl15', 'fk', 'anlasser']) assert.ok(ids.includes(id), id);
  const y = (id) => side.components.find((c) => c.id === id).rect[1];
  for (let k = 1; k < ids.length; k++) assert.ok(y(ids[k - 1]) <= y(ids[k]), `${ids[k - 1]} vor ${ids[k]}`);
});

test('every wire is owned by a module and has a colour or is marked open', () => {
  for (const i of cs.wires) {
    assert.ok(cs.modules.some((m) => m.id === i.owner), i.w.label);
    assert.ok(i.w.color || i.w.colorOpen, i.w.label);
  }
});

test('bundles Nucleo CN10 -> ULN: 21 wires, IN1-7 colours as built (Relaisbox.md Treiberplatine)', () => {
  const colours = ['Violet', 'Green', 'Orange', 'White', 'Yellow', 'Blue', 'Gray'];
  for (const chip of ['A', 'B', 'C']) {
    for (let k = 1; k <= 7; k++) {
      const i = cs.wires.find((x) => way(x).includes(`ULN ${chip} IN${k}`));
      assert.ok(i, `${chip} IN${k}`);
      assert.match(way(i), new RegExp(`Nucleo CN10 ${chip}${k} `));
      assert.equal(i.w.color, colours[k - 1], `${chip} IN${k}`);
    }
  }
});

test('Stichproben gegen Relaisbox.md (J6 gebaut, JST je Leiste, Spulenseite)', () => {
  for (const w of [
    'FK-Block FK4 aus — Nucleo J6/2', // Batterie, Abgriff Schiene
    'Kl.-15-Verteiler F15b aus — Nucleo J6/3',
    'Nucleo J6/4 — Warnblinkschalter/1',
    'Nucleo J6/5 — X7/1', // Zündschalter
    'Nucleo J6/6 — Speeduino Pin 29', // D47
    'Nucleo J6/1 — Tankgeber/1',
    'JST A/1 — Relais 1 · 85',
    'JST B/6 — Relais 12 · 85',
    'JST C/1 — Relais 13 · 85',
    'JST OUT7/1 — Parkmodus-Relais 85',
    'JST OUT7/2 — Relais 20 · 85',
    'Relais 19 · 85 — Speeduino Pin 31',
    'Masseband → Batterie − — Massebolzen/1',
  ]) assert.ok(ways.has(w), w);
  const fk1 = cs.wires.filter((i) => way(i).includes('FK1 aus'));
  assert.equal(fk1.length, 4, 'FK1: 2 Spleiße, ULN-COM, Parkmodus 86');
});

test('layout: every wire end has a position, top exits in the rear wall order', () => {
  for (const i of cs.wires) {
    const pts = lay.wires.get(i.w.id);
    assert.ok(pts && pts.length >= 2, i.w.label);
    const ends = [i.w.a, i.w.b].map((k) => lay.pinXY.get(k).map((v) => Math.round(v * 10) / 10).join());
    assert.deepEqual([pts[0].join(), pts.at(-1).join()].sort(), ends.sort(), `Ader endet nicht an ihren Pins: ${i.w.label}`);
    for (const k of [i.w.a, i.w.b]) assert.ok(lay.pinXY.has(k), `Pin ohne Lage: ${nm(k)}`);
  }
  const names = lay.plugs.map((p) => p.name);
  assert.ok(names.indexOf('X7') < names.indexOf('X3'), 'X7 (Steuerseite) links von X3 (Lastseite)');
  assert.ok(names.indexOf('CAN') < names.indexOf('X1B'));
});

test('layout: orthogonal polylines and no two wires on the same lane with overlapping spans', () => {
  for (const [id, pts] of lay.wires) {
    for (let k = 1; k < pts.length; k++) assert.ok(pts[k][0] === pts[k - 1][0] || pts[k][1] === pts[k - 1][1], `schräg: ${id}`);
  }
  const vert = [];
  for (const [id, pts] of lay.wires) for (let k = 1; k < pts.length; k++) {
    // vertical lane segments only; the last piece up into a plug pin is shared by all wires on that pin
    if (pts[k][0] === pts[k - 1][0] && pts[k][0] > lay.xLane0 - 1 && pts[k][0] < lay.xRight - 1 && !(k === pts.length - 1 && pts[k][1] < lay.yTrack0)) vert.push({ id, x: pts[k][0], y0: Math.min(pts[k][1], pts[k - 1][1]), y1: Math.max(pts[k][1], pts[k - 1][1]) });
  }
  for (const a of vert) for (const b of vert) {
    if (a.id >= b.id || a.x !== b.x) continue;
    assert.ok(a.y1 < b.y0 || b.y1 < a.y0, `Spur doppelt belegt: ${a.id} / ${b.id}`);
  }
});

test('layout: exits on the right do not sit on a pin row unless the wire runs straight across', () => {
  const rows = new Set([...lay.pins.values()].map((p) => p.y));
  for (const r of lay.right) {
    const straight = cs.wires.some((i) => i.exit === r.key && lay.wires.get(i.w.id).length === 2);
    if (!straight) assert.ok(!rows.has(r.y), `${r.name} auf einer Pin-Zeile`);
  }
  const ys = lay.right.map((r) => r.y);
  for (let k = 1; k < ys.length; k++) assert.ok(ys[k] - ys[k - 1] >= 12, 'Ausgänge überlappen');
});

test('assignLanes: overlapping spans get different lanes, disjoint ones share', () => {
  const { lane, count } = assignLanes([{ id: 'a', y0: 0, y1: 100 }, { id: 'b', y0: 50, y1: 60 }, { id: 'c', y0: 200, y1: 300 }]);
  assert.notEqual(lane.get('a'), lane.get('b'));
  assert.equal(lane.get('c'), lane.get('b'));
  assert.equal(count, 2);
});

test('selection helpers: wire, pin, module', () => {
  const i = cs.wires.find((x) => way(x) === 'FK-Block FK4 aus — Nucleo J6/2');
  assert.deepEqual([...wireSel(cs, i.w.id).wires], [i.w.id]);
  const fk1Pin = cs.wires.find((x) => way(x).includes('FK1 aus'));
  const key = nm(fk1Pin.w.a).includes('FK1') ? fk1Pin.w.a : fk1Pin.w.b;
  assert.equal(pinSel(cs, key).wires.size, 4);
  assert.equal(moduleSel(cs, 'uln').wires.size, 21 + 19 + 1 + 2, 'ULN: 21 Eingänge, 19 JST zu den Relais, Parkmodus, COM + GND');
});
