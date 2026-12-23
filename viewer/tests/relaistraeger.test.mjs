import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel } from '../relaisbox-plan.js';
import { buildCarrier, relayPath, wirePath, wireFacts, contactGender } from '../relaistraeger.js';
import { layoutCarrier } from '../relaistraeger-draw.js';

const dir = new URL('..', import.meta.url);
const side = JSON.parse(readFileSync(new URL('relaisbox-plan.json', dir)));
const files = Object.fromEntries(side.files.map((f) => [f, JSON.parse(readFileSync(new URL(`downloads/${f}.harness`, dir)))]));
const model = buildModel(files, side);
const car = buildCarrier(model, side);
const exitsOf = (n) => car.paths.get(n).exits.map((e) => e.name);

test('carrier builds without problems', () => {
  assert.deepEqual(car.problems, []);
});

test('all 20 sockets: odd = Leiste innen, even = aussen, zigzag rows (Relaisbox.md)', () => {
  assert.deepEqual(car.sockets.map((s) => s.n), Array.from({ length: 20 }, (_, i) => i + 1));
  for (const s of car.sockets) {
    assert.equal(s.leiste, s.n % 2 ? 'innen' : 'aussen', `Relais ${s.n}`);
    assert.equal(s.row, Math.ceil(s.n / 2), `Relais ${s.n}`);
    for (const p of ['30', '87', '86', '85', '87a']) assert.ok(s.pins[p], `Relais ${s.n} Pin ${p}`);
  }
});

test('relay n feeds fuse Fn; F1-F10 in the upper box, F11-F20 in the lower', () => {
  for (const s of car.sockets) {
    assert.equal(s.fuse.id, `F${s.n}`);
    assert.equal(s.fuse.box, s.n <= 10 ? 'oben' : 'unten');
    assert.equal(s.fuse.pos, ((s.n - 1) % 10) + 1);
  }
});

test('every Box wire on a relay pin appears exactly once in the carrier', () => {
  const relayKeys = new Set(car.sockets.flatMap((s) => Object.values(s.pins)));
  const want = model.wires.filter((w) => w.file === 'Box' && (relayKeys.has(w.a) || relayKeys.has(w.b))).map((w) => w.id);
  const got = car.wires.map((i) => i.w.id);
  assert.equal(new Set(got).size, got.length, 'no duplicates');
  for (const id of want) assert.equal(got.filter((g) => g === id).length, 1, id);
  assert.equal(want.length, 20 + 20 + 19 + 20 + 1 + 2, "red + blue + loops with grey + 85 + Motor 86 + diode legs");
});

test('every wire is owned by one relay or one coil loop and has a colour or is marked open', () => {
  for (const i of car.wires) {
    assert.ok(typeof i.owner === 'number' || /^schleife-(innen|aussen)$/.test(i.owner), i.w.label);
    assert.ok(i.w.color || i.w.colorOpen, `Farbe fehlt ohne „offen“: ${i.w.label}`);
  }
});

test('Stichproben gegen Relaisbox.md (Tabelle Verkabelungsplan komplett)', () => {
  assert.deepEqual(exitsOf(12), ['X1B/11']);
  assert.deepEqual(exitsOf(15), ['X3/7']);
  assert.deepEqual(exitsOf(13), ['X1B/9']);
  assert.deepEqual(exitsOf(1).sort(), ['X1B/5', 'X3/11', 'X8/1']);
  assert.deepEqual(exitsOf(5), ['X3/8']);
  assert.deepEqual(exitsOf(11).sort(), ['X3/9', 'X8/6']);
  assert.deepEqual(car.paths.get(11).further, []);
  assert.equal(car.paths.get(12).ctrl.find((c) => c.role === '85').name, 'JST B/6 (ULN B OUT6)');
  assert.equal(car.paths.get(1).ctrl.find((c) => c.role === '85').name, 'JST A/1 (ULN A OUT1)');
  assert.equal(car.paths.get(1).ctrl.find((c) => c.role === '86').name, 'FK1');
  assert.equal(car.paths.get(19).ctrl.find((c) => c.role === '85').name, 'Speeduino Pin 31');
  assert.equal(car.paths.get(19).ctrl.find((c) => c.role === '86').name, 'X7/5');
  assert.equal(car.sockets[12].fuse.rating, 10);
});

test('Motor-Relais 19 is not on the black loop (E19), relay 17 ends the inner loop', () => {
  const inner = car.loops.find((l) => l.leiste === 'innen');
  assert.deepEqual(inner.relays, [1, 3, 5, 7, 9, 11, 13, 15, 17]);
  assert.equal(car.paths.get(19).coilPlus.loop, false);
  assert.equal(car.loops.find((l) => l.leiste === 'aussen').relays.length, 10);
});

test('path of relay 17 includes the whole loop chain from the grey wire down to 17', () => {
  const p = relayPath(car, 17);
  const loopWires = car.paths.get(17).shared;
  assert.equal(loopWires.size, 10, 'grey + 8 black + FK1 feed');
  for (const id of loopWires) assert.ok(p.wires.has(id));
});

test('tapping a loop wire highlights the loop of its Leiste, a blue wire its relay', () => {
  const blk = car.wires.find((i) => i.kind === 'spulePlus' && i.owner === 'schleife-aussen');
  assert.equal(wirePath(car, blk.w.id).loop, 'schleife-aussen');
  const blue = car.wires.find((i) => i.kind === 'zuSicherung' && i.owner === 7);
  assert.equal(wirePath(car, blue.w.id).relay, 7);
  const f = wireFacts(model, car, blue.w.id, null);
  assert.equal(f.color, 'blau');
  assert.equal(f.mm2, 2.5);
  assert.equal(f.fuse.id, 'F7');
});

test('layout: every carrier wire gets a polyline, every relay and fuse a box', () => {
  const lay = layoutCarrier(car, model);
  for (const i of car.wires) assert.ok(lay.wires.get(i.w.id)?.length >= 2, i.w.label);
  assert.equal(lay.sockets.size, 20);
  assert.equal(lay.fuses.size, 20);
  for (const pt of [...lay.wires.values()].flat()) assert.ok(Number.isFinite(pt[0]) && Number.isFinite(pt[1]));
});

test('split at the fuse: at most 3 wires per fuse output, more over a splice behind it (User 2026-12-23)', () => {
  const n = Object.fromEntries(car.fuses.map((f) => [f.id, f.splitWires.length]));
  assert.deepEqual({ F1: n.F1, F2: n.F2, F3: n.F3, F9: n.F9, F10: n.F10, F11: n.F11 }, { F1: 3, F2: 3, F3: 5, F9: 2, F10: 2, F11: 2 });
  for (const f of car.fuses) if (!['F1', 'F2', 'F3', 'F9', 'F10', 'F11'].includes(f.id)) assert.equal(f.splitWires.length, 1, f.id);
  for (const f of car.fuses) assert.ok(f.outWires.length <= 3, `${f.id}: ${f.outWires.length} Adern in einer Hülse`);
  const f3 = car.fuses.find((f) => f.id === 'F3');
  assert.equal(f3.outWires.length, 1);
  assert.ok(f3.splice);
  assert.deepEqual(f3.outTargets.sort(), ['X1B/3', 'X3/10', 'X3/3', 'X8/5', 'X8/7']);
  assert.deepEqual(exitsOf(3).sort(), ['X1B/3', 'X3/10', 'X3/3', 'X8/5', 'X8/7']);
  assert.deepEqual(car.problems, []);
});

test('JST plugs on the driver board (Plan User 2026-12-21): A, B, C with 6 pins, OUT7 with 3; each used pin one coil wire', () => {
  assert.deepEqual(car.jst.map((j) => `${j.name}:${j.pins.length}`), ['A:6', 'B:6', 'C:6', 'OUT7:3']);
  const used = car.jst.flatMap((j) => j.pins).filter((p) => p.wire);
  assert.equal(used.length, 20, '19 relays + Parkmodus');
  const out7 = car.jst.find((j) => j.name === 'OUT7').pins;
  assert.equal(out7[0].target, 'Parkmodus-Relais');
  assert.equal(out7[1].target, 'Relais 20 · 85');
  assert.equal(out7[2].wire, null, 'C OUT7 frei');
  assert.equal(car.jst.find((j) => j.name === 'C').pins[5].target, 'Relais 18 · 85');
});

test('cut lengths from the wire labels (Relaisbox.md 2026-12-21): row 1 = 710 mm, +30 mm per row, outer row (even) +150 mm', () => {
  for (const s of car.sockets) {
    const w = car.wires.find((i) => i.kind === 'spuleMinus' && i.owner === s.n).w;
    const want = s.n === 19 ? 1070 : 680 + 30 * s.row + (s.n % 2 ? 0 : 150);
    assert.equal(Math.round(w.lengthM * 1000), want, `Relais ${s.n}`);
  }
});

test('contact gender at the box plugs: X1B pigtail female (built 2026-12-21), X3/X7/X8 male, JST cable female', () => {
  const g = (re) => contactGender([...model.comps.values()].find((c) => c.file === 'Box' && re.test(c.label)));
  assert.equal(g(/^X1B Pigtail/).own, 'Buchse ◀ female');
  assert.equal(g(/^X1B Pigtail/).mate, 'Stift ▶ male');
  for (const re of [/^X3 Pigtail/, /^X7 Pigtail/, /^X8 Pigtail/]) assert.equal(g(re).own, 'Stift ▶ male');
  assert.equal(g(/^Treiberplatine JST XH A/).own, 'Kabel: Buchse ◀ female');
  assert.equal(g(/^Speeduino 2-Pin/).open, true);
  assert.equal(g(/^Treiberplatine JST XH OUT7/).open, true);
});
