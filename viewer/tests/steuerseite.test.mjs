import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel } from '../relaisbox-plan.js';
import { layoutOf } from '../relaisbox-route.js';
import { buildControlSide, pinShortName, wireSel, pinSel, moduleSel } from '../steuerseite.js';
import { layoutControl } from '../steuerseite-draw.js';
import { BOX, CH, TRAYS, U_PARTS, KASTEN, DUCT, ALLOW, morpho, polyLen } from '../steuerseite-geo.js';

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
  assert.ok(got.length >= 95, `nur ${got.length} Adern`); // 100 until the brake Dioden-ODER was dropped (2026-12-23)
});

test('modules from Heck to vorn as in the plan, Speeduino first', () => {
  const ids = cs.modules.map((m) => m.id);
  assert.equal(ids[0], 'speeduino');
  for (const id of ['nucleo', 'uln', 'klein', 'masse', 'wandler', 'fk', 'anlasser']) assert.ok(ids.includes(id), id);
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
    'Kl.-15-Kasten F15b aus — Nucleo J6/3',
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

test('layout: every wire end has a position in the box, wires start and end at their pins', () => {
  assert.deepEqual(lay.problems, []);
  for (const i of cs.wires) {
    for (const k of [i.w.a, i.w.b]) {
      const [x, y] = lay.pos.get(k);
      assert.ok(x >= 0 && x <= BOX.w && y >= 0 && y <= BOX.l, `außerhalb der Box: ${nm(k)} ${x}/${y}`);
    }
    const pts = lay.wires.get(i.w.id), A = lay.pos.get(i.w.a), B = lay.pos.get(i.w.b);
    const ends = [pts[0].join(), pts.at(-1).join()].sort();
    assert.deepEqual(ends, [A.join(), B.join()].sort(), `Ader endet nicht an ihren Pins: ${i.w.label}`);
  }
});

test('layout: control-side pins inside the channel, load-side pins on the load side', () => {
  for (const i of cs.wires) for (const e of i.ends) {
    const [x, y] = lay.pos.get(e.key);
    if (e.mod && y > 4) assert.ok(x > CH.x0 && x < CH.x1, `${nm(e.key)} nicht in der Wanne (X ${x})`);
    if (!e.mod && y > 4) assert.ok(x > BOX.steg[1], `${nm(e.key)} sollte auf der Lastseite liegen`);
  }
});

test('layout: parts inside their 3D-print tray and the U parts do not overlap', () => {
  const tray = (k) => TRAYS.find((t) => t.key === k);
  const inside = (r, t) => r[0] >= CH.x0 - 0.01 && r[2] <= CH.x1 + 0.01 && r[1] >= t.y0 - 0.01 && r[3] <= t.y1 - (t.fan ?? 0) + 0.01;
  const o = (name) => lay.outlines.find((q) => q.name.startsWith(name)).rect;
  assert.ok(inside(o('Speeduino'), tray('S')), 'Speeduino in S');
  assert.ok(inside(o('Nucleo-F446RE'), tray('N')) && inside(o('Treiberplatine'), tray('N')), 'Nucleo + ULN in N');
  assert.ok(inside(o('Kleinrelais'), tray('K')) && inside(o('Massebolzen'), tray('K')), 'Kleinrelais + Masse in K');
  const u = Object.values(U_PARTS).map((p) => p.rect);
  for (const r of u) assert.ok(inside(r, tray('U')), `U-Teil außerhalb: ${r}`);
  for (let a = 0; a < u.length; a++) for (let b = a + 1; b < u.length; b++) {
    const [p, q] = [u[a], u[b]];
    assert.ok(p[2] <= q[0] || q[2] <= p[0] || p[3] <= q[1] || q[3] <= p[1], `U-Teile überlappen: ${p} / ${q}`);
  }
});

test('Nucleo after UM1724: board 70 x 82.5, CN7/CN10 2 x 19 at 2.54, pin 1 towards the ST-LINK (rear)', () => {
  const nuc = lay.outlines.find((q) => q.name.startsWith('Nucleo-F446RE')).rect;
  assert.ok(Math.abs(nuc[2] - nuc[0] - 70) < 0.01 && Math.abs(nuc[3] - nuc[1] - 82.5) < 0.01);
  for (const cn of [7, 10]) {
    const p1 = morpho(cn, 1), p2 = morpho(cn, 2), p37 = morpho(cn, 37);
    assert.ok(Math.abs(Math.abs(p2[0] - p1[0]) - 2.54) < 0.01 && p2[1] === p1[1], `CN${cn} Spalten`);
    assert.ok(Math.abs(p37[1] - p1[1] - 18 * 2.54) < 0.01 && p1[1] < p37[1], `CN${cn} Pin 1 hinten`);
    assert.ok(p1[0] > nuc[0] && p1[0] < nuc[2] && p1[1] > nuc[1] && p37[1] < nuc[3], `CN${cn} auf dem Board`);
  }
  assert.ok(morpho(7, 1)[0] < morpho(10, 1)[0], 'CN7 außen (zur Außenwand), CN10 zur ULN-Platine');
  const usb = lay.outlines.find((q) => q.name === 'USB').rect;
  assert.ok(usb[3] <= nuc[1] + 0.01, 'USB (ST-LINK) zeigt nach hinten (relaisbox_inner.py)');
});

test('routes: orthogonal, through a notch when crossing the angle wall, length = path + allowance', () => {
  for (const i of cs.wires) {
    const r = lay.routes.get(i.w.id), pts = r.pts;
    for (let k = 1; k < pts.length; k++) {
      const [a, b] = [pts[k - 1], pts[k]];
      assert.ok(Math.abs(a[0] - b[0]) < 1e-6 || Math.abs(a[1] - b[1]) < 1e-6, `schräg: ${i.w.label}`);
      const x0 = Math.min(a[0], b[0]), x1 = Math.max(a[0], b[0]);
      if (x0 < BOX.steg[0] + 1 && x1 > BOX.steg[1] - 1 && a[1] > 8) {
        assert.ok(BOX.notches.some((n) => Math.abs(a[1] - n) < BOX.notchW / 2), `quert die Winkelwand ohne Ausschnitt: ${i.w.label}`);
      }
    }
    const allow = 2 * (r.onBoard ? 20 : ALLOW);
    assert.ok(r.lengthMm >= r.pathMm + allow - 0.5 && r.lengthMm < r.pathMm + allow + 10.5, `Länge ≠ Weg + Zugabe: ${i.w.label}`);
    assert.ok(Math.abs(polyLen(pts) - r.pathMm) < 40, `gezeichneter Weg weicht ab: ${i.w.label}`);
    assert.ok(r.lengthMm >= 40 && r.lengthMm < 1500, `${i.w.label}: ${r.lengthMm} mm`);
  }
});

test('routes: wires of one duct never lie on top of each other', () => {
  const segs = [];
  for (const [id, pts] of lay.wires) for (let k = 2; k < pts.length - 1; k++) {
    const [a, b] = [pts[k - 1], pts[k]];
    if (Math.abs(a[0] - b[0]) < 1e-6) segs.push({ id, v: true, c: a[0], s0: Math.min(a[1], b[1]), s1: Math.max(a[1], b[1]) });
    else segs.push({ id, v: false, c: a[1], s0: Math.min(a[0], b[0]), s1: Math.max(a[0], b[0]) });
  }
  const ducts = (sg) => (sg.v ? [DUCT.wall, DUCT.outer, DUCT.load].some((d) => Math.abs(sg.c - d) < 30) : [DUCT.rear, ...BOX.notches].some((d) => Math.abs(sg.c - d) < 30));
  const ds = segs.filter(ducts);
  for (const a of ds) for (const b of ds) {
    if (a.id >= b.id || a.v !== b.v || Math.abs(a.c - b.c) > 1e-6) continue;
    assert.ok(a.s1 <= b.s0 || b.s1 <= a.s0, `zwei Adern übereinander: ${a.id} / ${b.id}`);
  }
});

test('lengths: every wire has one, the documented cut lengths of Relaisbox.md stay in the labels', () => {
  for (const i of cs.wires) assert.ok(lay.routes.get(i.w.id).lengthMm > 0, i.w.label);
  const jst = cs.wires.filter((i) => /JST [ABC]\//.test(way(i)));
  assert.equal(jst.length, 18);
  for (const i of jst) assert.ok(i.w.lengthM >= 0.7 && i.w.lengthM <= 1.2, `Zuschnitt fehlt: ${i.w.label}`);
});

test('selection helpers: wire, pin, module', () => {
  const i = cs.wires.find((x) => way(x) === 'FK-Block FK4 aus — Nucleo J6/2');
  assert.deepEqual([...wireSel(cs, i.w.id).wires], [i.w.id]);
  const fk1Pin = cs.wires.find((x) => way(x).includes('FK1 aus'));
  const key = nm(fk1Pin.w.a).includes('FK1') ? fk1Pin.w.a : fk1Pin.w.b;
  assert.equal(pinSel(cs, key).wires.size, 4);
  assert.equal(moduleSel(cs, 'uln').wires.size, 21 + 19 + 1 + 2, 'ULN: 21 Eingänge, 19 JST zu den Relais, Parkmodus, COM + GND');
});

test('Kl. 15: 6-way fuse box on the load side next to the rail, same place as in the plan, no distributor in Wanne U', () => {
  const k = side.components.find((c) => c.id === 'kl15');
  assert.equal(k.side, 'last');
  assert.deepEqual(KASTEN.rect, k.rect);
  assert.ok(KASTEN.rect[0] > BOX.steg[1] && KASTEN.rect[2] <= 295, 'zwischen Winkelwand und Schiene');
  assert.ok(!('kl15' in U_PARTS));
  // 85 x 63 x 36 mm box upright: footprint 36 x 85 (Teile-Bestand)
  assert.equal(KASTEN.rect[2] - KASTEN.rect[0], 36);
  assert.equal(KASTEN.rect[3] - KASTEN.rect[1], 85);
  assert.ok(ways.has('Kl.-15-Kasten F15a aus — Speeduino +12 V'));
  assert.ok(!cs.wires.some((i) => /Verteiler/.test(i.w.label)));
});
