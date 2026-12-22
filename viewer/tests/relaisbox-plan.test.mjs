import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildModel, trace, checks, nets, pinName, genderOf, isPlug, iecCode, relayExits, ulnWires } from '../relaisbox-plan.js';


const dir = new URL('..', import.meta.url);
const side = JSON.parse(readFileSync(new URL('relaisbox-plan.json', dir)));
const files = Object.fromEntries(side.files.map((f) => [f, JSON.parse(readFileSync(new URL(`downloads/${f}.harness`, dir)))]));
const model = buildModel(files, side);
const box = (label) => [...model.comps.values()].find((c) => c.file === 'Box' && c.label.startsWith(label));
const relay = (k) => box(`Relais ${String(k).padStart(2, '0')} `);
const reach = (key, n = 12) => trace(model, key, { maxNets: n }).flatMap((s) => s.pins).map((k) => pinName(model, k));

test('served .harness copies equal the sources', () => {
  for (const f of side.files) {
    const src = readFileSync(new URL(`../WiringDiagram/harness.design/${f}.harness`, dir), 'utf8');
    assert.equal(readFileSync(new URL(`downloads/${f}.harness`, dir), 'utf8'), src, f);
  }
});

test('sidecar resolves: every mate and bridge finds its parts, no wire end without a pin', () => {
  assert.deepEqual(model.problems, []);
});

// Rule 1 errors are expected until the plugs at the divider exist (Bauabschnitt 2); then set KNOWN_RULE1 to 0.
const KNOWN_RULE1 = 34; // 35 until 2026-12-21: Parkmodus 85 now runs through the JST OUT7 plug
test('no check reports an error except the known missing plugs (open items are allowed)', () => {
  const errs = checks(model, side).filter((c) => c.level === 'fehler');
  assert.deepEqual(errs.filter((c) => !c.text.startsWith('Ohne Stecker')), []);
  assert.equal(errs.length, KNOWN_RULE1);
});

test('20 relays: each 30 at the Kl.-30 rail, each 87 on its own fuse', () => {
  const { netOf } = nets(model);
  const rail = box('Kl.-30-Verteilerschiene');
  for (let k = 1; k <= 20; k++) {
    const r = relay(k);
    assert.equal(netOf.get(r.pins[0].key), netOf.get(rail.pins[0].key), `relay ${k} 30`);
    const fb = box(k <= 10 ? 'Sicherungskasten oben' : 'Sicherungskasten unten');
    assert.equal(netOf.get(r.pins[1].key), netOf.get(fb.pins[2 * ((k - 1) % 10)].key), `relay ${k} 87 -> F${k} ein`);
  }
});

test('every ULN output drives at most one coil; 19 relays + Parkmodus on the ULN, motor and starter relay not', () => {
  const out = box('Treiberplatine ULN2003 Ausgaenge');
  const used = out.pins.filter((p) => ulnWires(model, p.key).length === 1).length;
  assert.equal(used, 20);
  const { netOf: n } = nets(model);
  assert.equal(n.get(box('Anlasser-Relais').pins[3].key), n.get(box('Massebolzen').pins[0].key), 'starter 85 -> ground');
  assert.equal(ulnWires(model, out.pins[20].key).length, 0, 'C OUT7 free');
  assert.equal(n.get(box('Parkmodus-Relais').pins[3].key), n.get(out.pins[6].key), 'Parkmodus 85 -> A OUT7');
  const { netOf } = nets(model);
  const outNets = new Set(out.pins.map((p) => netOf.get(p.key)));
  assert.ok(!outNets.has(netOf.get(relay(19).pins[3].key)), 'motor relay coil must not be on the ULN');
});

test('coil loop: relays 1-18 and 20 share +12V_STEUER with ULN COM; motor relay 19 coil+ comes from X7/5', () => {
  const { netOf } = nets(model);
  const com = netOf.get(box('Treiberplatine COM/GND').pins[0].key);
  for (let k = 1; k <= 20; k++) {
    const n = netOf.get(relay(k).pins[2].key);
    if (k === 19) assert.notEqual(n, com);
    else assert.equal(n, com, `relay ${k} 86`);
  }
  assert.equal(netOf.get(relay(19).pins[2].key), netOf.get(box('X7 Pigtail').pins[4].key));
});

test('Blinker links traces from the Nucleo pin to both lamps (front + rear harness)', () => {
  const start = box('Nucleo CN10-Platine').pins[0].key;
  const names = reach(start);
  assert.ok(names.some((n) => n.startsWith('X1 Front DT12 · 5')), 'front X1/5');
  assert.ok(names.some((n) => n.startsWith('RearHarnessCon · 11')), 'rear X3/11');
});

test('brake light: relay path and emergency line meet only behind the diodes', () => {
  const { netOf } = nets(model);
  const or = box('Dioden-ODER Bremslicht');
  assert.notEqual(netOf.get(or.pins[0].key), netOf.get(or.pins[1].key));
  assert.equal(netOf.get(or.pins[1].key), netOf.get(box('X7 Pigtail').pins[3].key));
  assert.equal(netOf.get(or.pins[2].key), netOf.get(box('X3 Pigtail').pins[5].key));
  assert.equal(netOf.get(or.pins[2].key), netOf.get(box('X3 Pigtail').pins[8].key));
});

test('ZL180 coil+ is fed only by the ignition auxiliary relay, not by the Parkmodus path', () => {
  const { netOf } = nets(model);
  const zl = box('ZL180');
  const pm = box('Parkmodus-Relais');
  assert.equal(netOf.get(zl.pins[2].key), netOf.get(box('Hilfsrelais').pins[1].key));
  assert.notEqual(netOf.get(zl.pins[2].key), netOf.get(pm.pins[1].key));
});

test('no thin wire leaves the Kl.-30 rail without a fuse (only relays 30, ZL180 and the feed)', () => {
  const rail = box('Kl.-30-Verteilerschiene');
  const { netOf, groups } = nets(model);
  for (const k of groups.get(netOf.get(rail.pins[0].key))) {
    const p = model.pins.get(k);
    const ok = /^(Kl\.-30-Verteilerschiene|Relais \d\d |ZL180|Durchfuehrung Batterie|Kleinsicherungen|Anlasser-Sicherung|Sicherung FZL)/.test(p.comp.label);
    assert.ok(ok, `unfused at rail: ${pinName(model, k)}`);
  }
});

test('X1B and X3 box pins: every used pin of the Strang has a source in the box', () => {
  for (const [boxLabel, used] of [['X1B Pigtail', [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]], ['X3 Pigtail', [2, 3, 4, 5, 6, 7, 8, 9, 10, 11]]]) {
    const c = box(boxLabel);
    for (const n of used) assert.ok(model.pins.get(c.pins[n - 1].key).wires.length >= 1, `${boxLabel}/${n}`);
  }
});

// expected functions per relay (numbering of the 2026-11-01 draft): relay -> fuse text and exit pins
const EXPECT = {
  1: ['Blinker links', ['X1B/5', 'X3/11']], 2: ['Blinker rechts', ['X1B/4', 'X3/4']], 3: ['Stand', ['X1B/3', 'X3/3', 'X3/10']],
  4: ['V51', []], 5: ['Zusatz-Rückfahr', ['X3/8']], 6: ['Abblend', ['X1B/1']], 7: ['Fernlicht', ['X1B/2']], 8: ['Nebelscheinwerfer', ['X1B/6']],
  9: ['Nebelschluss', ['X3/5']], 10: ['Rückfahrlicht X3/2', ['X3/2']], 11: ['Bremslicht', []], 12: ['Spiegel', ['X1B/11']],
  13: ['Zusatz-Fernlicht', ['X1B/9']], 14: ['Offroad Mitte', ['X1B/10']], 15: ['Offroad Heck', ['X3/7']], 16: ['Rundum', []],
  17: ['Nahfeld', []], 18: ['Such', []], 19: ['Motor-Gruppe', []], 20: ['Servo', ['X1B/7']],
};
const pigtail = { X1B: 'X1B Pigtail', X3: 'X3 Pigtail' };

test('relay table: relay name, fuse text and exit pins agree (numbering 2026-11-01)', () => {
  const { netOf } = nets(model);
  for (const [k, [word, exits]] of Object.entries(EXPECT)) {
    const fz = side.fuses.find((f) => f.id === `F${k}`);
    assert.ok(fz.what.includes(word), `F${k} what "${fz.what}" should name ${word}`);
    const fb = box(k <= 10 ? 'Sicherungskasten oben' : 'Sicherungskasten unten');
    const out = netOf.get(fb.pins[2 * ((k - 1) % 10) + 1].key);
    for (const e of exits) {
      const [c, n] = e.split('/');
      assert.equal(netOf.get(box(pigtail[c]).pins[n - 1].key), out, `F${k} aus -> ${e}`);
    }
  }
  assert.ok(relay(13).label.includes('Zusatz-Fernlicht') && relay(12).label.includes('Spiegel') && relay(14).label.includes('Offroad Mitte'));
});

test('X7 pins: 1 aux relay 85, 2 via FZ, 4 brake diode B, 5 motor relay 86, 6 starter relay 86', () => {
  const { netOf } = nets(model);
  const x7 = box('X7 Pigtail').pins.map((p) => netOf.get(p.key));
  assert.equal(x7[0], netOf.get(box('Hilfsrelais').pins[3].key));
  assert.equal(x7[1], netOf.get(box('Sicherung FZ ').pins[1].key));
  assert.equal(x7[3], netOf.get(box('Dioden-ODER Bremslicht').pins[1].key));
  assert.equal(x7[4], netOf.get(relay(19).pins[2].key));
  assert.equal(x7[5], netOf.get(box('Anlasser-Relais').pins[2].key));
});

test('diodes conduct one way: brake lamp traces back to relay 11 only through the blocked diodes', () => {
  const lamp = box('X3 Pigtail').pins[5].key;
  const steps = trace(model, lamp, { maxNets: 40 });
  assert.ok(steps[0].blocked.length >= 2, 'both brake diodes blocked backwards');
  const names = steps.flatMap((s) => s.pins).map((k) => pinName(model, k));
  assert.ok(!names.some((n) => n.startsWith('X7 Pigtail')), 'no path back to the emergency line');
  const fwd = trace(model, box('X7 Pigtail').pins[3].key, { maxNets: 5 }).flatMap((s) => s.pins);
  assert.ok(fwd.includes(lamp), 'emergency line reaches the brake lamp forward');
});

test('5-V converter: ignition plus and Parkmodus meet only behind diodes; hazard switch pulls the Parkmodus coil through a diode', () => {
  const { netOf } = nets(model);
  const o = box('Dioden-ODER 5-V').pins.map((p) => netOf.get(p.key));
  assert.equal(new Set(o).size, 3);
  assert.equal(o[2], netOf.get(box('Kleiner 5-V-Wandler').pins[0].key));
  const sw = box('Warnblinkschalter').pins, d = box('Diode Warnblinker').pins, pm = box('Parkmodus-Relais').pins;
  assert.equal(netOf.get(sw[0].key), netOf.get(box('Relaisbox-Nucleo J6').pins[3].key), 'switch -> J6/4');
  assert.equal(netOf.get(sw[0].key), netOf.get(d[1].key), 'switch -> diode cathode');
  assert.equal(netOf.get(pm[3].key), netOf.get(d[0].key), 'diode anode -> Parkmodus 85');
  assert.notEqual(netOf.get(pm[3].key), netOf.get(sw[0].key), 'ULN must not pull J6/4 low');
  const back = trace(model, sw[0].key, { maxNets: 3 })[0];
  assert.ok(back.blocked.some((b) => b.link.text.includes('Warnblinker')), 'diode blocks switch -> coil direction for ULN');
});

test('only ground is black, only permanent plus is red (except E11 Kl.-15 16 mm2)', () => {
  const warn = checks(model, side).filter((c) => /^(Schwarz ohne Masse|Rot ohne Dauerplus|Masse nicht schwarz)/.test(c.text));
  assert.deepEqual(warn, []);
});

// mutations: the checks above must catch these defects
const clone = () => JSON.parse(JSON.stringify(files));
const rebuilt = (f) => buildModel(f, side);
const wireBy = (f, re) => f.Box.wires.find((w) => re.test(w.identLabel));

test('mutation: emergency line wired straight to the brake lamp is caught', () => {
  const f = clone();
  const w = wireBy(f, /X7\/4 Not-Leitung -> Dioden-ODER B/);
  const x3 = f.Box.connectors.find((c) => c.label.startsWith('X3 Pigtail'));
  w.target = { id: x3.id, handle: x3.cavities[5].id };
  const m = rebuilt(f), { netOf } = nets(m);
  const bb = (l) => [...m.comps.values()].find((c) => c.file === 'Box' && c.label.startsWith(l));
  assert.equal(netOf.get(bb('X7 Pigtail').pins[3].key), netOf.get(bb('X3 Pigtail').pins[5].key), 'mutation joins the nets');
});

test('mutation: a red wire on ground and a black wire on plus raise colour warnings', () => {
  const f = clone();
  wireBy(f, /Wandler In GND -> Massebolzen/).color = 'Red';
  wireBy(f, /FK4 -> J6\/2/).color = 'Black';
  const texts = checks(rebuilt(f), side).map((c) => c.text);
  assert.ok(texts.some((t) => t.startsWith('Masse nicht schwarz') && t.includes('Wandler In GND')));
  assert.ok(texts.some((t) => t.startsWith('Schwarz ohne Masse') && t.includes('FK4')));
});

test('mutation: two coils on one ULN output and an overloaded fuse are errors', () => {
  const f = clone();
  const jstA = f.Box.connectors.find((c) => c.label.startsWith('Treiberplatine JST XH A '));
  const w = wireBy(f, /Relais 02\/85 -> JST B\/1/);
  w.target = { id: jstA.id, handle: jstA.cavities[0].id };
  const s2 = JSON.parse(JSON.stringify(side));
  s2.fuses.find((x) => x.id === 'F8').rating = 5;
  const errs = checks(buildModel(f, s2), s2).filter((c) => c.level === 'fehler').map((c) => c.text);
  assert.ok(errs.some((t) => t.startsWith('ULN A OUT1')), errs.join('; '));
  assert.ok(errs.some((t) => t.startsWith('F8: Last')), errs.join('; '));
});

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

test('rule 4: X1B pigtail is a Buchse (built 2026-12-21), so no warning; as a Stift plug X1B/8 Kl. 30 warns', () => {
  const warn = (m) => checks(m, side).filter((c) => c.text.startsWith('Dauerplus auf Stift')).map((c) => c.text);
  assert.ok(!warn(model).some((t) => t.includes('X1B Pigtail')));
  const f = clone();
  const x1b = f.Box.connectors.find((c) => c.label.startsWith('X1B Pigtail'));
  x1b.label = 'X1B Pigtail Box DT04-12P Stift (-> Strang X1B)';
  assert.ok(warn(rebuilt(f)).some((t) => t.startsWith('Dauerplus auf Stift: X1B Pigtail') && t.endsWith(' · 8')));
});

test('rule 1: a coil wire from the driver board straight to a relay (no plug) is an error', () => {
  const f = clone();
  const w = wireBy(f, /Relais 01\/85 -> JST A\/1/);
  const jstA = f.Box.connectors.find((c) => c.label.startsWith('Treiberplatine JST XH A '));
  const uln = f.Box.connectors.find((c) => c.label.startsWith('Treiberplatine ULN2003 Ausgaenge'));
  const end = w.source.id === jstA.id ? 'source' : 'target';
  w[end] = { id: uln.id, handle: uln.cavities[0].id };
  const errs = checks(rebuilt(f), side).filter((c) => c.level === 'fehler' && c.text.startsWith('Ohne Stecker'));
  assert.equal(errs.length, KNOWN_RULE1 + 1);
  assert.ok(errs.some((c) => c.text.includes('ULN A OUT1')));
});

test('plugs without gender are listed as offen', () => {
  const open = checks(model, side).filter((c) => c.level === 'offen' && c.text.startsWith('Stecker ohne Stift/Buchse'));
  assert.ok(open.some((c) => c.text.includes('Relaisbox-Nucleo J6')));
  assert.ok(!open.some((c) => /Treiberplatine JST XH [ABC]\b/.test(c.text)), 'JST headers on the board are Stift');
  assert.ok(open.some((c) => c.text.includes('JST XH OUT7')), 'OUT7 plug off the board (User 2026-12-22): gender still open');
});

test('relayExits: Box exits only, deduplicated', () => {
  assert.deepEqual([...relayExits(model, 1)].sort(), ['X1B/5', 'X3/11', 'X8/1']);
  assert.deepEqual([...relayExits(model, 3)].sort(), ['X1B/3', 'X3/10', 'X3/3', 'X8/5', 'X8/7']);
});
