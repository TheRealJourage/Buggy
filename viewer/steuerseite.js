// Control side (Steuerseite) of the relay box: modules (Speeduino, Nucleo, ULN board, small relays, ...) and every
// Box wire that touches one of them, with short end names for the drawing and the check list.
// Pure functions on the model of relaisbox-plan.js; modules and their order come from relaisbox-plan.json
// (components with side "steuer", Heck first). Used by steuerseite.html and tests/steuerseite.test.mjs.
import { layoutOf } from './relaisbox-route.js';
import { buildCarrier } from './relaistraeger.js';

// Short prefix of a part and how its pins are named: 'idx' = prefix/n (plugs), 'word' = first word of the signal,
// 'head' = signal up to ':' or '->' (fuse outputs, diodes), 'two' = first two words.
const NAMES = [
  [/^Relaisbox-Nucleo (J\d)/, (m) => `Nucleo ${m[1]}`, 'idx'],
  [/^Relaisbox-Nucleo K4\/K5/, () => 'Nucleo', 'word'],
  [/^Relaisbox-Nucleo K10/, () => 'Nucleo', 'word'],
  [/^Nucleo CN10/, () => 'Nucleo CN10', 'two'],
  [/^Treiberplatine ULN2003 Eingaenge/, () => 'ULN', 'two'],
  [/^Treiberplatine COM\/GND/, () => 'ULN', 'word'],
  [/^Treiberplatine JST XH (\S+)/, (m) => `JST ${m[1]}`, 'idx'],
  [/^Speeduino Serial3/, () => 'Speeduino', (s) => (/^GND/.test(s) ? 'GND' : s.split(/\s+/).slice(0, 2).join(' '))],
  [/^Speeduino 2-Pin/, () => 'Speeduino', 'two'],
  [/^Speeduino Versorgung/, () => 'Speeduino', 'supply'],
  [/^Kleinsicherungen/, () => 'FK-Block', 'head'],
  [/^Anlasser-Sicherung FA/, () => 'FA', 'word'],
  [/^Sicherung FZL/, () => 'FZL', 'word'],
  [/^Sicherung FZ /, () => 'FZ', 'word'],
  [/^Kl\.-15-Verteiler/, () => 'Kl.-15-Verteiler', 'head'],
  [/^Hilfsrelais/, () => 'Hilfsrelais', 'word'],
  [/^Parkmodus-Relais/, () => 'Parkmodus-Relais', 'word'],
  [/^Anlasser-Relais/, () => 'Anlasser-Relais', 'word'],
  [/^ZL180/, () => 'ZL180', 'head'],
  [/^Freilaufdiode Hilfsrelais/, () => 'Freilaufdiode Hilfsrelais', 'word'],
  [/^Freilaufdiode ZL180/, () => 'Freilaufdiode ZL180', 'word'],
  [/^Dioden-ODER 5-V/, () => 'Dioden-ODER 5 V', 'head'],
  [/^Dioden-ODER Bremslicht/, () => 'Brems-ODER', 'head'],
  [/^Diode Warnblinker/, () => 'Diode Warnblinker', 'word'],
  [/^Massebolzen/, () => 'Massebolzen', 'idx'],
  [/^Masseband/, () => 'Masseband → Batterie −', 'none'],
  [/^Kleiner 5-V-Wandler/, () => '5-V-Wandler', (s) => s.replace(/\s+kleine Schiene$/, '')],
  [/^Kl\.-30-Verteilerschiene/, () => 'Kl.-30-Schiene', 'idx'],
  [/^(X\w+|CAN) Pigtail Box/, (m) => m[1], 'idx'],
  [/^CAN Pigtail Elektronik-Koffer/, () => 'CAN Koffer', 'idx'],
  [/^Durchfuehrung X2/, () => 'X2 (16 mm²)', 'none'],
  [/^Durchfuehrung Batterie/, () => 'Batterie Kl. 30', 'none'],
  [/^Durchfuehrung Kl\. 50/, () => 'Kl. 50 Anlasser', 'none'],
  [/^Durchfuehrung Motor/, () => 'Motor-Gruppe', 'idx'],
  [/^Tankgeber/, () => 'Tankgeber', 'idx'],
  [/^Luefter-Steuergeraet J293/, () => 'Lüfter J293', 'none'],
  [/^Warnblinkschalter/, () => 'Warnblinkschalter', 'idx'],
  [/^Ventilbox/, () => 'Ventilbox', 'idx'],
];

function pinShort(signal, mode) {
  const s = signal.replace(/\s*\(.*$/, '').trim();
  if (typeof mode === 'function') return mode(s);
  if (mode === 'word') return s.split(/\s+/)[0];
  if (mode === 'two') return s.split(/\s+/).slice(0, 2).join(' ');
  if (mode === 'supply') return /^GND/.test(s) ? 'GND Last' : '+12 V';
  return signal.split(':')[0].split(' -> ')[0].replace(/\s*\(.*$/, '').trim();
}

// Short name of the part: "Nucleo J6", "JST A", "FK-Block", "Relais 3" ...
export function partShort(comp) {
  const m = comp.label.match(/^Relais (\d\d)/);
  if (m) return `Relais ${Number(m[1])}`;
  for (const [re, f] of NAMES) { const r = comp.label.match(re); if (r) return f(r); }
  return comp.label.replace(/\s*\(.*$/, '');
}

// Short name of one pin, as written on the drawing and in the list: "Nucleo J6/2", "Hilfsrelais 87", "FK1 aus" ...
export function pinShortName(model, key, car = null) {
  const p = model.pins.get(key), c = p.comp;
  const rel = c.label.match(/^Relais (\d\d)/);
  if (rel) return `Relais ${Number(rel[1])} · ${['30', '87', '86', '85', '87a'][p.idx - 1]}`;
  if (car) {
    const f = car.fuses.find((x) => x.inKey === key || x.outKey === key);
    if (f) return `${f.id} ${f.inKey === key ? 'ein' : 'aus'}`;
    const l = car.loops.find((q) => q.splice === key);
    if (l) return `Spleiß Spulen-Plus ${l.leiste === 'aussen' ? 'außen' : 'innen'}`;
  }
  for (const [re, f, mode] of NAMES) {
    const r = c.label.match(re);
    if (!r) continue;
    const pre = f(r);
    if (mode === 'none') return pre;
    if (mode === 'idx') return `${pre}/${p.idx}`;
    return `${pre} ${pinShort(p.signal, mode)}`;
  }
  return c.pins.length > 1 ? `${c.label.replace(/\s*\(.*$/, '')}/${p.idx}` : c.label.replace(/\s*\(.*$/, '');
}

export function buildControlSide(model, side) {
  const problems = [];
  const car = buildCarrier(model, side);
  const layOf = (key) => layoutOf(side, model.pins.get(key).comp);
  const boxWire = (w) => w.file === 'Box';

  const modules = side.components
    .filter((c) => c.side === 'steuer')
    .map((lay) => ({ id: lay.id, name: lay.name, status: lay.status, note: lay.note ?? '', lay, comps: [] }))
    .sort((a, b) => a.lay.rect[1] - b.lay.rect[1] || a.lay.rect[0] - b.lay.rect[0]);
  const modById = new Map(modules.map((m) => [m.id, m]));
  const order = new Map(modules.map((m, i) => [m.id, i]));

  // parts of a module: only those with a Box wire (the ULN outputs are bridged to the JST pins, no wire of their own)
  const hasWire = (c) => c.pins.some((p) => model.pins.get(p.key).wires.some(boxWire));
  for (const c of model.comps.values()) {
    const lay = layoutOf(side, c);
    if (lay?.side !== 'steuer' || !hasWire(c)) continue;
    modById.get(lay.id).comps.push(c);
  }
  // inside a module: keep the order of the .harness file except the plugs of the Nucleo (J6 first, as built)
  for (const m of modules) m.comps.sort((a, b) => compRank(a) - compRank(b));
  const shown = modules.filter((m) => m.comps.length);

  const modOfKey = (key) => { const l = layOf(key); return l?.side === 'steuer' ? l.id : null; };
  const wires = [];
  const exits = new Map(); // pin key outside the control side -> { key, name, where }
  for (const w of model.wires.filter(boxWire)) {
    const ma = modOfKey(w.a), mb = modOfKey(w.b);
    if (!ma && !mb) continue;
    const ends = [w.a, w.b].map((key) => ({ key, mod: modOfKey(key) }));
    // owner = first module in Heck -> vorn order (the check list shows each wire once)
    const owner = [ma, mb].filter(Boolean).sort((a, b) => order.get(a) - order.get(b))[0];
    for (const e of ends) {
      if (e.mod) continue;
      const lay = layOf(e.key);
      if (!lay) problems.push(`Ader ohne Bauteil in der Zeichnung: ${w.label}`);
      if (!exits.has(e.key)) exits.set(e.key, { key: e.key, name: pinShortName(model, e.key, car), where: lay?.side === 'aus' ? 'oben' : 'rechts', lay: lay?.id ?? null, comp: model.pins.get(e.key).comp });
    }
    wires.push({ w, ends, owner, exit: ends.find((e) => !e.mod)?.key ?? null });
  }
  for (const i of wires) if (!i.w.color && !i.w.colorOpen) problems.push(`Farbe fehlt ohne „offen“: ${i.w.label}`);
  return { modules: shown, wires, exits: [...exits.values()], problems, car, wireById: new Map(wires.map((i) => [i.w.id, i])), modOfKey };
}

function compRank(c) {
  const order = [/J6/, /J3/, /J1 /, /J5/, /J2/, /K4/, /K10/, /CN10/, /Eingaenge/, /JST XH A/, /JST XH B/, /JST XH C/, /JST XH OUT7/, /COM\/GND/,
    /^Kleinsicherungen/, /^Anlasser-Sicherung/, /^Hilfsrelais/, /^Freilaufdiode Hilfsrelais/, /^Sicherung FZ /, /^Parkmodus/, /^Diode Warnblinker/, /^Dioden-ODER 5/,
    /^Massebolzen/, /^Masseband/, /Serial3/, /2-Pin/, /Versorgung/];
  const i = order.findIndex((re) => re.test(c.label));
  return i < 0 ? 99 : i;
}

// Wires and pins to highlight for a tap on a wire, a pin or a module.
export function wireSel(cs, id) {
  const i = cs.wireById.get(id);
  return { wires: new Set([id]), pins: new Set([i.w.a, i.w.b]) };
}
export function pinSel(cs, key) {
  const ws = cs.wires.filter((i) => i.w.a === key || i.w.b === key);
  return { wires: new Set(ws.map((i) => i.w.id)), pins: new Set([key, ...ws.flatMap((i) => [i.w.a, i.w.b])]) };
}
export function moduleSel(cs, modId) {
  const ws = cs.wires.filter((i) => i.ends.some((e) => e.mod === modId));
  return { wires: new Set(ws.map((i) => i.w.id)), pins: new Set(ws.flatMap((i) => [i.w.a, i.w.b])) };
}

// Text facts for the info box. Length: the cut length in the wire label first (Hypothese), else the strand route.
export function controlWireFacts(model, cs, id, routes) {
  const i = cs.wireById.get(id), w = i.w, r = routes?.get(w.id);
  return {
    color: w.color ? w.colorName : null,
    colorOpen: !w.color || w.colorOpen,
    mm2: w.mm2,
    lengthMm: w.lengthM != null ? Math.round(w.lengthM * 1000) : r && !r.outside ? r.lengthMm : null,
    lengthSource: w.lengthM != null ? 'label' : r && !r.outside && r.lengthMm != null ? (r.intern ? 'intern' : 'route') : null,
    from: pinShortName(model, w.a, cs.car),
    to: pinShortName(model, w.b, cs.car),
    status: w.status,
    owner: i.owner,
    label: w.text,
  };
}
