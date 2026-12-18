// Relay box wiring plan: builds one electrical graph from several .harness files plus a sidecar
// (relaisbox-plan.json: component layout, internal bridges, mates between files).
// Pure functions, no DOM: used by relaisbox-plan.html and tests/relaisbox-plan.test.mjs.
import { colorName, parseLabel } from './strang.js';

export const STATUS = ['gebaut', 'festgelegt', 'Plan User', 'Vorschlag', 'offen'];

export function parseStatus(label = '') {
  const m = label.match(/^\[([^\]]+)\]\s*/);
  return { status: m ? m[1] : 'offen', text: m ? label.slice(m[0].length) : label };
}

const pinKey = (file, comp, idx) => `${file}:${comp}:${idx}`;

// files: { name: harnessJson }, side: sidecar json
export function buildModel(files, side) {
  const comps = new Map();   // key file:id -> {file,id,label,kind,pins:[{idx,signal,key}]}
  const pins = new Map();    // pinKey -> {file, comp, idx, signal, wires:[], bridges:[]}
  const byLabel = new Map(); // file|label -> comp
  for (const [file, doc] of Object.entries(files)) {
    for (const c of doc.connectors ?? []) {
      const comp = { file, id: c.id, label: c.label ?? c.id, kind: 'connector', pins: [] };
      (c.cavities ?? []).forEach((cv, i) => {
        const key = pinKey(file, c.id, i + 1);
        const signal = (cv.signal ?? '').replace(new RegExp(`^${i + 1}\\s+`), '');
        comp.pins.push({ idx: i + 1, signal, key });
        pins.set(key, { key, file, comp: comp, idx: i + 1, signal, handle: cv.id, wires: [], links: [] });
      });
      comps.set(`${file}:${c.id}`, comp);
      byLabel.set(`${file}|${comp.label}`, comp);
    }
    for (const t of doc.terminals ?? []) {
      const comp = { file, id: t.id, label: t.signal ? `Ringöse ${t.signal}` : 'Ringöse', kind: 'terminal', pins: [] };
      const key = pinKey(file, t.id, 1);
      comp.pins.push({ idx: 1, signal: t.signal ?? '', key });
      pins.set(key, { key, file, comp, idx: 1, signal: t.signal ?? '', wires: [], links: [] });
      comps.set(`${file}:${t.id}`, comp);
      byLabel.set(`${file}|${comp.label}`, comp);
      byLabel.set(`${file}|${t.signal}`, comp);
    }
    (doc.splices ?? []).forEach((s, i) => {
      const comp = { file, id: s.id, label: `Spleiß ${i + 1} (${file})`, kind: 'splice', pins: [] };
      const key = pinKey(file, s.id, 1);
      comp.pins.push({ idx: 1, signal: '', key });
      pins.set(key, { key, file, comp, idx: 1, signal: '', wires: [], links: [] });
      comps.set(`${file}:${s.id}`, comp);
    });
  }

  const endKey = (file, end) => {
    const comp = comps.get(`${file}:${end.id}`);
    if (!comp) return null;
    if (comp.kind !== 'connector') return comp.pins[0].key;
    const p = comp.pins.find((q) => pins.get(q.key).handle === end.handle);
    return p ? p.key : null;
  };

  const wires = [];
  const problems = [];
  for (const [file, doc] of Object.entries(files)) {
    for (const w of doc.wires ?? []) {
      const a = endKey(file, w.source), b = endKey(file, w.target);
      if (!a || !b) { problems.push(`${file}: Ader ${w.id} hat ein Ende ohne Pin`); continue; }
      const st = parseStatus(w.identLabel ?? '');
      const wire = { id: `${file}:${w.id}`, file, a, b, color: w.color, stripeColor: w.stripeColor, colorName: colorName(w),
        label: w.identLabel ?? '', ...parseLabel(w.identLabel ?? ''), ...st };
      wires.push(wire);
      pins.get(a).wires.push(wire);
      pins.get(b).wires.push(wire);
    }
  }

  const find = (file, label) => {
    const c = byLabel.get(`${file}|${label}`);
    if (!c) problems.push(`Sidecar: Bauteil „${label}“ fehlt in ${file}.harness`);
    return c;
  };
  const matchComps = (file, pattern) => {
    const re = new RegExp(pattern);
    return [...comps.values()].filter((c) => c.file === file && re.test(c.label));
  };

  // links: mates (same pin number, two files) and bridges (inside a component)
  const links = [];
  const busPins = new Set();
  const link = (a, b, kind, text, dir = 0) => {
    if (!pins.has(a) || !pins.has(b)) { problems.push(`Sidecar: Pin fehlt (${a} / ${b})`); return; }
    const l = { a, b, kind, text, dir };
    links.push(l);
    pins.get(a).links.push(l);
    pins.get(b).links.push(l);
  };
  for (const m of side.mates ?? []) {
    const ca = find(m.a[0], m.a[1]), cb = find(m.b[0], m.b[1]);
    if (!ca || !cb) continue;
    if (m.pins) for (const [pa, pb] of m.pins) link(pinKey(ca.file, ca.id, pa), pinKey(cb.file, cb.id, pb), 'mate', m.text ?? 'Steckverbindung');
    else ca.pins.forEach((p, i) => { if (cb.pins[i]) link(p.key, cb.pins[i].key, 'mate', m.text ?? 'Steckverbindung'); });
  }
  for (const br of side.bridges ?? []) {
    for (const c of matchComps(br.file, br.match)) {
      for (const [pa, pb, text] of br.pairs ?? []) {
        link(pinKey(c.file, c.id, pa), pinKey(c.file, c.id, pb), br.kind, (text ?? br.text ?? '').replace('{label}', c.label), br.dir ?? 0);
      }
      if (br.bus) { busPins.add(c.pins[0].key); for (let i = 1; i < c.pins.length; i++) link(c.pins[0].key, c.pins[i].key, 'bus', br.text ?? 'Schiene'); }
    }
    for (const x of br.across ?? []) {
      const ca = find(br.file, x.a), cb = find(br.file, x.b);
      if (!ca || !cb) continue;
      ca.pins.forEach((p, i) => { if (cb.pins[i]) link(p.key, cb.pins[i].key, br.kind, (br.text ?? '').replace('{n}', p.signal), br.dir ?? 0); });
    }
  }
  return { comps, pins, wires, links, problems, byLabel, busPins };
}

// Nets: pins joined by wires, mates and buses (no switching element in between).
export function nets(model) {
  const parent = new Map();
  const f = (k) => { while (parent.get(k) !== k) { parent.set(k, parent.get(parent.get(k))); k = parent.get(k); } return k; };
  for (const k of model.pins.keys()) parent.set(k, k);
  const join = (a, b) => parent.set(f(a), f(b));
  for (const w of model.wires) join(w.a, w.b);
  for (const l of model.links) if (l.kind === 'mate' || l.kind === 'bus') join(l.a, l.b);
  const groups = new Map();
  for (const k of model.pins.keys()) {
    const r = f(k);
    if (!groups.has(r)) groups.set(r, []);
    groups.get(r).push(k);
  }
  const netOf = new Map();
  for (const [r, ks] of groups) for (const k of ks) netOf.set(k, r);
  return { netOf, groups };
}

// Trace from a pin: the start net, then every net reachable through bridges (relay contact, fuse, diode, ULN ...).
// Nets with more than `hubSize` pins (Kl.-30-Schiene, ground bolt) are shown but not expanded further.
export function trace(model, start, { hubSize = 60, maxNets = 40 } = {}) {
  const { netOf, groups } = model._nets ?? (model._nets = nets(model));
  const first = netOf.get(start);
  if (!first) return [];
  const out = [], seen = new Set([first]);
  const queue = [{ net: first, via: null, depth: 0 }];
  while (queue.length && out.length < maxNets) {
    const cur = queue.shift();
    const members = groups.get(cur.net);
    const hub = cur.depth > 0 && (members.length > hubSize || members.some((k) => model.busPins?.has(k)));
    const wires = new Set();
    for (const k of members) for (const w of model.pins.get(k).wires) wires.add(w);
    const step = { net: cur.net, depth: cur.depth, via: cur.via, hub, pins: members, wires: [...wires], next: [], blocked: [] };
    out.push(step);
    if (hub) continue;
    for (const k of members) {
      for (const l of model.pins.get(k).links) {
        if (l.kind === 'mate' || l.kind === 'bus') continue;
        const other = l.a === k ? l.b : l.a;
        const on = netOf.get(other);
        // a diode conducts a -> b only: the reverse path is shown as blocked, not followed
        if (l.kind === 'diode' && l.dir === 1 && k === l.b) { step.blocked.push({ link: l, from: k, to: other, net: on }); continue; }
        step.next.push({ link: l, from: k, to: other, net: on });
        if (!seen.has(on)) { seen.add(on); queue.push({ net: on, via: { link: l, from: k, to: other }, depth: cur.depth + 1 }); }
      }
    }
  }
  return out;
}

export function pinName(model, key) {
  const p = model.pins.get(key);
  if (!p) return key;
  const c = p.comp;
  return c.kind === 'connector' ? `${c.label} · ${p.idx}${p.signal ? ` (${p.signal})` : ''}` : c.label;
}

// Consistency checks used by the test suite and shown in the viewer.
export function checks(model, side) {
  const out = [];
  const push = (level, text) => out.push({ level, text });
  for (const p of model.problems) push('fehler', p);
  const box = [...model.wires].filter((w) => w.file === 'Box');
  for (const w of box) {
    if (!STATUS.includes(w.status)) push('fehler', `Ader ohne gültigen Status: ${w.label}`);
    if (w.a === w.b) push('fehler', `Ader auf sich selbst: ${w.label}`);
  }
  // colour rules (User): red only permanent plus, black only ground
  const { netOf, groups } = model._nets ?? (model._nets = nets(model));
  const netHas = (k, re) => groups.get(netOf.get(k)).some((q) => new RegExp(re).test(pinName(model, q)));
  for (const w of box) {
    const gnd = netHas(w.a, side.rules.groundNet) || netHas(w.b, side.rules.groundNet);
    if (w.color === 'Black' && !w.stripeColor && !gnd && !side.rules.blackAllowed.some((s) => w.label.includes(s)))
      push('warnung', `Schwarz ohne Masse: ${w.label}`);
    const plus = side.rules.plusNet && (netHas(w.a, side.rules.plusNet) || netHas(w.b, side.rules.plusNet));
    if (w.color === 'Red' && !plus && !(side.rules.redAllowed ?? []).some((s) => w.label.includes(s)))
      push('warnung', `Rot ohne Dauerplus: ${w.label}`);
    if (gnd && w.color !== 'Black' && !side.rules.groundOtherColour.some((s) => w.label.includes(s)))
      push('warnung', `Masse nicht schwarz: ${w.label}`);
  }
  // each fuse: rating >= load / derating and rating <= limit of the thinnest wire behind it
  for (const fz of side.fuses ?? []) {
    if (fz.rating == null) { push('offen', `${fz.id}: Wert offen (${fz.why ?? ''})`); continue; }
    if (fz.load != null && fz.load > fz.rating * side.rules.fuseDerating)
      push(fz.accepted ? 'warnung' : 'fehler', `${fz.id}: Last ${fz.load} A > ${Math.round(side.rules.fuseDerating * 100)} % von ${fz.rating} A${fz.accepted ? ` (${fz.accepted})` : ''}`);
    const lim = side.rules.maxFuseForMm2[String(fz.minMm2)];
    if (lim == null) push('offen', `${fz.id}: kein Grenzwert für ${fz.minMm2} mm² hinterlegt`);
    else if (fz.rating > lim) push(fz.accepted ? 'warnung' : 'fehler', `${fz.id}: ${fz.rating} A > ${lim} A für ${fz.minMm2} mm²${fz.accepted ? ` (${fz.accepted})` : ''}`);
  }
  // ULN channels: each output used at most once
  const uln = [...model.comps.values()].find((c) => c.file === 'Box' && c.label.startsWith('Treiberplatine ULN2003 Ausgaenge'));
  if (uln) for (const p of uln.pins) {
    const n = model.pins.get(p.key).wires.length;
    if (n > 1) push('fehler', `ULN ${p.signal}: ${n} Adern`);
  }
  return out;
}
