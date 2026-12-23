// Relay carrier (Relaisträger) wiring: which wire runs from which relay pin over which fuse to which plug pin.
// Pure functions on the model of relaisbox-plan.js (no own parsing, no DOM). Used by relaistraeger.html and tests.
// Coil side since 2026-12-21 (Plan User): 85 runs straight to a JST XH plug on the ULN driver board (no Steuerstecker
// at the carrier); the grey Spulen-Plus wire of each Leiste joins FK1 in a splice.
import { nets, pinName, genderOf } from './relaisbox-plan.js';

export const PIN_NAMES = ['30', '87', '86', '85', '87a']; // cavity order of the "Relais NN" parts in Box.harness

const RELAY_RE = /^Relais (\d\d) \((innen|aussen), Reihe (\d+)\)\s*(.*)$/;
const isRelay = (c) => c.file === 'Box' && RELAY_RE.test(c.label);
const isFuseBox = (c) => c.file === 'Box' && /^Sicherungskasten (oben|unten)/.test(c.label);
const isPlugComp = (c) => c.file === 'Box' && /^(X1B|X3|X8|X7) Pigtail/.test(c.label);
const isDiode19 = (c) => c.file === 'Box' && /^Freilaufdiode Motor-Relais/.test(c.label);
export const isJst = (c) => c.file === 'Box' && /^Treiberplatine JST XH/.test(c.label);

export const plugShort = (comp) => comp.label.split(' ')[0];

// Metal contacts at the wire end inside the box: Stift = male, Buchse = female. DT pigtails from the part label
// (DT04 Stift, DT06 Buchse); JST XH: header on the board is male, the crimped cable housing is female.
const GENDER = { Stift: 'Stift ▶ male', Buchse: 'Buchse ◀ female' };
export function contactGender(comp) {
  if (isPlugComp(comp) || /^Speeduino 2-Pin/.test(comp.label)) {
    const g = genderOf(comp.label);
    return { own: GENDER[g] ?? 'offen', mate: g === 'Stift' ? GENDER.Buchse : g === 'Buchse' ? GENDER.Stift : 'offen', open: !GENDER[g] };
  }
  if (isJst(comp) && /nicht auf der Platine/.test(comp.label)) return { own: 'offen', mate: 'offen', open: true }; // OUT7: cable-to-cable plug
  if (isJst(comp)) return { own: 'Kabel: ' + GENDER.Buchse, mate: 'Platine: ' + GENDER.Stift, open: false };
  return null;
}
export const jstShort = (comp) => comp.label.match(/^Treiberplatine JST XH (\S+)/)[1];

// Short name of a pin outside the carrier, e.g. "X1B/11", "JST A/1 (ULN A OUT1)", "Speeduino Pin 31".
export function endName(model, key) {
  const p = model.pins.get(key);
  const c = p.comp;
  if (isPlugComp(c)) return `${plugShort(c)}/${p.idx}`;
  if (isJst(c)) return `JST ${jstShort(c)}/${p.idx} (ULN ${p.signal.replace(/^\d+\s+/, '').replace(/\s*\(.*$/, '')})`;
  if (/^Treiberplatine ULN2003 Ausgaenge/.test(c.label)) return `ULN ${p.signal.replace(/\s*\(.*$/, '')}`;
  if (/^Speeduino 2-Pin/.test(c.label)) return `Speeduino ${p.signal.split(' ').slice(0, 2).join(' ')}`;
  if (/^Kleinsicherungen/.test(c.label)) return p.signal.split(':')[0].replace(/ aus$/, '');
  if (/^Dioden-ODER Bremslicht/.test(c.label)) return `Dioden-ODER Bremslicht ${p.signal.split(':')[0]}`;
  if (c.kind === 'splice') {
    const fz = p.wires.map((w) => model.pins.get(w.a === key ? w.b : w.a)).find((q) => isFuseBox(q.comp));
    return fz ? `Spleiß ${fz.signal.split(' ')[0]}` : 'Spleiß Spulen-Plus';
  }
  return c.label.replace(/\s*\(.*$/, '');
}

export function buildCarrier(model, side) {
  const { netOf, groups } = model._nets ?? (model._nets = nets(model));
  const comps = [...model.comps.values()].filter((c) => c.file === 'Box');
  const fuseSpec = new Map((side.fuses ?? []).map((f) => [f.id, f]));
  const problems = [];
  const compOf = (key) => model.pins.get(key).comp;
  const onPin = (key) => (model.pins.get(key)?.wires ?? []).filter((w) => w.file === 'Box');
  const other = (w, key) => (w.a === key ? w.b : w.a);

  const sockets = [];
  for (const c of comps) {
    const m = c.label.match(RELAY_RE);
    if (!m) continue;
    const pins = Object.fromEntries(PIN_NAMES.map((n, i) => [n, c.pins[i]?.key]));
    sockets.push({ n: Number(m[1]), leiste: m[2], row: Number(m[3]), func: m[4].trim(), comp: c, pins });
  }
  sockets.sort((a, b) => a.n - b.n);

  const fuses = [];
  for (const c of comps.filter(isFuseBox)) {
    const box = /oben/.test(c.label) ? 'oben' : 'unten';
    const br = (side.bridges ?? []).find((b) => b.kind === 'sicherung' && new RegExp(b.match).test(c.label));
    (br?.pairs ?? []).forEach(([a, b, id], i) => {
      const spec = fuseSpec.get(id) ?? {};
      fuses.push({ id, box, pos: i + 1, comp: c, inKey: c.pins[a - 1].key, outKey: c.pins[b - 1].key, rating: spec.rating ?? null, spec });
    });
  }

  // splices joined to a relay pin (Spulen-Plus of each Leiste) or to a fuse output (more than 3 wires,
  // Festgelegt User 2026-12-23) belong to the carrier
  const carrierSplices = new Set(comps.filter((c) => c.kind === 'splice' && onPin(c.pins[0].key).some((w) => { const o = compOf(other(w, c.pins[0].key)); return isRelay(o) || isFuseBox(o); })));
  const inCarrier = (c) => isRelay(c) || isFuseBox(c) || isDiode19(c) || carrierSplices.has(c);
  const wires = model.wires.filter((w) => w.file === 'Box' && (inCarrier(compOf(w.a)) || inCarrier(compOf(w.b))));
  const info = new Map(wires.map((w) => [w.id, { w, kind: null, owner: null }]));
  const setKind = (w, kind, owner) => {
    const i = info.get(w.id);
    if (!i) return;
    if (i.owner != null && i.owner !== owner) problems.push(`Ader zwei Relais zugeordnet: ${w.label}`);
    i.kind = kind; i.owner = owner;
  };

  // chain of wires from a relay 86 pin over the black loop to the first pin that is not a relay pin (splice, X7)
  const chainToFeed = (start) => {
    const prev = new Map([[start, null]]);
    const q = [start];
    while (q.length) {
      const k = q.shift();
      if (k !== start && !isRelay(compOf(k))) {
        const chain = [];
        for (let cur = k; prev.get(cur); cur = prev.get(cur).from) chain.push(prev.get(cur).w);
        return { end: k, chain: chain.reverse() };
      }
      for (const w of onPin(k)) {
        const o = other(w, k);
        if (prev.has(o) || isDiode19(compOf(o))) continue;
        prev.set(o, { from: k, w });
        q.push(o);
      }
    }
    return null;
  };

  const paths = new Map();
  const loopOwner = (s) => `schleife-${s.leiste}`;
  for (const s of sockets) {
    const own = new Set(), shared = new Set(), pinsHi = new Set(Object.values(s.pins));
    const exits = [], further = [], ctrl = [];
    for (const w of onPin(s.pins['30'])) { setKind(w, 'kl30', s.n); own.add(w.id); pinsHi.add(other(w, s.pins['30'])); }
    let fuse = null;
    for (const w of onPin(s.pins['87'])) {
      setKind(w, 'zuSicherung', s.n); own.add(w.id);
      const o = other(w, s.pins['87']);
      pinsHi.add(o);
      const f = fuses.find((x) => x.inKey === o);
      if (f) fuse = f;
    }
    if (!fuse) problems.push(`Relais ${s.n}: 87 führt auf keine Sicherung`);
    if (fuse) {
      pinsHi.add(fuse.inKey); pinsHi.add(fuse.outKey);
      const outs = [];
      for (const w of onPin(fuse.outKey)) {
        const o = other(w, fuse.outKey);
        if (compOf(o).kind !== 'splice') { outs.push([w, fuse.outKey]); continue; }
        setKind(w, 'zuSpleiss', s.n); own.add(w.id); pinsHi.add(o);
        fuse.splice = o;
        for (const w2 of onPin(o)) if (w2 !== w) outs.push([w2, o]);
      }
      for (const [w, from] of outs) {
        setKind(w, 'ausgang', s.n); own.add(w.id);
        const o = other(w, from);
        pinsHi.add(o);
        exits.push({ key: o, name: endName(model, o), wire: w.id });
        for (const l of model.pins.get(o).links) {
          if (l.kind !== 'diode' || l.a !== o) continue;
          for (const k of groups.get(netOf.get(l.b))) {
            if (isPlugComp(compOf(k))) { further.push({ key: k, name: endName(model, k), via: l.text }); pinsHi.add(k); }
          }
        }
      }
    }
    // coil minus: 85 straight to the JST plug (or Speeduino Pin 31 for the Motor-Relais); diode legs
    for (const w of onPin(s.pins['85'])) {
      const o = other(w, s.pins['85']);
      if (isDiode19(compOf(o))) { setKind(w, 'diode', s.n); own.add(w.id); continue; }
      setKind(w, 'spuleMinus', s.n); own.add(w.id); pinsHi.add(o);
      ctrl.push({ key: o, name: endName(model, o), wire: w.id, role: '85' });
    }
    // coil plus: over the black loop to the splice (then FK1) or straight from X7/5
    for (const w of onPin(s.pins['86'])) if (isDiode19(compOf(other(w, s.pins['86'])))) { setKind(w, 'diode', s.n); own.add(w.id); }
    const ch = chainToFeed(s.pins['86']);
    let coilPlus = null;
    if (!ch) problems.push(`Relais ${s.n}: 86 erreicht keine Einspeisung`);
    else {
      const loop = compOf(ch.end).kind === 'splice';
      const owner = loop ? loopOwner(s) : s.n;
      for (const w of ch.chain) { setKind(w, 'spulePlus', owner); (loop ? shared : own).add(w.id); pinsHi.add(w.a); pinsHi.add(w.b); }
      if (loop) {
        for (const w2 of onPin(ch.end)) if (!ch.chain.includes(w2)) {
          setKind(w2, 'zuleitung', owner); shared.add(w2.id);
          const e = other(w2, ch.end); pinsHi.add(e);
          ctrl.push({ key: e, name: endName(model, e), wire: w2.id, role: '86' });
        }
      } else ctrl.push({ key: ch.end, name: endName(model, ch.end), wire: ch.chain.at(-1).id, role: '86' });
      coilPlus = { end: ch.end, loop };
    }
    paths.set(s.n, { own, shared, pins: pinsHi, exits, further, ctrl, fuse, coilPlus });
    s.fuse = fuse;
  }

  for (const s of sockets) {
    for (const w of onPin(s.pins['86'])) {
      const o = other(w, s.pins['86']);
      if (isRelay(compOf(o)) && info.get(w.id).owner == null) setKind(w, 'spulePlus', loopOwner(s));
    }
  }
  const loops = ['innen', 'aussen'].map((leiste) => {
    const id = `schleife-${leiste}`;
    const ws = [...info.values()].filter((i) => i.owner === id).map((i) => i.w);
    const relays = sockets.filter((s) => s.leiste === leiste && paths.get(s.n).coilPlus?.loop).map((s) => s.n);
    const splice = sockets.filter((s) => s.leiste === leiste).map((s) => paths.get(s.n).coilPlus).find((c) => c?.loop)?.end ?? null;
    return { id, leiste, wires: ws, relays, splice };
  });

  for (const i of info.values()) if (i.owner == null) problems.push(`Ader ohne Zuordnung: ${i.w.label}`);
  // several wires on one fuse output = split at the fuse (User 2026-12-21: show it, easy to forget);
  // splitWires/Targets: the wires after a splice behind the fuse (or straight on the output)
  for (const f of fuses) {
    const ws = onPin(f.outKey);
    f.outWires = ws.map((w) => w.id);
    const from = f.splice ?? f.outKey;
    const split = onPin(from).filter((w) => !(f.splice && ws.includes(w)));
    f.splitWires = split.map((w) => w.id);
    f.outTargets = split.map((w) => endName(model, w.a === from ? w.b : w.a));
  }
  // JST plugs on the driver board: each pin with its wire and target (for the drawing and the list)
  const jst = comps.filter(isJst).map((c) => ({
    comp: c, name: jstShort(c),
    pins: c.pins.map((p) => {
      const w = onPin(p.key)[0] ?? null;
      const t = w ? other(w, p.key) : null;
      return { key: p.key, idx: p.idx, signal: p.signal, wire: w?.id ?? null, target: t ? (isRelay(compOf(t)) ? `Relais ${compOf(t).label.slice(7, 9).replace(/^0/, '')} · 85` : endName(model, t)) : null };
    }),
  }));
  return { sockets, fuses, wires: [...info.values()], paths, loops, jst, problems, wireById: new Map(model.wires.map((w) => [w.id, w])) };
}

export function relayPath(carrier, n) {
  const p = carrier.paths.get(n);
  return { wires: new Set([...p.own, ...p.shared]), pins: p.pins };
}

export function wirePath(carrier, id) {
  const i = carrier.wires.find((x) => x.w.id === id);
  if (!i) return null;
  if (typeof i.owner === 'number') return { relay: i.owner, ...relayPath(carrier, i.owner) };
  const loop = carrier.loops.find((l) => l.id === i.owner);
  const ws = new Set(loop.wires.map((w) => w.id)), pins = new Set();
  for (const w of loop.wires) { pins.add(w.a); pins.add(w.b); }
  return { loop: loop.id, wires: ws, pins };
}

// Text facts for the info box. Length: the cut length in the wire label first (Hypothese), else the strand route.
export function wireFacts(model, carrier, id, routes) {
  const i = carrier.wires.find((x) => x.w.id === id);
  const w = i.w;
  const r = routes?.get(w.id);
  const relay = typeof i.owner === 'number' ? carrier.sockets.find((s) => s.n === i.owner) : null;
  return {
    color: w.color ? w.colorName : null,
    colorOpen: !w.color || w.colorOpen,
    mm2: w.mm2,
    lengthMm: w.lengthM != null ? Math.round(w.lengthM * 1000) : r && !r.intern ? r.lengthMm : null,
    lengthSource: w.lengthM != null ? 'label' : r && !r.intern ? 'route' : null,
    from: pinName(model, w.a),
    to: pinName(model, w.b),
    status: w.status,
    kind: i.kind,
    relay: relay?.n ?? null,
    fuse: relay?.fuse ?? null,
    label: w.text,
  };
}
