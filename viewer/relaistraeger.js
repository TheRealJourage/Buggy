// Relay carrier (Relaisträger) wiring: which wire runs from which relay pin over which fuse to which plug pin.
// Pure functions on the model of relaisbox-plan.js (no own parsing, no DOM). Used by relaistraeger.html and tests.
import { nets, pinName } from './relaisbox-plan.js';

export const PIN_NAMES = ['30', '87', '86', '85', '87a']; // cavity order of the "Relais NN" parts in Box.harness
export const EXIT_PLUGS = ['X1B', 'X3', 'X8', 'X7'];

const RELAY_RE = /^Relais (\d\d) \((innen|aussen), Reihe (\d+)\)\s*(.*)$/;
const isFuseBox = (c) => c.file === 'Box' && /^Sicherungskasten (oben|unten)/.test(c.label);
const isPlugComp = (c) => c.file === 'Box' && /^(X1B|X3|X8|X7) Pigtail/.test(c.label);
const isSteuer = (c) => c.file === 'Box' && /^Steuerstecker Leiste (innen|aussen)/.test(c.label);
const isRail = (c) => c.file === 'Box' && /^Kl\.-30-Verteilerschiene/.test(c.label);

export const plugShort = (comp) => comp.label.split(' ')[0];

// Short name of a pin outside the carrier, e.g. "X1B/11", "ULN A OUT1", "Speeduino Pin 31".
export function endName(model, key) {
  const p = model.pins.get(key);
  const c = p.comp;
  if (isPlugComp(c)) return `${plugShort(c)}/${p.idx}`;
  if (/^Treiberplatine ULN2003 Ausgaenge/.test(c.label)) return `ULN ${p.signal.replace(/\s*\(.*$/, '')}`;
  if (/^Speeduino 2-Pin/.test(c.label)) return `Speeduino ${p.signal.split(' ').slice(0, 2).join(' ')}`;
  if (/^Kleinsicherungen/.test(c.label)) return p.signal.split(':')[0].replace(/ aus$/, '');
  if (/^Dioden-ODER Bremslicht/.test(c.label)) return `Dioden-ODER Bremslicht ${p.signal.split(':')[0]}`;
  return c.label.replace(/\s*\(.*$/, '');
}

export function buildCarrier(model, side) {
  const { netOf, groups } = model._nets ?? (model._nets = nets(model));
  const comps = [...model.comps.values()].filter((c) => c.file === 'Box');
  const fuseSpec = new Map((side.fuses ?? []).map((f) => [f.id, f]));
  const problems = [];

  // sockets
  const sockets = [];
  for (const c of comps) {
    const m = c.label.match(RELAY_RE);
    if (!m) continue;
    const pins = Object.fromEntries(PIN_NAMES.map((n, i) => [n, c.pins[i]?.key]));
    sockets.push({ n: Number(m[1]), leiste: m[2], row: Number(m[3]), func: m[4].trim(), comp: c, pins });
  }
  sockets.sort((a, b) => a.n - b.n);

  // fuses: pairs (ein, aus) from the sidecar bridges
  const fuses = [];
  for (const c of comps.filter(isFuseBox)) {
    const box = /oben/.test(c.label) ? 'oben' : 'unten';
    const br = (side.bridges ?? []).find((b) => b.kind === 'sicherung' && new RegExp(b.match).test(c.label));
    (br?.pairs ?? []).forEach(([a, b, id], i) => {
      const spec = fuseSpec.get(id) ?? {};
      fuses.push({ id, box, pos: i + 1, comp: c, inKey: c.pins[a - 1].key, outKey: c.pins[b - 1].key, rating: spec.rating ?? null, spec });
    });
  }

  const wireById = new Map(model.wires.map((w) => [w.id, w]));
  const onPin = (key) => model.pins.get(key)?.wires ?? [];
  const other = (w, key) => (w.a === key ? w.b : w.a);
  const compOf = (key) => model.pins.get(key).comp;

  // wires drawn on the carrier: every Box wire with one end on a relay, a fuse box or a Steuerstecker
  const inCarrier = (c) => RELAY_RE.test(c.label) || isFuseBox(c) || isSteuer(c) || /^Freilaufdiode Motor-Relais/.test(c.label);
  const wires = model.wires.filter((w) => w.file === 'Box' && (inCarrier(compOf(w.a)) || inCarrier(compOf(w.b))));
  const info = new Map(wires.map((w) => [w.id, { w, kind: null, owner: null }]));
  const setKind = (w, kind, owner) => {
    const i = info.get(w.id);
    if (!i) return;
    if (i.owner != null && i.owner !== owner) problems.push(`Ader zwei Relais zugeordnet: ${w.label}`);
    i.kind = kind; i.owner = owner;
  };

  // shortest chain of wires from a pin to a Steuerstecker pin (coil plus loop)
  const chainToSteuer = (start) => {
    const prev = new Map([[start, null]]);
    const q = [start];
    while (q.length) {
      const k = q.shift();
      if (k !== start && isSteuer(compOf(k))) {
        const chain = [];
        for (let cur = k; prev.get(cur); cur = prev.get(cur).from) chain.push(prev.get(cur).w);
        return { end: k, chain: chain.reverse() };
      }
      for (const w of onPin(k)) {
        if (w.file !== 'Box') continue;
        const o = other(w, k);
        if (prev.has(o)) continue;
        const oc = compOf(o);
        if (!(RELAY_RE.test(oc.label) || isSteuer(oc))) continue;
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
    // Kl. 30
    for (const w of onPin(s.pins['30'])) { setKind(w, 'kl30', s.n); own.add(w.id); pinsHi.add(other(w, s.pins['30'])); }
    // 87 -> fuse
    let fuse = null;
    for (const w of onPin(s.pins['87'])) {
      setKind(w, 'zuSicherung', s.n); own.add(w.id);
      const o = other(w, s.pins['87']);
      pinsHi.add(o);
      const f = fuses.find((x) => x.inKey === o);
      if (f) fuse = f;
    }
    if (!fuse) problems.push(`Relais ${s.n}: 87 führt auf keine Sicherung`);
    // fuse out -> plugs (+ beyond the brake light diode OR)
    if (fuse) {
      pinsHi.add(fuse.inKey); pinsHi.add(fuse.outKey);
      for (const w of onPin(fuse.outKey)) {
        setKind(w, 'ausgang', s.n); own.add(w.id);
        const o = other(w, fuse.outKey);
        pinsHi.add(o);
        exits.push({ key: o, name: endName(model, o), wire: w.id });
        for (const l of model.pins.get(o).links) {
          if (l.kind !== 'diode' || l.a !== o) continue;
          for (const k of groups.get(netOf.get(l.b))) {
            const pc = compOf(k);
            if (isPlugComp(pc)) { further.push({ key: k, name: endName(model, k), via: l.text }); pinsHi.add(k); }
          }
        }
      }
    }
    // coil minus: 85 -> Steuerstecker -> ULN / Speeduino; free-wheeling diode legs
    for (const w of onPin(s.pins['85'])) {
      const o = other(w, s.pins['85']);
      const oc = compOf(o);
      if (/^Freilaufdiode/.test(oc.label)) { setKind(w, 'diode', s.n); own.add(w.id); continue; }
      setKind(w, 'spuleMinus', s.n); own.add(w.id); pinsHi.add(o);
      if (isSteuer(oc)) for (const w2 of onPin(o)) if (w2 !== w) {
        setKind(w2, 'steuer', s.n); own.add(w2.id);
        const e = other(w2, o); pinsHi.add(e);
        ctrl.push({ key: e, name: endName(model, e), steuerPin: o, wire: w2.id, role: '85' });
      }
    }
    // coil plus: chain over the 86 loop to a Steuerstecker pin, then its feed (FK1 / X7)
    const ch = chainToSteuer(s.pins['86']);
    for (const w of onPin(s.pins['86'])) if (/^Freilaufdiode/.test(compOf(other(w, s.pins['86'])).label)) { setKind(w, 'diode', s.n); own.add(w.id); }
    let coilPlus = null;
    if (!ch) problems.push(`Relais ${s.n}: 86 erreicht keinen Steuerstecker`);
    else {
      const loop = ch.chain.length > 1 || onPin(s.pins['86']).filter((w) => RELAY_RE.test(compOf(other(w, s.pins['86'])).label)).length > 0;
      const owner = loop ? loopOwner(s) : s.n;
      for (const w of ch.chain) { setKind(w, 'spulePlus', owner); (loop ? shared : own).add(w.id); pinsHi.add(w.a); pinsHi.add(w.b); }
      for (const w2 of onPin(ch.end)) if (!ch.chain.includes(w2)) {
        setKind(w2, 'zuleitung', owner); (loop ? shared : own).add(w2.id);
        const e = other(w2, ch.end); pinsHi.add(e);
        ctrl.push({ key: e, name: endName(model, e), steuerPin: ch.end, wire: w2.id, role: '86' });
      }
      coilPlus = { steuerPin: ch.end, loop };
    }
    paths.set(s.n, { own, shared, pins: pinsHi, exits, further, ctrl, fuse, coilPlus });
    s.fuse = fuse;
  }

  // loop wires not on any relay's chain (should not happen) and the loop rows of the list
  for (const s of sockets) {
    for (const w of onPin(s.pins['86'])) {
      const o = other(w, s.pins['86']);
      if (RELAY_RE.test(compOf(o).label) && info.get(w.id).owner == null) setKind(w, 'spulePlus', loopOwner(s));
    }
  }
  const loops = ['innen', 'aussen'].map((leiste) => {
    const id = `schleife-${leiste}`;
    const ws = [...info.values()].filter((i) => i.owner === id).map((i) => i.w);
    const relays = sockets.filter((s) => s.leiste === leiste && paths.get(s.n).coilPlus?.loop).map((s) => s.n);
    return { id, leiste, wires: ws, relays };
  });

  for (const i of info.values()) if (i.owner == null) problems.push(`Ader ohne Zuordnung: ${i.w.label}`);
  // several wires on one fuse output = split at the fuse (User 2026-12-21: show it, easy to forget)
  for (const f of fuses) {
    const ws = (model.pins.get(f.outKey)?.wires ?? []).filter((w) => w.file === 'Box');
    f.outWires = ws.map((w) => w.id);
    f.outTargets = ws.map((w) => endName(model, w.a === f.outKey ? w.b : w.a));
  }
  return { sockets, fuses, wires: [...info.values()], paths, loops, problems, wireById };
}

// All wires and pins to highlight for a relay (its own wires plus the shared coil loop up to it).
export function relayPath(carrier, n) {
  const p = carrier.paths.get(n);
  return { wires: new Set([...p.own, ...p.shared]), pins: p.pins };
}

// A wire belongs to one relay (its path) or to a coil loop (the loop of the whole Leiste).
export function wirePath(carrier, id) {
  const i = carrier.wires.find((x) => x.w.id === id);
  if (!i) return null;
  if (typeof i.owner === 'number') return { relay: i.owner, ...relayPath(carrier, i.owner) };
  const loop = carrier.loops.find((l) => l.id === i.owner);
  const ws = new Set(loop.wires.map((w) => w.id)), pins = new Set();
  for (const w of loop.wires) { pins.add(w.a); pins.add(w.b); }
  return { loop: loop.id, wires: ws, pins };
}

// Text facts for the info box of one wire. Lengths only where relaisbox-route gives a path (Hypothese).
export function wireFacts(model, carrier, id, routes) {
  const i = carrier.wires.find((x) => x.w.id === id);
  const w = i.w;
  const r = routes?.get(w.id);
  const relay = typeof i.owner === 'number' ? carrier.sockets.find((s) => s.n === i.owner) : null;
  return {
    color: w.color ? w.colorName : null,
    colorOpen: !w.color || w.colorOpen,
    mm2: w.mm2,
    lengthMm: r && !r.intern ? r.lengthMm : null,
    from: pinName(model, w.a),
    to: pinName(model, w.b),
    status: w.status,
    kind: i.kind,
    relay: relay?.n ?? null,
    fuse: relay?.fuse ?? null,
    label: w.text,
  };
}
