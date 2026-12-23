// Drawing of the relay carrier (schematic top view, Schiene on top, Leiste innen left, aussen right).
// Units are drawing units, not mm (User 2026-12-21: dimensions do not matter, only how to wire).
// layoutCarrier() is pure and tested; createCarrierView() renders the SVG and handles zoom, pan, pinch and taps.
import { COLOR_CSS } from './strang.js';
import { plugShort, endName, contactGender } from './relaistraeger.js';

const L = { rowH: 92, relW: 124, relH: 66, lane: 7, track: 7, pinPitch: 26, fuseW: 78, fuseH: 36, textW: 150 };
const OPEN = '#f2d13d';
const r1 = (x) => Math.round(x * 10) / 10;
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// Pin positions inside a relay box (schematic): outer column 30 / 86 / 85, inner column 87 / 87a.
const PIN_ROW = { '30': 0, '86': 1, '85': 2, '87': 0.5, '87a': 2 };
const PIN_OUTER = { '30': true, '86': true, '85': true, '87': false, '87a': false };

export function layoutCarrier(car, model) {
  const comp = (key) => model.pins.get(key).comp;
  const idx = (key) => model.pins.get(key).idx;
  const own = (i) => (typeof i.owner === 'number' ? i.owner : null);

  // exits on top: the Box plugs X1B, X3, X8 with all pins, then other targets with the pins in use
  const outWires = car.wires.filter((i) => i.kind === 'ausgang');
  const exitComps = [];
  const seen = new Set();
  const addComp = (c) => { if (!seen.has(c)) { seen.add(c); exitComps.push(c); } };
  for (const name of ['X1B', 'X3', 'X8']) {
    const c = [...model.comps.values()].find((x) => x.file === 'Box' && x.label.startsWith(`${name} Pigtail`));
    if (c) addComp(c);
  }
  for (const i of outWires) addComp(comp(exitEnd(car, i)));

  // x columns
  const nOdd = outWires.filter((i) => own(i) % 2 === 1).length, nEven = outWires.length - nOdd;
  // coil wires leaving the carrier: 85 of every relay, Motor-Relais 86 from X7, FK1 feeds of the two splices
  const ctlWires = car.wires.filter((i) => ['spuleMinus', 'zuleitung', 'spulePlus'].includes(i.kind) && [i.w.a, i.w.b].some((k) => !isCarrierKey(car, model, k)));
  const nCtl = ctlWires.length;
  let x = L.textW + 30;
  const xCtl = x; x += 24;                     // control column: JST plugs, Speeduino, X7, FK1 (Steuerseite)
  const xColl0 = x + 14; x += 14 + nCtl * 6 + 10; // collector lanes (nearest to the column = topmost pin)
  const xCoilL = x + 10 * 6; x += 10 * 6 + 14;  // coil lanes innen (85 / 86 to the Steuerkanal)
  const xRedL = x + 10 * 6 + 6; x += 10 * 6 + 14; // red lanes (row 1 nearest to the relay)
  const xLoopL = x + 4; x += 12;              // black loop lane
  const xRelL = x; x += L.relW;
  const xBlueL = x + 10; x += 10 + 5 * 6 + 10;
  const xOutL = x + nEven * L.lane; x += nEven * L.lane + 12; // lanes of even fuse outputs (left of the fuses)
  const xFuse = x; x += L.fuseW;
  const xOutR = x + 12; x += 12 + nOdd * L.lane;
  const xBlueR = x + 10; x += 10 + 5 * 6 + 10;
  const xRelR = x; x += L.relW;
  const xLoopR = x + 8; x += 12;
  const xRedR = x + 6; x += 10 * 6 + 14;
  const xCoilR = x + 6; x += 10 * 6 + 20;
  const xLeft = xCtl - L.textW - 30, xRight = x;
  const widthRel = x + 20;

  // exits row
  const blockW = (c) => Math.max(c.pins.length * L.pinPitch, 104);
  const exitW = exitComps.reduce((s, c) => s + blockW(c) + 34, -34);
  const width = Math.max(widthRel, exitW + 20);
  let ex = Math.max(10, (width - exitW) / 2);
  const plugs = [];
  const pinXY = new Map();
  const yPlug = 30;
  for (const c of exitComps) {
    const p = { comp: c, name: /Pigtail/.test(c.label) ? plugShort(c) : exitTitle(c.label), x: ex, y: yPlug, w: blockW(c), pins: [] };
    c.pins.forEach((q, i) => {
      const px = ex + (blockW(c) - c.pins.length * L.pinPitch) / 2 + i * L.pinPitch + L.pinPitch / 2;
      p.pins.push({ key: q.key, idx: q.idx, x: px, y: yPlug });
      pinXY.set(q.key, [px, yPlug + 10]);
    });
    plugs.push(p);
    ex += p.w + 34;
  }

  // tracks between plugs and Schiene, one per output wire
  const outSorted = [...outWires].sort((a, b) => {
    const pa = pinXY.get(exitKey(a)), pb = pinXY.get(exitKey(b));
    return pa[0] - pb[0];
  });
  function exitKey(i) { return exitEnd(car, i); }
  const yTrack0 = yPlug + 50;
  const trackY = new Map(outSorted.map((i, k) => [i.w.id, yTrack0 + k * L.track]));
  const ySchiene = yTrack0 + outSorted.length * L.track + 20;
  const schiene = { x0: xCoilL - 10 * 6 - 6, x1: xCoilR + 10 * 6 + 6, y: ySchiene, h: 26 };
  const yKanal0 = ySchiene + schiene.h + 16;     // Steuerkanal: one track per coil wire, Schienenende
  const ySplice = yKanal0 + nCtl * 6 + 10;
  const yRow1 = ySplice + 34;
  const rowY = (r) => yRow1 + (r - 1) * L.rowH;

  // sockets
  const sockets = new Map();
  for (const s of car.sockets) {
    const left = s.leiste === 'innen';
    const bx = left ? xRelL : xRelR, by = rowY(s.row);
    const pins = {};
    for (const [name, key] of Object.entries(s.pins)) {
      const outer = PIN_OUTER[name];
      const onLeft = left ? outer : !outer;
      const px = onLeft ? bx + 12 : bx + L.relW - 12;
      const py = by + 13 + PIN_ROW[name] * 20;
      pins[name] = [px, py];
      pinXY.set(key, [px, py]);
    }
    sockets.set(s.n, { x: bx, y: by, w: L.relW, h: L.relH, left, pins });
  }

  // fuses: one column, F1..F10 beside rows 1-5, F11..F20 beside rows 6-10
  const fuses = new Map();
  const boxes = [];
  for (const [box, r0] of [['oben', 1], ['unten', 6]]) {
    const y0 = rowY(r0) - 6, y1 = rowY(r0 + 4) + L.relH + 6;
    const pitch = (y1 - y0) / 10;
    boxes.push({ box, x: xFuse - 6, y: y0 - 4, w: L.fuseW + 12, h: y1 - y0 + 8 });
    for (const f of car.fuses.filter((q) => q.box === box)) {
      const fy = y0 + (f.pos - 1) * pitch + (pitch - L.fuseH) / 2;
      const odd = Number(f.id.slice(1)) % 2 === 1; // fed from the side of its relay (odd = innen = left)
      const inXY = [odd ? xFuse : xFuse + L.fuseW, fy + L.fuseH / 2];
      const outXY = [odd ? xFuse + L.fuseW : xFuse, fy + L.fuseH / 2];
      pinXY.set(f.inKey, inXY); pinXY.set(f.outKey, outXY);
      if (f.splice) pinXY.set(f.splice, [outXY[0] + (odd ? 7 : -7), outXY[1]]);
      fuses.set(f.id, { x: xFuse, y: fy, w: L.fuseW, h: L.fuseH, inXY, outXY, f });
    }
  }

  // control column (Steuerseite): JST A, B, C, OUT7 on the driver board, then Speeduino Pin 31, X7/5, FK1
  const ctlBlocks = [];
  let cy = yRow1 - 10;
  const ctlPinY = new Map();
  for (const j of car.jst) {
    const blk = { title: `JST ${j.name} (XH ${j.pins.length}-pol)`, gender: contactGender(model.pins.get(j.pins[0].key).comp), sub: 'Treiberplatine', jst: j, y: cy, pins: [] };
    cy += 22;
    for (const p of j.pins) { blk.pins.push({ key: p.key, idx: p.idx, y: cy, label: p.target ?? 'frei', wire: p.wire }); ctlPinY.set(p.key, cy); cy += 24; }
    blk.h = cy - blk.y; cy += 18;
    ctlBlocks.push(blk);
  }
  const extra = [];
  for (const i of ctlWires) {
    const end = [i.w.a, i.w.b].find((k) => !isCarrierKey(car, model, k));
    if (!end || ctlPinY.has(end) || extra.some((e) => e.key === end)) continue;
    extra.push({ key: end, label: endName(model, end), gender: contactGender(model.pins.get(end).comp) });
  }
  for (const e of extra) {
    const blk = { title: e.label, gender: e.gender, sub: '', y: cy, pins: [] };
    cy += 22;
    blk.pins.push({ key: e.key, idx: '', y: cy, label: '' }); ctlPinY.set(e.key, cy); cy += 24;
    blk.h = cy - blk.y; cy += 18;
    ctlBlocks.push(blk);
  }
  for (const [k, y] of ctlPinY) pinXY.set(k, [xCtl + 12, y]);
  // order of the coil wires by their pin in the control column (top first): lane and track index
  const ctlOrder = [...ctlWires].sort((a, b) => ctlPinY.get(ctlEnd(a)) - ctlPinY.get(ctlEnd(b)));
  function ctlEnd(i) { return [i.w.a, i.w.b].find((k) => ctlPinY.has(k)); }
  const ctlIdx = new Map(ctlOrder.map((i, k) => [i.w.id, k]));
  const splices = car.loops.filter((l) => l.splice).map((l) => ({ key: l.splice, left: l.leiste === 'innen' }));

  // wire polylines
  const wires = new Map();
  const blueIdx = new Map();
  let laneL = 0, laneR = 0;
  const outByFuse = [...outWires].sort((a, b) => fuses.get(car.paths.get(own(a)).fuse.id).y - fuses.get(car.paths.get(own(b)).fuse.id).y);
  const outLane = new Map();
  for (const i of outByFuse) {
    const odd = own(i) % 2 === 1;
    outLane.set(i.w.id, odd ? xOutR + (laneR++) * L.lane : xOutL - (laneL++) * L.lane);
  }
  for (const sp of splices) pinXY.set(sp.key, [sp.left ? xLoopL : xLoopR, ySplice]);

  for (const i of car.wires) {
    const w = i.w;
    const A = pinXY.get(w.a), B = pinXY.get(w.b);
    const n = own(i);
    const s = n ? car.sockets.find((q) => q.n === n) : null;
    const left = s ? s.leiste === 'innen' : i.owner === 'schleife-innen';
    let pts = null;
    if (i.kind === 'kl30') {
      const pin = sockets.get(n).pins['30'];
      const lx = left ? xRedL - (s.row - 1) * 6 : xRedR + (s.row - 1) * 6;
      pts = [[lx, ySchiene + schiene.h], [lx, pin[1]], pin];
    } else if (i.kind === 'zuSicherung') {
      const pin = sockets.get(n).pins['87'], fz = fuses.get(s.fuse.id);
      const k = (s.row - 1) % 5;
      const lx = left ? xBlueL + k * 6 : xBlueR + (4 - k) * 6;
      pts = [pin, [lx, pin[1]], [lx, fz.inXY[1]], fz.inXY];
    } else if (i.kind === 'zuSpleiss') {
      const fz = fuses.get(s.fuse.id);
      pts = [fz.outXY, pinXY.get(fz.f.splice)];
    } else if (i.kind === 'ausgang') {
      const fz = fuses.get(s.fuse.id);
      const ek = exitEnd(car, i), st = fz.f.splice ? pinXY.get(fz.f.splice) : fz.outXY;
      const [px, py] = pinXY.get(ek), lx = outLane.get(w.id), ty = trackY.get(w.id);
      pts = [st, [lx, st[1]], [lx, ty], [px, ty], [px, py]];
    } else if (ctlIdx.has(w.id)) {
      // relay pin (or splice) -> own coil lane -> up to the Steuerkanal -> collector lane -> control column pin
      const k = ctlIdx.get(w.id), end = ctlEnd(i), [px, py] = pinXY.get(end);
      const start = pinXY.get(w.a === end ? w.b : w.a);
      const ty = yKanal0 + k * 6, cx = xColl0 + k * 6;
      let lx;
      if (i.kind === 'zuleitung') lx = start[0];
      else {
        const slot = (s.row - 1) + (i.kind === 'spulePlus' ? 0.5 : 0);
        lx = left ? xCoilL - slot * 6 : xCoilR + slot * 6;
      }
      pts = i.kind === 'zuleitung' ? [start, [lx, ty], [cx, ty], [cx, py], [px, py]] : [start, [lx, start[1]], [lx, ty], [cx, ty], [cx, py], [px, py]];
    } else if (i.kind === 'spulePlus') {
      const aRel = car.sockets.find((q) => Object.values(q.pins).includes(w.a));
      const bRel = car.sockets.find((q) => Object.values(q.pins).includes(w.b));
      const lx = left ? xLoopL : xLoopR;
      if (aRel && bRel) pts = [A, [lx, A[1]], [lx, B[1]], B];
      else {
        const rel = aRel ? A : B, sp = aRel ? B : A;
        pts = [rel, [lx, rel[1]], [lx, sp[1]], sp];
      }
    } else if (i.kind === 'diode') {
      const relPin = s.pins['86'] === w.a || s.pins['86'] === w.b ? sockets.get(n).pins['86'] : sockets.get(n).pins['85'];
      const dx = left ? xLoopL - 2 : xLoopR + 2;
      const mid = (sockets.get(n).pins['86'][1] + sockets.get(n).pins['85'][1]) / 2;
      pts = [relPin, [dx, relPin[1]], [dx, mid + (relPin === sockets.get(n).pins['86'] ? -5 : 5)]];
    }
    if (!pts) pts = [A, B];
    wires.set(w.id, pts.map(([a, b]) => [r1(a), r1(b)]));
  }

  const diodes = car.sockets.filter((s) => car.wires.some((i) => i.kind === 'diode' && i.owner === s.n)).map((s) => {
    const sk = sockets.get(s.n);
    return { n: s.n, x: sk.left ? xLoopL - 2 : xLoopR + 2, y: (sk.pins['86'][1] + sk.pins['85'][1]) / 2 };
  });
  const height = Math.max(rowY(10) + L.relH + 40, cy + 10);
  return { width, height, widthRel, xFuse, fuseW: L.fuseW, sockets, fuses, boxes, plugs, ctl: { x: xCtl, blocks: ctlBlocks }, splices, schiene, wires, pinXY, diodes, xLeft, xRight, rowY };
}

export function wireSvg(i, pts, cls) {
  const w = i.w;
  const P = pts.map((p) => p.join(',')).join(' ');
  const open = !w.color || w.colorOpen;
  const base = open ? OPEN : COLOR_CSS[w.color] ?? '#888';
  const dark = w.color === 'Black' || w.color === 'Brown' || w.color === 'Blue' && !w.stripeColor;
  const halo = w.color === 'Black' ? '#8a8a8a' : '#000';
  let s = `<g class="wire ${cls}" data-kind="wire" data-id="${esc(w.id)}">`;
  s += `<polyline points="${P}" fill="none" stroke="${halo}" stroke-width="${dark ? 5.4 : 5}" stroke-linejoin="round" stroke-linecap="round"/>`;
  s += `<polyline points="${P}" fill="none" stroke="${base}" stroke-width="3.4" stroke-linejoin="round" stroke-linecap="round"${open ? ' stroke-dasharray="8 5"' : ''}/>`;
  if (w.stripeColor) s += `<polyline points="${P}" fill="none" stroke="${COLOR_CSS[w.stripeColor] ?? '#666'}" stroke-width="1.6" stroke-dasharray="5 6"/>`;
  s += `<polyline class="hit" points="${P}" fill="none" stroke="transparent" stroke-width="16"/>`;
  return s + '</g>';
}

export function renderCarrier(lay, car, model, { selected = null, extraPins = new Set(), checked = () => false } = {}) {
  const hiW = selected?.wires ?? null, hiP = selected?.pins ?? null;
  const dim = (on) => (hiW && !on ? ' dim' : '');
  let s = '';
  // Schiene
  const S = lay.schiene;
  s += `<rect x="${S.x0}" y="${S.y}" width="${S.x1 - S.x0}" height="${S.h}" rx="4" fill="#6b3030" stroke="#e23b3b" stroke-width="2"/>`;
  s += `<text x="${S.x0 + 8}" y="${S.y + 18}" class="t-big">Kl.-30-Schiene</text><text x="${S.x1 - 8}" y="${S.y + 18}" class="t-big" text-anchor="end">Kl.-30-Schiene</text>`;
  // fuse boxes
  for (const b of lay.boxes) s += `<rect x="${b.x}" y="${b.y}" width="${b.w}" height="${b.h}" rx="6" fill="#20242a" stroke="#555"/>`;
  for (const b of lay.boxes) s += `<text x="${b.x + b.w / 2}" y="${b.y - 6}" class="t-sm" text-anchor="middle">Sicherungskasten ${b.box}</text>`;
  // plugs
  for (const p of lay.plugs) {
    const isPig = /Pigtail/.test(p.comp.label);
    const openComp = /offen/.test(p.comp.label);
    s += `<g data-kind="plug" data-id="${esc(p.comp.id)}"><rect x="${p.x - 4}" y="${p.y - 22}" width="${p.w + 8}" height="${42}" rx="5" fill="#1d2228" stroke="${openComp ? OPEN : '#667'}"${openComp ? ' stroke-dasharray="5 3"' : ''}/>`;
    const g = contactGender(p.comp);
    s += `<text x="${p.x + p.w / 2}" y="${p.y - 8}" class="t-mid" text-anchor="middle">${esc(p.name)}${g ? `<tspan class="${g.open ? 't-gender open' : 't-gender'}"> · ${esc(g.own)}</tspan>` : ''}</text></g>`;
    for (const q of p.pins) {
      const used = model.pins.get(q.key).wires.some((w) => w.file === 'Box');
      const on = hiP?.has(q.key) || extraPins.has(q.key);
      s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(q.key)}"><rect x="${q.x - 10}" y="${q.y - 3}" width="20" height="20" rx="3" fill="${on ? '#8cf' : used ? '#ddd' : '#555'}" stroke="#111"/>`;
      s += `<text x="${q.x}" y="${q.y + 12}" class="t-pin" text-anchor="middle">${q.idx}</text></g>`;
    }
  }
  // control column: JST plugs on the driver board, Speeduino, X7, FK1
  const C = lay.ctl;
  s += `<text x="${C.x + 12}" y="${C.blocks[0].y - 26}" class="t-mid" text-anchor="middle">Steuerseite</text>`;
  for (const b of C.blocks) {
    s += `<rect x="${C.x}" y="${b.y}" width="24" height="${b.h}" rx="4" fill="#1d2228" stroke="#b48ce8"/>`;
    s += `<text x="${C.x - 6}" y="${b.y + 14}" class="t-mid" text-anchor="end">${esc(b.title)}${b.gender ? `<tspan class="${b.gender.open ? 't-gender open' : 't-gender'}"> · ${esc(b.gender.own)}</tspan>` : ''}</text>`;
    for (const p of b.pins) {
      const on = hiP?.has(p.key);
      s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(p.key)}"><circle cx="${C.x + 12}" cy="${p.y}" r="9" fill="${on ? '#8cf' : p.label === 'frei' ? '#555' : '#ddd'}" stroke="#111"/><text x="${C.x + 12}" y="${p.y + 4}" class="t-pin" text-anchor="middle">${p.idx}</text>`;
      if (p.label) s += `<text x="${C.x - 6}" y="${p.y + 4}" class="t-sm" text-anchor="end">${esc(p.label === 'Parkmodus-Relais' ? '→ Parkmodus-Relais 85' : p.label === 'frei' ? 'frei' : '→ ' + p.label)}</text>`;
      s += '</g>';
    }
  }
  for (const sp of lay.splices) {
    const [x, y] = lay.pinXY.get(sp.key);
    const on = hiP?.has(sp.key);
    s += `<g class="${dim(on)}"><circle cx="${x}" cy="${y}" r="6" fill="#e8e8e8" stroke="#111" stroke-width="1.5"/><text x="${x + (sp.left ? -10 : 10)}" y="${y - 8}" class="t-xs" text-anchor="${sp.left ? 'end' : 'start'}">Spleiß Spulen-Plus</text></g>`;
  }
  // sockets
  for (const sk of car.sockets) {
    const g = lay.sockets.get(sk.n);
    const on = hiP?.has(sk.pins['30']);
    const fz = sk.fuse;
    s += `<g class="sock${dim(on)}" data-kind="relay" data-id="${sk.n}"><rect x="${g.x}" y="${g.y}" width="${g.w}" height="${g.h}" rx="6" fill="${on ? '#233446' : '#262a30'}" stroke="${on ? '#8cf' : '#777'}" stroke-width="${on ? 2.5 : 1.2}"/>`;
    s += `<text x="${g.x + g.w / 2}" y="${g.y + 30}" class="t-num" text-anchor="middle">${sk.n}</text>`;
    s += `<text x="${g.x + g.w / 2}" y="${g.y + 46}" class="t-xs" text-anchor="middle">${esc(shortFunc(sk.func))}</text>`;
    s += `<text x="${g.x + g.w / 2}" y="${g.y + 60}" class="t-xs" text-anchor="middle">${esc(fz ? fz.id : '?')}</text>`;
    for (const [name, [px, py]] of Object.entries(g.pins)) {
      const free = !model.pins.get(sk.pins[name]).wires.length;
      s += `<circle cx="${px}" cy="${py}" r="4.5" fill="${free ? '#444' : '#ddd'}" stroke="#111"/>`;
      const right = px > g.x + g.w / 2;
      s += `<text x="${px + (right ? -8 : 8)}" y="${py + 4}" class="t-pinl${free ? ' free' : ''}" text-anchor="${right ? 'end' : 'start'}">${name}</text>`;
    }
    s += '</g>';
  }
  // fuses (split badges drawn after the wires so they stay readable)
  let badges = '';
  for (const [id, fz] of lay.fuses) {
    const on = hiP?.has(fz.f.inKey);
    const openR = fz.f.rating == null;
    s += `<g class="${dim(on)}" data-kind="fuse" data-id="${id}"><rect x="${fz.x}" y="${fz.y}" width="${fz.w}" height="${fz.h}" rx="4" fill="${openR ? '#4a4320' : on ? '#233446' : '#2e3238'}" stroke="${openR ? OPEN : on ? '#8cf' : '#888'}"/>`;
    const tag = fz.f.spec?.tag;
    s += `<text x="${fz.x + fz.w / 2}" y="${fz.y + 15}" class="t-mid" text-anchor="middle">${id}${tag ? ` · <tspan class="t-tag">${esc(tag)}</tspan>` : ''}</text>`;
    s += `<text x="${fz.x + fz.w / 2}" y="${fz.y + 30}" class="t-xs" text-anchor="middle">${openR ? 'offen' : String(fz.f.rating).replace('.', ',') + ' A'}</text></g>`;
    const nOut = fz.f.splitWires?.length ?? 0;
    if (nOut > 1) {
      const [ox, oy] = fz.f.splice ? lay.pinXY.get(fz.f.splice) : fz.outXY, bx = ox + (ox > fz.x + fz.w / 2 ? 2 : -2);
      badges += `<g class="split${dim(on)}" data-kind="fuse" data-id="${id}"><circle cx="${bx}" cy="${oy}" r="11" fill="${fz.f.splice ? '#fff' : '#f08a24'}" stroke="${fz.f.splice ? '#f08a24' : '#111'}" stroke-width="${fz.f.splice ? 3 : 1.5}"/><text x="${bx}" y="${oy + 4.5}" class="t-split" text-anchor="middle">${nOut}×</text></g>`;
    }
  }
  // diodes
  for (const d of lay.diodes) s += `<path d="M${d.x - 6},${d.y - 5} L${d.x + 6},${d.y - 5} L${d.x},${d.y + 5} Z M${d.x - 6},${d.y + 5} L${d.x + 6},${d.y + 5}" fill="#ccc" stroke="#ccc" stroke-width="1.5"/>`;
  // wires on top, highlighted last
  const order = [...car.wires].sort((a, b) => (hiW?.has(a.w.id) ? 1 : 0) - (hiW?.has(b.w.id) ? 1 : 0));
  for (const i of order) s += wireSvg(i, lay.wires.get(i.w.id), `${dim(hiW?.has(i.w.id))}${selected?.wire === i.w.id ? ' sel' : ''}${checked(i.w.id) ? ' done' : ''}`);
  return s + badges;
}

// plug-side end of an output wire (from the fuse output or from the splice behind it)
function exitEnd(car, i) {
  const f = car.fuses.find((x) => [x.outKey, x.splice].some((k) => k && (k === i.w.a || k === i.w.b)));
  const from = [f.outKey, f.splice].find((k) => k === i.w.a || k === i.w.b);
  return i.w.a === from ? i.w.b : i.w.a;
}
const exitTitle = (l) => (/^Dioden-ODER Brems/.test(l) ? 'Brems-ODER' : /^Nachlaufpumpe/.test(l) ? 'V51 (offen)' : /^Motor-Gruppe/.test(l) ? 'Motor (offen)' : /^Spaeter/.test(l) ? 'Später (offen)' : l.replace(/\s*\(.*$/, ''));
const shortFunc = (f) => { const t = f.replace(/\s*\(.*$/, '').replace('Standlicht / Ruecklicht / Kennzeichen', 'Stand/Rück/Kennz.').replace('Ruec', 'Rüc').replace('Nebelschlussleuchte', 'Nebelschluss').replace('Nebelscheinwerfer', 'Nebel').replace('Servolenkung Einschalten', 'Servo ein').replace('Suchscheinwerfer + Pan/Tilt', 'Suchscheinw.'); return t.length > 20 ? t.slice(0, 19) + '…' : t; };
const isRelayKey = (car, a, b) => car.sockets.some((s) => Object.values(s.pins).includes(a)) && car.sockets.some((s) => Object.values(s.pins).includes(b));
// a pin drawn on the carrier itself (relay, fuse, splice); everything else is drawn in the control column
function isCarrierKey(car, model, k) {
  if (car.sockets.some((s) => Object.values(s.pins).includes(k))) return true;
  if (car.fuses.some((f) => f.inKey === k || f.outKey === k)) return true;
  if (car.loops.some((l) => l.splice === k)) return true;
  return /^Freilaufdiode Motor-Relais/.test(model.pins.get(k).comp.label);
}

export function createCarrierView(svg, { lay, onTap }) {
  const base = { x: -10, y: -10, w: lay.width + 20, h: lay.height + 20 };
  let view = { ...base };
  const apply = () => svg.setAttribute('viewBox', `${r1(view.x)} ${r1(view.y)} ${r1(view.w)} ${r1(view.h)}`);
  const clampW = (w) => Math.min(Math.max(w, base.w / 25), base.w * 1.5);
  function zoomAt(px, py, f) {
    const nw = clampW(view.w * f), k = nw / view.w;
    view = { x: px - (px - view.x) * k, y: py - (py - view.y) * k, w: nw, h: view.h * k };
    apply();
  }
  const toSvg = (cx, cy) => new DOMPoint(cx, cy).matrixTransform(svg.getScreenCTM().inverse());
  svg.addEventListener('wheel', (e) => { e.preventDefault(); const p = toSvg(e.clientX, e.clientY); zoomAt(p.x, p.y, Math.exp(e.deltaY * 0.0015)); }, { passive: false });

  const ptrs = new Map();
  let drag = null, pinch = null;
  svg.addEventListener('pointerdown', (e) => {
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
    svg.setPointerCapture(e.pointerId);
    if (ptrs.size === 1) drag = { sx: e.clientX, sy: e.clientY, v: { ...view }, k: 1 / svg.getScreenCTM().a, moved: false };
    if (ptrs.size === 2) {
      const [a, b] = [...ptrs.values()];
      pinch = { d: Math.hypot(a.x - b.x, a.y - b.y), v: { ...view }, c: toSvg((a.x + b.x) / 2, (a.y + b.y) / 2) };
      if (drag) drag.moved = true;
    }
  });
  svg.addEventListener('pointermove', (e) => {
    if (!ptrs.has(e.pointerId)) return;
    ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pinch && ptrs.size === 2) {
      const [a, b] = [...ptrs.values()];
      const f = pinch.d / Math.max(10, Math.hypot(a.x - b.x, a.y - b.y));
      view = { ...pinch.v };
      zoomAt(pinch.c.x, pinch.c.y, f);
      return;
    }
    if (!drag) return;
    const dx = e.clientX - drag.sx, dy = e.clientY - drag.sy;
    if (!drag.moved && Math.hypot(dx, dy) < 6) return;
    drag.moved = true;
    view = { ...drag.v, x: drag.v.x - dx * drag.k, y: drag.v.y - dy * drag.k };
    apply();
  });
  const end = (e) => {
    ptrs.delete(e.pointerId);
    if (ptrs.size < 2) pinch = null;
    if (ptrs.size > 0) return;
    const d = drag;
    drag = null;
    if (!d || d.moved || e.type === 'pointercancel') return;
    const t = document.elementFromPoint(e.clientX, e.clientY)?.closest('[data-kind]');
    onTap?.(t ? { kind: t.dataset.kind, id: t.dataset.id } : null);
  };
  svg.addEventListener('pointerup', end);
  svg.addEventListener('pointercancel', end);
  apply();
  return {
    fit() { view = { ...base }; apply(); },
    zoomBy(f) { zoomAt(view.x + view.w / 2, view.y + view.h / 2, f); },
    zoomTo([x0, y0, x1, y1]) {
      const r = svg.clientHeight / Math.max(1, svg.clientWidth);
      const w = clampW(Math.max((x1 - x0) * 1.15, ((y1 - y0) * 1.15) / r));
      view = { x: (x0 + x1) / 2 - w / 2, y: (y0 + y1) / 2 - (w * r) / 2, w, h: w * r };
      apply();
    },
    fitWidth() { const r = svg.clientHeight / Math.max(1, svg.clientWidth); view = { x: base.x, y: base.y, w: base.w, h: base.w * r }; apply(); },
  };
}
