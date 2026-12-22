// Geometry of the relay box control side in mm, top view: Heck on top (Y = 0 at the rear end wall), X from the
// outer side wall (0) over the angle wall (190..240) to the load side (430). Same frame as relaisbox-plan.json.
// Box frame of tools/relaisbox_inner.py (x forward, y left, mm) maps as X = y + 215, Y = x + 250.
// Trays and the six parts placed there come from tools/relaisbox_inner.py layout() (run 2026-12-22, foam gaps); parts added
// after 2026-11-25 (FK block, FA, Anlasser-Relais, small relays of the Hilfsrelais) are Vorschlag Claude 2026-12-21.
// The Kl.-15 distributor is gone (Festgelegt User 2026-12-21): 6-way fuse box on the load side next to the rail (KASTEN). Nucleo after ST UM1724 (board 70 x 82.5, morpho CN7/CN10 2 x 19, pitch 2.54),
// CN7 plug-on board as built 2026-11-20 (Relaisbox.md), positions within a few mm (Hypothese).
// Pure functions, no DOM: used by steuerseite-draw.js and tests.
import { layoutOf } from './relaisbox-route.js';

export const BOX = { w: 430, l: 500, wall: 1.5, flange: 25, steg: [190, 240], notches: [100, 250, 400], notchW: 80, beams: [[105, 135], [390, 420]] };
export const CH = { x0: 27, x1: 188 };                       // tray width (TY0/TY1 of relaisbox_inner.py)
export const toDraw = (x, y) => [y + 215, x + 250];
const r2 = (v) => Math.round(v * 100) / 100;

// trays from relaisbox_inner.py layout(): x0/x1 in the box frame -> Y in the drawing
export const TRAYS = [
  { key: 'S', name: 'Wanne S – Speeduino', x0: -246.5, x1: -124.5 },
  { key: 'N', name: 'Wanne N – Nucleo + ULN', x0: -124.0, x1: 37.0 },
  { key: 'K', name: 'Wanne K – Kleinrelais, Dioden, Masse', x0: 37.5, x1: 106.5 },
  { key: 'U', name: 'Wanne U – Wandler + Erweiterung', x0: 107.0, x1: 246.5, fan: 33 },
].map((t) => ({ ...t, y0: t.x0 + 250, y1: t.x1 + 250 }));

// parts placed by relaisbox_inner.py (centre x/y in the box frame, rot = angle of u)
const PLACED = {
  speeduino: { x: -179.5, y: -131.0, rot: -90 },   // 2026-12-22: 43 mm towards the outer wall, no stud in tray S (USB cable room)
  nucleo: { x: -47.5, y: -104.0, rot: 90 },
  uln: { x: 0.0, y: -46.5, rot: 0 },         // 2026-12-22: plugs in front of the middle notch (relaisbox_inner.py)
  kleinrelais: { x: 72.0, y: -140.0, rot: 0 },
  dioden: { x: 72.0, y: -62.0, rot: 0 },
  masse: { x: 72.0, y: -38.0, rot: 0 },
};
export function partXY(key, u, v) {
  const p = PLACED[key], a = (p.rot * Math.PI) / 180;
  const c = Math.round(Math.cos(a)), s = Math.round(Math.sin(a));
  const [X, Y] = toDraw(p.x + u * c - v * s, p.y + u * s + v * c);
  return [r2(X), r2(Y)];
}
// rectangle in part coordinates -> drawing rect [X0, Y0, X1, Y1]
function partRect(key, u0, u1, v0, v1) {
  const a = partXY(key, u0, v0), b = partXY(key, u1, v1);
  return [Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.max(a[0], b[0]), Math.max(a[1], b[1])];
}

// Nucleo: hole (c, r) of the CN7 plug-on board (tools/perfboard/heck_left.py: CN7 odd = col 13, pin 1 in row 12);
// pin 1 of CN7 sits at u = -32.85, v = 9.7 (fits CN7_C of relaisbox_inner.py), v falls towards the board's lower end
const hole = (c, r) => partXY('nucleo', -32.85 + (c - 13) * 2.54, 9.7 - (r - 12) * 2.54);
export const morpho = (cn, n) => {
  const row = Math.floor((n - 1) / 2), odd = n % 2 === 1;
  const u = cn === 7 ? (odd ? -32.85 : -30.31) : odd ? 30.31 : 32.85; // odd = left column on both headers (UM1724)
  return partXY('nucleo', u, 9.7 - row * 2.54);
};

// ULN board (65 x 30): chips C, A, B from the rear (Vorschlag: C = outer chip and its bundle leaves CN10 at the top), inputs IN1-7 at the edge towards the Nucleo,
// JST XH and COM/GND at the edge towards the angle wall. Festgelegt User 2026-12-22: stripboard, strips straight down from
// the chip pins, JST A/B/C directly below pins 16-11 of their own chip (JST pin k on the strip of OUTk = pin 17-k);
// OUT7 (pin 10) of each chip as single wires to an external 3-pin plug off the board (position here = Vorschlag Claude).
const ULN_CHIP = { C: -19.6, A: 0.72, B: 21.04 };        // built, 8 holes apart; board position from the measurements 2026-12-22 (relaisbox_inner.py)
const ulnIn = (chip, k) => partXY('uln', ULN_CHIP[chip] - 8.89 + (k - 1) * 2.54, -13);
const ulnJst = (name, k) => name === 'OUT7'
  ? partXY('uln', -36 - (k - 1) * 2.5, 19)
  : partXY('uln', ULN_CHIP[name] - 8.89 + (k - 1) * 2.54, 19);   // mating plug at the front of the right-angled header

// small relay board (60 x 40, Wanne K): coordinates u (along the box) / v, Vorschlag Claude 2026-12-21
const KR = {
  Hilfsrelais: { 30: [-21, -7], 87: [-9, -7], 86: [-21, 3], 85: [-9, 3] },
  Parkmodus: { 30: [9, -7], 87: [21, -7], 86: [9, 3], 85: [21, 3] },
};

// parts of the Wanne U (Vorschlag Claude 2026-12-21, moved +20 mm on 2026-12-22 with tray U; sizes = Hypothese), drawing mm
export const U_PARTS = {
  wandler: { rect: [125, 362, 185, 412], name: '5-V-Wandler XW1224 (Maße nicht gemessen)' },
  fk: { rect: [33, 398, 117, 424], name: 'FK-Block FK1–FK5' },
  fa: { rect: [33, 430, 85, 446], name: 'FA Anlasser' },
  anlasser: { rect: [125, 414, 165, 456], name: 'Anlasser-Relais (Hella)' },
};

// 6-way fuse box Kl. 15 on the load side, upright (36 x 85 footprint), fuses facing the angle wall: rect = relaisbox-plan.json
// component kl15 (Vorschlag Claude 2026-12-22, User: "wie er passt"); feed bolt at the rear end, outputs F15a.. from the rear
export const KASTEN = { rect: [252, 62, 288, 147], feed: [270, 68], out: (k) => [255, 80 + (k - 1) * 11] };

// load side (drawing mm, from relaisbox-plan.json rects; relay pitch 300 mm / 10 rows, schematic inside the socket)
const CARRIER = { y0: 195, pitch: 30, xInnen: 283, xAussen: 387, xFuse: 335 };
const relayPin = (n, pin) => {
  const row = Math.ceil(n / 2), innen = n % 2 === 1, cx = innen ? CARRIER.xInnen : CARRIER.xAussen, cy = CARRIER.y0 + (row - 0.5) * CARRIER.pitch;
  const d = { 30: [-7, -6], 87: [7, -6], 86: [-7, 6], 85: [7, 6], '87a': [0, 0] }[pin];
  return [cx + (innen ? d[0] : -d[0]), cy + d[1]];
};
const fusePin = (k, out) => {
  const y = CARRIER.y0 + (k <= 10 ? k - 0.5 : k - 0.5) * 15;
  const odd = k % 2 === 1; // fed from the side of its relay (odd = innen = left)
  return [CARRIER.xFuse + ((odd !== out) ? -9 : 9), y];
};

// all part outlines for the drawing: { rect, name, kind, mod }
export function outlines() {
  const o = [];
  const add = (rect, name, kind, mod = null) => o.push({ rect, name, kind, mod });
  add(partRect('speeduino', -50, 50, -50, 50), 'Speeduino v0.4.3d (Shield 100 × 100)', 'board', 'speeduino');
  add(partRect('speeduino', -50.53, 51.07, -20.8, 32.54), 'Arduino Mega 2560', 'sub', 'speeduino');
  add(partRect('nucleo', -56.5, 3.5, -58.2, 21.8), 'CN7-Steckplatine 6 × 8 cm (gebaut)', 'sub', 'nucleo');
  add(partRect('nucleo', 22.5, 39.5, -39.5, 11.5), 'CN10-Platine (gebaut)', 'sub', 'nucleo');
  add(partRect('nucleo', -35, 35, -41.25, 41.25), 'Nucleo-F446RE (70 × 82,5)', 'board', 'nucleo');
  add(partRect('nucleo', -35, 35, 18, 41.25), 'ST-LINK', 'stlink', 'nucleo');
  add(partRect('nucleo', 4, 12, 41.25, 47), 'USB', 'usb', 'nucleo');
  add(partRect('nucleo', -34.12, -29.04, 9.7 - 18 * 2.54 - 1.27, 9.7 + 1.27), 'CN7', 'header', 'nucleo');
  add(partRect('nucleo', 29.04, 34.12, 9.7 - 18 * 2.54 - 1.27, 9.7 + 1.27), 'CN10', 'header', 'nucleo');
  add(partRect('uln', -31.2, 31.2, -14.7, 14.7), 'Treiberplatine 3 × ULN2003AN (62,4 × 29,4)', 'board', 'uln');
  for (const [chip, cu] of Object.entries(ULN_CHIP)) add(partRect('uln', cu - 9.9, cu + 9.9, -3.3, 3.3), `ULN ${chip}`, 'chip', 'uln');
  add(partRect('kleinrelais', -30, 30, -20, 20), 'Kleinrelais-Platine (Vorschlag)', 'board', 'klein');
  for (const [nm, cu] of [['Hilfsrelais', -15], ['Parkmodus-Relais', 15]]) add(partRect('kleinrelais', cu - 9, cu + 9, -10, 6), nm, 'chip', 'klein');
  add(partRect('dioden', -22, 22, -9, 9), 'Dioden-ODER Bremslicht', 'board', 'bremsoder');
  add(partRect('masse', -28, 28, -6, 6), 'Massebolzen / Masseschiene', 'board', 'masse');
  for (const [k, p] of Object.entries(U_PARTS)) add(p.rect, p.name, 'board', { wandler: 'wandler', fk: 'fk', fa: 'fk', anlasser: 'anlasser' }[k]);
  return o;
}

// Position of every pin that a wire of the control side touches. Returns Map key -> [X, Y] and problems.
export function placePins(model, side, keys) {
  const pos = new Map(), problems = [];
  const exitSlots = new Map(); // rear-wall pigtail -> used pins in order
  for (const key of keys) {
    const p = model.pins.get(key), c = p.comp, L = c.label, i = p.idx;
    let xy = null, m;
    if ((m = L.match(/^Relais (\d\d)/))) xy = relayPin(Number(m[1]), ['30', '87', '86', '85', '87a'][i - 1]);
    else if (/^Sicherungskasten (oben|unten)/.test(L)) {
      const br = (side.bridges ?? []).find((b) => b.kind === 'sicherung' && new RegExp(b.match).test(L));
      const pair = br?.pairs?.find(([a, b]) => a === i || b === i);
      if (pair) xy = fusePin(Number(pair[2].slice(1)), pair[1] === i);
    } else if (c.kind === 'splice') {
      const innen = model.pins.get(key).wires.some((w) => [w.a, w.b].some((k) => /^Relais \d\d \(innen/.test(model.pins.get(k).comp.label)));
      xy = [innen ? CARRIER.xInnen : CARRIER.xAussen, CARRIER.y0 - 6];
    } else if (/^Kl\.-30-Verteilerschiene/.test(L)) xy = [298 + (i % 4) * 6, 186];
    else if (/^ZL180/.test(L)) xy = [[310, 20], [360, 20], [310, 44], [322, 44]][i - 1];
    else if (/^Relaisbox-Nucleo J6/.test(L)) xy = hole(16 + i, 36);
    else if (/^Relaisbox-Nucleo J3/.test(L)) xy = hole(6, 11 + i);
    else if (/^Relaisbox-Nucleo J1 /.test(L)) xy = hole(6, 20 + i);
    else if (/^Relaisbox-Nucleo J5/.test(L)) xy = hole(6, 32 + i);
    else if (/^Relaisbox-Nucleo J2/.test(L)) xy = hole(8 + i, 31);
    else if (/^Relaisbox-Nucleo K4\/K5/.test(L)) xy = hole(14, 13 + i);
    else if (/^Relaisbox-Nucleo K10/.test(L)) xy = hole(16, 36);
    else if (/^Nucleo CN10/.test(L)) { const n = Number(p.signal.match(/CN10-(\d+)/)?.[1]); if (n) xy = morpho(10, n); }
    else if (/^Treiberplatine ULN2003 Eingaenge/.test(L)) xy = ulnIn('ABC'[Math.floor((i - 1) / 7)], ((i - 1) % 7) + 1);
    else if ((m = L.match(/^Treiberplatine JST XH (A|B|C|OUT7)/))) xy = ulnJst(m[1], i);
    else if (/^Treiberplatine COM\/GND/.test(L)) xy = partXY('uln', 25 + i * 3, 12);
    else if (/^Speeduino Serial3/.test(L)) xy = partXY('speeduino', 20 + (i - 1) * 2.54, 30);
    else if (/^Speeduino Versorgung/.test(L)) xy = partXY('speeduino', -46, -28 + (i - 1) * 4);
    else if (/^Speeduino 2-Pin/.test(L)) xy = partXY('speeduino', -46, -10 + (i - 1) * 4);
    else if (/^Hilfsrelais/.test(L)) { const d = KR.Hilfsrelais[['30', '87', '86', '85'][i - 1]]; xy = partXY('kleinrelais', d[0], d[1]); }
    else if (/^Parkmodus-Relais/.test(L)) { const d = KR.Parkmodus[['30', '87', '86', '85'][i - 1]]; xy = partXY('kleinrelais', d[0], d[1]); }
    else if (/^Freilaufdiode Hilfsrelais/.test(L)) xy = partXY('kleinrelais', i === 1 ? -21 : -9, 12);
    else if (/^Sicherung FZ /.test(L)) xy = partXY('kleinrelais', i === 1 ? -24 : -12, -16);
    else if (/^Diode Warnblinker/.test(L)) xy = partXY('kleinrelais', i === 1 ? 21 : 9, 12);
    else if (/^Dioden-ODER 5-V/.test(L)) xy = partXY('kleinrelais', -2 + i * 7, -16);
    else if (/^Dioden-ODER Bremslicht/.test(L)) xy = partXY('dioden', -15 + (i - 1) * 15, 0);
    else if (/^Massebolzen/.test(L)) xy = partXY('masse', -25 + (i - 1) * 5, 0);
    else if (/^Kleiner 5-V-Wandler/.test(L)) xy = [[129, 350], [129, 360], [181, 350], [181, 360]][i - 1];
    else if (/^Kl\.-15-Sicherungskasten/.test(L)) xy = i === 1 ? KASTEN.feed : KASTEN.out(i - 1);
    else if (/^Kleinsicherungen/.test(L)) xy = i === 1 ? [37, 411] : [55 + (i - 2) * 13, 402];
    else if (/^Anlasser-Sicherung FA/.test(L)) xy = [i === 1 ? 40 : 78, 438];
    else if (/^Anlasser-Relais/.test(L)) xy = [[130, 410], [160, 410], [130, 440], [160, 440]][i - 1];
    else {
      const lay = layoutOf(side, c);
      if (lay?.side === 'aus' || /^Masseband/.test(L)) {
        const id = lay?.id ?? 'd_gnd';
        if (!exitSlots.has(id)) exitSlots.set(id, []);
        exitSlots.get(id).push(key);
      }
    }
    if (xy) pos.set(key, [r2(xy[0]), r2(xy[1])]);
  }
  // rear wall: pins of one opening spread over its X range (relaisbox-plan.json), in pigtail pin order
  for (const [id, ks] of exitSlots) {
    const rect = side.components.find((l) => l.id === id)?.rect ?? [190, -26, 230, -2];
    ks.sort((a, b) => model.pins.get(a).comp.label.localeCompare(model.pins.get(b).comp.label) || model.pins.get(a).idx - model.pins.get(b).idx);
    const x0 = Math.max(rect[0], 4), x1 = rect[2], step = (x1 - x0) / ks.length;
    ks.forEach((k, n) => pos.set(k, [r2(x0 + (n + 0.5) * step), 3]));
  }
  for (const k of keys) if (!pos.has(k)) problems.push(`Pin ohne Lage: ${model.pins.get(k).comp.label} · ${model.pins.get(k).idx}`);
  return { pos, problems };
}

// ---------------- routes and lengths ----------------
// Ducts (Vorschlag Claude): along the angle wall inside the control side (X 186, lanes towards the inside),
// in the open strip under the outer flange (X 22, lanes outwards), along the rear end wall (Y 6), on the load side
// along the angle wall (X 246). Crossing the angle wall only through the three notches (Y 100 / 250 / 400).
export const DUCT = { wall: 186, outer: 22, rear: 6, load: 246, lane: 0.55 };
export const ALLOW = 100; // 2 x 100 mm allowance per wire (Festgelegt User 2026-12-18), short on-board wires: 2 x 20

const side_ = (P) => (P[0] > BOX.steg[1] ? 'L' : 'S');
const rear = (P) => P[1] <= 4;
const nearestNotch = (y) => BOX.notches.reduce((a, b) => (Math.abs(b - y) < Math.abs(a - y) ? b : a));

// Route of one wire as an orthogonal polyline (no lanes yet: duct coordinates are tagged for later offsets).
export function rawRoute(A, B, sameModule) {
  if (sameModule) return { pts: [A, [A[0], B[1]], B], ducts: [] };
  let [P, Q] = [A, B];
  if (side_(P) === 'L' && side_(Q) === 'S') [P, Q] = [Q, P];
  const sP = side_(P), sQ = side_(Q);
  if (sP === 'S' && sQ === 'S') {
    if (rear(Q) || rear(P)) {
      const [M, E] = rear(Q) ? [P, Q] : [Q, P];
      const d = Math.abs(M[0] - DUCT.outer) + Math.abs(E[0] - DUCT.outer) <= Math.abs(M[0] - DUCT.wall) + Math.abs(E[0] - DUCT.wall) ? 'outer' : 'wall';
      return { pts: [M, [DUCT[d], M[1]], [DUCT[d], DUCT.rear], [E[0], DUCT.rear], E], ducts: [[1, 'x', d], [2, 'y', 'rear']], from: M };
    }
    // neighbours (adjacent trays): straight over the tray wall, longer runs in a duct
    if (Math.abs(P[1] - Q[1]) < 110 && Math.abs(P[0] - Q[0]) < 100) return { pts: [P, [P[0], Q[1]], Q], ducts: [] };
    const lo = Math.abs(P[0] - DUCT.outer) + Math.abs(Q[0] - DUCT.outer), lw = Math.abs(P[0] - DUCT.wall) + Math.abs(Q[0] - DUCT.wall);
    const d = lo < lw ? 'outer' : 'wall';
    return { pts: [P, [DUCT[d], P[1]], [DUCT[d], Q[1]], Q], ducts: [[1, 'x', d]] };
  }
  // P on the control side, Q on the load side (or rear wall beyond the angle wall)
  const ny = rear(Q) ? BOX.notches[0] : nearestNotch(Q[1]);
  const pts = [P, [DUCT.wall, P[1]], [DUCT.wall, ny], [DUCT.load, ny]];
  const ducts = [[1, 'x', 'wall'], [2, 'y', 'notch' + ny]];
  if (rear(Q)) { pts.push([DUCT.load, DUCT.rear], [Q[0], DUCT.rear], Q); ducts.push([3, 'x', 'load'], [4, 'y', 'rear']); }
  else if (Q[0] < CARRIER.xInnen + 20 || Q[1] < CARRIER.y0) { pts.push([DUCT.load, Q[1]], Q); ducts.push([3, 'x', 'load']); }
  else { const yr = Q[1] - 12; pts.push([DUCT.load, yr], [Q[0], yr], Q); ducts.push([3, 'x', 'load']); } // over the carrier in the gap above the row
  return { pts, ducts };
}

export const polyLen = (pts) => pts.slice(1).reduce((s, p, i) => s + Math.abs(p[0] - pts[i][0]) + Math.abs(p[1] - pts[i][1]), 0);
const ceil10 = (v) => Math.ceil(v / 10) * 10;

// Lanes inside each duct: wires whose duct pieces overlap get side-by-side offsets (greedy interval colouring).
export function routeAll(wires, pos) {
  const out = new Map(), pieces = new Map();
  for (const i of wires) {
    const A = pos.get(i.w.a), B = pos.get(i.w.b);
    const same = i.ends.every((e) => e.mod) && i.ends[0].mod === i.ends[1].mod && i.ends[0].key.split(':')[1] === i.ends[1].key.split(':')[1];
    const sameMod = i.ends.every((e) => e.mod) && i.ends[0].mod === i.ends[1].mod && Math.abs(A[0] - B[0]) + Math.abs(A[1] - B[1]) < 70;
    const r = rawRoute(A, B, same || sameMod);
    const path = polyLen(r.pts);
    const onBoard = same || sameMod;
    out.set(i.w.id, { ...r, pathMm: Math.round(path), onBoard, lengthMm: ceil10(path + 2 * (onBoard ? 20 : ALLOW)) });
    for (const [k, axis, name] of r.ducts) {
      const a = r.pts[k], b = r.pts[k + 1];
      const span = axis === 'x' ? [Math.min(a[1], b[1]), Math.max(a[1], b[1])] : [Math.min(a[0], b[0]), Math.max(a[0], b[0])];
      if (!pieces.has(name)) pieces.set(name, []);
      pieces.get(name).push({ id: i.w.id, k, axis, y0: span[0], y1: span[1] });
    }
  }
  // greedy lanes per duct, then shift the duct coordinate of the piece (and the neighbouring corners)
  for (const [name, list] of pieces) {
    const lanes = [];
    for (const s of [...list].sort((a, b) => (b.y1 - b.y0) - (a.y1 - a.y0) || a.y0 - b.y0)) {
      let n = lanes.findIndex((occ) => occ.every(([a, b]) => s.y1 + 0.5 < a || s.y0 - 0.5 > b));
      if (n < 0) { n = lanes.length; lanes.push([]); }
      lanes[n].push([s.y0, s.y1]);
      const dir = name === 'wall' ? -1 : name === 'outer' ? 1 : name === 'load' ? 1 : name === 'rear' ? 1 : (n % 2 ? 1 : -1);
      const off = name.startsWith('notch') ? Math.ceil(n / 2) * DUCT.lane * dir : n * DUCT.lane * dir;
      const pts = out.get(s.id).pts;
      const idx = s.axis === 'x' ? 0 : 1;
      pts[s.k] = [...pts[s.k]]; pts[s.k + 1] = [...pts[s.k + 1]];
      pts[s.k][idx] = r2(pts[s.k][idx] + off); pts[s.k + 1][idx] = r2(pts[s.k + 1][idx] + off);
    }
  }
  // length from the drawn route (lanes included)
  for (const r of out.values()) { r.pathMm = Math.round(polyLen(r.pts)); r.lengthMm = ceil10(r.pathMm + 2 * (r.onBoard ? 20 : ALLOW)); }
  return out;
}
