// Drawing of the control side (schematic, not to scale): modules in one column from Heck (top) to vorn, pins on the
// right edge, then a channel with one vertical lane per wire, then the exits to the Lastseite on the right
// (Relaisträger, Schiene, ZL180). Durchführungen in the rear wall are drawn on top, in their order along the wall.
// layoutControl() is pure and tested; rendering reuses wireSvg/createCarrierView of the carrier page.
import { wireSvg } from './relaistraeger-draw.js';
import { partShort, pinShortName } from './steuerseite.js';

export const L = { x0: 20, modW: 330, pin: 24, compHead: 26, modHead: 36, modGap: 30, lane: 7, track: 7, plugPitch: 30, plugGap: 26, exitPitch: 24, laneGap: 6 };
const OPEN = '#f2d13d';
const ST_CSS = { gebaut: '#4caf50', festgelegt: '#2f8fe0', 'Plan User': '#b48ce8', Vorschlag: '#e8a33d', offen: '#e05555' };
const r1 = (x) => Math.round(x * 10) / 10;
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fit = (t, n) => (t.length > n ? t.slice(0, n - 1) + '…' : t);

// Greedy interval colouring: shortest spans first, each into the lowest lane (nearest to the modules) that is free.
export function assignLanes(spans, gap = L.laneGap) {
  const lanes = [], out = new Map();
  for (const s of [...spans].sort((a, b) => (a.y1 - a.y0) - (b.y1 - b.y0) || a.y0 - b.y0)) {
    let k = lanes.findIndex((occ) => occ.every(([a, b]) => s.y1 + gap < a || s.y0 - gap > b));
    if (k < 0) { k = lanes.length; lanes.push([]); }
    lanes[k].push([s.y0, s.y1]);
    out.set(s.id, k);
  }
  return { lane: out, count: lanes.length };
}

export function layoutControl(cs, model, side) {
  const pinXY = new Map(), pins = new Map();
  const xPin = L.x0 + L.modW;

  // top: Durchführungen and outside parts, in the order of their place along the rear wall (relaisbox-plan.json)
  const topExits = cs.exits.filter((e) => e.where === 'oben');
  const plugComps = [...new Set(topExits.map((e) => e.comp))];
  const rectX = (c) => side.components.find((l) => l.id === topExits.find((e) => e.comp === c).lay)?.rect[0] ?? 0;
  plugComps.sort((a, b) => rectX(a) - rectX(b) || a.label.localeCompare(b.label));
  const yPlug = 40;
  const plugs = [];
  let px = L.x0;
  for (const c of plugComps) {
    const used = topExits.filter((e) => e.comp === c).sort((a, b) => model.pins.get(a.key).idx - model.pins.get(b.key).idx);
    const name = partShort(c).replace(/ \(16 mm²\)/, '');
    const w = Math.max(used.length * L.plugPitch, name.length * 7.4 + 14);
    const p = { comp: c, name, x: px, y: yPlug, w, pins: [] };
    used.forEach((e, i) => {
      const x = px + (w - used.length * L.plugPitch) / 2 + (i + 0.5) * L.plugPitch;
      const idx = model.pins.get(e.key).idx;
      p.pins.push({ key: e.key, x, y: yPlug, idx: c.pins.length > 1 ? idx : '' });
      pinXY.set(e.key, [x, yPlug + 20]);
    });
    plugs.push(p);
    px += w + L.plugGap;
  }

  // tracks under the plugs, one per wire to the top; the leftmost plug pin gets the uppermost track
  const topWires = cs.wires.filter((i) => topExits.some((e) => e.key === i.exit));
  topWires.sort((a, b) => pinXY.get(a.exit)[0] - pinXY.get(b.exit)[0] || a.w.id.localeCompare(b.w.id));
  const yTrack0 = yPlug + 44;
  const trackY = new Map(topWires.map((i, k) => [i.w.id, yTrack0 + k * L.track]));

  // module column
  let y = yTrack0 + topWires.length * L.track + 34;
  const modules = [], comps = [], pinRows = new Set();
  for (const m of cs.modules) {
    const mb = { id: m.id, name: m.name, status: m.status, x: L.x0, y, w: L.modW };
    y += L.modHead;
    for (const c of m.comps) {
      comps.push({ comp: c, mod: m.id, y, title: c.label });
      y += L.compHead;
      for (const p of c.pins) {
        const ws = model.pins.get(p.key).wires.filter((w) => cs.wireById.has(w.id));
        pins.set(p.key, { key: p.key, idx: p.idx, signal: p.signal, x: xPin, y, count: ws.length, comp: c });
        pinXY.set(p.key, [xPin, y]);
        pinRows.add(y);
        y += L.pin;
      }
      y += 4;
    }
    mb.h = y - mb.y + 6;
    modules.push(mb);
    y += L.modGap;
  }
  const height0 = y;

  // exits on the right (Lastseite): as level with their module pin as possible, else pushed down between pin rows
  const rightExits = cs.exits.filter((e) => e.where === 'rechts');
  const ownY = (e) => Math.min(...cs.wires.filter((i) => i.exit === e.key).map((i) => pinXY.get(i.ends.find((x) => x.mod).key)[1]));
  rightExits.sort((a, b) => ownY(a) - ownY(b) || a.name.localeCompare(b.name, 'de', { numeric: true }));
  const right = [];
  let prev = -Infinity;
  for (const e of rightExits) {
    let ey = ownY(e);
    if (ey < prev + L.exitPitch) { ey = prev + L.exitPitch; while (pinRows.has(ey)) ey += L.exitPitch / 2; }
    right.push({ key: e.key, name: e.name, y: ey, comp: e.comp });
    prev = ey;
  }

  // lanes
  const spans = [];
  const ends = (i) => [pinXY.get(i.w.a), pinXY.get(i.w.b)];
  for (const i of cs.wires) {
    if (trackY.has(i.w.id)) {
      const mod = i.ends.find((e) => e.mod).key;
      spans.push({ id: i.w.id, y0: trackY.get(i.w.id), y1: pinXY.get(mod)[1] });
      continue;
    }
    if (i.exit) {
      const ry = right.find((r) => r.key === i.exit).y, my = pinXY.get(i.ends.find((e) => e.mod).key)[1];
      if (ry === my) continue; // straight across
      spans.push({ id: i.w.id, y0: Math.min(ry, my), y1: Math.max(ry, my) });
      continue;
    }
    const [A, B] = ends(i);
    spans.push({ id: i.w.id, y0: Math.min(A[1], B[1]), y1: Math.max(A[1], B[1]) });
  }
  const { lane, count } = assignLanes(spans);
  const xLane0 = xPin + 36;
  const laneX = (id) => xLane0 + lane.get(id) * L.lane;
  const xRight = xLane0 + count * L.lane + 40;
  for (const r of right) pinXY.set(r.key, [xRight, r.y]);

  const wires = new Map();
  for (const i of cs.wires) {
    const id = i.w.id;
    let pts;
    if (trackY.has(id)) {
      const m = pinXY.get(i.ends.find((e) => e.mod).key), t = pinXY.get(i.exit), ty = trackY.get(id), lx = laneX(id);
      pts = [m, [lx, m[1]], [lx, ty], [t[0], ty], t];
    } else if (i.exit) {
      const m = pinXY.get(i.ends.find((e) => e.mod).key), t = pinXY.get(i.exit);
      pts = !lane.has(id) ? [m, t] : [m, [laneX(id), m[1]], [laneX(id), t[1]], t];
    } else {
      const [A, B] = ends(i), lx = laneX(id);
      pts = [A, [lx, A[1]], [lx, B[1]], B];
    }
    wires.set(id, pts.map(([a, b]) => [r1(a), r1(b)]));
  }

  const rightW = Math.max(...right.map((r) => r.name.length * 7.2), 160) + 40;
  const width = Math.max(xRight + rightW, px);
  return { width, height: Math.max(height0, prev + 40), plugs, modules, comps, pins, right, xRight, xLane0, lanes: count, wires, pinXY, trackY, yTrack0 };
}

export function renderControl(lay, cs, model, { selected = null, checked = () => false } = {}) {
  const hiW = selected?.wires ?? null, hiP = selected?.pins ?? null;
  const dim = (on) => (hiW && !on ? ' dim' : '');
  let s = '';
  // rear wall + Lastseite captions
  s += `<text x="${L.x0}" y="14" class="t-sm">▲ Heck – Durchführungen in der hinteren Wand (Reihenfolge wie Verkabelungsplan)</text>`;
  s += `<line x1="${lay.xRight - 20}" y1="${lay.yTrack0 - 10}" x2="${lay.xRight - 20}" y2="${lay.height - 20}" stroke="#556" stroke-width="2" stroke-dasharray="6 5"/>`;
  s += `<text x="${lay.xRight + 6}" y="${lay.yTrack0 + 4}" class="t-mid">Lastseite ▶</text><text x="${lay.xRight + 6}" y="${lay.yTrack0 + 20}" class="t-xs">Winkelwand, Relaisträger, Schiene, ZL180</text>`;
  // plugs on top
  for (const p of lay.plugs) {
    const open = /offen/.test(p.comp.label);
    s += `<g data-kind="comp" data-id="${esc(p.comp.file + ':' + p.comp.id)}"><rect x="${p.x}" y="${p.y - 22}" width="${p.w}" height="40" rx="5" fill="#1d2228" stroke="${open ? OPEN : '#667'}"${open ? ' stroke-dasharray="5 3"' : ''}/>`;
    s += `<text x="${p.x + p.w / 2}" y="${p.y - 8}" class="t-mid" text-anchor="middle">${esc(p.name)}</text></g>`;
    for (const q of p.pins) {
      const on = hiP?.has(q.key);
      s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(q.key)}"><rect x="${q.x - 10}" y="${q.y}" width="20" height="18" rx="3" fill="${on ? '#8cf' : '#ddd'}" stroke="#111"/>`;
      s += `<text x="${q.x}" y="${q.y + 13}" class="t-pin" text-anchor="middle">${q.idx}</text></g>`;
    }
  }
  // modules
  for (const m of lay.modules) {
    const on = selected?.module === m.id;
    s += `<g data-kind="module" data-id="${esc(m.id)}"><rect x="${m.x}" y="${m.y}" width="${m.w}" height="${m.h}" rx="8" fill="${on ? '#1d2a38' : '#1b1f24'}" stroke="${on ? '#8cf' : ST_CSS[m.status] ?? '#777'}" stroke-width="${on ? 2.5 : 1.5}"/>`;
    s += `<text x="${m.x + 10}" y="${m.y + 23}" class="t-big">${esc(fit(m.name, 38))}</text></g>`;
  }
  for (const c of lay.comps) {
    s += `<g data-kind="comp" data-id="${esc(c.comp.file + ':' + c.comp.id)}"><rect x="${L.x0 + 6}" y="${c.y}" width="${L.modW - 12}" height="${L.compHead - 6}" rx="4" fill="#262b33"/>`;
    s += `<text x="${L.x0 + 12}" y="${c.y + 15}" class="t-sm" style="font-weight:600">${esc(fit(c.title, 50))}</text></g>`;
  }
  for (const p of lay.pins.values()) {
    const on = hiP?.has(p.key);
    s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(p.key)}"><rect x="${L.x0 + 6}" y="${p.y - 11}" width="${L.modW - 6}" height="22" fill="transparent"/>`;
    s += `<text x="${L.x0 + 14}" y="${p.y + 4}" class="t-sm${p.count ? '' : ' free'}">${esc(fit(p.signal || '–', 46))}</text>`;
    s += `<circle cx="${p.x}" cy="${p.y}" r="9" fill="${on ? '#8cf' : p.count ? '#ddd' : '#555'}" stroke="#111"/><text x="${p.x}" y="${p.y + 4}" class="t-pin" text-anchor="middle">${p.idx}</text></g>`;
  }
  // exits on the right
  for (const r of lay.right) {
    const on = hiP?.has(r.key);
    s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(r.key)}"><circle cx="${lay.xRight}" cy="${r.y}" r="7" fill="${on ? '#8cf' : '#ddd'}" stroke="#111"/>`;
    s += `<text x="${lay.xRight + 12}" y="${r.y + 4}" class="t-sm">${esc(r.name)}</text></g>`;
  }
  // wires on top, highlighted last
  const order = [...cs.wires].sort((a, b) => (hiW?.has(a.w.id) ? 1 : 0) - (hiW?.has(b.w.id) ? 1 : 0));
  for (const i of order) s += wireSvg(i, lay.wires.get(i.w.id), `${dim(hiW?.has(i.w.id))}${selected?.wire === i.w.id ? ' sel' : ''}${checked(i.w.id) ? ' done' : ''}`);
  // several wires on one pin: orange count, so the split is not forgotten
  for (const p of lay.pins.values()) {
    if (p.count < 2) continue;
    s += `<g class="split${dim(hiP?.has(p.key))}" data-kind="pin" data-id="${esc(p.key)}"><circle cx="${p.x + 17}" cy="${p.y - 9}" r="9" fill="#f08a24" stroke="#111" stroke-width="1.2"/><text x="${p.x + 17}" y="${p.y - 5}" class="t-split" text-anchor="middle">${p.count}×</text></g>`;
  }
  return s;
}

export { pinShortName };
