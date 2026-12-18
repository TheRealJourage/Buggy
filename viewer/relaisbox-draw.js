// Zoomable SVG drawing of the relay box (top view, mm): components, bundles, plugs with pins, single wires.
// The detail level follows the zoom factor; clicks are reported as { kind: 'comp'|'plug'|'seg'|'pin', id }.
import { COLOR_CSS } from './strang.js';
import { genderOf, isPlug } from './relaisbox-plan.js';
import { layoutOf, segPoints } from './relaisbox-route.js';

export const LEVELS = { mid: 1.8, near: 4 };
export const ST_CSS = { gebaut: '#4caf50', festgelegt: '#2f8fe0', 'Plan User': '#b48ce8', Vorschlag: '#e8a33d', offen: '#e05555' };
const LANE = 0.7;
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const r2 = (x) => Math.round(x * 100) / 100;
const fit = (t, w, fs) => { const n = Math.max(3, Math.floor(w / (fs * 0.55))); return t.length > n ? t.slice(0, n - 1) + '…' : t; };
const HALO = (w) => ` paint-order="stroke" stroke="#15181b" stroke-width="${r2(w)}" stroke-linejoin="round"`;

// Flow the parts of one layout component into its rect (rows left to right); shrink the pin pitch until it fits.
export function placePlugs(rect, comps, { w = 14, gap = 3, maxPitch = 2.2, minPitch = 0.6 } = {}) {
  const [x0, y0, x1, y1] = rect;
  for (let p = maxPitch; p >= minPitch - 1e-9; p -= 0.1) {
    const s = p / maxPitch, bw = w * s, g = gap * s, head = 3 * s;
    const out = new Map();
    let x = x0 + g, y = y0 + g, rowH = 0, ok = true;
    for (const c of comps) {
      const h = head + Math.max(1, c.pins.length) * p;
      if (x + bw > x1 - g + 1e-9) { x = x0 + g; y += rowH + g; rowH = 0; }
      if (y + h > y1 - g + 1e-9 || x + bw > x1 - g + 1e-9) { ok = false; break; }
      out.set(c, { x, y, w: bw, h, pitch: p, head });
      x += bw + g;
      rowH = Math.max(rowH, h);
    }
    if (ok) return out;
  }
  return null;
}

// Offset the points of one segment for lane i of n, using the normal of the segment's own a->b direction.
export function lanePoints(pts, i, n) {
  const off = (i - (n - 1) / 2) * LANE;
  const out = [];
  for (let k = 0; k < pts.length - 1; k++) {
    const [ax, ay] = pts[k], [bx, by] = pts[k + 1];
    const L = Math.hypot(bx - ax, by - ay) || 1, nx = (-(by - ay) / L) * off, ny = ((bx - ax) / L) * off;
    out.push([ax + nx + 0, ay + ny + 0], [bx + nx + 0, by + ny + 0]); // + 0 turns -0 into 0
  }
  return out;
}

export function createDrawing(svg, { side, model, routing, onSelect, onView }) {
  const B = side.box;
  const base = { x: -20, y: -70, w: B.width + 40, h: B.length + 110 };
  let view = { ...base }, level = 0, sel = null, hiSegs = new Set();
  const nodes = routing.graph.nodes;

  const place = new Map(), pinXY = new Map(), pinDir = new Map();
  for (const lay of side.components) {
    const comps = [...model.comps.values()].filter((c) => layoutOf(side, c) === lay);
    const pl = comps.length ? placePlugs(lay.rect, comps) : null;
    if (!pl) continue;
    const a = lay.anchor ? nodes.get(lay.anchor) : null;
    for (const [c, b] of pl) {
      const right = a ? a.x >= b.x + b.w / 2 : true;
      place.set(c, { ...b, lay, right });
      for (const p of c.pins) { pinXY.set(p.key, [right ? b.x + b.w : b.x, b.y + b.head + (p.idx - 0.5) * b.pitch]); pinDir.set(p.key, right ? 1 : -1); }
    }
  }
  const lane = new Map([...routing.bundles].map(([id, ws]) => [id, new Map(ws.map((w, i) => [w.id, i]))]));

  const zoom = () => base.w / view.w;
  const levelOf = (z) => (z >= LEVELS.near ? 3 : z >= LEVELS.mid ? 2 : 1);

  function frame() {
    let s = `<rect x="0" y="0" width="${B.width}" height="${B.length}" fill="#1e2226" stroke="#889" stroke-width="1.5"/>`;
    s += `<rect x="${B.stegU[0]}" y="0" width="${B.stegU[1] - B.stegU[0]}" height="${B.length}" fill="#2a2f35" stroke="#556" stroke-width=".6"/>`;
    for (const v of B.notchesV) s += `<rect x="${B.stegU[0] - 2}" y="${v - 40}" width="${B.stegU[1] - B.stegU[0] + 4}" height="80" fill="#00bbff12" stroke="#0bf" stroke-width=".5" stroke-dasharray="2 2"/>`;
    for (const [a, b] of B.beamsV) s += `<rect x="-8" y="${a}" width="${B.width + 16}" height="${b - a}" fill="#ffffff08" stroke="#ffffff30" stroke-width=".5" stroke-dasharray="3 3"/>`;
    s += `<text x="${B.width / 2}" y="-58" fill="#aaa" font-size="9" text-anchor="middle">▲ Heck – Durchführungen in der hinteren Wand (Vorschlag)</text>`;
    s += `<text x="95" y="${B.length + 14}" fill="#aaa" font-size="9" text-anchor="middle">Steuerseite (rechts i. F.)</text>`;
    s += `<text x="335" y="${B.length + 14}" fill="#aaa" font-size="9" text-anchor="middle">Lastseite (links i. F.)</text>`;
    s += `<text x="${B.width / 2}" y="${B.length + 28}" fill="#aaa" font-size="9" text-anchor="middle">▼ vorn (Fahrer)</text>`;
    return s;
  }

  function wrapText(t, x0, y0, w, fs) {
    const maxc = Math.max(4, Math.floor(w / (fs * 0.55))), lines = [];
    let cur = '';
    for (const wd of t.split(' ')) { if ((cur + ' ' + wd).trim().length > maxc) { lines.push(cur); cur = wd; } else cur = (cur + ' ' + wd).trim(); }
    lines.push(cur);
    return lines.slice(0, 4).map((l, i) => `<text x="${x0 + w / 2}" y="${y0 + fs + 1 + i * (fs + 1)}" fill="#fff" font-size="${fs}" text-anchor="middle">${esc(l)}</text>`).join('');
  }

  function components() {
    let s = '';
    for (const c of side.components) {
      const [x0, y0, x1, y1] = c.rect, col = ST_CSS[c.status] ?? '#777';
      const on = sel?.kind === 'comp' && sel.id === c.id;
      s += `<g data-kind="comp" data-id="${esc(c.id)}" class="hit"><title>${esc(c.name)}</title>`;
      s += `<rect x="${x0}" y="${y0}" width="${x1 - x0}" height="${y1 - y0}" rx="2" fill="${col}${level === 1 ? '33' : '14'}" stroke="${on ? '#fff' : col}" stroke-width="${on ? 1.6 : 0.8}"/>`;
      if (level === 1) s += wrapText(c.name, x0, y0, x1 - x0, c.side === 'aus' ? 6 : 8);
      else { const fs = level === 2 ? 3.2 : 1.8; s += `<text x="${x0 + 1}" y="${y0 - 1}" fill="${col}" font-size="${fs}"${HALO(fs * 0.35)}>${esc(fit(c.name, x1 - x0, fs))}</text>`; }
      s += '</g>';
    }
    return s;
  }

  const pieceLen = ([p, q]) => Math.hypot(q[0] - p[0], q[1] - p[1]);
  function mm2Summary(ws) {
    const m = new Map();
    for (const w of ws) { const k = w.mm2 == null ? '?' : String(w.mm2).replace('.', ','); m.set(k, (m.get(k) ?? 0) + 1); }
    return [...m].map(([k, n]) => `${n}×${k}`).join(' ');
  }

  function bundles() {
    let s = '';
    for (const [id, seg] of routing.graph.segs) {
      const ws = routing.bundles.get(id) ?? [], n = ws.length;
      const pts = segPoints(seg, nodes), on = hiSegs.has(id) || (sel?.kind === 'seg' && sel.id === id);
      const width = level === 3 ? Math.max(1, n * LANE + 0.6) : Math.min(1.2 + Math.sqrt(n) * 1.1, 10);
      const op = level === 3 ? (on ? 0.35 : 0.12) : n ? 0.6 : 0.2;
      s += `<polyline data-kind="seg" data-id="${esc(id)}" class="hit" points="${pts.map((p) => p.join(',')).join(' ')}" fill="none" stroke="${on ? '#fc6' : '#8a9bb0'}" stroke-opacity="${op}" stroke-width="${r2(width)}" stroke-linejoin="round"><title>${esc(id)} · ${n} Adern</title></polyline>`;
      if (!n) continue;
      const [p, q] = pts.slice(1).map((pt, i) => [pts[i], pt]).sort((a, b) => pieceLen(b) - pieceLen(a))[0];
      const mx = (p[0] + q[0]) / 2, my = (p[1] + q[1]) / 2, vert = Math.abs(q[1] - p[1]) > Math.abs(q[0] - p[0]);
      const fs = level === 1 ? 5 : level === 2 ? 3 : 1.6;
      const long = `${id} · ${n} Adern · ${mm2Summary(ws)} mm²`;
      const txt = level === 1 || long.length * fs * 0.55 > pieceLen([p, q]) ? `${id} · ${n}` : long;
      s += `<text x="${mx}" y="${r2(my - width / 2 - 0.8)}" fill="#dde" font-size="${fs}" text-anchor="middle"${HALO(fs * 0.3)}${vert ? ` transform="rotate(-90 ${mx} ${my})"` : ''}>${esc(txt)}</text>`;
    }
    for (const [id, nd] of nodes) {
      if (nd.kind === 'abzweig' && routing.graph.adj.get(id).length >= 3) s += `<circle cx="${nd.x}" cy="${nd.y}" r="${level === 3 ? 0.6 : 1.4}" fill="#8a9bb0"/>`;
    }
    return s;
  }

  function plugs() {
    let s = '';
    for (const [c, b] of place) {
      const plug = isPlug(side, c), g = plug ? genderOf(c.label) : null, key = `${c.file}:${c.id}`;
      const on = sel?.kind === 'plug' && sel.id === key, fs = b.pitch * 0.75;
      s += `<g data-kind="plug" data-id="${esc(key)}" class="hit"><title>${esc(c.label)}</title>`;
      s += `<rect x="${r2(b.x)}" y="${r2(b.y)}" width="${r2(b.w)}" height="${r2(b.h)}" rx=".5" fill="${plug ? '#2b2b45' : '#222'}" stroke="${on ? '#fff' : plug ? '#aab' : '#555'}" stroke-width="${on ? 0.5 : 0.25}"/>`;
      const mark = g ? ` ${g === 'Stift' ? '▶' : g === 'Buchse' ? '◀' : '?'}` : '';
      const name = c.label.replace(/\s*\(.*$/, ''), lfs = Math.min(b.head * 0.55, (b.w - 0.8) / ((name.length + mark.length) * 0.55));
      s += `<text x="${r2(b.x + 0.4)}" y="${r2(b.y + b.head * 0.75)}" fill="#ddd" font-size="${r2(lfs)}">${esc(name)}${mark}</text></g>`;
      for (const p of c.pins) {
        const [x, y] = pinXY.get(p.key), pon = sel?.kind === 'pin' && sel.id === p.key;
        s += `<circle data-kind="pin" data-id="${esc(p.key)}" class="hit" cx="${r2(x)}" cy="${r2(y)}" r="${r2(b.pitch * (pon ? 0.45 : 0.28))}" fill="${pon ? '#fc6' : '#9cf'}"><title>${esc(`${p.idx} ${p.signal}`)}</title></circle>`;
        const tx = b.right ? x - 0.5 : x + 0.5;
        s += `<text x="${r2(tx)}" y="${r2(y + fs * 0.35)}" fill="#bbb" font-size="${r2(fs)}" text-anchor="${b.right ? 'end' : 'start'}">${p.idx}${level === 3 && p.signal ? ' ' + esc(p.signal.slice(0, 22)) : ''}</text>`;
      }
    }
    return s;
  }

  function wirePath(w) {
    const a = pinXY.get(w.a), b = pinXY.get(w.b), r = routing.routes.get(w.id);
    if (!a || !b) return null;
    const lead = (k, [x, y]) => [x + pinDir.get(k) * 1.5, y];
    if (!r || r.intern) return [a, lead(w.a, a), lead(w.b, b), b];
    const pts = [a, lead(w.a, a)];
    r.segs.forEach((id, i) => {
      const seg = routing.graph.segs.get(id);
      const lp = lanePoints(segPoints(seg, nodes), lane.get(id).get(w.id), routing.bundles.get(id).length);
      pts.push(...(seg.a === r.nodes[i] ? lp : lp.reverse()));
    });
    pts.push(lead(w.b, b), b);
    return pts;
  }

  function wires() {
    let s = '';
    for (const w of model.wires) {
      if (w.file !== 'Box') continue;
      const pts = wirePath(w);
      if (!pts) continue;
      const P = pts.map((p) => `${r2(p[0])},${r2(p[1])}`).join(' ');
      s += `<polyline data-kind="pin" data-id="${esc(w.a)}" class="hit" points="${P}" fill="none" stroke="${COLOR_CSS[w.color] ?? '#666'}" stroke-width=".45" stroke-linejoin="round"><title>${esc(`${w.colorName}${w.mm2 ? ` ${w.mm2} mm²` : ''} – ${w.label}`)}</title></polyline>`;
      if (w.stripeColor) s += `<polyline points="${P}" fill="none" stroke="${COLOR_CSS[w.stripeColor] ?? '#666'}" stroke-width=".45" stroke-dasharray="1 1" pointer-events="none"/>`;
    }
    return s;
  }

  function render() {
    let s = frame() + bundles() + components();
    if (level === 3) s += wires();
    if (level >= 2) s += plugs();
    svg.innerHTML = s;
  }

  function applyView(force = false) {
    svg.setAttribute('viewBox', `${r2(view.x)} ${r2(view.y)} ${r2(view.w)} ${r2(view.h)}`);
    const l = levelOf(zoom());
    if (force || l !== level) { level = l; render(); }
    onView?.({ zoom: zoom(), level });
  }

  function zoomAt(px, py, f) {
    const nw = Math.min(Math.max(view.w * f, base.w / 40), base.w * 1.2), k = nw / view.w;
    view = { x: px - (px - view.x) * k, y: py - (py - view.y) * k, w: nw, h: view.h * k };
    applyView();
  }

  const toSvg = (e) => new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse());

  svg.addEventListener('wheel', (e) => {
    e.preventDefault();
    const p = toSvg(e);
    zoomAt(p.x, p.y, Math.exp(e.deltaY * 0.0015));
  }, { passive: false });

  let drag = null;
  svg.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    drag = { sx: e.clientX, sy: e.clientY, v: { ...view }, k: 1 / svg.getScreenCTM().a, moved: false };
    svg.setPointerCapture(e.pointerId);
  });
  svg.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.sx, dy = e.clientY - drag.sy;
    if (!drag.moved && Math.hypot(dx, dy) < 4) return;
    drag.moved = true;
    view = { ...drag.v, x: drag.v.x - dx * drag.k, y: drag.v.y - dy * drag.k };
    applyView();
  });
  svg.addEventListener('pointerup', (e) => {
    const d = drag;
    drag = null;
    if (!d || d.moved) return;
    const t = document.elementFromPoint(e.clientX, e.clientY)?.closest('[data-kind]');
    if (t) onSelect?.({ kind: t.dataset.kind, id: t.dataset.id });
  });

  applyView(true);

  return {
    fit() { view = { ...base }; applyView(); },
    zoomBy(f) { zoomAt(view.x + view.w / 2, view.y + view.h / 2, f); },
    zoomTo([x0, y0, x1, y1]) {
      const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, ratio = base.h / base.w;
      const w = Math.max((x1 - x0) * 1.25, ((y1 - y0) * 1.25) / ratio, base.w / 40);
      view = { x: cx - w / 2, y: cy - (w * ratio) / 2, w, h: w * ratio };
      applyView();
    },
    setSelection(s, segs = new Set()) { sel = s; hiSegs = segs; render(); },
    get level() { return level; },
  };
}
