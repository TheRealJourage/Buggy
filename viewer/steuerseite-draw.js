// Drawing of the control side in mm (top view, Heck on top): box, angle wall with notches, the 3D-print trays,
// parts after relaisbox_inner.py / UM1724 (steuerseite-geo.js), every wire in its colour along its duct route.
// layoutControl() is pure and tested; zoom/pan/taps reuse createCarrierView of the carrier page.
import { COLOR_CSS } from './strang.js';
import { partShort, pinShortName } from './steuerseite.js';
import { BOX, CH, TRAYS, KASTEN, outlines, placePins, routeAll } from './steuerseite-geo.js';

const OPEN = '#f2d13d';
const ST_CSS = { gebaut: '#4caf50', festgelegt: '#2f8fe0', 'Plan User': '#b48ce8', Vorschlag: '#e8a33d', offen: '#e05555' };
const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// compact pin label inside the drawing
export function pinLabel(model, key, car) {
  const p = model.pins.get(key), L = p.comp.label;
  if (/^Nucleo CN10|^Treiberplatine ULN2003 Eingaenge/.test(L)) return p.signal.split(' ')[0].replace(/^([ABC])\s?IN/, '$1');
  if (/^Relaisbox-Nucleo J|^Treiberplatine JST/.test(L)) return String(p.idx);
  return pinShortName(model, key, car).replace(/^(Nucleo|FK-Block|Kl\.-15-Kasten|Speeduino|5-V-Wandler|Massebolzen|Hilfsrelais|Parkmodus-Relais|Anlasser-Relais|Brems-ODER|Dioden-ODER 5 V|ZL180|Kl\.-30-Schiene) ?\/?/, '');
}

export function layoutControl(cs, model, side) {
  const keys = new Set(cs.wires.flatMap((i) => [i.w.a, i.w.b]));
  const { pos, problems } = placePins(model, side, keys);
  const routes = routeAll(cs.wires, pos);
  // groups = one frame per part around its pins (plugs J1..J6, JST, relays, pigtails at the rear wall)
  const groups = [];
  const byComp = new Map();
  for (const k of keys) { const c = model.pins.get(k).comp; if (!byComp.has(c)) byComp.set(c, []); byComp.get(c).push(k); }
  for (const [c, ks] of byComp) {
    const xs = ks.map((k) => pos.get(k)?.[0]).filter((v) => v != null), ys = ks.map((k) => pos.get(k)?.[1]).filter((v) => v != null);
    if (!xs.length) continue;
    const mod = cs.modOfKey(ks[0]);
    groups.push({ comp: c, mod, keys: ks, rect: [Math.min(...xs) - 1.6, Math.min(...ys) - 1.6, Math.max(...xs) + 1.6, Math.max(...ys) + 1.6], name: partShort(c) });
  }
  return { width: BOX.w + 20, height: BOX.l + 30, pos, routes, groups, outlines: outlines(), problems, wires: new Map([...routes].map(([id, r]) => [id, r.pts])) };
}

function wireSvg(w, pts, cls) {
  const P = pts.map((p) => p.join(',')).join(' ');
  const open = !w.color || w.colorOpen;
  const base = open ? OPEN : COLOR_CSS[w.color] ?? '#888';
  const halo = w.color === 'Black' ? '#8a8a8a' : '#000';
  let s = `<g class="wire ${cls}" data-kind="wire" data-id="${esc(w.id)}">`;
  s += `<polyline points="${P}" fill="none" stroke="${halo}" stroke-width="0.8" stroke-linejoin="round"/>`;
  s += `<polyline points="${P}" fill="none" stroke="${base}" stroke-width="0.5" stroke-linejoin="round"${open ? ' stroke-dasharray="1.6 1"' : ''}/>`;
  if (w.stripeColor) s += `<polyline points="${P}" fill="none" stroke="${COLOR_CSS[w.stripeColor] ?? '#666'}" stroke-width="0.24" stroke-dasharray="1 1.2"/>`;
  s += `<polyline class="hit" points="${P}" fill="none" stroke="transparent" stroke-width="2.6"/>`;
  return s + '</g>';
}

const rect = ([x0, y0, x1, y1], attrs) => `<rect x="${x0}" y="${y0}" width="${Math.round((x1 - x0) * 100) / 100}" height="${Math.round((y1 - y0) * 100) / 100}" ${attrs}/>`;

export function renderControl(lay, cs, model, { selected = null, checked = () => false } = {}) {
  const hiW = selected?.wires ?? null, hiP = selected?.pins ?? null;
  const dim = (on) => (hiW && !on ? ' dim' : '');
  let s = '';
  // box, flange strips, angle wall with notches, seat beams
  s += rect([0, 0, BOX.w, BOX.l], 'fill="#1b1f23" stroke="#889" stroke-width="1"');
  s += rect([0, 0, BOX.flange, BOX.l], 'fill="#ffffff06" stroke="#556" stroke-width=".3" stroke-dasharray="2 2"');
  s += rect([BOX.w - BOX.flange, 0, BOX.w, BOX.l], 'fill="#ffffff06" stroke="#556" stroke-width=".3" stroke-dasharray="2 2"');
  let y = 0;
  for (const n of BOX.notches) { s += rect([BOX.steg[0], y, BOX.steg[1], n - BOX.notchW / 2], 'fill="#2a2f35" stroke="#667" stroke-width=".4"'); y = n + BOX.notchW / 2; }
  s += rect([BOX.steg[0], y, BOX.steg[1], BOX.l], 'fill="#2a2f35" stroke="#667" stroke-width=".4"');
  for (const n of BOX.notches) s += `<text x="${(BOX.steg[0] + BOX.steg[1]) / 2}" y="${n + 1.5}" class="t-ann" text-anchor="middle">Ausschnitt</text>`;
  for (const [a, b] of BOX.beams) s += rect([-6, a, BOX.w + 6, b], 'fill="none" stroke="#ffffff30" stroke-width=".4" stroke-dasharray="3 3"');
  s += `<text x="${BOX.w + 2}" y="${BOX.beams[0][0] - 1.5}" class="t-ann" text-anchor="end">Sitzquerbalken</text>`;
  s += `<text x="2" y="-4" class="t-cap">▲ Heck – hintere Stirnwand mit Durchführungen</text><text x="2" y="${BOX.l + 8}" class="t-cap">▼ vorn · links Außenwand (25 mm unter dem Flansch frei) · Mitte Winkelwand · rechts Lastseite</text>`;
  // load side (context only): carrier, fuse column, rail, ZL180
  s += rect([262, 195, 408, 497], 'fill="#23272c" stroke="#556" stroke-width=".5"');
  for (let n = 1; n <= 20; n++) {
    const row = Math.ceil(n / 2), cx = n % 2 ? 283 : 387, cy = 195 + (row - 0.5) * 30;
    s += rect([cx - 12, cy - 11, cx + 12, cy + 11], 'fill="#2c3138" stroke="#666" stroke-width=".3"') + `<text x="${cx}" y="${cy + 2}" class="t-relay" text-anchor="middle">${n}</text>`;
  }
  s += rect([326, 198, 344, 494], 'fill="#2e3238" stroke="#666" stroke-width=".3"') + `<text x="335" y="192" class="t-ann" text-anchor="middle">Sicherungen</text>`;
  s += rect([295, 60, 375, 190], 'fill="#4a2626" stroke="#a33" stroke-width=".5"') + '<text x="335" y="125" class="t-lbl" text-anchor="middle">Kl.-30-Schiene</text>';
  s += rect([300, 6, 370, 52], 'fill="#2c3138" stroke="#777" stroke-width=".5"') + '<text x="335" y="32" class="t-lbl" text-anchor="middle">ZL180</text>';
  s += rect(KASTEN.rect, 'fill="#2c3138" stroke="#777" stroke-width=".5"') + `<text x="${(KASTEN.rect[0] + KASTEN.rect[2]) / 2 + 2}" y="${KASTEN.rect[3] - 4}" class="t-ann" text-anchor="middle">Kl.-15-Kasten</text>`;
  s += '<text x="335" y="210" class="t-lbl" text-anchor="middle">Relaisträger (Lastseite)</text>';
  // trays of the 3D print
  for (const t of TRAYS) {
    s += rect([CH.x0, t.y0, CH.x1, t.y1], 'fill="#ffffff05" stroke="#4a8" stroke-width=".5" stroke-dasharray="4 2"');
    s += `<text x="${CH.x0 + 1.5}" y="${t.y0 + 5}" class="t-tray">${esc(t.name)}</text>`;
    if (t.fan) s += rect([CH.x0 + 2, t.y1 - t.fan, CH.x1 - 2, t.y1 - 2], 'fill="none" stroke="#4a8" stroke-width=".3" stroke-dasharray="1 1"') + `<text x="${(CH.x0 + CH.x1) / 2}" y="${t.y1 - 14}" class="t-ann" text-anchor="middle">Lüfterkammer 40 mm (Platz frei)</text>`;
  }
  // parts
  const STYLE = { board: 'fill="#1e3a2e" stroke="#5a8" stroke-width=".5"', sub: 'fill="#203026" stroke="#4a7" stroke-width=".35"', stlink: 'fill="#26332c" stroke="#4a7" stroke-width=".3"', usb: 'fill="#888" stroke="#ccc" stroke-width=".3"', header: 'fill="#111" stroke="#777" stroke-width=".3"', chip: 'fill="#151515" stroke="#777" stroke-width=".3"' };
  for (const o of lay.outlines) {
    const on = selected?.module && o.mod === selected.module;
    s += `<g data-kind="module" data-id="${esc(o.mod ?? '')}">${rect(o.rect, (STYLE[o.kind] ?? STYLE.board).replace(/stroke="[^"]+"/, on ? 'stroke="#8cf"' : '$&'))}`;
    if (o.kind === 'board') s += `<text x="${o.rect[0] + 1.2}" y="${o.rect[1] + 3.2}" class="t-board">${esc(o.name)}</text>`;
    if (o.kind === 'chip') s += `<text x="${(o.rect[0] + o.rect[2]) / 2}" y="${(o.rect[1] + o.rect[3]) / 2 + 0.7}" class="t-chip" text-anchor="middle">${esc(o.name)}</text>`;
    if (o.kind === 'header' || o.kind === 'stlink') s += `<text x="${(o.rect[0] + o.rect[2]) / 2}" y="${o.rect[1] - 0.8}" class="t-chip" text-anchor="middle">${esc(o.name)}</text>`;
    s += '</g>';
  }
  // morpho pins (all 2 x 19 per header, only for the look)
  for (const o of lay.outlines.filter((q) => q.kind === 'header')) {
    for (let r = 0; r < 19; r++) for (const dx of [1.27, 3.81]) s += `<circle cx="${o.rect[0] + dx}" cy="${o.rect[1] + 1.27 + r * 2.54}" r=".45" fill="#bb9"/>`;
  }
  // part frames (plugs, relays, pigtails) with their short name
  for (const g of lay.groups) {
    const pig = g.rect[1] < 6;
    const big = g.keys.length > 1 || pig;
    // parts that are one board of their own already carry the name in their outline
    if (!big || ['bremsoder', 'wandler', 'anlasser', 'fk', 'masse'].includes(g.mod)) continue;
    const on = g.keys.some((k) => hiP?.has(k));
    s += `<g class="${dim(on)}" data-kind="comp" data-id="${esc(g.comp.file + ':' + g.comp.id)}">${rect(pig ? [g.rect[0] - 1, -8, g.rect[2] + 1, 6] : g.rect, `fill="${pig ? '#1d2228' : 'none'}" stroke="${/offen/.test(g.comp.label) ? OPEN : '#9ab'}" stroke-width=".3"`)}`;
    s += `<text x="${g.rect[0]}" y="${pig ? -9.2 : g.rect[1] - 0.6}" class="t-grp">${esc(g.name)}</text></g>`;
  }
  // wires (highlighted last)
  const order = [...cs.wires].sort((a, b) => (hiW?.has(a.w.id) ? 1 : 0) - (hiW?.has(b.w.id) ? 1 : 0));
  for (const i of order) s += wireSvg(i.w, lay.wires.get(i.w.id), `${dim(hiW?.has(i.w.id))}${selected?.wire === i.w.id ? ' sel' : ''}${checked(i.w.id) ? ' done' : ''}`);
  // pins on top
  for (const [k, [x, y2]] of lay.pos) {
    const on = hiP?.has(k);
    const n = cs.wires.filter((i) => i.w.a === k || i.w.b === k).length;
    s += `<g class="${dim(on)}" data-kind="pin" data-id="${esc(k)}"><circle cx="${x}" cy="${y2}" r="${on ? 1.1 : 0.8}" fill="${on ? '#8cf' : '#ddd'}" stroke="#111" stroke-width=".25"/>`;
    s += `<text x="${x + 1.2}" y="${y2 - 0.6}" class="t-pin">${esc(pinLabel(model, k, cs.car))}</text>`;
    if (n > 1) s += `<circle cx="${x - 1.4}" cy="${y2 - 1.4}" r="1" fill="#f08a24" stroke="#111" stroke-width=".2"/><text x="${x - 1.4}" y="${y2 - 1.05}" class="t-split" text-anchor="middle">${n}</text>`;
    s += '</g>';
  }
  return s;
}
