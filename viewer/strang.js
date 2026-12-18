export const COLOR_DE = {
  Black: 'schwarz', Brown: 'braun', Red: 'rot', Orange: 'orange', Yellow: 'gelb', Green: 'grün', Blue: 'blau',
  Violet: 'violett', Gray: 'grau', White: 'weiß', Pink: 'rosa', Tan: 'beige', Maroon: 'weinrot',
  'Light Yellow': 'hellgelb', 'Light Green': 'hellgrün', 'Light Blue': 'hellblau', 'Light Gray': 'hellgrau',
  Transparent: 'transparent', Shield: 'Schirm',
};

export const COLOR_CSS = {
  Black: '#1b1b1b', Brown: '#8a5a2b', Red: '#e23b3b', Orange: '#f08a24', Yellow: '#f2d13d', Green: '#2fa84f', Blue: '#2f6fe0',
  Violet: '#9a5ad6', Gray: '#9a9a9a', White: '#f4f4f4', Pink: '#f29ac4', Tan: '#d2b48c', Maroon: '#800000',
  'Light Yellow': '#fff6a8', 'Light Green': '#a8e6a8', 'Light Blue': '#a8d0ff', 'Light Gray': '#cfcfcf',
  Transparent: '#666', Shield: '#bbb',
};

export function colorName(w) {
  const base = COLOR_DE[w.color] ?? w.color ?? '?';
  return w.stripeColor ? `${base}-${COLOR_DE[w.stripeColor] ?? w.stripeColor}` : base;
}

const num = (s) => Number(s.replace(',', '.'));

export function parseLabel(label = '') {
  const mm = label.match(/(\d+(?:,\d+)?)\s*mm2/);
  const len = label.match(/ca\.\s*(\d+(?:,\d+)?)\s*m\b/);
  return {
    mm2: mm ? num(mm[1]) : null,
    lengthM: len ? num(len[1]) : null,
    colorOpen: /Farbe( vorn)? offen/.test(label),
  };
}

function endpoint(index, end) {
  const node = index.get(end.id);
  if (!node) return { comp: end.id, compLabel: `? ${end.id}`, pin: null, signal: '' };
  if (node.kind === 'connector') {
    const i = node.cavities.findIndex((c) => c.id === end.handle);
    const cav = node.cavities[i];
    return { comp: node.id, compLabel: node.label, pin: i >= 0 ? i + 1 : null, signal: (cav?.signal ?? '').replace(new RegExp(`^${i + 1}\\s+`), '') };
  }
  return { comp: node.id, compLabel: node.label, pin: null, signal: node.signal ?? '' };
}

export function parseHarness(doc) {
  const index = new Map();
  for (const c of doc.connectors ?? []) index.set(c.id, { kind: 'connector', id: c.id, label: c.label ?? c.id, cavities: c.cavities ?? [] });
  for (const t of doc.terminals ?? []) index.set(t.id, { kind: 'terminal', id: t.id, label: t.signal ? `Ringöse ${t.signal}` : 'Ringöse', signal: t.signal });
  let n = 0;
  for (const s of doc.splices ?? []) index.set(s.id, { kind: 'splice', id: s.id, label: `Spleiß ${++n}` });

  const wires = (doc.wires ?? []).map((w) => {
    const from = endpoint(index, w.source);
    const to = endpoint(index, w.target);
    return { id: w.id, color: w.color, stripeColor: w.stripeColor, colorName: colorName(w), label: w.identLabel ?? '', ...parseLabel(w.identLabel), from, to };
  });

  const groups = new Map();
  for (const w of wires) {
    const key = `${w.from.comp}>${w.to.comp}`;
    if (!groups.has(key)) groups.set(key, { key, from: w.from.compLabel, to: w.to.compLabel, wires: [] });
    groups.get(key).wires.push(w);
  }
  for (const g of groups.values()) g.wires.sort((a, b) => (a.from.pin ?? 99) - (b.from.pin ?? 99));

  return { title: doc.titleBlock?.title ?? '', wires, groups: [...groups.values()], cutList: cutList(wires) };
}

// Connector label convention: "Name (own part Buchse|Stift) ↔ counterpart Buchse|Stift [status]".
// Buchse = female (DT06 / socket contacts), Stift = male (DT04 / pin contacts).
export function parseConnector(label = '') {
  const m = label.match(/^(.*?)\s*\(([^)]*)\)\s*↔\s*(.+?)\s*\[([^\]]+)\]\s*$/);
  if (!m) return { name: label, own: null, ownGender: null, mate: null, mateGender: null, status: null };
  const g = (s) => (/Buchse/.test(s) ? 'Buchse' : /Stift/.test(s) ? 'Stift' : 'offen');
  return { name: m[1], own: m[2], ownGender: g(m[2]), mate: m[3], mateGender: g(m[3]), status: m[4] };
}

export function cutList(wires) {
  const m = new Map();
  for (const w of wires) {
    const key = `${w.colorName}|${w.mm2 ?? '?'}`;
    if (!m.has(key)) m.set(key, { colorName: w.colorName, color: w.color, stripeColor: w.stripeColor, mm2: w.mm2, count: 0, totalM: 0, unknownLength: 0 });
    const e = m.get(key);
    e.count++;
    if (w.lengthM == null) e.unknownLength++;
    else e.totalM = Math.round((e.totalM + w.lengthM) * 10) / 10;
  }
  return [...m.values()].sort((a, b) => (a.mm2 ?? 0) - (b.mm2 ?? 0) || a.colorName.localeCompare(b.colorName));
}

export const STRANG_BUNDLES = [
  { name: 'Kabelbaum Box ↔ Front', match: /^(X1B |X7 Box|CAN Box)/ },
  { name: 'Verlängerung Box ↔ Heck', match: /^X3 Box/ },
];

export function bundleWires(wires, defs) {
  const out = defs.map((d) => ({ name: d.name, sections: new Map() }));
  for (const w of wires) {
    const b = out.find((_, i) => defs[i].match.test(w.from.compLabel));
    if (!b) continue;
    if (!b.sections.has(w.from.comp)) b.sections.set(w.from.comp, { from: w.from.compLabel, wires: [] });
    b.sections.get(w.from.comp).wires.push(w);
  }
  return out.filter((b) => b.sections.size).map((b) => ({
    name: b.name,
    sections: [...b.sections.values()].map((s) => {
      const count = new Map();
      for (const w of s.wires) count.set(w.to.comp, (count.get(w.to.comp) ?? 0) + 1);
      const main = [...count.entries()].sort((a, c) => c[1] - a[1])[0][0];
      const wires = s.wires.map((w) => ({ ...w, branch: w.to.comp !== main })).sort((a, c) => (a.from.pin ?? 99) - (c.from.pin ?? 99));
      return { from: s.from, to: wires.find((w) => !w.branch).to.compLabel, wires };
    }),
  }));
}
