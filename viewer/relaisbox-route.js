// Bundle routing for the relay box drawing (pure, no DOM): sidecar nodes/segments -> graph,
// one shortest path per Box wire between the anchors of its two layout components, bundle contents, lengths.

export function layoutOf(side, comp) {
  if (comp.file !== 'Box') return null;
  return side.components.find((c) => (c.harness ?? []).some((r) => new RegExp(r).test(comp.label))) ?? null;
}

export function segPoints(seg, nodeById) {
  const a = nodeById.get(seg.a), b = nodeById.get(seg.b);
  return [[a.x, a.y], ...(seg.via ?? []), [b.x, b.y]];
}

export const polyLength = (pts) => pts.slice(1).reduce((s, p, i) => s + Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]), 0);

export function buildGraph(side) {
  const nodes = new Map((side.nodes ?? []).map((n) => [n.id, n]));
  const segs = new Map();
  const adj = new Map([...nodes.keys()].map((k) => [k, []]));
  const problems = [];
  for (const s of side.segments ?? []) {
    if (!nodes.has(s.a) || !nodes.has(s.b)) { problems.push(`Segment ${s.id}: Knoten fehlt (${s.a} / ${s.b})`); continue; }
    const len = polyLength(segPoints(s, nodes));
    segs.set(s.id, { ...s, len });
    adj.get(s.a).push({ seg: s.id, to: s.b, len });
    adj.get(s.b).push({ seg: s.id, to: s.a, len });
  }
  for (const c of side.components ?? []) {
    if (c.anchor && !nodes.has(c.anchor)) problems.push(`Bauteil ${c.id}: Anker ${c.anchor} fehlt`);
  }
  return { nodes, segs, adj, problems };
}

// Dijkstra; the graph is small (< 100 nodes), a linear scan for the minimum is enough.
export function shortestPath(graph, from, to) {
  if (!graph.nodes.has(from) || !graph.nodes.has(to)) return null;
  const dist = new Map([[from, 0]]), prev = new Map(), done = new Set();
  for (;;) {
    let cur = null;
    for (const [k, d] of dist) if (!done.has(k) && (cur === null || d < dist.get(cur))) cur = k;
    if (cur === null) return null;
    if (cur === to) break;
    done.add(cur);
    for (const e of graph.adj.get(cur)) {
      const d = dist.get(cur) + e.len;
      if (!dist.has(e.to) || d < dist.get(e.to)) { dist.set(e.to, d); prev.set(e.to, { node: cur, seg: e.seg }); }
    }
  }
  const segs = [], nodes = [to];
  for (let k = to; k !== from; k = prev.get(k).node) { segs.unshift(prev.get(k).seg); nodes.unshift(prev.get(k).node); }
  return { segs, nodes, len: dist.get(to) };
}

const round10 = (x) => Math.round(x / 10) * 10;

// Worst case: Manhattan distance from the anchor to the farthest corner of the component rect.
function farMm(graph, c) {
  const a = graph.nodes.get(c.anchor), [x0, y0, x1, y1] = c.rect;
  return Math.max(...[[x0, y0], [x1, y0], [x0, y1], [x1, y1]].map(([x, y]) => Math.abs(x - a.x) + Math.abs(y - a.y)));
}

export function routeWires(model, side, graph = buildGraph(side)) {
  const allow = side.rules?.wireAllowanceMm ?? 100;
  const routes = new Map(), bundles = new Map([...graph.segs.keys()].map((k) => [k, []]));
  const problems = [...graph.problems];
  for (const w of model.wires) {
    if (w.file !== 'Box') continue;
    const la = layoutOf(side, model.pins.get(w.a).comp), lb = layoutOf(side, model.pins.get(w.b).comp);
    if (!la || !lb) { problems.push(`Ader ohne Bauteil in der Zeichnung: ${w.label}`); continue; }
    if (la === lb) {
      const outside = la.side === 'aus';
      const lengthMm = outside ? null : round10((la.rect[2] - la.rect[0]) + (la.rect[3] - la.rect[1]) + 2 * allow);
      routes.set(w.id, { from: la.id, to: lb.id, segs: [], nodes: [], pathMm: 0, lengthMm, intern: true, outside });
      continue;
    }
    const p = shortestPath(graph, la.anchor, lb.anchor);
    if (!p) { problems.push(`Ader ohne Weg (${la.id} → ${lb.id}): ${w.label}`); continue; }
    routes.set(w.id, { from: la.id, to: lb.id, segs: p.segs, nodes: p.nodes, pathMm: p.len, lengthMm: round10(p.len + farMm(graph, la) + farMm(graph, lb) + 2 * allow), intern: false, outside: false });
    for (const s of p.segs) bundles.get(s).push(w);
  }
  return { routes, bundles, problems, graph };
}
