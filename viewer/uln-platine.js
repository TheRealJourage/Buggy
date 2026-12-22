// ULN2003 driver board (Treiberplatine): what sits on every pin of the three DIP-16 sockets, read from Box.harness.
// Pure functions, no DOM: used by uln-platine.html and tests.
// Built (User 2026-11-07): 3 sockets side by side on a stripboard, inputs IN1-7 in the colours below, pull-downs, GND/COM.
// Festgelegt User 2026-12-22: strips run straight down from the chip pins; JST A/B/C sit directly below pins 16-11 of
// their own chip (JST pin k on the strip of OUTk = pin 17-k); pin 10 (OUT7) of each chip as a single wire to an external
// 3-pin plug off the board. Built like this (User 2026-12-22): chip order, 8 holes spacing, JST A/B/C, pin-10 wires; pull-down
// positions are not recorded.

export const IN_COLORS = [['Lila', '#b05fd8'], ['Grün', '#3cb44b'], ['Orange', '#f58231'], ['Weiß', '#eeeeee'], ['Gelb', '#ffe119'], ['Blau', '#4a7dff'], ['Grau', '#9a9a9a']];
// centre of each socket along the board (mm), seen from the component side with the inputs at the top. Mirror image of
// the steuerseite frame (there u runs the other way), so C (u = -21 there) is on the right here.
// 8 holes apart (built); offset from the board centre derived from the 3.9 mm free at the B end (measured 2026-12-22)
export const CHIP_U = { C: 19.6, A: -0.72, B: -21.04 };
// JST XH top-entry header: pitch 2.5 in 2.54 holes (0.2 mm over 6 pins, Hypothese), housing (n-1)*2.5 + 4.9 wide
// (JST XH catalogue: 6-pin 17.4) and 5.75 deep.
export const jstWidth = (n) => (n - 1) * 2.5 + 4.9;
export const JST_V = 11.43;                                     // hole row 3 below the output row (3.81 + 3 x 2.54)
export const OUT7_SOLDER_V = 6.35;                              // pin-10 wire: first hole below the socket (built 2026-12-22)
export const BOARD = { l: 62.4, w: 29.4, wMin: 28.8 };          // measured by the user 2026-12-22 (cut askew 29.4..28.8)
// right-angled XH headers, opening sideways: overhang 4.6 (34.0 - 29.4, measured), part on the board 5.2 (Hypothese)
export const PLUG = { out: 4.6, in: 5.2 };

// DIP-16 pin n -> position relative to the chip centre (mm), seen from the component side with the input row (1-8)
// at the top (v < 0, towards the Nucleo). Pins count counter-clockwise from the top, so pin 1 and the notch are at the
// RIGHT end, 1-8 run right to left, 9-16 back left to right; pin 17-k sits opposite pin k.
export const NOTCH_U = 10.2;
export function dipPin(n) {
  return n <= 8 ? [8.89 - (n - 1) * 2.54, -3.81] : [-8.89 + (n - 9) * 2.54, 3.81];
}

const ULN_IN = /^Treiberplatine ULN2003 Eingaenge/;
const JST = /^Treiberplatine JST XH (A|B|C|OUT7)\b/;

export function buildBoard(doc) {
  const conns = new Map(doc.connectors.map((c) => [c.id, c]));
  const cav = new Map();
  for (const c of doc.connectors) (c.cavities ?? []).forEach((cv, i) => cav.set(cv.id, { c, idx: i + 1, signal: cv.signal ?? '' }));
  const ends = (cavId) => doc.wires.filter((w) => w.source?.handle === cavId || w.target?.handle === cavId)
    .map((w) => ({ w, other: cav.get(w.source.handle === cavId ? w.target.handle : w.source.handle) }));
  const problems = [];
  const chips = { A: { name: 'A', pins: {} }, B: { name: 'B', pins: {} }, C: { name: 'C', pins: {} } };

  const inConn = doc.connectors.find((c) => ULN_IN.test(c.label));
  if (!inConn) problems.push('Treiberplatine ULN2003 Eingaenge fehlt');
  else inConn.cavities.forEach((cv) => {
    const m = cv.signal.match(/^([ABC]) IN(\d)/);
    if (!m) return problems.push(`Eingang ohne Kanal: ${cv.signal}`);
    const [, chip, k] = m;
    const e = ends(cv.id);
    if (e.length !== 1) problems.push(`${chip} IN${k}: ${e.length} Adern statt 1`);
    const src = e[0]?.other?.signal ?? '';
    const mm = src.match(/(P[A-H]\d+) (CN10-\d+)/);
    chips[chip].pins[+k] = { kind: 'in', k: +k, color: IN_COLORS[k - 1], mcu: mm?.[1] ?? '?', cn: mm?.[2] ?? '?', wire: e[0]?.w.identLabel ?? '' };
  });

  const jst = {};
  for (const c of doc.connectors) {
    const m = c.label.match(JST);
    if (!m) continue;
    const name = m[1];
    jst[name] = { name, label: c.label, pins: [] };
    c.cavities.forEach((cv, i) => {
      const s = cv.signal.match(/([ABC]) OUT(\d)/);
      const e = ends(cv.id);
      if (e.length > 1) problems.push(`JST ${name}/${i + 1}: ${e.length} Adern`);
      const tgt = e[0]?.other;
      const relay = tgt ? tgt.c.label.replace(/\s*\((Kleinrelais|innen|aussen)[^)]*\)\s*/, ' ').trim() : null;
      const pin = { jst: name, no: i + 1, chip: s?.[1], out: s ? +s[2] : null, target: relay, targetPin: tgt?.signal ?? null,
        wire: e[0]?.w.identLabel ?? null, color: e[0] ? [e[0].w.color, e[0].w.stripeColor].filter(Boolean).join('/') : null };
      jst[name].pins.push(pin);
      if (!s) return problems.push(`JST ${name}/${i + 1}: kein Kanal im Signal „${cv.signal}“`);
      const outPin = 17 - pin.out;
      if (chips[pin.chip].pins[outPin]) problems.push(`${pin.chip} OUT${pin.out} doppelt (JST ${name})`);
      chips[pin.chip].pins[outPin] = { kind: 'out', out: pin.out, jst: pin };
    });
  }
  for (const ch of Object.values(chips)) {
    ch.pins[8] = { kind: 'gnd' };
    ch.pins[9] = { kind: 'com' };
    for (let n = 1; n <= 16; n++) if (!ch.pins[n]) problems.push(`${ch.name} Pin ${n} unbelegt im Plan`);
    for (let k = 1; k <= 7; k++) {
      const i = ch.pins[k], o = ch.pins[17 - k];
      if (i && o && o.kind === 'out' && o.out !== k) problems.push(`${ch.name}: IN${k} liegt nicht gegenüber OUT${k}`);
    }
  }
  return { chips, jst, problems };
}

// Board coordinates (mm, u along the board, v across: input edge v < 0 towards the Nucleo, JST edge v > 0).
// mirror = view from the solder side (u flipped).
export function geo(mirror = false) {
  const f = mirror ? -1 : 1;
  const pin = (chip, n) => { const [du, dv] = dipPin(n); return [f * (CHIP_U[chip] + du), dv]; };
  return {
    pin,
    jst: (name, no) => [pin(name, 17 - no)[0], JST_V],
    jstBox: (name) => {
      const a = pin(name, 16)[0], b = pin(name, 11)[0], m = (jstWidth(6) - 12.5) / 2;
      return [Math.min(a, b) - m, Math.max(a, b) + m];
    },
    chip: (chip) => [f * CHIP_U[chip], 0],
    f,
  };
}
