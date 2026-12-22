// Overview map: which viewer page belongs to which area of the buggy.
// Positions/regions are in STEP model coordinates (mm): X = width, Y = height, Z = length (front = +Z).
// The STEP is an early rough model, so every region is only a rough marker, not a measurement.
// Mesh data/cad-full.json (not in git): buggy-cad/export_parts.py Baugr2TUV.STEP viewer/data/cad-full.json
// New viewer page? Add it to a zone below, tests/uebersicht.test.mjs fails otherwise.

export const KINDS = {
  kabel: { label: 'Verkabelung', color: '#e0a030' },
  bau: { label: 'Bau & Maße', color: '#5aa0e0' },
  plan: { label: 'Planung & Rechnung', color: '#8fc070' },
};

export const ZONES = [
  {
    id: 'front', name: 'Front & Licht', short: 'Front', at: [1020, 1300, 2100],
    region: [380, 940, 1790, 1660, 1300, 2240],
    note: 'Lage von Scheinwerfern, ABS, Unterdruckpumpe und Front-Sicherungsblock ist nicht erfasst, daher nur der Vorbau markiert.',
    doc: 'Kabelbaum-Übersicht.md, Bordnetz-Konzept.md',
    pages: [
      { f: 'hochstrom-front.html', t: 'Front-Kabelbaum Hochstrom', d: 'X1/X2, Front-Sicherungsblock, Servo, Licht', k: 'kabel' },
      { f: 'strang.html', t: 'Verkabelung: Farben, Längen, Stecker', d: 'Strang Box ↔ Front aus den .harness-Dateien, Zuschnitt, Abhaken', k: 'kabel' },
      { f: 'kabelbaum.html', t: 'Kabelbaum-Übersicht', d: 'Zonen, Leitungswege, Stecker X1–X8', k: 'kabel' },
    ],
  },
  {
    id: 'cockpit', name: 'Lenksäule & Armaturen', short: 'Lenksäule', at: [1020, 1660, 1250],
    region: [780, 1330, 880, 1260, 1670, 1560], view: [0.25, 0.45, -1], dist: 1300,
    note: 'Lenksäulen-Box aus lenkbox.js (Entwurf 2026-11-07). Lage im Rahmen, Lenkrad, Säule und Servo sind Hypothese.',
    doc: 'Kabelbaum-Übersicht.md (Lenksäulen-Box), SteeringControl.md, Werteliste.md',
    pages: [
      { f: 'nucleo-front.html', t: 'Front-Controller Lötplan', d: 'Nucleo-F446RE vorn, Steckplatinen, Pins', k: 'kabel' },
      { f: 'lenksaeule.html', t: 'Lenksäulen-Box', d: 'Armaturenbrett um die Lenksäule, Druckteile, Displays', k: 'bau' },
      { f: 'cockpit.html', t: 'Cockpit / Schaltpanels', d: 'Panels und Lenkrad-Tasten, Freigabe-Kette', k: 'plan' },
      { f: 'panel3d.html', t: 'Schaltpanels 3D', d: 'Druckteile der Panels', k: 'bau' },
      { f: 'displays.html', t: 'Rund-Displays', d: '3 × GC9A01, Belegung, Notbetrieb', k: 'plan' },
      { f: 'pi-dash.html', t: 'Pi-Fahrdisplay', d: 'Entwürfe 7"-Display', k: 'plan' },
    ],
  },
  {
    id: 'pedal', name: 'Fußraum & Kupplung', short: 'Pedale', at: [1020, 1150, 1640],
    region: [860, 990, 1560, 1190, 1250, 1720], view: [1, 0.3, -0.45], dist: 1100,
    note: 'Kupplungspedal links nach Hallenfoto (25 mm Rohr, 210 mm hoch, 30 mm über dem Boden). Bremse und Gas nur angedeutet.',
    doc: 'Druckluftanlage.md (Kupplungsschalter S1/S2)',
    pages: [
      { f: 'kupplung.html', t: 'Kupplungspedal: 2 Mikroschalter', d: 'Skizze nach Hallenfoto, Pedalwege', k: 'plan' },
      { f: 'kupplungsschalter.html', t: 'Kupplungsschalter 3D', d: 'Druckteil mit STL', k: 'bau' },
    ],
  },
  {
    id: 'box', name: 'Relaisbox (unter Beifahrersitz)', short: 'Relaisbox', at: [1010, 1085, -190],
    region: [795, 974, -441, 1225, 1089, 59], detail: 'uebersicht-relaisbox.html',
    doc: 'Relaisbox.md, Strombilanz.md',
    pages: [
      { f: 'relaisbox-plan.html', t: 'Verkabelungsplan Relaisbox', d: 'Bauteile anklicken, jede Ader vom Pin bis zur Lampe', k: 'kabel' },
      { f: 'relaistraeger.html', t: 'Relaisträger: Verdrahtung', d: 'Ader für Ader am Relaisträger, Häkchen', k: 'kabel' },
      { f: 'steuerseite.html', t: 'Steuerseite: Verdrahtung', d: 'Module, Kanäle, Schnittlängen, Häkchen', k: 'kabel' },
      { f: 'relaistreiber.html', t: 'Relaistreiber ULN2003', d: 'Schaltplan Treiberplatine', k: 'kabel' },
      { f: 'uln-platine.html', t: 'ULN-Platine: Bestückung', d: 'Chips, Pins, Eingangsadern, JST-Stecker → Spule 85', k: 'kabel' },
      { f: 'nucleo-heck.html', t: 'Nucleo Relaisbox Lötplan', d: 'CN7-Steckplatine, Pins', k: 'kabel' },
      { f: 'hw184-umbau.html', t: 'HW-184 als CAN-Transceiver', d: 'Notlösung: TJA1050 an 5 V, Nucleo 3,3 V', k: 'kabel' },
      { f: 'verkabelung.html', t: 'Speeduino Verkabelung', d: 'Speeduino sitzt in der Box: Pins zum Motor', k: 'kabel' },
      { f: 'relaisbox.html', t: 'Relaisbox-Gehäuse', d: 'Wanne, Deckel, Einbauraum', k: 'bau' },
      { f: 'relaisbox-blech.html', t: 'Relaisbox Blechteile', d: 'Biegemuster, DXF', k: 'bau' },
      { f: 'relaisbox-blech3d.html', t: 'Relaisbox Biegemuster 3D', d: 'Blech gefaltet', k: 'bau' },
      { f: 'wannen.html', t: 'Steuerseite: Wannen drucken', d: 'PETG-Wannen der Steuerseite, Druckteile', k: 'bau' },
    ],
  },
  {
    id: 'motor', name: 'Motor VR6 & Speeduino', short: 'Motor', at: [900, 1650, -1000],
    region: [485, 941, -1337, 1300, 1660, -674],
    doc: 'Speeduino/Verkabelung.md, Speeduino/Start-Tune.md, Ansaugung.md, Kühlkreislauf.md',
    pages: [
      { f: 'verkabelung.html', t: 'Speeduino Verkabelung', d: 'Pin-Verteilung, Sensoren, Aktoren', k: 'kabel' },
      { f: 'loetplan.html', t: 'Lötplan Öldruck + G22', d: 'Öldrucksensor und Geschwindigkeitsgeber', k: 'kabel' },
      { f: 'handbuch.html', t: 'Speeduino-Handbuch: VR-Modul', d: 'Auszug Kurbelsensor', k: 'plan' },
      { f: 'ansaugung.html', t: 'Ansaugbrücke v2', d: 'Übergang K100-Klappen → Kopf, STL', k: 'bau' },
      { f: 'flansch-abdruck.html', t: 'Flanschabdruck Ansaugbrücke', d: 'Abdruck gegen STEP, Dichtungsnut', k: 'bau' },
      { f: 'kuehlkreislauf.html', t: 'Kühlkreislauf', d: 'K1–K14, L1–L5', k: 'plan' },
      { f: 'luefter.html', t: 'Lüftermodul J293', d: 'Prüfstand, PWM-Ansteuerung', k: 'kabel' },
    ],
  },
  {
    id: 'shift', name: 'Getriebe & Schaltung', short: 'Schaltung', at: [1550, 1300, -1000],
    region: [1300, 941, -1337, 1799, 1577, -674],
    doc: 'Druckluftanlage.md, Zylinderbox.md, Getriebe.md',
    note: 'Einbauort der Zylinderbox noch offen. Welche Seite des Motorblocks im Modell das Getriebe ist, ist nicht geprüft.',
    pages: [
      { f: 'index.html', t: 'Pneumatische Schaltung 3D', d: 'Aufbau + Simulation der Schaltlogik', k: 'plan' },
      { f: 'auslegung.html', t: 'Auslegung Schaltzylinder', d: 'Neuberechnung 2026-10-24', k: 'plan' },
      { f: 'messung.html', t: 'Schaltung vermessen', d: 'Messformular Wege und Kräfte', k: 'plan' },
      { f: 'zylinderbox.html', t: 'Zylinderbox Bauplan', d: 'Edelstahl-Wanne, Zylinder', k: 'bau' },
      { f: 'zylinderbox-ventile.html', t: 'Ventile in der Zylinderbox', d: 'Ventilstapel', k: 'bau' },
      { f: 'zeichnungen.html', t: 'Zylinderbox Zeichnungssatz', d: 'Zeichnungen, PDF', k: 'bau' },
      { f: 'ventilbox.html', t: 'Elektronik-Koffer Montageplatte', d: 'Gangschaltungs-Controller', k: 'bau' },
      { f: 'ventilbox3d.html', t: 'Elektronik-Koffer 3D', d: 'Koffer mit Platte', k: 'bau' },
      { f: 'hw039.html', t: 'HW-039 BTS7960', d: 'H-Brücke (EPB), Maße, STEP/STL', k: 'bau' },
    ],
  },
  {
    id: 'rear', name: 'Heck, Abgas & Räder hinten', short: 'Heck', at: [1010, 1050, -1600],
    region: [150, 940, -1641, 1900, 1400, -1337],
    doc: 'Abgasanlage.md, ABS.md, Kabelbaum-Übersicht.md (X3, X8)',
    pages: [
      { f: 'abgas-heck.html', t: 'Abgasanlage hinter dem VR6', d: 'Bauraum nach Halle-Maßen', k: 'bau' },
      { f: 'abgas.html', t: 'Abgasanlage im Heck', d: 'Krümmer, Y, Kats', k: 'plan' },
      { f: 'abs-fuehler.html', t: 'ABS-Fühler hinten', d: 'Radlager-Würfel, Abstandshalter', k: 'bau' },
      { f: 'cad-heck.html', t: 'Heck aus dem CAD-Modell', d: 'STEP-Auslese, nur Grobaufbau', k: 'bau' },
      { f: 'strang.html', t: 'Verkabelung: Farben, Längen, Stecker', d: 'X3 Box → Heck, X8 Anhängersteckdose', k: 'kabel' },
    ],
  },
];

export const WHOLE = {
  name: 'Ganzes Fahrzeug',
  pages: [
    { f: 'kabelbaum.html', t: 'Kabelbaum-Übersicht', d: 'Draufsicht mit allen Zonen und Steckern', k: 'kabel' },
    { f: 'strang.html', t: 'Verkabelung: Farben, Längen, Stecker', d: 'alle .harness-Dateien, Zuschnittliste', k: 'kabel' },
  ],
};

export function allPages() {
  const seen = new Map();
  for (const z of [...ZONES, WHOLE]) for (const p of z.pages) if (!seen.has(p.f)) seen.set(p.f, p);
  return [...seen.values()];
}

export function zonesOf(file) {
  return ZONES.filter((z) => z.pages.some((p) => p.f === file)).map((z) => z.id);
}

export function matches(p, kind, query) {
  if (kind && p.k !== kind) return false;
  if (!query) return true;
  const q = query.toLowerCase();
  return (p.t + ' ' + p.d + ' ' + p.f).toLowerCase().includes(q);
}

// --- Relaisbox detail (uebersicht-relaisbox.html). Parts come from relaisbox-plan.json (same source as the wiring plan).
// Placement in the STEP model: under the passenger seat where the model has a box (solid 172); box x = across, y = from the rear end.
export const BOX_PLACE = { x0: 795, y0: 974, z0: -441, height: 115 };
export const boxToModel = (x, y, h = 0) => [BOX_PLACE.x0 + x, BOX_PLACE.y0 + h, BOX_PLACE.z0 + y];

export const BOX_AREAS = {
  body: {
    name: 'Gehäuse', color: '#9aa3ad', doc: 'Relaisbox.md (Gehäuse, Maßblatt, Deckel)',
    pages: ['relaisbox.html', 'relaisbox-blech.html', 'relaisbox-blech3d.html'],
  },
  last: {
    name: 'Lastseite (Leistung)', color: '#e0a030', doc: 'Relaisbox.md (Relaisbelegung), Strombilanz.md (Sicherungen)',
    pages: ['relaistraeger.html', 'relaisbox-plan.html', 'strang.html?f=Box'],
  },
  steuer: {
    name: 'Steuerseite (Elektronik)', color: '#5aa0e0', doc: 'Relaisbox.md (Steuerseite, Pinbelegung)',
    pages: ['steuerseite.html', 'wannen.html', 'nucleo-heck.html', 'relaistreiber.html', 'verkabelung.html'],
  },
  aus: {
    name: 'Stecker an der Heckwand', color: '#b58ad6', doc: 'Kabelbaum-Übersicht.md (Schnittstellen X1–X8)',
    pages: ['strang.html?f=Box', 'strang.html?f=Strang', 'kabelbaum.html', 'hochstrom-front.html'],
  },
};

// s = short label in the drawing, l = pages for this part (the wiring plan relaisbox-plan.html#c=<id> is always added)
export const BOX_PARTS = {
  schiene: { s: 'Kl.-30-Schiene', l: ['relaistraeger.html'] },
  zl180: { s: 'ZL180 Kl. 15', l: ['relaistraeger.html'] },
  traeger: { s: 'Relaisträger 20 Relais + 2 Sicherungskästen', l: ['relaistraeger.html'] },
  speeduino: { s: 'Speeduino', l: ['verkabelung.html', 'handbuch.html', 'steuerseite.html'] },
  nucleo: { s: 'Nucleo F446RE', l: ['nucleo-heck.html', 'steuerseite.html'] },
  uln: { s: 'ULN', l: ['relaistreiber.html', 'steuerseite.html'] },
  klein: { s: 'Kleinrelais', l: ['steuerseite.html'] },
  bremsoder: { s: 'Brems-ODER', l: ['steuerseite.html'] },
  masse: { s: 'Masse', l: ['steuerseite.html'] },
  wandler: { s: '5 V', l: ['steuerseite.html'] },
  kl15: { s: 'Kl.-15-Kasten', l: ['steuerseite.html'] },
  fk: { s: 'FK1–5', l: ['steuerseite.html'] },
  anlasser: { s: 'Anlasser', l: ['steuerseite.html'] },
  luefter: { s: 'Lüfter', l: ['steuerseite.html'] },
  d_x1b: { s: 'X1B', l: ['strang.html?f=Strang', 'hochstrom-front.html'] },
  d_x8: { s: 'X8', l: ['strang.html?f=Box'] },
  d_x3: { s: 'X3', l: ['strang.html?f=Strang'] },
  d_bat: { s: 'Bat', l: ['relaistraeger.html'] },
  d_x2: { s: 'X2', l: ['hochstrom-front.html'] },
  d_kl50: { s: 'Kl50', l: ['steuerseite.html'] },
  d_mot: { s: 'Motor', l: ['relaistraeger.html'] },
  d_gnd: { s: 'Masse', l: ['steuerseite.html'] },
  d_x5: { s: 'X5', l: ['verkabelung.html'] },
  d_x7: { s: 'X7', l: ['strang.html?f=Lenkbox', 'nucleo-front.html'] },
  d_can: { s: 'CAN', l: ['nucleo-front.html', 'nucleo-heck.html'] },
  d_sig: { s: 'Signale', l: ['steuerseite.html'] },
};

const LINK_SUFFIX = { Box: 'Datei Relaisbox', Strang: 'Datei Strang Box ↔ Front/Heck', Lenkbox: 'Datei Lenkbox' };
export function linkInfo(href) {
  const [file, query] = href.split('?');
  const p = WHOLE.pages.find((x) => x.f === file) || allPages().find((x) => x.f === file);
  const f = query && new URLSearchParams(query).get('f');
  return { href, t: p ? p.t + (f ? ` (${LINK_SUFFIX[f] || f})` : '') : file, d: p ? p.d : '', k: p ? p.k : 'plan' };
}

// --- steering column and pedals in the STEP model (all placements are hypotheses, see zone notes)
// lenkbox.js frame: u = forward from the driver-side front face, y = lateral (+ = left = +X here), z = up from the free-space bottom.
export const STEER = {
  origin: [1020, 1420, 1195],      // u = 0 / y = 0 / z = 0 in model mm, just ahead of the dashboard hoop (solids 94-101)
  wheel: { at: [1020, 1475, 900], r: 160, tube: 14 },
  columnEnd: [1020, 1455, 1560],
  servo: { at: [1020, 1455, 1470], size: [150, 140, 170] },
};
const FLOOR_Y = 990;               // top of the floor tubes in the model
export const PEDALS = [
  { name: 'Kupplung', x: 1132, measured: true },
  { name: 'Bremse', x: 1010, measured: false },
  { name: 'Gas', x: 900, measured: false },
].map((p) => ({ ...p, w: 25, y0: FLOOR_Y + 30, h: 210, z: 1660, lean: 12 }));

// --- cable routes (Kabelbaum-Übersicht.md „Leitungswege“). Left = +X, right = −X (driving direction +Z).
// Festgelegt (User 2026-12-22): all harnesses run on the right (passenger side); only the winch cables run left.
// `wires`: sections shown when a route is clicked, taken from the .harness files (re = connector label, to = optional far end).
// A point 'plug:<id>' is the box plug from relaisbox-plan.json. Everything not named in `src` is an assumption by Claude.
// `marks`: points along a route (i = index into points, negative from the end) drawn as plug or device; `tail`: from this index on the route is another cable, drawn in tail.color.
export const BATTERY = { solid: 132, region: [1060, 990, -730, 1302, 1190, -555], note: 'quadratischer Kasten quer unter dem Alutank (User 2026-12-22), STEP-Teil 132' };
const LAMP = '#fff4c2';
const F = 1005;                     // cable height along the floor tubes
export const ROUTES = [
  // measured = length the user measured on the vehicle, cable = length of a bought cable; both are shown next to the drawn length
  {
    id: 'front', name: 'Box ↔ Front (X1B, X7, CAN, USB Tacho-Pi)', color: '#f2c14e', measured: 2.2,
    src: 'ein Kabelbaum Box → vorn (User 2026-12-17), ca. 2,20 m (gemessen 2026-12-13); Abzweige nach 40 und 100 cm (Halle 2026-12-18)',
    guess: 'Weg am rechten Bodenrohr und Lage X1 an der Spritzwand angenommen; Front-Strang und Lage des Abzweig-Splitters stimmen laut User (2026-12-22) nicht ganz, bewusst so gelassen',
    pts: ['plug:d_x1b', [1205, F, -500], [735, F, -500], [735, F, 360], [795, F, 1165], [850, F, 1700], [920, 1060, 1735]],
    wires: [
      { n: 'X1B → X1 vorn (Licht, Blinker, Servo, Kl. 30)', f: 'Strang', re: /^X1B /, to: /^X1 Front/ },
      { n: 'X7 → Lenkbox (Zündung, Start, 5 V, Bremslicht-Not)', f: 'Strang', re: /^X7 Box/ },
      { n: 'CAN + 5 V große Schiene → Front', f: 'Strang', re: /^CAN Box/ },
      { n: 'Abzweige Mitte (X1B/9, X1B/10)', f: 'Strang', re: /^X1B /, to: /^Abzweig/ },
    ],
    extra: 'USB-Kabel Speeduino → Tacho-Pi läuft laut Festlegung 2026-11-06 von der Box zur Lenksäule (Weg nicht festgelegt, keine Ader in den .harness-Dateien).',
  },
  // Hoops in the STEP: hoop B behind the passenger at Z ≈ −535 (solids 116–119), hoop A behind the driver at Z ≈ 365 (105–108), right legs at X ≈ 643.
  { id: 'fern', name: 'Abzweig X1B/9 Zusatz-Fernlicht', color: '#f2c14e', branchOf: 'front', near: [643, F, -535], measuredAt: 0.4,
    src: 'Austritt nach 40 cm (Halle 2026-12-18); Fernlichter oben auf dem Bügel hinter dem Beifahrer, Kabel läuft dort nur hoch (User 2026-12-22)',
    guess: 'Weg am rechten Bügelbein angenommen', abs: [[643, 1055, -535], [643, 1450, -535], [643, 1964, -535], [1020, 2111, -535]],
    marks: [{ i: 1, t: 'Stecker Kabelbaum ↔ Lampenkabel, ca. 5 cm über dem Boden (User 2026-12-22)' }], tail: { from: 1, color: LAMP, t: 'Lampenkabel' },
    wires: [{ n: 'X1B/9 Zusatz-Fernlicht', f: 'Strang', re: /^X1B /, to: /Zusatz-Fern/ }] },
  { id: 'offroad', name: 'Abzweig X1B/10 Offroad Mitte', color: '#f2c14e', branchOf: 'front', near: [643, F, 365], measuredAt: 1.0,
    src: 'Austritt nach 100 cm (Halle 2026-12-18); Offroad-Scheinwerfer oben auf dem Bügel hinter dem Fahrer, eigenes Lampenkabel am rechten Bein runter bis zum Kabelbaum (User 2026-12-22)',
    guess: '', abs: [[643, 1055, 365], [643, 1450, 365], [643, 1970, 365], [1020, 2111, 365]],
    marks: [{ i: 1, t: 'Stecker Kabelbaum ↔ Lampenkabel, ca. 5 cm über dem Boden (User 2026-12-22)' }], tail: { from: 1, color: LAMP, t: 'Lampenkabel' },
    wires: [{ n: 'X1B/10 Offroad Mitte', f: 'Strang', re: /^X1B /, to: /Offroad Mitte/ }] },
  { id: 'lenk', name: 'Abzweig X7 + CAN → Lenksäulen-Box', color: '#f2c14e', branchOf: 'front', atZ: 1200,
    src: 'X7 und CAN enden an der Lenkbox (Kabelbaum-Übersicht.md)', guess: 'Abzweigpunkt angenommen', abs: [[1020, 1420, 1260]],
    wires: [{ n: 'X7 → Lenkbox', f: 'Strang', re: /^X7 Box/ }, { n: 'CAN + 5 V → Front', f: 'Strang', re: /^CAN Box/ }] },
  {
    id: 'x2', name: 'X2 Kl. 15 16 mm² → Front-Sicherungsblock', color: '#e05a4f',
    src: 'Box → Front-Sicherungsblock (Kabelbaum-Übersicht.md)', guess: 'Weg wie der Front-Strang angenommen, Lage Sicherungsblock unbekannt',
    pts: ['plug:d_x2', [1106, F - 20, -510], [760, F - 20, -510], [760, F - 20, 360], [820, F - 20, 1165], [875, F - 20, 1700]],
    wires: [{ n: 'X2 16 mm² Kl. 15 (Box F30 → Bolzen vorn)', f: 'Front', re: /^Ringöse X2 Box/ }, { n: 'Front-Sicherungsblock: Abgänge', f: 'Front', re: /^Front-Sicherungen \(X2\)/ }],
  },
  {
    id: 'x3', name: 'X3 Box → Heck (Verlängerung)', color: '#4fb0e0', measured: 1.4,
    src: 'ca. 1,4 m ab Box (gemessen 2026-12-19); von der Box hoch und schräg nach hinten oben, dort beginnt der Heckkabelbaum (User 2026-12-22)',
    guess: 'genauer Weg an der Schrägstrebe (STEP-Teil 62) angenommen',
    pts: ['plug:d_x3', [1172, F, -500], [700, F, -500], [643, 1060, -540], [630, 1390, -709], [300, 1830, -1265]],
    marks: [{ i: -1, t: 'Stecker X3-Verlängerung ↔ Heckkabelbaum, oben hinten rechts (User 2026-12-22)' }],
    wires: [{ n: 'X3 Verlängerung Box → Heck', f: 'Strang', re: /^X3 Box/ }],
  },
  {
    id: 'heck', name: 'Heckkabelbaum (verbaut)', color: '#f28db2',
    src: 'verbaut; beginnt am Stecker oben hinten rechts, die Lichter sitzen oben, zwei untere Lichter über einen Mittelsteg von oben versorgt, unten verteilt nur nach rechts (User 2026-12-22)',
    guess: 'Lage der Lichter und des Mittelstegs angenommen (Mittelsteg fehlt im STEP)',
    pts: [[300, 1830, -1265], [1790, 1830, -1265], [1020, 1830, -1265], [1020, 1300, -1615], [830, 1300, -1615]], noLength: true,
    wires: [{ n: 'Heckkabelbaum', f: 'Heck', re: /./ }],
  },
  {
    id: 'x8', name: 'X8 Anhängersteckdose → Box (eigener Kabelbaum)', color: '#8fd16a', cable: 2.0,
    src: 'eigener Kabelbaum, 2-m-Kabel reicht bis zur Box (User 2026-12-20); AHK hinten mittig, Kabel am oberen Längsrohr von hinten nach vorn, am Knick runter zur Box; hinten endet es mittig 5–10 cm über dem Boden (User 2026-12-22)',
    guess: 'oberes Längsrohr = STEP-Teil 50/76 (Y ≈ 1390) angenommen, Lage Steckdose angenommen',
    pts: ['plug:d_x8', [1209, F + 20, -515], [700, F + 20, -515], [655, 1060, -560], [630, 1390, -709], [630, 1390, -1600], [1010, 1365, -1630], [1010, 1070, -1690]],
    wires: [{ n: 'X8 an der Box (Box-Seite)', f: 'Box', re: /^X8 Pigtail/ }],
    extra: 'Der Anhänger-Kabelbaum selbst (Steckdose → X8) steht noch in keiner .harness-Datei.',
  },
  {
    id: 'x5', name: 'X5 Motorkabelbaum', color: '#c47ee0',
    src: 'Sammelpunkt mittig vor dem Motor unten → unter den Beifahrersitz in die Box (Kabelbaum-Übersicht.md)', guess: 'Weg in den Motor angenommen',
    pts: ['plug:d_x5', [890, 965, -500], [1010, 960, -690], [1000, 1100, -900]],
    wires: [{ n: 'X5 Leistung (Motor-Gruppe)', f: 'Box', re: /^Durchfuehrung Motor-Gruppe/ }],
    extra: 'Die Speeduino-Adern zum Motor stehen nicht in den .harness-Dateien, sondern in der Speeduino-Verkabelung (verkabelung.html).',
  },
  {
    id: 'tank', name: 'Signale: Tankgeber', color: '#9aa3ad',
    src: 'Tank = Kiste hinter dem Beifahrersitz (User 2026-11-04)', guess: 'Weg angenommen',
    pts: ['plug:d_sig', [826, F, -500], [800, 1000, -600]],
    wires: [{ n: 'Tankgeber', f: 'Box', re: /^Tankgeber/ }],
  },
  {
    id: 'bat', name: 'Batterie Kl. 30 → Box', color: '#e05a4f',
    src: 'Batterie = quadratischer Kasten quer unter dem Alutank (User 2026-12-22)', guess: 'Pol-Lage angenommen',
    pts: ['plug:d_bat', [1139, F, -500], [1180, 1150, -552]],
    wires: [{ n: 'Batterie-Zuleitung und Masseband', f: 'Box', re: /^(Durchfuehrung Batterie|Masseband)/ }],
  },
  {
    id: 'winde', name: 'Seilwinde → Batterie (2 dicke Kabel)', color: '#ff8a3d',
    src: 'links rum direkt zur Batterie, nicht durch die Box (Festgelegt User 2026-10-24); Winden-Elektrikbox innen hinten auf AHK-Höhe, Kabel hoch zur Mittelkante, dann spiegelbildlich zum Anhängerkabel am linken oberen Längsrohr nach vorn zur Batterie (User 2026-12-22)',
    guess: 'Lage der Winden-Box und Anschluss an der Batterie angenommen',
    pts: [[1060, 1100, -1585], [1040, 1365, -1625], [1410, 1390, -1600], [1410, 1390, -709], [1390, 1160, -650], [1305, 1160, -640]],
    marks: [{ i: 0, t: 'Winden-Elektrikbox (im Fahrzeug, AHK-Höhe)', kind: 'dev' }],
    extra: 'Winden-Kabel stehen in keiner .harness-Datei. Die Winde bleibt links rum (Festlegung 2026-10-24).',
  },
  {
    id: 'x4', name: 'X4 Rückfahrkamera → Pi vorn (AV)', color: '#5ad1c8',
    src: 'Kamera am T-Punkt oben hinten, wo der Mittelsteg abzweigt; Kabel parallel zum oberen Heckkabelbaum, wie X3 die Seite runter, dann parallel zum Front-Strang nach vorn; Verwendung vorn offen (User 2026-12-22)',
    guess: 'Ende vorn offen, dort am Front-Strang-Ende gezeichnet; läuft laut User (2026-12-22) wahrscheinlich hoch mit in die Box, nicht eingezeichnet',
    pts: [[1020, 1800, -1250], [325, 1800, -1250], [655, 1372, -712], [668, 1060, -545], [712, F + 15, -520], [712, F + 15, 360], [772, F + 15, 1165], [827, F + 15, 1700]],
    marks: [{ i: 0, t: 'Rückfahrkamera (T-Punkt Mittelsteg)', kind: 'dev' }],
    extra: 'AV-Kabel, Steckertyp offen, in keiner .harness-Datei.',
  },
];

const plugPos = (plan, id) => {
  const c = plan.components.find((x) => x.id === id);
  if (!c) throw new Error(`plug ${id} not in relaisbox-plan.json`);
  const [x0, y0, x1, y1] = c.rect;
  return boxToModel((x0 + x1) / 2, (y0 + y1) / 2, 40);
};
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
export const polyLength = (pts) => pts.slice(1).reduce((s, p, i) => s + dist(pts[i], p), 0);
function pointAt(pts, m) {
  let left = m;
  for (let i = 1; i < pts.length; i++) {
    const d = dist(pts[i - 1], pts[i]);
    if (left <= d) return pts[i - 1].map((v, k) => v + (pts[i][k] - v) * (left / d));
    left -= d;
  }
  return pts[pts.length - 1];
}
function pointAtZ(pts, z) {
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i];
    if ((a[2] - z) * (b[2] - z) <= 0 && a[2] !== b[2]) return a.map((v, k) => v + (b[k] - v) * ((z - a[2]) / (b[2] - a[2])));
  }
  return pts[pts.length - 1];
}

function nearestOn(pts, q) {
  let best = null, bd = Infinity;
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i], ab = b.map((v, k) => v - a[k]), L2 = ab.reduce((s, v) => s + v * v, 0);
    const t = L2 ? Math.max(0, Math.min(1, ab.reduce((s, v, k) => s + v * (q[k] - a[k]), 0) / L2)) : 0;
    const p = a.map((v, k) => v + ab[k] * t), d = dist(p, q);
    if (d < bd) { bd = d; best = p; }
  }
  return best;
}
function distanceTo(pts, q) {
  let s = 0;
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i], d = dist(a, b);
    if (Math.abs(dist(a, q) + dist(q, b) - d) < 1e-6) return s + dist(a, q);
    s += d;
  }
  return s;
}

// Model points (mm) and lengths (m) of every route.
export function resolveRoutes(plan) {
  const out = {};
  for (const r of ROUTES) {
    let pts;
    if (r.branchOf) {
      const base = out[r.branchOf].points;
      const start = r.near ? nearestOn(base, r.near) : r.atZ != null ? pointAtZ(base, r.atZ) : pointAt(base, r.at * 1000);
      pts = [start, ...(r.abs || r.rel.map((d) => start.map((v, k) => v + d[k])))];
      out[r.id] = { ...r, points: pts, length: polyLength(pts) / 1000, at: distanceTo(base, start) / 1000 };
      continue;
    } else {
      pts = r.pts.map((p) => (typeof p === 'string' ? plugPos(plan, p.slice(5)) : p));
    }
    out[r.id] = { ...r, points: pts, length: polyLength(pts) / 1000 };
  }
  return out;
}

// Wires of one route, grouped by section, from parsed .harness files ({ Strang: parsed, Box: parsed, … }).
export function routeWires(route, parsed) {
  return (route.wires || []).map((sec) => {
    const doc = parsed[sec.f];
    const ws = !doc ? [] : doc.wires.filter((w) => {
      const [a, b] = sec.re.test(w.from.compLabel) ? [w.from, w.to] : sec.re.test(w.to.compLabel) ? [w.to, w.from] : [null, null];
      return a && (!sec.to || sec.to.test(b.compLabel));
    }).map((w) => (sec.re.test(w.from.compLabel) ? w : { ...w, from: w.to, to: w.from }))
      .sort((x, y) => (x.from.pin ?? 99) - (y.from.pin ?? 99));
    return { name: sec.n, file: sec.f, wires: ws };
  });
}
