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
    id: 'front', name: 'Front & Licht', short: 'Front', at: [1010, 1300, 2050],
    region: [300, 950, 1750, 1750, 1450, 2240],
    doc: 'Kabelbaum-Übersicht.md, Bordnetz-Konzept.md',
    pages: [
      { f: 'hochstrom-front.html', t: 'Front-Kabelbaum Hochstrom', d: 'X1/X2, Front-Sicherungsblock, Servo, Licht', k: 'kabel' },
      { f: 'strang.html', t: 'Verkabelung: Farben, Längen, Stecker', d: 'Strang Box ↔ Front aus den .harness-Dateien, Zuschnitt, Abhaken', k: 'kabel' },
      { f: 'kabelbaum.html', t: 'Kabelbaum-Übersicht', d: 'Zonen, Leitungswege, Stecker X1–X8', k: 'kabel' },
    ],
  },
  {
    id: 'cockpit', name: 'Lenksäule & Armaturen', short: 'Lenksäule', at: [1010, 1520, 1450],
    region: [600, 1250, 1300, 1420, 1650, 1600],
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
    id: 'pedal', name: 'Fußraum & Kupplung', short: 'Pedale', at: [1010, 1060, 1680],
    region: [700, 950, 1550, 1320, 1200, 1800],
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
      { f: 'nucleo-heck.html', t: 'Nucleo Relaisbox Lötplan', d: 'CN7-Steckplatine, Pins', k: 'kabel' },
      { f: 'verkabelung.html', t: 'Speeduino Verkabelung', d: 'Speeduino sitzt in der Box: Pins zum Motor', k: 'kabel' },
      { f: 'relaisbox.html', t: 'Relaisbox-Gehäuse', d: 'Wanne, Deckel, Einbauraum', k: 'bau' },
      { f: 'relaisbox-blech.html', t: 'Relaisbox Blechteile', d: 'Biegemuster, DXF', k: 'bau' },
      { f: 'relaisbox-blech3d.html', t: 'Relaisbox Biegemuster 3D', d: 'Blech gefaltet', k: 'bau' },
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
    pages: ['steuerseite.html', 'nucleo-heck.html', 'relaistreiber.html', 'verkabelung.html'],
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
