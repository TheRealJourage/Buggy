#!/usr/bin/env python3
"""One-off migration (2026-12-18): Box.harness becomes the complete relay box
(load side + control side). Rebuilds from the 2026-11-25 file in git (commit 9226d79),
keeping the ids of the built Nucleo connectors. After this run Box.harness is the source;
later edits go into the .harness file, not into this script.

Sources: Vault Relaisbox.md (carrier photo 2026-12-18, zigzag numbering, coil loop),
Kabelbaum-Uebersicht.md (X1B/X3/X7/CAN pins and colours), Bordnetz-Konzept.md,
reviews .review-relaisbox-A.md / -B.md (2026-12-18).
Wire status tags in identLabel: [gebaut] [festgelegt] [Plan User] [Vorschlag] [offen].
Coil pins after DIN 72552: 86 = coil +, 85 = coil -.

Usage: python3 tools/harness_box_v2.py
"""
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DST = ROOT / 'WiringDiagram' / 'harness.design' / 'Box.harness'
BASE = json.loads(subprocess.run(['git', '-c', f'safe.directory={ROOT}', '-C', str(ROOT), 'show',
                                  '9226d79:WiringDiagram/harness.design/Box.harness'],
                                 capture_output=True, text=True, check=True).stdout)


def hid(*parts):
    h = hashlib.sha1('|'.join(map(str, parts)).encode()).digest()
    alpha = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-'
    return ''.join(alpha[b % 64] for b in h[:6])


# ---------------------------------------------------------------- relay carrier
# Socket numbers = draft 2026-11-01 (Strang/Front/Kabelbaum-Uebersicht refer to 12/13/14), except:
# motor relay 5 -> 19 (end of the inner coil loop), Zusatz-Rueckfahrlicht -> 5 (had no relay), Servo signal -> 20.
# position k: zigzag (user 2026-12-18), odd = rail photo-left (inner, angle wall), even = photo-right (outer wall)
# chip/ch: ULN2003 channel (A/B/C, IN1..7 = Lila Gruen Orange Weiss Gelb Blau Grau); None = not on the ULN
RELAYS = {
    1: ('Blinker links', 'A', 1, ['X1B/5', 'X3/11']),
    2: ('Blinker rechts', 'B', 1, ['X1B/4', 'X3/4']),
    3: ('Standlicht / Ruecklicht / Kennzeichen', 'A', 2, ['X1B/3', 'X3/3', 'X3/10']),
    4: ('Nachlaufpumpe V51', 'A', 6, ['V51']),
    5: ('Zusatz-Rueckfahrlicht', 'B', 6, ['X3/8']),
    6: ('Abblendlicht', 'A', 3, ['X1B/1']),
    7: ('Fernlicht', 'B', 2, ['X1B/2']),
    8: ('Nebelscheinwerfer vorn', 'B', 4, ['X1B/6']),
    9: ('Nebelschlussleuchte', 'B', 5, ['X3/5']),
    10: ('Rueckfahrlicht', 'B', 3, ['X3/2']),
    11: ('Bremslicht', 'A', 4, ['ODER/A']),
    12: ('Spiegelheizung', 'B', 7, ['X1B/11']),
    13: ('Zusatz-Fernlicht Mitte', 'C', 1, ['X1B/9']),
    14: ('Offroad Mitte', 'C', 2, ['X1B/10']),
    15: ('Offroad Heck L+R', 'C', 3, ['X3/7']),
    16: ('Rundumleuchte (spaeter)', 'C', 4, ['SPAETER/1']),
    17: ('Nahfeldlicht (spaeter)', 'C', 5, ['SPAETER/2']),
    18: ('Suchscheinwerfer + Pan/Tilt (spaeter)', 'C', 6, ['SPAETER/3']),
    19: ('Motor-Relais (Pumpe, Spulen, Duesen, Lambda)', None, None, ['MOTOR']),
    20: ('Servolenkung Einschalten', 'A', 5, ['X1B/7']),
}
PARK_CH = ('A', 7)      # Parkmodus relay
START_CH = ('C', 7)     # starter release (BEREIT), PA5 = board LED LD2 lights with it
DRV = {'A': ['PA9', 'PA8', 'PB10', 'PB4', 'PB5', 'PB3', 'PA10'],
       'B': ['PB12', 'PB2', 'PB1', 'PB15', 'PB14', 'PB13', 'PC4'],
       'C': ['PB8', 'PB9', 'PC5', 'PA6', 'PA7', 'PB6', 'PA5']}
CN10 = {'PA9': 21, 'PA8': 23, 'PB10': 25, 'PB4': 27, 'PB5': 29, 'PB3': 31, 'PA10': 33,
        'PB12': 16, 'PB2': 22, 'PB1': 24, 'PB15': 26, 'PB14': 28, 'PB13': 30, 'PC4': 34,
        'PB8': 3, 'PB9': 5, 'PC5': 6, 'PA6': 13, 'PA7': 15, 'PB6': 17, 'PA5': 11}
INCOL = [('Lila', 'Violet'), ('Gruen', 'Green'), ('Orange', 'Orange'), ('Weiss', 'White'),
         ('Gelb', 'Yellow'), ('Blau', 'Blue'), ('Grau', 'Gray')]

# colours inside the box (Festgelegt 2026-12-14, Kabelbaum-Uebersicht): load blau-weiss 1,0, control violett-weiss 0,5;
# user rule: red only permanent plus, black only ground. Red is ordered only as 1,0 mm2.
CTRL = ('Violet', 'White')
LOAD = ('Blue', 'White')
PLUS = ('Red', None)
GNDC = ('Black', None)

conns, wires = [], []
by_label = {}


def conn(label, cavs, pos, cid=None):
    c = {'id': cid or hid('c', label), 'label': label, 'schematicPosition': {'x': pos[0], 'y': pos[1]},
         'cavities': [{'id': hid('v', label, i, s), 'signal': s} for i, s in enumerate(cavs)]}
    conns.append(c)
    by_label[label] = c
    return c


def pin(label, n):
    c = by_label[label]
    return {'id': c['id'], 'handle': c['cavities'][n - 1]['id']}


def wire(a, b, col, label):
    color, stripe = col
    w = {'id': hid('w', json.dumps(a), json.dumps(b), label), 'color': color, 'source': a, 'target': b, 'identLabel': label}
    if stripe:
        w['stripeColor'] = stripe
    wires.append(w)


OLD = {c['label']: c for c in BASE['connectors']}


def keep(old_label, new_label=None, pos=None, cavs=None):
    o = OLD[old_label]
    label = new_label or old_label
    c = {'id': o['id'], 'label': label, 'schematicPosition': {'x': pos[0], 'y': pos[1]} if pos else o['schematicPosition'],
         'cavities': [dict(cv) for cv in o['cavities']]}
    if cavs:
        assert len(cavs) >= len(c['cavities'])
        for i, s in enumerate(cavs):
            if i < len(c['cavities']):
                c['cavities'][i]['signal'] = s
            else:
                c['cavities'].append({'id': hid('v', label, i, s), 'signal': s})
    conns.append(c)
    by_label[label] = c


X0, X1, X2, X3, X4, X5, X6 = 0, 900, 1800, 2700, 3600, 4500, 5400

# ---------------------------------------------------------------- control side (Nucleo, built 2026-11-20)
keep('Relaisbox-Nucleo J6 (6-pol)', pos=(X0, 0))
keep('Relaisbox-Nucleo J3 Serial3 (2-pol, Pinfolge offen)', 'Relaisbox-Nucleo J3 Serial3 (2-pol)', (X0, -600),
     ['1 D14 TX3 -> PC11 RX (R8 10k)', '2 D15 RX3 <- PC10 TX (Pegelwandler HV4)'])
keep('Relaisbox-Nucleo J1 Luefter (2-pol, Pinfolge offen)', 'Relaisbox-Nucleo J1 Luefter (2-pol)', (X0, -900),
     ['1 Kl. 15 fuer PWM-Pull-up (2 x 2k)', '2 Luefter-PWM 25 Hz (PA15, BC547B, TVS)'])
keep('Relaisbox-Nucleo J5 CAN (2-pol, Pinfolge offen)', 'Relaisbox-Nucleo J5 CAN (2-pol)', (X0, -1200), ['1 CAN-H', '2 CAN-L'])
keep('Relaisbox-Nucleo J2 ZL180 (JST XH 3)', pos=(X0, 600))
keep('Relaisbox-Nucleo K4/K5 (Loetpads 5 V)', pos=(X0, 1000))
keep('Relaisbox-Nucleo K10 (Loetpad Tank-GND)', pos=(X0, 1300))
conn('Nucleo CN10-Platine Buendel A/B/C (gebaut)',
     [f'{ch}{i + 1} {DRV[ch][i]} CN10-{CN10[DRV[ch][i]]} ({INCOL[i][0]})' for ch in 'ABC' for i in range(7)], (X0, -2400))

keep('Speeduino Serial3 (D14/D15 herausgefuehrt)', pos=(X1, -600))
keep('Speeduino 2-Pin-Stecker (Pin 29 / Pin 31)', pos=(X1, -200))
conn('Speeduino Versorgung (12 V Kl. 15 / Leistungsmasse)', ['1 +12 V Kl. 15', '2 GND (Lastmasse, Duesen-Rueckstrom)'], (X1, 200))
keep('Luefter-Steuergeraet J293 (RIDEX 508R0028)', pos=(X6, -900))
keep('Tankgeber (0-190 Ohm)', pos=(X6, 1000))
keep('Warnblinkschalter an der Relaisbox', 'Warnblinkschalter an der Relaisbox (2-polig, Vorschlag)', (X6, 1300),
     cavs=['1 Kontakt A -> J6/4 (Eingang)', '2 Kontakt A Masse', '3 Kontakt B ein: Kl. 30 ueber FK6',
           '4 Kontakt B aus: Weckpfad -> Dioden-ODER 5 V'])
keep('Kleiner 5-V-Wandler XWST XW1224-5-10W', pos=(X1, 1500),
     cavs=['1 In +12 V (Dioden-ODER: Zuend-Plus / Parkmodus / Warnblinker)', '2 In GND', '3 Out +5 V kleine Schiene', '4 Out GND'])

conn('Treiberplatine ULN2003 Eingaenge (gebaut)', [f'{ch} IN{i + 1} ({INCOL[i][0]})' for ch in 'ABC' for i in range(7)], (X1, -2400))
conn('Treiberplatine ULN2003 Ausgaenge (Pin 16..10)', [f'{ch} OUT{i + 1} (Pin {16 - i})' for ch in 'ABC' for i in range(7)], (X2, -2400))
conn('Treiberplatine COM/GND', ['1 COM Pin 9 Chip A+B+C (gebaut: 3 weisse Adern unter Schrumpfschlauch)',
                                '2 GND Pin 8 + Pull-downs (gebaut: weisses Kabel, lang)'], (X2, -2900))


def plug_cavs(side):
    ks = [k for k in RELAYS if (k % 2 == 1) == (side == 'innen')]
    cav = [f'{i + 1} Spule 85 (-) Relais {k:02d} {RELAYS[k][0]}' for i, k in enumerate(ks)]
    cav.append('11 Spulen-Plus +12V_STEUER (graues Kabel -> Schleife 86)')
    cav.append('12 Spule 86 (+) Motor-Relais vom Motor-Schalter (X7/5)' if side == 'innen' else '12 Reserve')
    return cav


PI = 'Steuerstecker Leiste innen (Foto links, Relais ungerade)'
PA = 'Steuerstecker Leiste aussen (Foto rechts, Relais gerade)'
conn(PI, plug_cavs('innen'), (X3, -2600))
conn(PA, plug_cavs('aussen'), (X3, -1800))

# ---------------------------------------------------------------- load side
S = 'Kl.-30-Verteilerschiene (Heck-Ende)'
conn(S, ['1 grosse Klemme: Zuleitung Batterie (ueber Hauptsicherung)', '2 kleine Klemme: Sicherung FZL -> ZL180'] +
     [f'{k + 2} Abgang Sockel {k:02d} (rot, gebaut)' for k in range(1, 21)] +
     ['23 Abgang Kleinsicherungen FK (Klemmplatz offen)', '24 Abgang Anlasser-Sicherung FA (Klemmplatz offen)'], (X3, 0))
for k, (name, chip, ch, _) in RELAYS.items():
    side = 'innen' if k % 2 else 'aussen'
    conn(f'Relais {k:02d} ({side}, Reihe {(k + 1) // 2}) {name}',
         ['30 Kl. 30 (rot von der Schiene)', '87 Ausgang -> Sicherung (blau 2,5)', '86 Spule +', '85 Spule -', '87a frei'],
         (X4, -3000 + 300 * k))
FO, FU = 'Sicherungskasten oben (F1-F10)', 'Sicherungskasten unten (F11-F20)'
conn(FO, [f'F{n} {io}' for n in range(1, 11) for io in ('ein', 'aus')], (X5, -2400))
conn(FU, [f'F{n} {io}' for n in range(11, 21) for io in ('ein', 'aus')], (X5, 600))
FK = 'Kleinsicherungen Kl. 30 (FK-Block, Vorschlag)'
conn(FK, ['1 Einspeisung Kl. 30', '2 FK1 aus: +12V_STEUER (Spulen-Plus, ULN-COM, Parkmodus-Spule)',
          '3 FK2 aus: Kl. 30 vorn (X1B/8)', '4 FK3 aus: Hilfsrelais Zuendschalter', '5 FK4 aus: Batteriemessung (J6/2)',
          '6 FK5 aus: Parkmodus-Kontakt', '7 FK6 aus: Warnblinkschalter Weckpfad'], (X3, 1600))
conn('Anlasser-Sicherung FA (Vorschlag)', ['1 ein Kl. 30', '2 aus -> Anlasser-Relais 30'], (X3, 2200))
conn('Sicherung FZL ZL180-Zuleitung (Vorschlag)', ['1 ein kleine Klemme Schiene', '2 aus -> ZL180 Eingang'], (X3, 2500))
ZL = 'ZL180 Kl.-15-Relais (200 A)'
conn(ZL, ['1 Bolzen Eingang Kl. 30', '2 Bolzen Ausgang Kl. 15', '3 Spule + (Zuend-Plus)', '4 Spule - (IRLZ44N, J2/2)'],
     (X4, 2400), cid=OLD['ZL180 Kl.-15-Relais (200 A)']['id'])
conn('Freilaufdiode ZL180 (1N4007, an den Spulenklemmen)', ['1 Kathode (Ring) -> Spule +', '2 Anode -> Spule -'], (X5, 2400))
K15 = 'Kl.-15-Verteiler (Vorschlag)'
conn(K15, ['1 Einspeisung vom ZL180-Ausgang', '2 F30 aus (80 A): X2 nach vorn', '3 F15a aus: Speeduino',
           '4 F15b aus: Kl.-15-Messung J6/3 + Luefter-Pull-up J1/1', '5 F15c aus: Luefter-Leistung (Variante A/B offen)',
           '6 F15d aus: 12-V-Dosen (Ort offen)', '7 F15e aus: Ventilbox 12 V Steuerung', '8 F15f aus: Ventilbox 12 V EPB'],
     (X4, 3000))
HR = 'Hilfsrelais Zuendschalter (Relaisbox)'
conn(HR, ['30 Kl. 30 ueber FK3', '87 Zuend-Plus geschaltet', '86 Spule + Kl. 30 ueber FK3',
          '85 Spule - -> X7/1 -> Zuendschalter (schaltet gegen Masse)'], (X3, 2800), cid=OLD['Hilfsrelais Zuendschalter (Relaisbox)']['id'])
conn('Freilaufdiode Hilfsrelais (1N4007, Vorschlag)', ['1 Kathode (Ring) -> 86', '2 Anode -> 85'], (X2, 3100))
conn('Sicherung FZ Zuend-Plus vorn (Vorschlag)', ['1 ein Zuend-Plus', '2 aus -> X7/2 Lenkrad + MCP2003'], (X3, 3100))
PM = 'Parkmodus-Relais (Kleinrelais, Vorschlag)'
conn(PM, ['30 Kl. 30 ueber FK5', '87 -> Dioden-ODER 5-V-Wandler', '86 Spule + (+12V_STEUER)', '85 Spule - (ULN A OUT7)'], (X2, 2800))
DO5 = 'Dioden-ODER 5-V-Wandler (3 x 1N5819, Vorschlag)'
conn(DO5, ['1 Anode A: Zuend-Plus (Hilfsrelais 87)', '2 Anode B: Parkmodus-Relais 87', '3 Anode C: Warnblinkschalter Kontakt B',
           '4 Kathode gemeinsam -> Wandler In +'], (X2, 2200))
AR = 'Anlasser-Relais (Sonderrelais in der Relaisbox)'
conn(AR, ['30 Kl. 30 ueber FA', '87 Kl. 50 -> Magnetschalter Anlasser', '86 Spule + vom Startknopf (X7/6, V10 vorn)',
          '85 Spule - -> ULN C OUT7 (Freigabe BEREIT)'], (X4, 3600), cid=OLD['Anlasser-Relais (Sonderrelais in der Relaisbox)']['id'])
BO = 'Dioden-ODER Bremslicht (2 x 1N5819, Prinzip festgelegt 2026-10-24)'
conn(BO, ['1 Anode A: Relais 11 ueber F11', '2 Anode B: Not-Leitung X7/4', '3 Kathode gemeinsam -> X3/6 + X3/9'], (X5, -600))
MG = 'Motor-Gruppe Unterverteilung (offen)'
conn(MG, ['1 Einspeisung von F19', '2 Benzinpumpe', '3 Zuendspulen', '4 Einspritzduesen', '5 Lambda-Heizung'], (X5, 1800))
conn('Freilaufdiode Motor-Relais 19 (1N4007, Vorschlag)', ['1 Kathode (Ring) -> 86', '2 Anode -> 85'], (X5, 1500))
GND = 'Massebolzen Box (zentraler Massepunkt, Plan User: an die Box geschweisst)'
conn(GND, ['1 Masseband -> Batterie Minus', '2 Treiberplatine GND', '3 Nucleo J2/3 GND', '4 Nucleo J2/1 Source IRLZ44N',
           '5 Speeduino GND (Serial3)', '6 Speeduino Lastmasse', '7 5-V-Wandler In GND', '8 Warnblinkschalter Kontakt A',
           '9 CAN Box Pin 4 GND', '10 Reserve'], (X2, 1200))

# exits (pigtails through the rear wall, Vorschlag), mate with Strang.harness
X1B = 'X1B Pigtail Box DT06-12S Buchse (-> Strang X1B)'
X3 = 'X3 Pigtail Box DT04-12P (-> Strang X3)'
X7 = 'X7 Pigtail Box DT04-08P (-> Strang X7)'
CANP = 'CAN Pigtail Box DT04-04P (-> Strang CAN)'
conn(X1B, [f'{n} ' + s for n, s in enumerate(
    ['Abblendlicht L+R', 'Fernlicht L+R', 'Standlicht/TFL L+R', 'Blinker R', 'Blinker L', 'Nebel L+R',
     'Servolenkung Einschalten', 'Kl. 30 Dauerplus vorn', 'Zusatz-Fernlicht (Relais 13)', 'Offroad Mitte (Relais 14)',
     'Spiegelheizung (Relais 12)', 'Reserve (Blindstopfen)'], 1)], (X6, -2400))
conn(X3, [f'{n} ' + s for n, s in enumerate(
    ['frei (Blindstopfen)', 'Rueckfahrlicht', 'Ruecklicht R', 'Blinker R', 'Nebelschluss', 'Bremslicht R',
     'Offroad Heck', 'Zusatz-Rueckfahrlicht', 'Bremslicht L', 'Ruecklicht L', 'Blinker L', 'frei (Blindstopfen)'], 1)], (X6, -600))
conn(X7, [f'{n} ' + s for n, s in enumerate(
    ['Zuendschalter geschaltete Masse (Hilfsrelais 85)', 'Zuend-Plus (Hilfsrelais 87 ueber FZ) -> Lenkrad + MCP2003',
     '+5 V kleine Schiene -> Front-Nucleo E5V', 'Bremslicht-Not-Leitung -> Dioden-ODER',
     'Motor-Schalter -> Motor-Relais 86', 'Start -> Anlasser-Relais 86', 'Reserve (Blindstopfen)', 'Reserve (Blindstopfen)'], 1)],
     (X0 - 900, 1800))
conn(CANP, ['1 CAN-H', '2 CAN-L', '3 +5 V grosse Schiene (durch die Box zum Elektronik-Koffer)', '4 GND'], (X0 - 900, -1200),
     cid=OLD['CAN Box (Gegenstueck CAN Front)']['id'])
conn('CAN Pigtail Elektronik-Koffer (offen)', ['1 CAN-H', '2 CAN-L', '3 +5 V grosse Schiene', '4 GND'], (X0 - 900, -1600))
conn('Durchfuehrung X2 (16 mm2 Kl. 15 nach vorn)', ['1 X2 Kl. 15 -> Front-Sicherungsblock'], (X6, 3000))
conn('Durchfuehrung Batterie-Zuleitung (Kl. 30)', ['1 von der Hauptsicherung an der Batterie'], (X2, 0))
conn('Masseband Box -> Batterie Minus', ['1 Batterie Minus'], (X2, 1700))
conn('Durchfuehrung Kl. 50 Anlasser', ['1 Kl. 50 -> Magnetschalter'], (X6, 3600))
conn('Durchfuehrung Motor-Gruppe (X5, Leistung)', ['1 Benzinpumpe', '2 Zuendspulen', '3 Einspritzduesen', '4 Lambda-Heizung'], (X6, 1800))
conn('Nachlaufpumpe V51 (Ausgang offen)', ['1 + von F4'], (X6, 1300))
conn('Spaeter: Zusatzverbraucher (Ausgaenge offen)', ['1 Rundumleuchte (F16)', '2 Nahfeldlicht (F17)', '3 Suchscheinwerfer (F18)'], (X6, 2200))
conn('Ventilbox / Elektronik-Koffer 12 V (offen)', ['1 12 V Steuerung (F15e)', '2 12 V EPB (F15f)'], (X6, 2600))

# ---------------------------------------------------------------- wires
fin = lambda k: pin(FO if k <= 10 else FU, 2 * ((k - 1) % 10) + 1)
fout = lambda k: pin(FO if k <= 10 else FU, 2 * ((k - 1) % 10) + 2)
R = lambda k: next(l for l in by_label if l.startswith(f'Relais {k:02d} '))
plug_of = lambda k: (PI if k % 2 else PA, (k - 1) // 2 + 1)
idx = lambda ch, i: 'ABC'.index(ch) * 7 + i
ULNO = 'Treiberplatine ULN2003 Ausgaenge (Pin 16..10)'
J6 = 'Relaisbox-Nucleo J6 (6-pol)'

for k in RELAYS:
    wire(pin(S, k + 2), pin(R(k), 1), PLUS, f'[gebaut] Kl. 30 Schiene -> Relais {k:02d}/30 (Querschnitt nicht gemessen)')
    wire(pin(R(k), 2), fin(k), ('Blue', None), f'[gebaut] 2,5 mm2 Relais {k:02d}/87 -> F{k} ein')
for side, ks in (('innen', [1, 3, 5, 7, 9, 11, 13, 15, 17]), ('aussen', [2, 4, 6, 8, 10, 12, 14, 16, 18, 20])):
    plug = PI if side == 'innen' else PA
    wire(pin(plug, 11), pin(R(ks[0]), 3), ('Gray', None), f'[gebaut] Schleife {side}: graues Kabel -> Relais {ks[0]:02d}/86 (Querschnitt messen)')
    for a, b in zip(ks, ks[1:]):
        wire(pin(R(a), 3), pin(R(b), 3), ('Black', None), f'[gebaut] Schleife {side}: Relais {a:02d}/86 -> {b:02d}/86 (schwarz = Spulen-Plus, nicht Masse!)')
for k, (name, chip, ch, outs) in RELAYS.items():
    plug, p = plug_of(k)
    if chip:
        wire(pin(R(k), 4), pin(plug, p), CTRL, f'[Vorschlag] 0,5 mm2 Relais {k:02d}/85 -> Steuerstecker Pin {p}')
        wire(pin(plug, p), pin(ULNO, idx(chip, ch)), CTRL, f'[Vorschlag] 0,5 mm2 Steuerstecker Pin {p} -> ULN {chip} OUT{ch} (Pin {17 - ch})')
# motor relay 19: + from X7/5 via inner plug pin 12, - to Speeduino pin 31; NOT on the loop (loop ends at 17: check on the carrier)
wire(pin(X7, 5), pin(PI, 12), CTRL, '[Vorschlag] 0,5 mm2 X7/5 Motor-Schalter -> Steuerstecker innen Pin 12 (Leitung festgelegt 2026-11-01)')
wire(pin(PI, 12), pin(R(19), 3), CTRL, '[Vorschlag] 0,5 mm2 Steuerstecker Pin 12 -> Motor-Relais 19/86 (Schleife 17 -> 19 darf nicht existieren: pruefen)')
wire(pin(R(19), 4), pin(PI, 10), CTRL, '[Vorschlag] 0,5 mm2 Motor-Relais 19/85 -> Steuerstecker innen Pin 10')
wire(pin(PI, 10), pin('Speeduino 2-Pin-Stecker (Pin 29 / Pin 31)', 2), CTRL, '[Vorschlag] 0,5 mm2 Steuerstecker Pin 10 -> Speeduino Pin 31 (Pumpenausgang, Zuordnung festgelegt 2026-11-01)')
FD19 = 'Freilaufdiode Motor-Relais 19 (1N4007, Vorschlag)'
wire(pin(FD19, 1), pin(R(19), 3), CTRL, '[Vorschlag] Diodenbein, Ring an 86')
wire(pin(FD19, 2), pin(R(19), 4), CTRL, '[Vorschlag] Diodenbein an 85')
for ch in 'ABC':
    for i in range(7):
        wire(pin('Nucleo CN10-Platine Buendel A/B/C (gebaut)', idx(ch, i + 1)), pin('Treiberplatine ULN2003 Eingaenge (gebaut)', idx(ch, i + 1)),
             (INCOL[i][1], None), f'[gebaut] Buendel {ch}: {DRV[ch][i]} -> {ch} IN{i + 1}')
# small Kl. 30 fuses
wire(pin(S, 23), pin(FK, 1), PLUS, '[Vorschlag] 1,0 mm2 Schiene -> FK-Block (Klemmplatz offen)')
for plug in (PI, PA):
    wire(pin(FK, 2), pin(plug, 11), PLUS, '[Vorschlag] 1,0 mm2 FK1 +12V_STEUER -> Steuerstecker Pin 11 (Spulen-Plus Schleife)')
wire(pin(FK, 2), pin('Treiberplatine COM/GND', 1), PLUS, '[Vorschlag] 1,0 mm2 FK1 +12V_STEUER -> ULN COM (fest verloeten, Abriss = Treiber ohne Freilauf)')
wire(pin('Treiberplatine COM/GND', 2), pin(GND, 2), ('White', None), '[gebaut] weisses Kabel ULN GND -> Massebolzen (als Masse markieren)')
wire(pin(FK, 3), pin(X1B, 8), PLUS, '[Vorschlag] 1,0 mm2 FK2 -> X1B/8 Kl. 30 vorn (Pin festgelegt 2026-10-19)')
wire(pin(FK, 5), pin(J6, 2), PLUS, '[Vorschlag] 1,0 mm2 FK4 -> J6/2 Batteriemessung (Abgriff Schiene festgelegt 2026-12-18)')
# ignition aux relay, Parkmodus, hazard wake path, 5 V
FZ = 'Sicherung FZ Zuend-Plus vorn (Vorschlag)'
FDH = 'Freilaufdiode Hilfsrelais (1N4007, Vorschlag)'
W5 = 'Kleiner 5-V-Wandler XWST XW1224-5-10W'
WB = 'Warnblinkschalter an der Relaisbox (2-polig, Vorschlag)'
wire(pin(FK, 4), pin(HR, 1), PLUS, '[Vorschlag] 1,0 mm2 FK3 -> Hilfsrelais 30')
wire(pin(HR, 1), pin(HR, 3), PLUS, '[Vorschlag] 1,0 mm2 Hilfsrelais 30 -> 86 (Spule + an Kl. 30, festgelegt 2026-12-14)')
wire(pin(FDH, 1), pin(HR, 3), CTRL, '[Vorschlag] Diodenbein, Ring an 86')
wire(pin(FDH, 2), pin(HR, 4), CTRL, '[Vorschlag] Diodenbein an 85')
wire(pin(HR, 4), pin(X7, 1), CTRL, '[festgelegt] 0,5 mm2 Hilfsrelais 85 -> X7/1 Zuendschalter (geschaltete Masse)')
wire(pin(X7, 1), pin(J6, 5), CTRL, '[Vorschlag] 0,5 mm2 X7/1 -> J6/5 Zuendschalter-Zustand (PA1, Diode sperrt 12 V)')
wire(pin(HR, 2), pin(ZL, 3), CTRL, '[festgelegt] 0,5 mm2 Zuend-Plus -> ZL180 Spule + (eigener Knoten, Parkmodus nur ueber Diode)')
wire(pin(HR, 2), pin(FZ, 1), CTRL, '[Vorschlag] 0,5 mm2 Zuend-Plus -> FZ')
wire(pin(FZ, 2), pin(X7, 2), CTRL, '[festgelegt] 0,5 mm2 FZ -> X7/2 Lenkrad + MCP2003 (Ader festgelegt 2026-12-14)')
wire(pin(HR, 2), pin(DO5, 1), CTRL, '[Vorschlag] 0,5 mm2 Zuend-Plus -> Dioden-ODER A')
wire(pin(FK, 6), pin(PM, 1), PLUS, '[Vorschlag] 1,0 mm2 FK5 -> Parkmodus-Relais 30')
wire(pin(FK, 2), pin(PM, 3), PLUS, '[Vorschlag] 1,0 mm2 +12V_STEUER -> Parkmodus-Relais 86')
wire(pin(PM, 4), pin(ULNO, idx(*PARK_CH)), CTRL, '[Vorschlag] 0,5 mm2 Parkmodus 85 -> ULN A OUT7 (Pin 10)')
wire(pin(PM, 2), pin(DO5, 2), CTRL, '[Vorschlag] 0,5 mm2 Parkmodus 87 -> Dioden-ODER B')
wire(pin(FK, 7), pin(WB, 3), PLUS, '[Vorschlag] 1,0 mm2 FK6 -> Warnblinkschalter Kontakt B (weckt den Nucleo ohne Zuendung)')
wire(pin(WB, 4), pin(DO5, 3), CTRL, '[Vorschlag] 0,5 mm2 Warnblinkschalter Kontakt B -> Dioden-ODER C')
wire(pin(J6, 4), pin(WB, 1), CTRL, '[Vorschlag] 0,5 mm2 J6/4 -> Warnblinkschalter Kontakt A')
wire(pin(WB, 2), pin(GND, 8), GNDC, '[Vorschlag] 0,5 mm2 Warnblinkschalter Kontakt A -> Massebolzen')
wire(pin(DO5, 4), pin(W5, 1), CTRL, '[Vorschlag] 0,5 mm2 Dioden-ODER -> 5-V-Wandler In + (Pufferelko hier, falls Startspannung < 9 V)')
wire(pin(W5, 2), pin(GND, 7), GNDC, '[Vorschlag] 0,5 mm2 5-V-Wandler In GND -> Massebolzen')
wire(pin('Relaisbox-Nucleo K4/K5 (Loetpads 5 V)', 1), pin(W5, 3), CTRL, '[Vorschlag] 0,5 mm2 K4 +5 V <- Wandler Out + (Anschluss festgelegt, Farbe Vorschlag)')
wire(pin('Relaisbox-Nucleo K4/K5 (Loetpads 5 V)', 2), pin(W5, 4), GNDC, '[Vorschlag] 0,5 mm2 K5 GND <- Wandler Out GND')
wire(pin(W5, 3), pin(X7, 3), CTRL, '[festgelegt] 0,5 mm2 Wandler Out +5 V -> X7/3 Front-Nucleo E5V')
# ZL180 / Kl. 15
FZL = 'Sicherung FZL ZL180-Zuleitung (Vorschlag)'
wire(pin(S, 2), pin(FZL, 1), PLUS, '[Plan User] 16 mm2 kleine Klemme Schiene -> FZL (Sicherung Vorschlag, Wert offen)')
wire(pin(FZL, 2), pin(ZL, 1), PLUS, '[Plan User] 16 mm2 FZL -> ZL180 Eingang (kurz, Schutzschlauch)')
wire(pin(ZL, 2), pin(K15, 1), PLUS, '[Vorschlag] 16 mm2 ZL180 Ausgang -> Kl.-15-Verteiler (rot wie X2; Regel "rot nur Dauerplus" widerspricht, offen)')
wire(pin(K15, 2), pin('Durchfuehrung X2 (16 mm2 Kl. 15 nach vorn)', 1), PLUS, '[festgelegt] 16 mm2 rot F30 80 A -> X2 nach vorn (festgelegt 2026-10-19)')
wire(pin(K15, 3), pin('Speeduino Versorgung (12 V Kl. 15 / Leistungsmasse)', 1), CTRL, '[Vorschlag] 1,0 mm2 F15a -> Speeduino 12 V (Speeduino an Kl. 15 festgelegt 2026-11-01)')
wire(pin('Speeduino Versorgung (12 V Kl. 15 / Leistungsmasse)', 2), pin(GND, 6), GNDC, '[offen] >= 1,5 mm2 schwarz (nicht im Bestand): Speeduino-Lastmasse -> Massebolzen; Motorblock-Masse pruefen')
wire(pin(K15, 4), pin(J6, 3), CTRL, '[Vorschlag] 0,5 mm2 F15b -> J6/3 Kl.-15-Messung')
wire(pin(K15, 4), pin('Relaisbox-Nucleo J1 Luefter (2-pol)', 1), CTRL, '[Vorschlag] 0,5 mm2 F15b -> J1/1 PWM-Pull-up')
wire(pin('Relaisbox-Nucleo J1 Luefter (2-pol)', 2), pin('Luefter-Steuergeraet J293 (RIDEX 508R0028)', 1), CTRL, '[Vorschlag] 0,5 mm2 J1/2 PWM -> J293 (PWM-Pin am J293: Hypothese)')
wire(pin(K15, 7), pin('Ventilbox / Elektronik-Koffer 12 V (offen)', 1), LOAD, '[offen] F15e -> Ventilbox 12 V Steuerung (festgelegt 2026-11-11: Kl. 15; Wert/Querschnitt offen)')
wire(pin(K15, 8), pin('Ventilbox / Elektronik-Koffer 12 V (offen)', 2), LOAD, '[offen] F15f -> Ventilbox 12 V EPB (festgelegt 2026-11-11: Kl. 15; EPB-Strom messen)')
wire(pin('Relaisbox-Nucleo J2 ZL180 (JST XH 3)', 2), pin(ZL, 4), CTRL, '[Vorschlag] 0,5 mm2 J2/2 Drain -> ZL180 Spule -')
wire(pin('Relaisbox-Nucleo J2 ZL180 (JST XH 3)', 1), pin(GND, 4), GNDC, '[Vorschlag] 0,5 mm2 J2/1 Source -> Massebolzen (eigene Ader)')
wire(pin('Relaisbox-Nucleo J2 ZL180 (JST XH 3)', 3), pin(GND, 3), GNDC, '[Vorschlag] 0,5 mm2 J2/3 GND -> Massebolzen')
FD = 'Freilaufdiode ZL180 (1N4007, an den Spulenklemmen)'
wire(pin(FD, 1), pin(ZL, 3), CTRL, '[Vorschlag] Diodenbein, Ring an Spule +')
wire(pin(FD, 2), pin(ZL, 4), CTRL, '[Vorschlag] Diodenbein an Spule -')
# starter
wire(pin(S, 24), pin('Anlasser-Sicherung FA (Vorschlag)', 1), PLUS, '[Vorschlag] 2,5 mm2 Schiene -> FA (Klemmplatz offen; rot 2,5 nicht im Bestand)')
wire(pin('Anlasser-Sicherung FA (Vorschlag)', 2), pin(AR, 1), PLUS, '[Vorschlag] 2,5 mm2 FA -> Anlasser-Relais 30')
wire(pin(AR, 2), pin('Durchfuehrung Kl. 50 Anlasser', 1), ('Blue', None), '[festgelegt] 2,5 mm2 blau (Bestand) Kl. 50 -> Anlasser (Querschnitt nach Einrueckstrom: Hypothese)')
wire(pin(X7, 6), pin(AR, 3), CTRL, '[festgelegt] 0,5 mm2 X7/6 Start -> Anlasser-Relais 86')
wire(pin(AR, 4), pin(ULNO, idx(*START_CH)), CTRL, '[Vorschlag] 0,5 mm2 Anlasser-Relais 85 -> ULN C OUT7 (Freigabe nur bei BEREIT; ULN-COM = Freilauf)')
# fuse outputs -> exits
EXIT = {'X1B': X1B, 'X3': X3}
for k, (name, chip, ch, outs) in RELAYS.items():
    for o in outs:
        c, _, p = o.partition('/')
        if c in EXIT:
            col, mm = (('White', None), '1,5') if (c, p) == ('X1B', '9') else (LOAD, '1,0')
            wire(fout(k), pin(EXIT[c], int(p)), col, f'[Vorschlag] {mm} mm2 F{k} aus -> {c}/{p} {name}')
wire(fout(11), pin(BO, 1), LOAD, '[Vorschlag] 1,0 mm2 F11 aus -> Dioden-ODER A')
wire(pin(X7, 4), pin(BO, 2), CTRL, '[festgelegt] 0,5 mm2 X7/4 Not-Leitung -> Dioden-ODER B')
wire(pin(BO, 3), pin(X3, 6), LOAD, '[Vorschlag] 1,0 mm2 Dioden-ODER -> X3/6 Bremslicht R')
wire(pin(BO, 3), pin(X3, 9), LOAD, '[Vorschlag] 1,0 mm2 Dioden-ODER -> X3/9 Bremslicht L')
wire(fout(4), pin('Nachlaufpumpe V51 (Ausgang offen)', 1), LOAD, '[offen] F4 aus -> V51 (Stecker/Querschnitt offen)')
wire(fout(19), pin(MG, 1), LOAD, '[offen] 2,5 mm2 F19 aus -> Motor-Gruppe')
for i in range(4):
    wire(pin(MG, i + 2), pin('Durchfuehrung Motor-Gruppe (X5, Leistung)', i + 1), LOAD, '[offen] Sicherung/Querschnitt je Zweig offen')
for k, p in ((16, 1), (17, 2), (18, 3)):
    wire(fout(k), pin('Spaeter: Zusatzverbraucher (Ausgaenge offen)', p), LOAD, f'[offen] F{k} aus -> {RELAYS[k][0]}')
wire(pin('Durchfuehrung Batterie-Zuleitung (Kl. 30)', 1), pin(S, 1), PLUS, '[festgelegt] Zuleitung 25-35 mm2 ueber Hauptsicherung (festgelegt 2026-10-24, Wert offen, Strombilanz C)')
wire(pin(GND, 1), pin('Masseband Box -> Batterie Minus', 1), GNDC, '[offen] Masseband Massebolzen -> Batterie Minus (Vorschlag >= 6 mm2)')
# remaining control wires (colours: user delegated to Claude 2026-12-18, rule violett-weiss)
wire(pin('Relaisbox-Nucleo J3 Serial3 (2-pol)', 1), pin('Speeduino Serial3 (D14/D15 herausgefuehrt)', 1), CTRL, '[Vorschlag] 0,5 mm2 J3/1 <- D14 TX3 (Speeduino-Seite rot)')
wire(pin('Relaisbox-Nucleo J3 Serial3 (2-pol)', 2), pin('Speeduino Serial3 (D14/D15 herausgefuehrt)', 2), CTRL, '[Vorschlag] 0,5 mm2 J3/2 -> D15 RX3 (Speeduino-Seite weiss)')
wire(pin('Speeduino Serial3 (D14/D15 herausgefuehrt)', 3), pin(GND, 5), GNDC, '[festgelegt] 0,5 mm2 Speeduino GND -> Massebolzen (festgelegt 2026-11-06)')
wire(pin(J6, 6), pin('Speeduino 2-Pin-Stecker (Pin 29 / Pin 31)', 1), CTRL, '[Vorschlag] 0,5 mm2 J6/6 <- D47 Luefter-Anforderung')
wire(pin('Relaisbox-Nucleo J5 CAN (2-pol)', 1), pin(CANP, 1), CTRL, '[Vorschlag] 0,5 mm2 verdrillt J5/1 -> CAN-H')
wire(pin('Relaisbox-Nucleo J5 CAN (2-pol)', 2), pin(CANP, 2), CTRL, '[Vorschlag] 0,5 mm2 verdrillt J5/2 -> CAN-L')
wire(pin(CANP, 4), pin(GND, 9), GNDC, '[Vorschlag] 0,5 mm2 CAN GND -> Massebolzen')
CK = 'CAN Pigtail Elektronik-Koffer (offen)'
for n in (1, 2, 3, 4):
    wire(pin(CANP, n), pin(CK, n), GNDC if n == 4 else CTRL, f'[offen] CAN-Bus weiter zum Elektronik-Koffer Pin {n} (Abschluss 120 Ohm: Busenden offen)')
wire(pin(J6, 1), pin('Tankgeber (0-190 Ohm)', 1), CTRL, '[Vorschlag] 0,5 mm2 J6/1 -> Tankgeber Signal')
wire(pin('Relaisbox-Nucleo K10 (Loetpad Tank-GND)', 1), pin('Tankgeber (0-190 Ohm)', 2), GNDC,
     '[Vorschlag] 0,5 mm2 K10 (Nucleo-GND = ueber J2/3 am Massebolzen = Box-Masse) -> Tankgeber Masse; Geber-Gehaeuse an Rahmenmasse?: offen')

out = dict(BASE)
out['titleBlock'] = {'title': 'Buggy Relaisbox komplett (Lastseite + Steuerseite), Verkabelungsplan 2026-12-18',
                     'date': '2026-12-18', 'drawnBy': 'TheRealJourage + Claude'}
out['connectors'] = conns
out['terminals'] = []
out['splices'] = []
out['wires'] = wires
ids = [c['id'] for c in conns] + [w['id'] for w in wires] + [cv['id'] for c in conns for cv in c['cavities']]
assert len(ids) == len(set(ids)), 'duplicate ids'
tmp = DST.with_suffix('.tmp')
tmp.write_text(json.dumps(out, indent=2, ensure_ascii=False) + '\n')
tmp.replace(DST)
print(f'{DST.name}: {len(conns)} connectors, {len(wires)} wires')
