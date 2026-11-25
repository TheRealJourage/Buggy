"""Front controller (hub, Nucleo-F446RE): plug-on board for CN7 on the small 4 x 6 cm perfboard (14 x 20 holes, A..T).
Board sits completely under the Nucleo (cols 13..26, rows 11..30): only flat parts, all cables soldered to pads
(exit downwards), plug at the cable end. Hole coordinates as in router.py: CN7 odd = col 13 (outer), even = col 14 (inner), pin 1 in row 12."""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from router import Board

C0, R0 = 13, 11          # board = cols C0..C0+13, rows R0..R0+19


def jst(b, ref, title, pins, at, card, vertical=False):
    c, r = at
    holes = [(c, r + k) if vertical else (c + k, r) for k in range(len(pins))]
    b.part(ref, 'JST', f'JST XH {len(pins)}-polig', [(h, net, str(k + 1)) for k, (h, (net, lab)) in enumerate(zip(holes, pins))], card,
           title, names=[lab for net, lab in pins], title=title)


def build():
    b = Board('L', (C0, C0 + 13), (R0, R0 + 19), 'CN7')
    P = b.pin
    P(1, 'TXD'); P(2, 'RXD'); P(4, 'CS'); P(6, 'E5V'); P(8, 'GND'); P(16, '3V3'); P(20, 'GND2'); P(22, 'GND2')
    P(28, 'BLK'); P(30, 'WPF'); P(32, 'FRN'); P(34, 'WPR')
    W = lambda h, net, label, card: b.pad(h, net, label, 'W', card)

    # ---------- 5 V feed right at E5V (row 14) / GND (row 15); dead-end island between CS and GND ----------
    b.preroute('E5V', [(14, 14), (17, 14)])
    b.preroute('GND', [(14, 15), (17, 15)])
    b.part('C3', 'C', '100 nF', [((15, 14), 'E5V', 'a'), ((15, 15), 'GND', 'b')], 'e5v', 'flache Bauform, dicht am Pin')
    b.part('C4', 'E', '100 µF/25 V (liegend)', [((16, 14), 'E5V', '+'), ((16, 15), 'GND', '-')], 'e5v',
           'liegend, Körper nach unten über Spalte 4, Reihe F–J (dort keine Bauteile); Minus (Streifen) unten')
    W((17, 14), 'E5V', '+5 V kleine Leitung', 'e5v')
    W((17, 15), 'GND', 'GND (5-V-Leitung)', 'e5v')

    # ---------- LIN: MCP2003 upright (notch top), pins 1-4 in col 18, 5-8 in col 21 ----------
    names = ['RXD', 'CS', 'WAKE', 'TXD', 'VSS', 'LBUS', 'VBB', 'VREN']
    nets = ['RXD', 'CS', None, 'TXD', 'GND', 'LBUS', 'V12', None]
    holes = [(18, 12), (18, 13), (18, 14), (18, 15), (21, 15), (21, 14), (21, 13), (21, 12)]
    b.part('U1', 'DIP', 'MCP2003 (DIP-8)', [(h, nets[k], str(k + 1)) for k, h in enumerate(holes)], 'lin',
           'Kerbe oben (Pin 1 links oben); flach direkt eingelötet. Pin 3 WAKE und Pin 8 VREN bleiben frei. RXD-Pull-up = interner Pull-up des STM32', notch='T', names=names)
    b.preroute('RXD', [(14, 12), (18, 12)])
    b.preroute('CS', [(14, 13), (18, 13)])
    b.preroute('TXD', [(13, 12), (13, 11), (19, 11), (19, 15), (18, 15)])
    b.preroute('GND', [(16, 15), (16, 16), (22, 16), (22, 15), (21, 15)])
    b.part('C1', 'C', '100 nF', [((22, 13), 'V12', 'a'), ((22, 15), 'GND', 'b')], 'lin', 'VBB–VSS dicht am Chip')
    b.preroute('V12', [(21, 13), (22, 13)])
    b.preroute('LBUS', [(21, 14), (23, 14)])
    b.part('C2', 'C', '220 pF', [((23, 14), 'LBUS', 'a'), ((23, 16), 'GND', 'b')], 'lin', 'nie 100 nF an LBUS')
    b.part('R1', 'R', '1 kΩ', [((24, 14), 'LBUS', 'a'), ((24, 18), 'PU', 'b')], 'lin', 'Master-Pull-up, liegend senkrecht')
    b.part('D1', 'D', '1N4148', [((25, 18), 'PU', 'k'), ((25, 14), 'V12', 'a')], 'lin', 'liegend senkrecht, Ring unten (zum 1 kΩ)')
    W((26, 13), 'V12', '12 V Zündschalter (LIN)', 'lin')
    W((26, 16), 'LBUS', 'LIN-Draht Lenkrad', 'lin')
    W((26, 17), 'GND', 'GND Lenkrad', 'lin')

    # ---------- 3.3 V: elko right of CN7-16, GND2 from CN7-20/22 stays left, 3V3 goes around it ----------
    b.preroute('3V3', [(14, 19), (19, 19), (19, 23), (26, 23), (26, 30), (17, 30)])
    b.part('C5', 'E', '10 µF/25 V (liegend)', [((18, 19), '3V3', '+'), ((18, 20), 'GND2', '-')], 'v3', 'liegend, Körper nach rechts über Spalte 7–10; Minus (Streifen) unten')
    b.preroute('GND2', [(14, 21), (18, 21), (18, 20)])
    b.preroute('GND2', [(14, 22), (15, 22), (15, 24)])
    W((20, 24), '3V3', '3,3 V → rechte Platine', 'v3')
    W((15, 23), 'GND2', 'GND → rechte Platine', 'v3')

    # ---------- steering-column stalk: single 220 Ohm pull-ups, lying, long, jumping over the neighbouring lanes ----------
    # 3V3 rails: row 23 (above) and row 30 (below), joined by col 26; resistors in every second column (bodies 5 mm apart)
    for net, row, c in (('BLK', 25, 17), ('WPF', 26, 19), ('FRN', 27, 21), ('WPR', 28, 23)):
        b.preroute(net, [(14, row), (c + 1, row)])
    for ref, net, row, c, end, lab in (('R2', 'BLK', 25, 17, 30, 'Bl'), ('R3', 'WPF', 26, 19, 30, 'Wv'), ('R4', 'FRN', 27, 21, 23, 'Fl'), ('R5', 'WPR', 28, 23, 23, 'Wh')):
        b.part(ref, 'R', '220 Ω', [((c, row), net, 'a'), ((c, end), '3V3', 'b')], 'stalk',
               f'liegend senkrecht, {abs(end - row)} Raster, springt über die Bahnen {"darunter" if end > row else "darüber"}; Pull-up an 3,3 V')
    for net, row, c, lab in (('BLK', 25, 17, 'Lichthebel Blinker'), ('WPF', 26, 19, 'Wischerhebel vorn'), ('FRN', 27, 21, 'Lichthebel Fernlicht'), ('WPR', 28, 23, 'Wischerhebel hinten')):
        W((c + 1, row), net, lab, 'stalk')
    W((15, 24), 'GND2', 'GND Lenkstockhebel', 'stalk')

    order = ['TXD', 'RXD', 'CS', 'V12', 'LBUS', 'PU', 'E5V', 'BLK', 'WPF', 'FRN', 'WPR', '3V3', 'GND', 'GND2']
    return b, order


LEG = {'GND': 'g', 'GND2': 'G', '3V3': 'v', 'E5V': '5', 'TXD': 't', 'RXD': 'r', 'CS': 'c', 'V12': 'k', 'LBUS': 'l', 'PU': 'u',
       'BLK': 'x', 'WPF': 'w', 'FRN': 'y', 'WPR': 'W'}

if __name__ == '__main__':
    b, order = build()
    for n in order:
        try:
            b.route(n)
        except RuntimeError as e:
            print('FAIL', e)
    print(b.ascii(LEG))
    print('jumpers', b.jumpers)
    print('bad', b.check(order))
