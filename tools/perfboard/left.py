"""Front controller (hub, Nucleo-F446RE): plug-on board for CN7 on a 6 x 8 cm perfboard (22 x 27 holes, 1..22 / A..AA),
board = cols 5..26, rows 11..37; cols 5..12 stay empty (can be cut off). Under the Nucleo (rows <= 31) only flat parts.
Angled JST-XH sockets (90 deg, housing only towards the plug) in row 34 below the Nucleo, opening down to the board edge.
J2 (5 V feed) stays a soldered cable: E5V sits between CS and GND and cannot reach the edge without a bridge.
Hole coordinates as in router.py: CN7 odd = col 13 (outer), even = col 14 (inner), pin 1 in row 12."""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from router import Board

C0, R0 = 5, 11           # board = cols C0..C0+21, rows R0..R0+26


def jst(b, ref, title, pins, at, card, vertical=False, opening='D'):
    """angled JST-XH socket; pins listed in hole order, each (net, label, pin number); housing extends towards `opening`"""
    c, r = at
    holes = [(c, r + k) if vertical else (c + k, r) for k in range(len(pins))]
    b.part(ref, 'JST', f'JST XH {len(pins)}-polig, 90° gewinkelt', [(h, net, str(no)) for h, (net, lab, no) in zip(holes, pins)], card,
           title, names=[lab for net, lab, no in pins], title=title, opening=opening)


def build():
    b = Board('L', (C0, C0 + 21), (R0, R0 + 26), 'CN7')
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

    # ---------- 3.3 V: elko right of CN7-16, rail down col 22; GND2 from CN7-20/22 down col 20 and along row 35 ----------
    b.preroute('3V3', [(14, 19), (22, 19), (22, 33), (21, 33), (21, 34)])
    b.part('C5', 'E', '10 µF/25 V (liegend)', [((18, 19), '3V3', '+'), ((18, 20), 'GND2', '-')], 'v3', 'liegend, Körper nach rechts über Spalte 14–18; Minus (Streifen) unten')
    b.preroute('GND2', [(14, 21), (18, 21), (18, 20)])
    b.preroute('GND2', [(14, 22), (20, 22), (20, 35), (14, 35), (14, 34)])
    b.preroute('GND2', [(20, 35), (24, 35), (24, 34)])

    # ---------- steering-column stalk: staircase down to J3, single 220 Ohm pull-ups lying to the 3V3 rail (col 22) ----------
    for net, row, c in (('BLK', 25, 18), ('WPF', 26, 17), ('FRN', 27, 16), ('WPR', 28, 15)):
        b.preroute(net, [(14, row), (c, row), (c, 34)])
    for ref, net, row, c in (('R2', 'BLK', 26, 18), ('R3', 'WPF', 28, 17), ('R4', 'FRN', 30, 16), ('R5', 'WPR', 32, 15)):
        b.part(ref, 'R', '220 Ω', [((c, row), net, 'a'), ((22, row), '3V3', 'b')], 'stalk',
               f'liegend, {22 - c} Raster, springt über die Bahnen rechts davon; Pull-up an 3,3 V')

    # ---------- angled JST sockets in row 34 (outside the Nucleo), opening down ----------
    jst(b, 'J3', 'Lenkstockhebel', [('GND2', 'GND', 1), ('WPR', 'Wischer hinten', 2), ('FRN', 'Fernlicht', 3), ('WPF', 'Wischer vorn', 4), ('BLK', 'Blinker', 5)], (14, 34), 'stalk')
    jst(b, 'J4', '3,3 V → rechte Platine', [('GND2', 'GND', 2), ('3V3', '3,3 V', 1)], (20, 34), 'v3')
    jst(b, 'J1', 'Lenkrad / LIN', [('GND2', 'GND', 3), ('LBUS', 'LIN', 2), ('V12', '12 V Zündschalter', 1)], (24, 34), 'lin')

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
