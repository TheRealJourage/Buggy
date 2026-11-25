"""Front controller (hub, Nucleo-F446RE): plug-on board for CN10 on a 6 x 8 cm perfboard (22 x 27 holes, 1..22 / A..AA).
Board = cols 29..50, rows 10..36: cols 29..37 under the Nucleo (flat parts only), cols 40..50 and rows 32..36 outside
(standing parts allowed). Inner side: ABS, poti, brake light (pins unchanged) + pump/clutch lanes under the header end.
Outer side: LED driver, CAN module in a socket (CAN moved to PA12/PA11), panel switches (moved to PB15/PB14/PB13).
Hole coordinates as in router.py: CN10 odd = col 38 (inner), even = col 39 (outer), pin 1 in row 12."""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from router import Board

C0, R0 = 29, 10          # board = cols C0..C0+21, rows R0..R0+26


def build():
    b = Board('R', (C0, C0 + 21), (R0, R0 + 26), 'CN10')
    P = b.pin
    P(1, 'ABS'); P(2, 'LED'); P(9, 'GND'); P(12, 'CTX'); P(13, 'POT'); P(14, 'CRX'); P(15, 'BRK'); P(20, 'GNDL')
    P(23, 'PMP'); P(25, 'S2'); P(26, 'KAN'); P(27, 'S1'); P(28, 'KAU'); P(30, 'FAN')
    W = lambda h, net, label, card: b.pad(h, net, label, 'W', card)

    # ================= inner side (under the Nucleo, flat) =================
    # rails: 3V3 down the left edge (col 29) and along the bottom edge (row 36) to the outer side; GND row 16 from CN10-9
    b.preroute('3V3', [(29, 11), (29, 36), (49, 36), (49, 15), (42, 15)])
    b.preroute('GND', [(38, 16), (30, 16)])
    # ---- ABS lamp (CN10-1, PC9) above the GND rail ----
    b.preroute('ABS', [(38, 12), (33, 12), (33, 11)])
    b.part('D1', 'D', '1N5819', [((33, 11), 'ABS', 'a'), ((29, 11), '3V3', 'k')], 'abs', 'liegend, Ring links (3,3-V-Schiene)')
    b.part('R1', 'R', '2,7 kΩ', [((35, 12), 'ABS', 'a'), ((35, 16), 'GND', 'b')], 'abs', 'liegend senkrecht, über die Bahnen')
    b.part('C1', 'C', '100 nF', [((36, 13), 'ABS', 'a'), ((36, 15), 'GND', 'b')], 'abs')
    b.part('R2', 'R', '10 kΩ', [((34, 13), 'ABS', 'a'), ((30, 13), 'ABSL', 'b')], 'abs', 'liegend, Reihenwiderstand')
    b.part('R3', 'R', '1 kΩ 0,5 W', [((30, 15), 'ABSL', 'a'), ((34, 15), 'KL15', 'b')], 'abs', 'liegend, 0,5-W-Typ (0,21 W gerechnet); 2 Reihen Abstand zu R2')
    W((30, 12), 'ABSL', 'ABS-Lampe J104 Pin 16', 'abs')
    W((34, 14), 'KL15', 'Kl. 15 (V4) für ABS-Pull-up', 'abs')
    # ---- poti (CN10-13, PA6) and brake light (CN10-15, PA7) below the GND rail ----
    b.preroute('POT', [(38, 18), (35, 18)])
    b.part('C4', 'C', '100 nF', [((36, 18), 'POT', 'a'), ((36, 16), 'GND', 'b')], 'poti', 'springt über Reihe 17')
    W((35, 17), 'POT', 'Lüfter-Poti Schleifer', 'poti')
    W((30, 18), '3V3', 'Lüfter-Poti 3,3 V', 'poti')
    W((31, 17), 'GND', 'Lüfter-Poti GND', 'poti')
    b.preroute('BRK', [(38, 19), (33, 19)])
    b.part('R6', 'R', '2,7 kΩ', [((34, 19), 'BRK', 'a'), ((34, 16), 'GND', 'b')], 'brake', 'liegend senkrecht, springt über die Poti-Bahn')
    b.part('C3', 'C', '100 nF', [((33, 19), 'BRK', 'a'), ((33, 17), 'GND', 'b')], 'brake')
    b.part('D2', 'D', '1N5819', [((33, 21), 'BRK', 'a'), ((29, 21), '3V3', 'k')], 'brake', 'liegend, Ring links (3,3-V-Schiene)')
    b.part('R5', 'R', '10 kΩ', [((34, 23), 'BRK', 'a'), ((30, 23), 'BRKL', 'b')], 'brake', 'liegend, Reihenwiderstand')
    W((30, 24), 'BRKL', 'Bremslicht (12 V)', 'brake')
    W((32, 17), 'GND', 'Bremslicht GND', 'brake')
    # ---- pump / clutch (CN10-23/25/27): inward, down, under the header end to the outer side ----
    b.preroute('S1', [(38, 25), (37, 25), (37, 31), (40, 31), (40, 30), (45, 30)])
    b.preroute('S2', [(38, 24), (36, 24), (36, 32), (43, 32)])
    b.preroute('PMP', [(38, 23), (35, 23), (35, 34), (45, 34)])

    # ================= outer side (outside the Nucleo, standing parts ok) =================
    # ---- LED driver 74AHCT125 (CN10-2, PC8), notch left, pins 1-7 in row 13, 14-8 in row 10 ----
    names = ['1OE', '1A', '1Y', '2OE', '2A', '2Y', 'GND', '3Y', '3A', '3OE', '4Y', '4A', '4OE', 'VCC']
    nets = ['GNDC', 'LED', 'LEDY', 'GNDC', 'GNDC', 'GNDC', 'GNDC', 'V5', 'V5', 'V5', 'V5', 'V5', 'V5', 'V5']
    holes = [(42 + k, 13) for k in range(7)] + [(48 - k, 10) for k in range(7)]
    b.part('U1', 'DIP', '74AHCT125 (DIP-14)', [(h, nets[k], str(k + 1)) for k, h in enumerate(holes)], 'led',
           'Kerbe links; Pinfolge im Datenblatt prüfen. Gatter 2 an Masse, Gatter 3/4 an 5 V', notch='L', names=names)
    b.preroute('LED', [(39, 12), (43, 12), (43, 13)])
    b.preroute('LEDY', [(44, 13), (44, 12), (49, 12)])
    b.preroute('GNDC', [(42, 13), (42, 14), (50, 14), (50, 35)])
    b.preroute('V5', [(42, 10), (50, 10)])
    b.part('C2', 'C', '100 nF', [((41, 10), 'V5', 'a'), ((41, 13), 'GNDC', 'b')], 'led', '5 V–GND dicht am Chip, springt über die LED-Bahn')
    b.part('R4', 'R', '330 Ω', [((49, 12), 'LEDY', 'a'), ((49, 11), 'DIN', 'b')], 'led', 'stehend (außerhalb des Nucleo)')
    W((50, 10), 'V5', 'LED-Leiste +5 V (große Schiene)', 'led')
    W((50, 11), 'DIN', 'LED-Leiste DIN', 'led')
    W((50, 12), 'GNDC', 'LED-Leiste GND', 'led')
    # ---- CAN module standing in a 6-pin socket right next to CN10-12/14 (PA12 TX, PA11 RX) ----
    can = ['3V3', 'GND', 'CTX', 'CRX', 'CANH', 'CANL']
    cnet = ['3V3', 'GNDL', 'CTX', 'CRX', 'CANH', 'CANL']
    b.part('U2', 'MOD', 'SN65HVD230-Modul (gesteckt)', [((41, 15 + k), cnet[k], n) for k, n in enumerate(can)], 'can',
           'in Buchsenleiste 6-polig, Modul steht senkrecht (außerhalb des Nucleo); Pinfolge am eigenen Modul prüfen', names=can)
    b.preroute('CTX', [(39, 17), (41, 17)])
    b.preroute('CRX', [(39, 18), (41, 18)])
    b.preroute('GNDL', [(41, 16), (42, 16), (42, 21), (40, 21)])
    b.preroute('GNDL', [(39, 21), (40, 21)])
    W((40, 19), 'CANH', 'CAN-H (Bus)', 'can')
    W((40, 20), 'CANL', 'CAN-L (Bus)', 'can')
    # ---- panel switches (CN10-26/28/30) + pump/clutch: lanes on every second row (24..34), 3V3 fingers in between
    #      (rows 25..35, from the 3V3 rail in col 49); single 10 kOhm pull-ups standing between lane and finger ----
    b.preroute('KAN', [(39, 24), (43, 24)])
    b.preroute('KAU', [(39, 25), (41, 25), (41, 26), (45, 26)])
    b.preroute('FAN', [(39, 26), (40, 26), (40, 28), (43, 28)])
    pu = (('R7', 'KAN', 24, 43, 'comp'), ('R8', 'KAU', 26, 45, 'comp'), ('R9', 'FAN', 28, 43, 'fan'),
          ('R10', 'S1', 30, 45, 'clutch'), ('R11', 'S2', 32, 43, 'clutch'), ('R12', 'PMP', 34, 45, 'pump'))
    for ref, net, row, c, card in pu:
        b.part(ref, 'R', '10 kΩ', [((c, row), net, 'a'), ((c, row + 1), '3V3', 'b')], card,
               'stehend (außerhalb des Nucleo), Körper über dem unteren Loch (3,3 V); Pull-up an 3,3 V')
        b.preroute('3V3', [(c, row + 1), (49, row + 1)])
    W((47, 24), 'KAN', 'Kompressor AN', 'comp')
    W((47, 26), 'KAU', 'Kompressor AUTO', 'comp')
    W((47, 28), 'FAN', 'Lüfter A/M', 'fan')
    W((50, 27), 'GNDC', 'Panel „Motor“ GND', 'comp')
    b.part('D_S1', 'D', '1N5819', [((46, 30), 'S1', 'a'), ((47, 30), 'S1L', 'k')], 'clutch', 'stehend, Körper über dem Ring-Loch (rechts)')
    b.part('D_S2', 'D', '1N5819', [((46, 32), 'S2', 'a'), ((47, 32), 'S2L', 'k')], 'clutch', 'stehend, Körper über dem Ring-Loch (rechts)')
    b.part('D_PMP', 'D', '1N5819', [((46, 34), 'PMP', 'a'), ((47, 34), 'PMPL', 'k')], 'pump', 'stehend, Körper über dem Ring-Loch (rechts)')
    W((48, 30), 'S1L', 'Kupplung S1', 'clutch')
    W((48, 32), 'S2L', 'Kupplung S2', 'clutch')
    W((48, 34), 'PMPL', 'Pumpe K3/87a', 'pump')
    W((50, 30), 'GNDC', 'Fußraum GND (Kupplung)', 'clutch')
    # ---- 3.3 V + GND cable from the left board ----
    W((49, 35), '3V3', '3,3 V von der linken Platine', 'v3')
    W((50, 36), 'GNDC', 'GND von der linken Platine', 'v3')
    b.preroute('GNDC', [(50, 35), (50, 36)])

    order = ['ABS', 'ABSL', 'KL15', 'LED', 'LEDY', 'DIN', 'V5', 'CTX', 'CRX', 'CANH', 'CANL', 'POT', 'BRK', 'BRKL',
             'KAN', 'KAU', 'FAN', 'PMP', 'PMPL', 'S2', 'S2L', 'S1', 'S1L', '3V3', 'GND', 'GNDL', 'GNDC']
    return b, order


LEG = {'GND': 'g', 'GNDL': 'h', 'GNDC': 'G', '3V3': 'v', 'V5': '5', 'ABS': 'a', 'ABSL': 'A', 'KL15': 'k', 'LED': 'l', 'LEDY': 'y', 'DIN': 'd',
       'CTX': 't', 'CRX': 'r', 'CANH': 'H', 'CANL': 'L', 'KAN': 'n', 'KAU': 'u', 'FAN': 'f', 'PMP': 'p', 'PMPL': 'P', 'S2': '2', 'S2L': '@',
       'S1': '1', 'S1L': '!', 'BRK': 'b', 'BRKL': 'B', 'POT': 'o'}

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
