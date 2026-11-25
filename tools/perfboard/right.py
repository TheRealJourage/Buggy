"""Front controller (hub, Nucleo-F446RE): plug-on board for CN10 on a 6 x 8 cm perfboard (22 x 27 holes, 1..22 / A..AA).
Board = cols 29..50, rows 10..36: cols 29..37 under the Nucleo (flat parts only), cols 40..50 and rows 32..36 outside
(standing parts allowed). Angled JST-XH sockets (90 deg, housing only towards the plug): J6/J11/J12/J9/J10/J8 in row 35,
opening down; J5 in col 50, opening right. CAN (J7) stays a soldered cable (the module blocks the way to the edge).
Inner side: ABS, poti, brake light (pins unchanged). Outer side: LED driver, CAN module in a socket (PA12/PA11),
panel + pump/clutch on the outer pin row (PB2, PB1, PB15, PB14, PB13, PC4).
Hole coordinates as in router.py: CN10 odd = col 38 (inner), even = col 39 (outer), pin 1 in row 12."""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from router import Board
from left import jst

C0, R0 = 29, 10          # board = cols C0..C0+21, rows R0..R0+26


def build():
    b = Board('R', (C0, C0 + 21), (R0, R0 + 26), 'CN10')
    P = b.pin
    P(1, 'ABS'); P(2, 'LED'); P(9, 'GND'); P(12, 'CTX'); P(13, 'POT'); P(14, 'CRX'); P(15, 'BRK'); P(20, 'GNDL')
    P(22, 'KAN'); P(24, 'KAU'); P(26, 'FAN'); P(28, 'S1'); P(30, 'S2'); P(34, 'PMP')
    W = lambda h, net, label, card: b.pad(h, net, label, 'W', card)

    # ================= inner side (under the Nucleo, flat) =================
    # 3V3 down col 32 (top end at D1), GND row 16 + down col 33, connectors J6 / J11 / J12 in row 35
    b.preroute('3V3', [(32, 11), (32, 35)])
    b.preroute('GND', [(38, 16), (33, 16), (33, 35)])
    b.preroute('GND', [(33, 35), (33, 36), (42, 36), (42, 35)])
    b.preroute('GND', [(37, 36), (37, 35)])
    # ---- ABS lamp (CN10-1, PC9): group above the GND rail, R2/R3 carry the signal down to the left lanes ----
    b.preroute('ABS', [(38, 12), (33, 12)])
    b.part('D1', 'D', '1N5819', [((36, 11), 'ABS', 'a'), ((32, 11), '3V3', 'k')], 'abs', 'liegend, Ring links (3,3-V-Bahn)')
    b.preroute('ABS', [(36, 12), (36, 11)])
    b.part('R1', 'R', '2,7 kΩ', [((35, 12), 'ABS', 'a'), ((35, 16), 'GND', 'b')], 'abs', 'liegend senkrecht, über die Bahnen')
    b.part('C1', 'C', '100 nF', [((36, 13), 'ABS', 'a'), ((36, 15), 'GND', 'b')], 'abs')
    b.part('R2', 'R', '10 kΩ', [((33, 13), 'ABS', 'a'), ((29, 13), 'ABSL', 'b')], 'abs', 'liegend, Reihenwiderstand, springt über die 3,3-V-Bahn')
    b.part('R3', 'R', '1 kΩ 0,5 W', [((29, 14), 'ABSL', 'a'), ((29, 18), 'KL15', 'b')], 'abs', 'liegend senkrecht, 0,5-W-Typ (0,21 W gerechnet)')
    b.preroute('ABSL', [(29, 13), (30, 13), (30, 35)])
    b.preroute('KL15', [(29, 18), (29, 35)])
    # ---- poti (CN10-13, PA6) ----
    b.preroute('POT', [(38, 18), (34, 18), (34, 35)])
    b.part('C4', 'C', '100 nF', [((34, 30), 'POT', 'a'), ((33, 30), 'GND', 'b')], 'poti')
    # ---- brake light (CN10-15, PA7): divider + clamp jump over the poti lane, series resistor down to J12 ----
    b.preroute('BRK', [(38, 19), (36, 19), (36, 27)])
    b.part('R6', 'R', '2,7 kΩ', [((36, 21), 'BRK', 'a'), ((33, 21), 'GND', 'b')], 'brake', 'liegend, 3 Raster, springt über die Poti-Bahn')
    b.part('C3', 'C', '100 nF', [((36, 23), 'BRK', 'a'), ((33, 23), 'GND', 'b')], 'brake', 'springt über die Poti-Bahn')
    b.part('D2', 'D', '1N5819', [((36, 25), 'BRK', 'a'), ((32, 25), '3V3', 'k')], 'brake', 'liegend, Ring links (3,3-V-Bahn)')
    b.part('R5', 'R', '10 kΩ', [((36, 27), 'BRK', 'a'), ((36, 31), 'BRKL', 'b')], 'brake', 'liegend senkrecht, Reihenwiderstand')
    b.preroute('BRKL', [(36, 31), (36, 35)])
    jst(b, 'J6', 'ABS (J104) / Kl. 15', [('KL15', 'Kl. 15 (V4)', 1), ('ABSL', 'J104 Pin 16', 2)], (29, 35), 'abs')
    jst(b, 'J11', 'Lüfter-Poti', [('3V3', '3,3 V', 1), ('GND', 'GND', 2), ('POT', 'Schleifer', 3)], (32, 35), 'poti')
    jst(b, 'J12', 'Bremslicht', [('BRKL', 'Bremslicht', 1), ('GND', 'GND', 2)], (36, 35), 'brake')
    # inner 3V3 to the outer side: one insulated wire bridge outside the Nucleo (row 34, component side)
    for h in ((32, 34), (43, 34)):
        b.take(h, '3V3', 'Drahtbrücke BR1')
    b.jumpers.append(dict(net='3V3', a=[32, 34], b=[43, 34], plug=True))

    # ================= outer side (outside the Nucleo, standing parts ok) =================
    # ---- LED driver 74AHCT125 (CN10-2, PC8), notch left, pins 1-7 in row 13, 14-8 in row 10; J5 at the right edge ----
    names = ['1OE', '1A', '1Y', '2OE', '2A', '2Y', 'GND', '3Y', '3A', '3OE', '4Y', '4A', '4OE', 'VCC']
    nets = ['GNDC', 'LED', 'LEDY', 'GNDC', 'GNDC', 'GNDC', 'GNDC', 'V5', 'V5', 'V5', 'V5', 'V5', 'V5', 'V5']
    holes = [(42 + k, 13) for k in range(7)] + [(48 - k, 10) for k in range(7)]
    b.part('U1', 'DIP', '74AHCT125 (DIP-14)', [(h, nets[k], str(k + 1)) for k, h in enumerate(holes)], 'led',
           'Kerbe links; Pinfolge im Datenblatt prüfen. Gatter 2 an Masse, Gatter 3/4 an 5 V', notch='L', names=names)
    b.preroute('LED', [(39, 12), (43, 12), (43, 13)])
    b.preroute('LEDY', [(44, 13), (44, 12), (49, 12)])
    b.preroute('GNDC', [(42, 13), (42, 14), (50, 14), (50, 12)])
    b.preroute('V5', [(42, 10), (50, 10)])
    b.part('C2', 'C', '100 nF', [((41, 10), 'V5', 'a'), ((41, 13), 'GNDC', 'b')], 'led', '5 V–GND dicht am Chip, springt über die LED-Bahn')
    b.part('R4', 'R', '330 Ω', [((49, 12), 'LEDY', 'a'), ((49, 11), 'DIN', 'b')], 'led', 'stehend (außerhalb des Nucleo)')
    jst(b, 'J5', 'LED-Leiste', [('V5', '+5 V groß', 3), ('DIN', 'DIN', 2), ('GNDC', 'GND', 1)], (50, 10), 'led', vertical=True, opening='R')
    # ---- CAN module standing in a 6-pin socket right next to CN10-12/14 (PA12 TX, PA11 RX); CAN bus as soldered cable ----
    can = ['3V3', 'GND', 'CTX', 'CRX', 'CANH', 'CANL']
    cnet = ['3V3', 'GNDL', 'CTX', 'CRX', 'CANH', 'CANL']
    b.part('U2', 'MOD', 'SN65HVD230-Modul (gesteckt)', [((41, 15 + k), cnet[k], n) for k, n in enumerate(can)], 'can',
           'in Buchsenleiste 6-polig, Modul steht senkrecht (außerhalb des Nucleo); Pinfolge am eigenen Modul prüfen', names=can)
    b.preroute('CTX', [(39, 17), (41, 17)])
    b.preroute('CRX', [(39, 18), (41, 18)])
    b.preroute('3V3', [(41, 15), (49, 15), (49, 36), (43, 36), (43, 25)])
    b.preroute('GNDL', [(41, 16), (42, 16), (42, 21), (39, 21)])
    b.preroute('GNDL', [(42, 21), (47, 21), (47, 35)])
    W((40, 19), 'CANH', 'CAN-H (Bus)', 'can')
    W((40, 20), 'CANL', 'CAN-L (Bus)', 'can')
    b.preroute('GNDC', [(50, 14), (50, 35)])
    # ---- panel switches (J10): lanes right, then down to row 35; pull-ups lying over GND col 47 to the 3V3 rail in col 49 ----
    b.preroute('KAN', [(39, 22), (46, 22), (46, 35)])
    b.preroute('KAU', [(39, 23), (45, 23), (45, 35)])
    b.preroute('FAN', [(39, 24), (44, 24), (44, 35)])
    for ref, net, c, row, card in (('R7', 'KAN', 46, 26, 'comp'), ('R8', 'KAU', 45, 28, 'comp'), ('R9', 'FAN', 44, 30, 'fan')):
        b.part(ref, 'R', '10 kΩ', [((c, row), net, 'a'), ((49, row), '3V3', 'b')], card,
               f'liegend, {49 - c} Raster, springt über die Bahnen rechts (GND, 3,3 V); Pull-up an 3,3 V')
    jst(b, 'J10', 'Panel „Motor“', [('FAN', 'Lüfter A/M', 1), ('KAU', 'Kompressor AUTO', 2), ('KAN', 'Kompressor AN', 3), ('GNDL', 'GND', 4)], (44, 35), 'comp')
    # ---- pump / clutch (J9): lanes right, down, one step left at the bottom; pull-ups to 3V3 col 43, diodes standing in the lane ----
    b.preroute('S1', [(39, 25), (42, 25), (42, 31)])
    b.preroute('S2', [(39, 26), (41, 26), (41, 30)])
    b.preroute('PMP', [(39, 28), (40, 28), (40, 29)])
    b.part('R10', 'R', '10 kΩ', [((42, 26), 'S1', 'a'), ((43, 26), '3V3', 'b')], 'clutch', 'stehend (außerhalb des Nucleo), Pull-up an 3,3 V')
    b.part('R11', 'R', '10 kΩ', [((41, 27), 'S2', 'a'), ((43, 27), '3V3', 'b')], 'clutch', 'stehend, Beine 2 Raster über die S1-Bahn; Pull-up an 3,3 V')
    b.part('R12', 'R', '10 kΩ', [((40, 28), 'PMP', 'a'), ((43, 28), '3V3', 'b')], 'pump', 'liegend, 3 Raster, springt über die Kupplungs-Bahnen; Pull-up an 3,3 V')
    b.part('D_PMP', 'D', '1N5819', [((40, 29), 'PMP', 'a'), ((40, 30), 'PMPL', 'k')], 'pump', 'stehend in der Bahn, Körper über dem Ring-Loch (unten)')
    b.part('D_S2', 'D', '1N5819', [((41, 30), 'S2', 'a'), ((41, 31), 'S2L', 'k')], 'clutch', 'stehend in der Bahn, Körper über dem Ring-Loch (unten)')
    b.part('D_S1', 'D', '1N5819', [((42, 31), 'S1', 'a'), ((42, 32), 'S1L', 'k')], 'clutch', 'stehend in der Bahn, Körper über dem Ring-Loch (unten)')
    b.preroute('PMPL', [(40, 30), (40, 31), (39, 31), (39, 35)])
    b.preroute('S2L', [(41, 31), (41, 32), (40, 32), (40, 35)])
    b.preroute('S1L', [(42, 32), (42, 33), (41, 33), (41, 35)])
    jst(b, 'J9', 'Fußraum (Pumpe, Kupplung)', [('PMPL', 'Pumpe K3/87a', 1), ('S2L', 'Kupplung S2', 2), ('S1L', 'Kupplung S1', 3), ('GND', 'GND', 4)], (39, 35), 'clutch')
    # ---- 3.3 V + GND from the left board ----
    jst(b, 'J8', '3,3 V von der linken Platine', [('3V3', '3,3 V', 1), ('GNDC', 'GND', 2)], (49, 35), 'v3')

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
