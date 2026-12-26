"""CAN FD magnetic encoder node: schematic only (no PCB).

Run from anywhere:  python3 design.py
Reuses the mainboard schematic engine (../../generator) with the installed KiCad stock libraries.
Set KICAD_SYMBOL_DIR if the stock symbols are not in /usr/share/kicad/symbols.
"""
import copy, json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'generator'))
import engine, symlib
from engine import Sheet
from sexp import Sym as S, dump, parse, find, find1
from customsyms import _symbol, _pin

symlib.STOCK = os.environ.get('KICAD_SYMBOL_DIR', '/usr/share/kicad/symbols')
symlib.from_can = symlib.from_stock          # engine pulls power symbols through from_can
engine.PROJECT = NAME = 'encoder_node'
LIB = NAME

DS_STM = 'https://www.st.com/resource/en/datasheet/stm32c092gb.pdf'
DS_CAN = 'https://www.ti.com/lit/ds/symlink/tcan11623-q1.pdf'
DS_ENC = 'https://www.infineon.com/row/public/documents/24/49/infineon-as5047p-datasheet-en.pdf'
DS_XTAL = 'https://ecsxtal.com/store/pdf/ECX-1637B2.pdf'
DS_GH = 'https://www.jst-mfg.com/product/pdf/eng/eGH.pdf'

FP_MCU = 'Package_DFN_QFN:QFN-28_4x4mm_P0.5mm'                       # ST UFQFPN28: no exposed pad
FP_CAN = 'Package_SON:VSON-14-1EP_3x4.45mm_P0.65mm_EP1.6x4.2mm'      # TI DMT0014B
FP_ENC = 'Package_SO:TSSOP-14_4.4x5mm_P0.65mm'
FP_XTAL = 'Crystal:Crystal_SMD_2016-4Pin_2.0x1.6mm'
FP_J = 'Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal'
C0402 = 'Capacitor_SMD:C_0402_1005Metric'
C0603 = 'Capacitor_SMD:C_0603_1608Metric'
R0603 = 'Resistor_SMD:R_0603_1608Metric'
TPFP = 'TestPoint:TestPoint_Pad_D1.0mm'
HOLE = 'MountingHole:MountingHole_2.7mm_M2.5'


# ------------------------------------------------------------------ project symbols
def stm32():
    """STM32C092GBUx, UFQFPN28. DS14720 Table 12 / Figure 5."""
    B, I = 'bidirectional', 'passive'
    left = [('5', 'PF2-NRST', B), None, ('1', 'PC14-OSCX_IN', B), ('2', 'PC15-OSCX_OUT', B), None,
            ('6', 'PA0', B), ('7', 'PA1', B), ('8', 'PA2', B), ('9', 'PA3', B), ('10', 'PA4', B),
            ('11', 'PA5', B), ('12', 'PA6', B), ('13', 'PA7', B)]
    right = [('14', 'PB0', B), ('15', 'PB1', B), ('16', 'PA8', B), ('17', 'PC6', B), ('18', 'PA11[PA9]', B),
             ('19', 'PA12[PA10]', B), ('20', 'PA13', B), ('21', 'PA14-BOOT0', B), ('22', 'PA15', B),
             ('23', 'PB3', B), ('24', 'PB4', B), ('25', 'PB5', B), ('26', 'PB6', B), ('27', 'PB7', B),
             ('28', 'PB8', B)]
    pins = []
    for i, p in enumerate(left):
        if p:
            pins.append(_pin(p[2], -15.24, 17.78 - i * 2.54, 0, p[1], p[0]))
    for i, p in enumerate(right):
        pins.append(_pin(p[2], 15.24, 17.78 - i * 2.54, 180, p[1], p[0]))
    pins.append(_pin('power_in', 0, 22.86, 270, 'VDD/VDDA', '3'))
    pins.append(_pin('power_in', 0, -22.86, 90, 'VSS/VSSA', '4'))
    return _symbol('STM32C092GBUx', 'U', 'STM32C092GBU6', FP_MCU, DS_STM,
                   'Cortex-M0+ 48 MHz, 128 KB flash, FDCAN, UFQFPN28', -12.7, 20.32, 12.7, -20.32, pins)


def tcan():
    """TCAN11623-Q1 DMT, datasheet SLLSF83B Table 4-2. Pin 15 = thermal pad."""
    left = [('1', 'TXD', 'input'), ('4', 'RXD', 'output'), ('14', 'nSLP', 'input'), ('11', 'nRST', 'bidirectional'),
            ('9', 'WAKE', 'input'), ('6', 'TS', 'output'), ('7', 'INH', 'output')]
    right = [('10', 'VSUP', 'power_in'), ('8', 'VLDO3', 'power_out'), ('5', 'VIO', 'power_in'),
             ('3', 'VFLT', 'passive'), None, ('13', 'CANH', 'bidirectional'), ('12', 'CANL', 'bidirectional')]
    pins = []
    for i, p in enumerate(left):
        pins.append(_pin(p[2], -12.7, 7.62 - i * 2.54, 0, p[1], p[0]))
    for i, p in enumerate(right):
        if p:
            pins.append(_pin(p[2], 12.7, 7.62 - i * 2.54, 180, p[1], p[0]))
    pins.append(_pin('power_in', -2.54, -12.7, 90, 'GND', '2'))
    pins.append(_pin('passive', 2.54, -12.7, 90, 'PAD', '15'))
    return _symbol('TCAN11623DMT', 'U', 'TCAN11623DMTRQ1', FP_CAN, DS_CAN,
                   'CAN FD transceiver with 3.3 V 70 mA LDO, VSON-14', -10.16, 10.16, 10.16, -10.16, pins)


def as5047p():
    """KiCad stock Sensor_Magnetic:AS5047D (same pinout), renamed. VDD3V3 is an input in 3.3 V mode."""
    s = symlib.from_stock('Sensor_Magnetic:AS5047D')
    s[1] = 'AS5047P'
    for sub in find(s, 'symbol'):
        sub[1] = sub[1].replace('AS5047D', 'AS5047P')
        for p in find(sub, 'pin'):
            if find1(p, 'number')[1] == '12':
                p[1] = S('passive')
    for p in find(s, 'property'):
        if p[1] == 'Value':
            p[2] = 'AS5047P'
        if p[1] == 'Datasheet':
            p[2] = DS_ENC
        if p[1] == 'Description':
            p[2] = 'Magnetic rotary position sensor, SPI/ABI/UVW/PWM, TSSOP-14'
    return s


LIBFILE = os.path.join(OUT, LIB + '.kicad_sym')
with open(LIBFILE, 'w', encoding='utf-8') as f:
    f.write(dump([S('kicad_symbol_lib'), [S('version'), S('20251024')], [S('generator'), 'kicad_symbol_editor'],
                  [S('generator_version'), '10.0'], as5047p(), stm32(), tcan()]) + '\n')


def cust(n):
    return symlib.from_file(LIBFILE, n, LIB + ':' + n)


# ------------------------------------------------------------------ schematic
W = Sheet(paper=(420, 297))


def part(lib, ref, val, x, y, nets, fp, mpn=None, ds='', fields='above', src=None, side='F', dnp=False,
         shapes=None):
    extra = {'Side': 'Back (B.Cu), centered' if side == 'B' else 'Front (F.Cu)'}
    if mpn:
        extra['MPN'] = mpn
    return W.place(lib, ref, val, x, y, nets, footprint=fp, src=src, fields=fields, extra=extra,
                   datasheet=ds, dnp=dnp, shapes=shapes)


def cap(ref, val, x, y, rail, fp=C0402):
    part('Device:C_Small', ref, val, x, y, {'1': rail, '2': 'GND'}, fp, fields='right')


V = '+3.3V'
W.region(15.24, 15.24)                       # keep clear of the drawing-sheet frame

# --- connector, CAN, power ------------------------------------------------------------------------
W.box(10.16, 10.16, 137.16, 86.36, 'CAN FD transceiver + 3V3 regulator + bus connector')
part('Connector_Generic:Conn_01x04', 'J1', 'CAN', 25.4, 45.72,
     {'1': 'VIN', '2': 'CANH', '3': 'CANL', '4': 'GND'}, FP_J, 'SM04B-GHS-TB', DS_GH)
W.text('1 VIN (5.5-28 V)  2 CANH', 13.97, 57.15)
W.text('3 CANL            4 GND', 13.97, 59.69)
part(LIB + ':TCAN11623DMT', 'U2', 'TCAN11623DMTRQ1', 81.28, 45.72,
     {'1': 'CAN_TX', '4': 'CAN_RX', '14': V, '11': None, '9': 'GND', '6': None, '7': None,
      '10': 'VIN', '8': V, '5': V, '3': 'VFLT', '13': 'CANH', '12': 'CANL', '2': 'GND', '15': 'GND'},
     FP_CAN, 'TCAN11623DMTRQ1', DS_CAN, src=cust('TCAN11623DMT'), fields=(-10.16, -17.78),
     shapes={'CAN_TX': 'input', 'CAN_RX': 'output'})
part('Device:R', 'R1', '120R DNP', 132.08, 45.72, {'1': 'CANH', '2': 'CANL'}, R0603, fields='right', dnp=True)
cap('C5', '100nF 50V', 33.02, 81.28, 'VIN')
cap('C6', '100nF', 58.42, 81.28, V)
cap('C7', '4.7uF', 83.82, 81.28, V, C0603)
cap('C8', '10uF', 109.22, 81.28, 'VFLT', C0603)
W.text('C5 VSUP   C6 VIO   C7 VLDO3 (3V3)   C8 VFLT', 27.94, 93.98)
W.flag('VIN', 124.46, 78.74)
W.flag('GND', 137.16, 78.74)

# --- encoder ------------------------------------------------------------------------------------
W.box(152.4, 10.16, 134.62, 86.36, 'Magnetic encoder (ONLY part on the back, centered)')
part(LIB + ':AS5047P', 'U3', 'AS5047P-ATSM', 205.74, 48.26,
     {'1': 'ENC_CS', '2': 'ENC_SCK', '3': 'ENC_MISO', '4': 'ENC_MOSI', '5': 'GND', '6': None, '7': None,
      '8': None, '9': None, '10': None, '11': V, '12': V, '13': 'GND', '14': None},
     FP_ENC, 'AS5047P-ATSM', DS_ENC, src=cust('AS5047P'), side='B', fields=(10.16, -22.86))
cap('C3', '100nF', 256.54, 48.26, V)
W.text('3.3 V mode: VDD (11) and VDD3V3 (12) both on 3V3.', 157.48, 83.82)
W.text('TEST (5) to GND. ABI / UVW / PWM outputs unused.', 157.48, 86.36)

# --- MCU ----------------------------------------------------------------------------------------
W.box(10.16, 101.6, 137.16, 96.52, 'MCU')
nc = {n: None for n in ('6', '7', '8', '9', '16', '17', '18', '19', '22', '23', '24', '25', '26', '27', '28')}
part(LIB + ':STM32C092GBUx', 'U1', 'STM32C092GBU6', 71.12, 147.32,
     dict(nc, **{'1': 'OSC_IN', '2': 'OSC_OUT', '3': V, '4': 'GND', '5': 'NRST', '10': 'ENC_CS', '11': 'ENC_SCK',
                 '12': 'ENC_MISO', '13': 'ENC_MOSI', '14': 'CAN_RX', '15': 'CAN_TX', '20': 'SWDIO',
                 '21': 'SWCLK'}),
     FP_MCU, 'STM32C092GBU6', DS_STM, src=cust('STM32C092GBUx'), fields=(5.08, -25.4),
     shapes={'OSC_IN': 'input', 'OSC_OUT': 'output', 'CAN_TX': 'output', 'CAN_RX': 'input', 'ENC_CS': 'output',
             'ENC_SCK': 'output', 'ENC_MOSI': 'output', 'ENC_MISO': 'input'})
cap('C1', '100nF', 119.38, 132.08, V)
cap('C2', '100nF', 119.38, 162.56, 'NRST')
W.text('C1 VDD', 116.84, 144.78)
W.text('C2 NRST', 116.84, 175.26)
W.text('PB0/PB1 = FDCAN1 RX/TX (ROM bootloader CAN pins).', 15.24, 190.5)
W.text('PA4-PA7 = SPI1 (CS is a software GPIO).', 15.24, 193.04)

# --- clock ----------------------------------------------------------------------------------------
W.box(152.4, 101.6, 60.96, 96.52, '40 MHz crystal')
part('Device:Crystal_GND24', 'Y1', '40MHz 8pF', 182.88, 134.62,
     {'1': 'OSC_IN', '2': 'GND', '3': 'OSC_OUT', '4': 'GND'}, FP_XTAL, 'ECS-400-8-37B2-CWY-TR', DS_XTAL,
     fields=(7.62, -10.16))
cap('C9', '8.2pF C0G', 167.64, 165.1, 'OSC_IN')
cap('C10', '8.2pF C0G', 190.5, 165.1, 'OSC_OUT')
W.text('HSE crystal mode on PC14/PC15.', 157.48, 185.42)
W.text('Load caps assume ~4 pF stray.', 157.48, 187.96)

# --- programming + mechanical -----------------------------------------------------------------------
W.box(218.44, 101.6, 68.58, 96.52, 'Programming pads + mounting')
for i, (ref, net) in enumerate((('TP1', 'SWDIO'), ('TP2', 'SWCLK'), ('TP3', 'NRST'), ('TP4', V), ('TP5', 'GND'))):
    part('Connector:TestPoint', ref, '3V3' if net == V else net, 228.6 + 20.32 * (i // 3), 121.92 + 22.86 * (i % 3), {'1': net}, TPFP,
         fields='right')
for i, ref in enumerate(('H1', 'H2')):
    W.place('Mechanical:MountingHole', ref, 'M2.5', 269.24, 121.92 + i * 22.86, {}, footprint=HOLE, fields='right')
W.text('Board 16 x 16 mm.', 223.52, 185.42)
W.text('H1/H2 on one diagonal.', 223.52, 187.96)

engine.number_power(W)
tree = W.tree('CAN FD magnetic encoder node', '16 x 16 mm; AS5047P on back, all else front. See README.md')
find1(find1(tree, 'title_block'), 'date')[1] = '2026-12-26'
engine.write(os.path.join(OUT, NAME + '.kicad_sch'), tree)

with open(os.path.join(OUT, 'sym-lib-table'), 'w') as f:
    f.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "%s") (type "KiCad") (uri "${KIPRJMOD}/%s.kicad_sym") '
            '(options "") (descr "Encoder node symbols"))\n)\n' % (LIB, LIB))
pro = os.path.join(OUT, NAME + '.kicad_pro')
if not os.path.exists(pro):
    with open(pro, 'w') as f:
        json.dump({'meta': {'filename': NAME + '.kicad_pro', 'version': 3}}, f, indent=2)
        f.write('\n')
for o in W.overlaps():
    print('overlap', o)
for o in W.outside():
    print('outside', o)
