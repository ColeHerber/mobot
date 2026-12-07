"""VL53L9CX ToF sub-board schematic. Run: python3 -I design_tof.py <out_dir>

Reuses the mainboard generator engine (mainboard/kicad/generator). Like the mainboard, rerunning this
makes new UUIDs, so don't rerun it once a PCB has been placed from the schematic: edit by hand instead.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'generator'))
import engine, symlib, customsyms
from engine import Sheet
from sexp import Sym as S, dump

OUT = sys.argv[1]
engine.PROJECT = 'vl53l9_tof'

# extra rails: stock power symbols (the mainboard engine only knows +3.3V/+5V/GND)
for rail in ('+2V8', '+1V8', '+1V2'):
    engine.POWER[rail] = 'power:' + rail
_from_can = symlib.from_can


def _can_or_stock(lib_id):
    try:
        return _from_can(lib_id)
    except KeyError:
        return symlib.from_stock(lib_id)


symlib.from_can = _can_or_stock
engine.symlib.from_can = _can_or_stock
CAN = _can_or_stock


# ---------------------------------------------------------------- project symbol: VL53L9CX
def vl53l9cx():
    P = customsyms._pin
    L = []
    x0, x1 = -20.32, 20.32
    left = [('A5', 'DATA_P', 'output'), ('A6', 'DATA_N', 'output'), ('A8', 'CLK_P', 'output'),
            ('A9', 'CLK_N', 'output'), None, ('A12', 'SDA', 'bidirectional'), ('A11', 'SCL', 'input'), None,
            ('E11', 'AP_CLK', 'input'), ('B12', 'XSHUT', 'input'), ('D12', 'SYNC_IN', 'bidirectional'),
            ('A10', 'INTR', 'bidirectional'), None, ('E3', 'RSVD1', 'no_connect'), ('E12', 'RSVD2', 'no_connect')]
    right = [('B1', 'VBAT_LDD', 'power_in'), ('D1', 'VBAT_RX', 'power_in'), None, ('E6', 'AVDD', 'power_in'),
             None, ('C12', 'DVDD', 'power_in'), None, ('E8', 'IOVDD', 'power_in'), None, None,
             ('E5', 'VSS/VPP', 'passive')]
    top = 17.78
    for col, x, ang in ((left, x0 - 2.54, 0), (right, x1 + 2.54, 180)):
        y = top
        for p in col:
            if p:
                L.append(P(p[2], x, y, ang, p[1], p[0]))
            y -= 2.54
    # AVDD is two pads (E6, E7): stack E7 under E6
    L.append(P('passive', x1 + 2.54, top - 3 * 2.54, 180, 'AVDD', 'E7', hide=True))
    bot = top - 15 * 2.54 - 2.54
    groups = [(-10.16, 'VSS', ['A1', 'A4', 'A7', 'C1', 'E1', 'E2', 'E4', 'E9', 'E10']),
              (0.0, 'VSS_DRIVER', ['A2', 'A3']),
              (10.16, 'THERMAL', ['B4', 'B5', 'B6', 'B7', 'B8', 'B9', 'D4', 'D5', 'D6', 'D7', 'D8', 'D9'])]
    for x, nm, nums in groups:
        for i, n in enumerate(nums):
            L.append(P('power_in' if i == 0 else 'passive', x, bot, 90, nm, n, hide=i > 0))
    return customsyms._symbol(
        'VL53L9CX', 'U', 'VL53L9CXV0VE/1', 'vl53l9:ST_VL53L9CX_OLGA42',
        'https://www.st.com/resource/en/datasheet/vl53l9cx.pdf',
        'ST VL53L9CX 2.3k-zone dToF 3D lidar module, OLGA 12.83 x 6.10 x 4.64 mm. I2C/I3C control (0x29), '
        'MIPI CSI-2 1-lane output. B4-B9/D4-D9 are the 12 thermal pads (VSS).',
        x0, top + 2.54, x1, bot + 2.54, L)


SYMLIB = os.path.join(OUT, 'vl53l9.kicad_sym')
with open(SYMLIB, 'w') as f:
    f.write(dump([S('kicad_symbol_lib'), [S('version'), S('20251024')], [S('generator'), 'kicad_symbol_editor'],
                  [S('generator_version'), '10.0'], vl53l9cx()]) + '\n')

# ---------------------------------------------------------------- footprints / helpers
R0402 = 'Resistor_SMD:R_0402_1005Metric'
C0402 = 'Capacitor_SMD:C_0402_1005Metric'
C0603 = 'Capacitor_SMD:C_0603_1608Metric'
C0805 = 'Capacitor_SMD:C_0805_2012Metric'
SOT235 = 'Package_TO_SOT_SMD:SOT-23-5'
TSSOP14 = 'vl53l9:TQFN-14-1EP_3.5x3.5mm_P0.5mm'      # PI4ULS3V204ZBEX
WR = '~'

W = Sheet(paper=(440, 340))


def vC(ref, val, x, ytop, fp=C0402, top=WR, bot='GND'):
    return W.place('Device:C_Small', ref, val, x, ytop + 2.54, {'1': top, '2': bot}, footprint=fp,
                   src=CAN('Device:C_Small'), fields='right')


def vR(ref, val, x, ytop, top=WR, bot=WR, fp=R0402, dnp=False):
    return W.place('Device:R_US', ref, val, x, ytop + 3.81, {'1': top, '2': bot}, footprint=fp,
                   src=CAN('Device:R_US'), fields='right', dnp=dnp)


def hR(ref, val, xl, y, left=WR, right=WR, fp=R0402):
    return W.place('Device:R_US', ref, val, xl + 3.81, y, {'1': left, '2': right}, rot=90, footprint=fp,
                   src=CAN('Device:R_US'), fields='hz')


def pflag(net, x, y):
    W.flag(net, x, y)


# ================================================================ connectors
W.region(15, 15)
W.box(0, 0, 150, 128, 'Connectors')
FPC = 'Connector_FFC-FPC:TE_1-84952-5_1x15-1MP_P1.0mm_Horizontal'   # leads stick out behind the body: hand-solderable
fpc_nets = {'1': 'GND', '2': 'MIPI_D0_N', '3': 'MIPI_D0_P', '4': 'GND', '5': None, '6': None, '7': 'GND',
            '8': 'MIPI_CLK_N', '9': 'MIPI_CLK_P', '10': 'GND', '11': 'H_XSHUT', '12': 'H_INTR',
            '13': 'H_SCL', '14': 'H_SDA', '15': '+3.3V'}
W.place('Connector_Generic:Conn_01x15', 'J1', 'CAMERA 1-84952-5', 45.72, 50.8, fpc_nets, rot=180,
        footprint=FPC, fields='above',
        shapes={'MIPI_D0_N': 'output', 'MIPI_D0_P': 'output', 'MIPI_CLK_N': 'output', 'MIPI_CLK_P': 'output',
                'H_INTR': 'output', 'H_XSHUT': 'input'})
W.place('Connector_Generic:Conn_01x02', 'J2', 'CAM TRIG', 116.84, 50.8, {'1': 'SYNC_IN', '2': 'GND'},
        footprint='Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal', fields='above',
        shapes={'SYNC_IN': 'input'})
MH = 'vl53l9:MountingHole_2.2mm_M2_Pad_3.2mm'     # Raspberry Pi camera holes: plated, GND, ring sized for the 2 mm edge margin
_n0 = len(W.syms)
for ref, x, y in (('H1', 99.06, 86.36), ('H2', 121.92, 86.36), ('H3', 99.06, 106.68), ('H4', 121.92, 106.68)):
    W.place('Mechanical:MountingHole_Pad', ref, 'M2', x, y, {'1': 'GND'}, footprint=MH, fields='right')
# test pads (back side, bare copper on existing vias): not in the BOM
for k, (net, x) in enumerate((('GND', 20.32), ('+3.3V', 38.1), ('+2V8', 55.88), ('+1V8', 73.66), ('+1V2', 91.44),
                              ('AP_CLK', 109.22))):
    W.place('Connector:TestPoint', 'TP%d' % (k + 1), net.lstrip('+'), x, 121.92, {'1': net},
            footprint='TestPoint:TestPoint_Pad_D1.0mm', fields='right')
for node, ref in W.syms[_n0:]:
    for item in node:
        if isinstance(item, list) and item and item[0] in ('in_bom', 'in_pos_files'):
            item[1] = S('no')

# ================================================================ power
W.region(175, 15)
W.box(0, 0, 240, 128, 'Power')
W.pwr('+3.3V', 7.62, 15.24)
W.wire((7.62, 15.24), (7.62, 20.32), (45.72, 20.32))
pflag('+3.3V', 17.78, 20.32)
vC('C1', '22uF 10V', 27.94, 20.32, C0805)
vC('C2', '22uF 10V', 45.72, 20.32, C0805)
pflag('GND', 17.78, 40.64)

ldos = [('U2', 'LDK130M28RY', '+2V8', 'Regulator_Linear:LDK130-18_SOT23_SOT353', 'C3', 'C4', 'C5', 15.24),
        ('U3', 'LDK130M18R', '+1V8', 'Regulator_Linear:LDK130-18_SOT23_SOT353', 'C6', 'C7', 'C8', 53.34),
        ('U4', 'LDK130M12R', '+1V2', 'Regulator_Linear:LDK130-12_SOT23_SOT353', 'C9', 'C10', 'C11', 91.44)]
for ref, val, rail, lib, cin, cbp, cout, y in ldos:
    xin = 66.04
    W.pwr('+3.3V', xin, y)
    U = W.place(lib, ref, val, 111.76, y + 5.08, {'1': WR, '2': 'GND', '3': WR, '4': WR, '5': WR},
                footprint=SOT235, fields='above')
    yi = U['1'][1]
    W.wire((xin, y), (xin, yi), U['1'])
    W.wire((99.06, yi), (99.06, U['3'][1]), U['3'])
    vC(cin, '1uF', 83.82, yi)
    # BP: 10 nF to GND (noise bypass)
    bp = U['4']
    W.wire(bp, (bp[0] + 5.08, bp[1]))
    vC(cbp, '10nF', bp[0] + 5.08, bp[1])
    yo = U['5'][1]
    W.wire(U['5'], (190.5, yo))
    vC(cout, '10uF', 162.56, yo, C0603)
    W.pwr(rail, 190.5, yo)

# ================================================================ level translation
W.region(15, 153)
W.box(0, 0, 200, 140, 'Level translation 3.3 V / 1.8 V')
LS = 'Logic_LevelTranslator:TXS0104EPW'
U = W.place(LS, 'U5', 'PI4ULS3V204ZBEX', 96.52, 38.1, {
    '1': WR, '2': 'H_SDA', '3': 'H_SCL', '4': None, '5': 'H_INTR', '6': None, '7': 'GND', '8': WR,
    '9': None, '10': 'INTR', '11': None, '12': 'SCL', '13': 'SDA', '14': WR}, footprint=TSSOP14,
    fields=(-30.48, 11.43), shapes={'H_INTR': 'output', 'INTR': 'input'})
va, vb, oe = U['1'], U['14'], U['8']
W.pwr('+3.3V', va[0] - 12.7, va[1] - 7.62)
W.wire((va[0] - 12.7, va[1] - 7.62), (va[0] - 12.7, va[1]), va)
W.wire((va[0] - 12.7, va[1]), (va[0] - 12.7, oe[1]), oe)
vC('C12', '100nF', va[0] - 22.86, va[1])
W.wire((va[0] - 22.86, va[1]), (va[0] - 12.7, va[1]))
W.pwr('+1V8', vb[0] + 12.7, vb[1] - 7.62)
W.wire((vb[0] + 12.7, vb[1] - 7.62), (vb[0] + 12.7, vb[1]), vb)
vC('C13', '100nF', vb[0] + 22.86, vb[1])
W.wire((vb[0] + 12.7, vb[1]), (vb[0] + 22.86, vb[1]))

# XSHUT and SYNC are 3.3 V -> 1.8 V inputs: plain dividers instead of a second translator.
# XSHUT: P4 CAM_PWR_EN (3.3 V) -> 1k / 1.2k -> 1.8 V. SYNC: mainboard CAM_TRIG has R32 = 1k in series, so 1.2k here
# makes 1.8 V (leave mainboard R33 unfitted).
hR('R4', '1k', 60.96, 88.9, left='H_XSHUT', right='XSHUT')
vR('R5', '1.2k', 101.6, 83.82, top='XSHUT', bot='GND')
vR('R3', '1.2k', 139.7, 83.82, top='SYNC_IN', bot='GND')
# I2C pull-ups: host side to 3.3 V, sensor side to 1.8 V (parallel with the translator's internal 10k)

# ================================================================ sensor
W.region(225, 153)
W.box(0, 0, 190, 140, 'VL53L9CX')
U = W.place('vl53l9:VL53L9CX', 'U1', 'VL53L9CXV0VE/1', 50.8, 60.96, {
    'A5': 'MIPI_D0_P', 'A6': 'MIPI_D0_N', 'A8': 'MIPI_CLK_P', 'A9': 'MIPI_CLK_N', 'A12': 'SDA', 'A11': 'SCL',
    'E11': 'AP_CLK', 'B12': 'XSHUT', 'D12': 'SYNC_IN', 'A10': 'INTR', 'E3': None, 'E12': None,
    'B1': '+3.3V', 'D1': '+3.3V', 'E6': '+2V8', 'C12': '+1V2', 'E8': '+1V8', 'E5': WR,
    'A1': 'GND', 'A2': 'GND', 'B4': 'GND'},
    footprint='vl53l9:ST_VL53L9CX_OLGA42', src=symlib.from_file(SYMLIB, 'VL53L9CX', 'vl53l9:VL53L9CX'),
    fields='above', datasheet='https://www.st.com/resource/en/datasheet/vl53l9cx.pdf',
    shapes={'MIPI_D0_P': 'output', 'MIPI_D0_N': 'output', 'MIPI_CLK_P': 'output', 'MIPI_CLK_N': 'output',
            'XSHUT': 'input', 'SYNC_IN': 'input', 'INTR': 'output'})
e5 = U['E5']
W.wire(e5, (e5[0] + 7.62, e5[1]))
R = W.place('Device:R_US', 'R1', '0R', e5[0] + 7.62, e5[1] + 3.81, {'1': WR, '2': 'GND'}, footprint=R0402,
            src=CAN('Device:R_US'), fields='right')
# decoupling at the module pins (DS14879 Fig. 6)
for i, (ref, val, rail, fp) in enumerate([('C16', '10uF', '+3.3V', C0603), ('C17', '10uF', '+3.3V', C0603),
                                          ('C18', '4.7uF', '+2V8', C0402), ('C19', '1uF', '+1V8', C0402),
                                          ('C20', '4.7uF', '+1V2', C0402)]):
    x = 106.68 + i * 15.24
    W.pwr(rail, x, 15.24)
    vC(ref, val, x, 15.24, fp)
# clock: ECS-2520MVLC 12 MHz, 1.8 V CMOS
Y = W.place('Oscillator:ECS-2520MV-xxx-xx', 'Y1', 'ECS-2520MVLC-120-CN-TR', 132.08, 78.74,
            {'1': '+1V8', '2': 'GND', '3': WR, '4': WR},
            footprint='Oscillator:Oscillator_SMD_ECS_2520MV-xxx-xx-4Pin_2.5x2.0mm', fields=(10.16, 6.35))
v4 = Y['4']
W.pwr('+1V8', v4[0], v4[1] - 7.62)
W.wire((v4[0], v4[1] - 7.62), v4)
vC('C21', '100nF', v4[0] + 15.24, v4[1] - 7.62)
W.wire((v4[0], v4[1] - 7.62), (v4[0] + 15.24, v4[1] - 7.62))
hR('R2', '0R', Y['3'][0] + 2.54, Y['3'][1], left=WR, right='AP_CLK')
W.wire(Y['3'], (Y['3'][0] + 2.54, Y['3'][1]))

W.region(0, 0)
W.cur_box = None
engine.number_power(W)
tree = W.tree('VL53L9CX ToF sub-board', '')
engine.find1(tree, 'title_block')[2][1] = '2026-12-05'
engine.write(os.path.join(OUT, 'vl53l9_tof.kicad_sch'), tree)
print('label nets:', len(W.nets_used), 'single-use:', sorted(k for k, v in W.nets_used.items() if v < 2))
ov = W.overlaps()
print('overlaps:', len(ov))
for o in ov:
    print('  ', o)
out = W.outside()
print('outside boxes:', len(out))
for o in out:
    print('  ', o)
