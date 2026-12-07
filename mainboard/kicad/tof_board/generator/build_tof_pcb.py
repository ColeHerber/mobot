"""VL53L9CX ToF board layout: Raspberry Pi Camera Module 2 footprint (25 x 23.862 mm, 2 mm corner radii,
4x 2.2 mm holes on a 21 x 12.5 mm grid, sensor at the lens position 9.462 mm above the FPC edge). 4-layer; all parts on
top except J1 (camera FPC) on the back, like camera boards, so the sensor can sit exactly at the lens position.

Run with KiCad's bundled python from tof_board/:
  kicad-cli sch export netlist --format kicadsexpr -o /tmp/x.net vl53l9_tof.kicad_sch
  $PY generator/build_tof_pcb.py /tmp/x.net
  kicad-cli pcb drc --refill-zones --save-board vl53l9_tof.kicad_pcb
Rebuilds vl53l9_tof.kicad_pcb from scratch (new UUIDs): don't rerun once the board is hand-edited.
"""
import os, sys
import pcbnew
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, '..', 'generator'))
import sexp

NETLIST = sys.argv[1]
OUT = os.path.join(HERE, 'vl53l9_tof.kicad_pcb')
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
STOCK = '/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints/'
LIBS = {'vl53l9': os.path.join(HERE, 'vl53l9.pretty'), 'mobot': os.path.join(HERE, '..', 'mobot.pretty')}
BX0, BY0, BW, BH, RAD = 137.5, 88.069, 25.0, 23.862, 2.0        # board top-left, size, corner radius
CX = BX0 + BW / 2
SY = BY0 + BH - 9.462                                         # sensor / lens centre y

# ------------------------------------------------------------------ placement: ref -> (x, y, rot, side)
PLACE = {
    'U1': (CX, SY, 180, 'F'),
    'J1': (CX, BY0 + BH - 6.58, 0, 'B'),                     # TE 1-84952-5: body front flush with the FPC edge
    'H1': (BX0 + 2, BY0 + 2, 0, 'F'), 'H2': (BX0 + 23, BY0 + 2, 0, 'F'),
    'H3': (BX0 + 2, BY0 + 14.5, 0, 'F'), 'H4': (BX0 + 23, BY0 + 14.5, 0, 'F'),
    # top band (above the sensor)
    'U3': (144.6, 90.9, 0, 'F'), 'U4': (150.5, 91.8, 0, 'F'), 'U2': (155.7, 91.6, 180, 'F'),
    'C8': (147.55, 90.5, 90, 'F'), 'C6': (142.9, 94.3, 90, 'F'), 'C7': (145.9, 93.2, 0, 'F'),
    'C9': (149.4, 88.8, 0, 'F'), 'C11': (152.3, 89.1, 0, 'F'), 'C10': (151.8, 94.0, 0, 'F'), 'C20': (149.6, 94.3, 0, 'F'),
    'Y1': (145.4, 95.4, 0, 'F'), 'R2': (145.725, 98.1, 270, 'F'), 'C21': (147.6, 95.0, 90, 'F'),
    'C19': (148.575, 98.1, 90, 'F'), 'C18': (150.0, 98.1, 90, 'F'), 'R1': (151.425, 98.1, 90, 'F'),
    'C4': (155.0, 88.75, 180, 'F'), 'C5': (153.6, 95.6, 270, 'F'), 'C3': (158.4, 94.6, 270, 'F'),
    'C17': (155.3, 98.0, 0, 'F'), 'C16': (156.4, 96.4, 0, 'F'), 'C1': (160.6, 97.4, 90, 'F'),
    # strip left of the sensor: SYNC pull-down, XSHUT divider
    'R3': (142.65, 100.6, 90, 'F'), 'R5': (142.65, 102.55, 90, 'F'), 'R4': (142.65, 104.5, 90, 'F'),
    # below the sensor (J1 is on the back)
    'U5': (145.3, 108.4, 90, 'F'), 'C13': (141.8, 107.65, 180, 'F'), 'C12': (141.8, 109.15, 180, 'F'),
    'C2': (139.8, 106.1, 0, 'F'),
    'J2': (158.1, 108.8, 0, 'F'),                            # JST GH horizontal, opening at the FPC edge like J1
    # test pads on the back, each centred on an existing via or trace of its net (2V8 and AP_CLK get their own via)
    'TP1': (158.2, 97.3, 0, 'B'), 'TP2': (155.6, 95.5, 0, 'B'), 'TP3': (151.0, 95.6, 0, 'B'),
    'TP4': (147.55, 92.2, 0, 'B'), 'TP5': (152.6, 90.2, 0, 'B'), 'TP6': (145.725, 99.35, 0, 'B'),
}

# ------------------------------------------------------------------ netlist
tree = sexp.parse(open(NETLIST).read())
comps = {}
for c in sexp.find1(tree, 'components')[1:]:
    ref = sexp.find1(c, 'ref')[1]
    comps[ref] = dict(value=sexp.find1(c, 'value')[1], fp=sexp.find1(c, 'footprint')[1],
                      uuid=sexp.find1(c, 'tstamps')[1])
pinnet = {}
for n in sexp.find1(tree, 'nets')[1:]:
    name = sexp.find1(n, 'name')[1]
    for node in sexp.find(n, 'node'):
        pinnet[(sexp.find1(node, 'ref')[1], sexp.find1(node, 'pin')[1])] = name
assert set(comps) == set(PLACE), set(comps) ^ set(PLACE)


def load(fpid):
    lib, name = fpid.split(':')
    return pcbnew.FootprintLoad(LIBS.get(lib, STOCK + lib + '.pretty'), name)


FOOT = {ref: load(c['fp']) for ref, c in comps.items()}      # load everything before editing a board

# ------------------------------------------------------------------ board
b = pcbnew.NewBoard(OUT)
b.SetCopperLayerCount(4)
nets = {}
for name in sorted(set(pinnet.values())):
    n = pcbnew.NETINFO_ITEM(b, name)
    b.Add(n)
    nets[name] = n

for ref, f in FOOT.items():
    c = comps[ref]
    x, y, rot, side = PLACE[ref]
    f.SetFPID(pcbnew.LIB_ID(*c['fp'].split(':')))
    b.Add(f)
    f.SetReference(ref)
    f.SetValue(c['value'])
    f.SetPath(pcbnew.KIID_PATH('/' + c['uuid']))
    f.SetSheetname('/')
    f.SetSheetfile('vl53l9_tof.kicad_sch')
    f.SetPosition(V(x, y))
    f.SetOrientationDegrees(rot)
    if side == 'B':
        f.SetLayerAndFlip(pcbnew.B_Cu)
    for p in f.Pads():
        key = (ref, p.GetNumber())
        if key in pinnet:
            p.SetNet(nets[pinnet[key]])

# outline: rounded rectangle (Raspberry Pi camera board, 2 mm radii)
x0, y0, x1, y1, r = BX0, BY0, BX0 + BW, BY0 + BH, RAD
for (a, bb), (cc, d) in (((x0 + r, y0), (x1 - r, y0)), ((x1, y0 + r), (x1, y1 - r)), ((x1 - r, y1), (x0 + r, y1)),
                         ((x0, y1 - r), (x0, y0 + r))):
    sh = pcbnew.PCB_SHAPE(b); sh.SetShape(pcbnew.SHAPE_T_SEGMENT)
    sh.SetStart(V(a, bb)); sh.SetEnd(V(cc, d)); sh.SetLayer(pcbnew.Edge_Cuts); sh.SetWidth(mm(0.05)); b.Add(sh)
import math
for (cx, cy), a0 in (((x0 + r, y0 + r), 180), ((x1 - r, y0 + r), 270), ((x1 - r, y1 - r), 0), ((x0 + r, y1 - r), 90)):
    sh = pcbnew.PCB_SHAPE(b); sh.SetShape(pcbnew.SHAPE_T_ARC)
    pt = lambda ang: V(cx + r * math.cos(math.radians(ang)), cy + r * math.sin(math.radians(ang)))
    sh.SetArcGeometry(pt(a0), pt(a0 + 45), pt(a0 + 90)); sh.SetLayer(pcbnew.Edge_Cuts); sh.SetWidth(mm(0.05)); b.Add(sh)
pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def zone(net, layers, prio=0):
    z = pcbnew.ZONE(b)
    z.SetLayerSet(layers)
    z.SetNet(nets[net])
    z.SetAssignedPriority(prio)
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(mm(0.25))
    z.SetThermalReliefSpokeWidth(mm(0.50))
    z.SetMinThickness(mm(0.2))
    z.SetLocalClearance(mm(0.2))
    ol = z.Outline()
    ol.NewOutline()
    for a, bb in pts:
        ol.Append(mm(a), mm(bb))
    b.Add(z)
    return z


def lset(*ls):
    s = pcbnew.LSET()
    for l in ls:
        s.AddLayer(l)
    return s


zone('GND', lset(pcbnew.F_Cu))
zone('GND', lset(pcbnew.In1_Cu))
zone('+3.3V', lset(pcbnew.In2_Cu))
zone('GND', lset(pcbnew.B_Cu))

# ------------------------------------------------------------------ silkscreen: passive refs to fab, small IC refs
for f in b.GetFootprints():
    r = f.Reference()
    ref = f.GetReference()
    back = f.GetLayer() == pcbnew.B_Cu
    if ref not in ('U1', 'J1', 'J2'):
        r.SetLayer(pcbnew.B_Fab if back else pcbnew.F_Fab)
    else:
        r.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8))); r.SetTextThickness(mm(0.12))
    f.Value().SetVisible(False)
label = pcbnew.PCB_TEXT(b)
label.SetText('VL53L9CX ToF  rev A')
label.SetPosition(V(CX, BY0 + 0.85)); label.SetLayer(pcbnew.B_SilkS); label.SetMirrored(True)
label.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8))); label.SetTextThickness(mm(0.12))
b.Add(label)
jr = [f for f in b.GetFootprints() if f.GetReference() == 'J1'][0]
jr.Reference().SetPosition(V(140.4, 97.6))                    # keep J1's label off the bare heatsink copper
for p in jr.Pads():                                           # GND pins: solid (stubs to vias; the heatsink blocks spokes)
    if p.GetNetname() == 'GND':
        p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
for txt, x, y in (('GND', 158.2, 98.55), ('3V3', 155.6, 94.25), ('2V8', 151.0, 96.85), ('1V8', 147.55, 93.45),
                  ('1V2', 152.6, 91.45), ('CLK', 145.725, 98.1)):
    t = pcbnew.PCB_TEXT(b); t.SetText(txt); t.SetPosition(V(x, y)); t.SetLayer(pcbnew.B_SilkS); t.SetMirrored(True)
    t.SetTextSize(pcbnew.VECTOR2I(mm(0.6), mm(0.6))); t.SetTextThickness(mm(0.1)); b.Add(t)

# ------------------------------------------------------------------ back-side heatsink pad: bare GND copper under the
# sensor's upper half (the lower half is J1's pad row), for a stick-on/clamped heatsink. Solid GND zone + mask opening.
HS = [(146.6, 99.5), (156.45, 99.5), (156.45, 102.3), (146.6, 102.3)]
hz = pcbnew.ZONE(b); hz.SetLayer(pcbnew.B_Cu); hz.SetNet(nets['GND']); hz.SetAssignedPriority(20)
hz.SetZoneName('heatsink'); hz.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL); hz.SetMinThickness(mm(0.2))
hz.SetLocalClearance(mm(0.2))
o = hz.Outline(); o.NewOutline()
for a, bb in HS:
    o.Append(mm(a), mm(bb))
b.Add(hz)
hm = pcbnew.PCB_SHAPE(b); hm.SetShape(pcbnew.SHAPE_T_RECT); hm.SetLayer(pcbnew.B_Mask); hm.SetFilled(True)
hm.SetStart(V(*HS[0])); hm.SetEnd(V(*HS[2])); hm.SetWidth(0); b.Add(hm)

# ------------------------------------------------------------------ copper
exec(open(os.path.join(HERE, 'generator', 'route_tof.py')).read())
# curved teardrops on every pad/via (KiCad builds the fillets at the next zone refill)
for f in b.GetFootprints():
    for p in f.Pads():
        if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH:
            p.SetTeardropsEnabled(True); p.SetTeardropCurved(True)
for t in b.GetTracks():
    if t.GetClass() == 'PCB_VIA':
        t.SetTeardropsEnabled(True); t.SetTeardropCurved(True)

b.Save(OUT)
# Y1: KiCad 10 ships no ECS-2520MV model; point it at the same-size Seiko Epson SG210 body
txt = open(OUT).read()
txt = txt.replace('Oscillator.3dshapes/Oscillator_SMD_ECS_2520MV-xxx-xx-4Pin_2.5x2.0mm.step',
                  'Oscillator.3dshapes/Oscillator_SMD_SeikoEpson_SG210-4Pin_2.5x2.0mm.step')
open(OUT, 'w').write(txt)
print('saved', OUT)
