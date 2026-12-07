"""Mainboard heater back on top: R16-R19 (39R 2W 2512) on F.Cu around the SCH16T. Undoes pcb_heater_bottom.py.
One-shot; run with KiCad's python, then refill:  $PY generator/pcb_heater_top.py mobot_mainboard.kicad_pcb

R18 above / R19 below U6 (horizontal), R16 left / R17 right (vertical), roughly point-symmetric about U6.
R18 sits 0.4 mm left (ISM_CS via), R17 0.8 mm low (S3->SCH16T SPI vias), partners mirrored; group centroid
is within 0.3 mm of U6. Q1-D reuses the original B.Cu routing; +5V reuses the In1/In2 +5V vias.
"""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
PLACE = {'R18': (61.1, 48.4, 0), 'R19': (61.9, 65.6, 180), 'R16': (48.6, 57.4, 270), 'R17': (74.4, 57.8, 90)}

b = pcbnew.LoadBoard(PATH)
fps = {f.GetReference(): f for f in b.GetFootprints()}
assert fps['R16'].GetLayer() == pcbnew.B_Cu, 'heater is not on the bottom'
net = {n: b.FindNet(n) for n in ('+5V', 'Net-(Q1-D)', 'SCH_MISO')}


def near(a, x, y, tol=0.003):
    return abs(T(a.x) - x) < tol and abs(T(a.y) - y) < tol


# 1. footprints: flip to top, place, restore TP6 (before any track removal: SWIG quirk)
for ref, (x, y, rot) in PLACE.items():
    f = fps[ref]
    f.SetLayerAndFlip(pcbnew.F_Cu)
    f.SetPosition(V(x, y))
    f.SetOrientationDegrees(rot)
    r = f.Reference()
    r.SetLayer(pcbnew.F_SilkS)
    r.SetPosition(V(x, y))
    r.SetTextAngleDegrees(rot % 180)
    r.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8))); r.SetTextThickness(mm(0.12))
tp6 = fps['TP6']
assert near(tp6.GetPosition(), 66.25, 57.40)
tp6.SetPosition(V(65.38262, 57.235))
for tp, dx in ((fps['TP5'], 0.9), (tp6, 1.8)):
    tv = tp.Value()
    tv.SetPosition(pcbnew.VECTOR2I(tv.GetPosition().x - mm(dx), tv.GetPosition().y))
pads = {(ref, p.GetNetname()): (T(p.GetPosition().x), T(p.GetPosition().y)) for ref in PLACE for p in fps[ref].Pads()}
print({k: (round(v[0], 3), round(v[1], 3)) for k, v in pads.items()})

# 2. remove the bottom-stack copper added by pcb_heater_bottom.py
BOTTOM_ONLY = [  # (net, layer, start, end) either direction
    ('Net-(Q1-D)', 'B.Cu', (58.0875, 51.075), (58.0875, 62.925)),
    ('+5V', 'B.Cu', (64.0125, 51.075), (64.0125, 62.925)),
    ('Net-(Q1-D)', 'B.Cu', (50.927874, 59.382126), (52.045748, 60.5)),
    ('Net-(Q1-D)', 'B.Cu', (52.045748, 60.5), (58.0875, 60.5)),
    ('+5V', 'B.Cu', (61.16, 49.33), (63.8125, 51.9825)), ('+5V', 'B.Cu', (63.8125, 51.9825), (64.0125, 51.9825)),
    ('+5V', 'B.Cu', (64.9, 65.25), (64.0125, 64.3625)), ('+5V', 'B.Cu', (64.0125, 64.3625), (64.0125, 62.925)),
    ('SCH_MISO', 'B.Cu', (65.38262, 57.235), (66.25, 57.40)),
]
gone = 0
for t in list(b.GetTracks()):
    if t.GetClass() == 'PCB_VIA':
        continue
    s, e, L = t.GetStart(), t.GetEnd(), b.GetLayerName(t.GetLayer())
    for n, l, a, c in BOTTOM_ONLY:
        if t.GetNetname() == n and L == l and ((near(s, *a) and near(e, *c)) or (near(s, *c) and near(e, *a))):
            b.Remove(t); gone += 1
            break
assert gone == len(BOTTOM_ONLY), (gone, len(BOTTOM_ONLY))


def track(pts, n, layer, w):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(V(x0, y0)); t.SetEnd(V(x1, y1)); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net[n])
        b.Add(t)


def via(n, x, y, d=0.6, drill=0.3):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(V(x, y)); v.SetWidth(mm(d)); v.SetDrill(mm(drill)); v.SetNet(net[n])
    b.Add(v)


F, B, I2 = pcbnew.F_Cu, pcbnew.B_Cu, pcbnew.In2_Cu
# 3. Q1-D: the original B.Cu tree from the Q1 drain via (49.774, 58.229)
track([(50.927874, 59.382126), (55.112146, 55.197854), (58.689646, 55.197854), (63.8125, 50.075), (63.8125, 48.75)],
      'Net-(Q1-D)', B, 1.0)
via('Net-(Q1-D)', 63.8125, 48.75)                                          # in R18's right pad
track([(63.8125, 48.75), (63.8825, 48.82), (64.58, 48.82), (71.51, 55.75)], 'Net-(Q1-D)', B, 1.0)
via('Net-(Q1-D)', 71.51, 55.75)
track([(71.51, 55.75), (72.35, 55.75), (72.9, 55.2)], 'Net-(Q1-D)', F, 1.0)   # into R17's top pad
track([(50.927874, 59.382126), (58.370749, 66.825), (60.38, 66.825)], 'Net-(Q1-D)', B, 1.0)
via('Net-(Q1-D)', 60.38, 66.825)
track([(60.38, 66.825), (59.3, 66.825)], 'Net-(Q1-D)', F, 1.0)             # into R19's left pad
# R16's bottom pad sits on the existing F.Cu drain track (48.725, 59.278 .. 61.0875)

# 4. +5V: existing In1/In2 vias
track([(61.16, 49.33), (58.6, 49.33)], '+5V', F, 1.0)                      # R18 left pad (via under the body)
track([(71.5, 61.26), (73.0, 61.26)], '+5V', F, 1.0)                       # R17 bottom pad
# R19's right pad sits on the via at (64.9, 65.25)
via('+5V', 51.0, 54.44, 0.8, 0.4)                                          # R16 top pad
track([(51.0, 54.44), (49.9, 54.44)], '+5V', F, 1.0)
track([(51.0, 54.44), (53.16, 56.6), (53.16, 57.33)], '+5V', I2, 1.0)
b.Save(PATH)
print('heater back on top')
