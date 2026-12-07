"""Mainboard: move the 2 mm +5V heater link off In1 (to a 1.0 mm B.Cu link; the island has no B.Cu pour) inside the IMU island ((64.9, 65.25) -> (71.97, 62.3)).
It is the only +5V path to R19's side of the heater, and on In1 it cut a slot through the island ground next to
the IMU. 1.0 mm keeps 0.5 mm off HEATER_PWM (B.Cu, y 66.45); ~0.5 A heater current. One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
T = pcbnew.ToMM
b = pcbnew.LoadBoard(PATH)
SEGS = [((67.8, 62.3), (71.97, 62.3)), ((64.9, 65.25), (64.9, 65.2)), ((64.9, 65.2), (67.8, 62.3))]


def at(p, x, y):
    return abs(T(p.x) - x) < 0.01 and abs(T(p.y) - y) < 0.01


rm = [t for t in list(b.GetTracks()) if t.GetClass() == 'PCB_TRACK' and t.GetNetname() == '+5V'
      and t.GetLayer() == pcbnew.In1_Cu and any((at(t.GetStart(), *a) and at(t.GetEnd(), *c)) or
                                                 (at(t.GetStart(), *c) and at(t.GetEnd(), *a)) for a, c in SEGS)]
assert len(rm) == 3, len(rm)
for t in rm:
    b.Remove(t)
net = b.FindNet('+5V')
mm = pcbnew.FromMM
pts = [(64.9, 65.25), (67.8, 62.35), (71.97, 62.3)]
for a, c in zip(pts, pts[1:]):
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(pcbnew.VECTOR2I(mm(a[0]), mm(a[1]))); t.SetEnd(pcbnew.VECTOR2I(mm(c[0]), mm(c[1])))
    t.SetWidth(mm(1.0)); t.SetLayer(pcbnew.B_Cu); t.SetNet(net); b.Add(t)
b.Save(PATH)
print('+5V heater link moved In1 -> B.Cu')
