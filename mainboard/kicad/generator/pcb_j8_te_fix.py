"""Mainboard: local copper fixes after the J8 -> TE 1-84952-5 swap (its 2 mm pads reach 0.5 mm further each way).
- CAM_PWR_EN (pin 11): drop the old dog-leg to the via in front of pin 12; new F stub straight out of pin 11 to a
  via at (105.55, 85.75), In1 rejoins the existing route at (104.752, 85.91).
- +3.3V stub behind pin 11 narrowed 1.0 -> 0.6 mm (pad 11 clearance).
- Two GND stitching vias next to the larger MP tabs moved 0.3 mm inward.
One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
b = pcbnew.LoadBoard(PATH)
ALL = list(b.GetTracks())


def at(p, x, y, tol=0.006):
    return abs(T(p.x) - x) < tol and abs(T(p.y) - y) < tol


def seg(t, a, c):
    s, e = t.GetStart(), t.GetEnd()
    return (at(s, *a) and at(e, *c)) or (at(s, *c) and at(e, *a))


OLD_PWR = [((105.02, 85.97), (104.92, 86.07)), ((104.545, 86.445), (104.14, 86.85)), ((105.02, 85.642), (105.02, 85.97)),
           ((104.92, 86.445), (104.545, 86.445)), ((104.92, 86.07), (104.92, 86.445)), ((105.02, 85.642), (104.752, 85.91))]
rm, n_w, moved = [], 0, 0
for t in ALL:
    n = t.GetNetname()
    if t.GetClass() == 'PCB_VIA':
        if n == 'CAM_PWR_EN' and at(t.GetPosition(), 105.02, 85.642):
            rm.append(t)
        elif n == 'GND' and at(t.GetPosition(), 104.75, 79.3):
            t.SetPosition(V(104.45, 79.3)); moved += 1
        elif n == 'GND' and at(t.GetPosition(), 104.79, 100.7):
            t.SetPosition(V(104.45, 100.7)); moved += 1
    elif n == 'CAM_PWR_EN' and any(seg(t, a, c) for a, c in OLD_PWR):
        rm.append(t)
    elif n == '+3.3V' and seg(t, (102.37, 86.45), (102.48, 86.56)):
        t.SetWidth(mm(0.6)); n_w += 1
assert (len(rm), n_w, moved) == (7, 1, 2), (len(rm), n_w, moved)
for t in rm:
    b.Remove(t)
net = b.FindNet('CAM_PWR_EN')
for layer, pts, w in ((pcbnew.F_Cu, [(104.025, 86.85), (105.55, 86.85), (105.55, 85.75)], 0.4),
                      (pcbnew.In1_Cu, [(105.55, 85.75), (104.752, 85.91)], 0.4)):
    for a, c in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net)
        b.Add(t)
v = pcbnew.PCB_VIA(b); v.SetPosition(V(105.55, 85.75)); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3)); v.SetNet(net); b.Add(v)
b.Save(PATH)
print('J8 local fixes applied')
