"""Mainboard: no GND pour on B.Cu inside the IMU island ('GND_Center' becomes In1-only; F.Cu/In1 stay stitched by
the island vias), and H2 (top-left mount) grounded by one 0.25 mm B.Cu trace down the left edge to J4 pin 4 (GND)
instead of the F.Cu stub to the island, so the screw isn't tied to the heated copper.
One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
b = pcbnew.LoadBoard(PATH)
ALL = list(b.GetTracks())
gc = [z for z in b.Zones() if z.GetZoneName() == 'GND_Center'][0]
ls = pcbnew.LSET(); ls.AddLayer(pcbnew.In1_Cu); gc.SetLayerSet(ls)
stub = [t for t in ALL if t.GetClass() == 'PCB_TRACK' and t.GetNetname() == 'GND' and t.GetLayer() == pcbnew.F_Cu
        and abs(T(t.GetStart().x) - 51.697) < 0.01 and abs(T(t.GetEnd().x) - 53.2) < 0.01]
assert len(stub) == 1, len(stub)
b.Remove(stub[0])
net = b.FindNet('GND')
pts = [(48.0, 52.4), (46.9, 53.5), (46.9, 75.6), (47.3, 76.0), (47.3, 76.43)]
for a, c in zip(pts, pts[1:]):
    t = pcbnew.PCB_TRACK(b); t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(mm(0.25)); t.SetLayer(pcbnew.B_Cu)
    t.SetNet(net); b.Add(t)
b.Save(PATH)
print('B.Cu island pour removed; H2 -> J4.4 on B.Cu')
