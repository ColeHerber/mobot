"""Mainboard: stitch the IMU island's GND through all layers. The island had no GND vias, so with the moat on every
layer its In1/B.Cu copper was either orphaned (B.Cu fill removed) or tied only through the bridge. Drops 0.6/0.3 mm
GND vias on a 2 mm grid wherever a via clears every pad, track and via on all layers by >= 0.25 mm and sits >= 0.8 mm
inside the island outline. One-shot; KiCad's python, then refill + DRC."""
import math
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
R, CLR, EDGE, PITCH = 0.3, 0.25, 0.8, 2.0
b = pcbnew.LoadBoard(PATH)
isl = [z for z in b.Zones() if z.GetZoneName() == '3v3 imu' and z.GetNetname() == 'GND'][0]
IO = isl.Outline()
o = IO.Outline(0)
poly = [(T(o.CPoint(i).x), T(o.CPoint(i).y)) for i in range(o.PointCount())]
ALL = list(b.GetTracks())


def segdist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def edge_dist(x, y):
    return min(segdist(x, y, *poly[i], *poly[(i + 1) % len(poly)]) for i in range(len(poly)))


obst = []      # (kind, geom, halfwidth)
for t in ALL:
    if t.GetClass() == 'PCB_VIA':
        obst.append(('c', (T(t.GetPosition().x), T(t.GetPosition().y)), T(t.GetWidth(pcbnew.F_Cu)) / 2))
    else:
        obst.append(('s', (T(t.GetStart().x), T(t.GetStart().y), T(t.GetEnd().x), T(t.GetEnd().y)), T(t.GetWidth()) / 2))
pads = []
for f in b.GetFootprints():
    for p in f.Pads():
        bb = p.GetBoundingBox()
        pads.append((T(bb.GetLeft()), T(bb.GetTop()), T(bb.GetRight()), T(bb.GetBottom())))
        if p.GetDrillSize().x > 0:
            obst.append(('c', (T(p.GetPosition().x), T(p.GetPosition().y)), T(max(p.GetDrillSize().x, p.GetDrillSize().y)) / 2 + 0.1))


def clear(x, y):
    if not IO.Contains(pcbnew.VECTOR2I(mm(x), mm(y))) or edge_dist(x, y) < EDGE:
        return False
    for l, t_, r_, b_ in pads:
        if l - R - CLR < x < r_ + R + CLR and t_ - R - CLR < y < b_ + R + CLR:
            return False
    for kind, g, hw in obst:
        d = math.hypot(x - g[0], y - g[1]) if kind == 'c' else segdist(x, y, *g)
        if d < hw + R + CLR:
            return False
    return True


xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
placed = []
y = min(ys) + 1.0
while y < max(ys):
    x = min(xs) + 1.0
    while x < max(xs):
        if clear(x, y) and all(math.hypot(x - a, y - c) >= PITCH * 0.9 for a, c in placed):
            placed.append((round(x, 2), round(y, 2)))
            obst.append(('c', (x, y), R))
        x += PITCH / 2          # half-pitch scan, spacing enforced above
    y += PITCH / 2
net = b.FindNet('GND')
for x, y in placed:
    v = pcbnew.PCB_VIA(b); v.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y))); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3))
    v.SetNet(net); v.SetIsFree(True); b.Add(v)      # free: keep GND (no tracks attached)
b.Save(PATH)
print('island stitching vias:', len(placed))
