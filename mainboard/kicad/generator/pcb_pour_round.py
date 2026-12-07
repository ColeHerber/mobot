"""Mainboard: round the main GND pour's moat corners and the IMU island to match (concentric fillets, so the
moat stays a uniform 1.0 mm). The H2 notch becomes an arc concentric with H2 (r 3.55, 0.35 mm off its 3.2 mm pad).
Outline edit only; run after pcb_island_clean.py, with KiCad's python, then refill zones."""
import math
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM


def arc(cx, cy, r, a0, a1, n=12):
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)), cy + r * math.sin(math.radians(a0 + (a1 - a0) * k / n)))
            for k in range(n + 1)]


# angles in screen coordinates (y down): 0 = +x, 90 = +y
ISLAND = (arc(54.55, 47.2, 1.0, 180, 270)            # top-left (next to H2)
          + arc(73.6, 47.7, 1.5, 270, 360)          # top-right
          + arc(73.6, 66.7, 1.5, 0, 90)             # right step corner      (moat partner r 2.5)
          + arc(69.2, 70.2, 2.0, 270, 180)          # inside step corner     (moat partner r 1.0)
          + arc(65.7, 72.6, 1.5, 0, 90)             # bottom of the step     (moat partner r 2.5)
          + arc(47.7, 72.6, 1.5, 90, 180)           # bottom-left
          + arc(47.2, 54.55, 1.0, 180, 270)         # left, below H2
          + arc(50.0, 50.0, 3.55, 90, 0, 18))       # around H2
CUTOUT = ([(76.1, 40.82)]
          + arc(73.6, 66.7, 2.5, 0, 90)
          + arc(69.2, 70.2, 1.0, 270, 180)
          + arc(65.7, 72.6, 2.5, 0, 90))


def pts(z):
    o = z.Outline().Outline(0)
    return [(round(T(o.CPoint(i).x), 3), round(T(o.CPoint(i).y), 3)) for i in range(o.PointCount())]


def redraw(z, new):
    ol = z.Outline()
    ol.RemoveAllContours()
    ol.NewOutline()
    for x, y in new:
        ol.Append(mm(x), mm(y))


b = pcbnew.LoadBoard(PATH)
isl = [z for z in b.Zones() if z.GetZoneName() == '3v3 imu' and z.GetNetname() == 'GND'][0]
main = [z for z in b.Zones() if z.GetZoneName() == 'GND' and z.GetNetname() == 'GND' and not z.IsTeardropArea()][0]
assert pts(isl)[1] == (75.1, 46.2), 'run pcb_island_clean.py first'
m = pts(main)
i, j = m.index((76.1, 40.82)), m.index((39.86, 75.1))
redraw(isl, ISLAND)
redraw(main, m[:i] + CUTOUT + m[j:])
b.Save(PATH)
print('pour corners rounded')
