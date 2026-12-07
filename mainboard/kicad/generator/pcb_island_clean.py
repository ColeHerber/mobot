"""Mainboard: redraw the IMU island (F.Cu GND zone '3v3 imu') as a clean 90/45-degree outline with a uniform
1.0 mm moat to the main GND pour, and redraw the matching cut-out in the main 'GND' zone.
- H2 notch: square with a 45-degree chamfer, 0.35 mm off H2's GND pad (r 3.2 at 50,50); this also removes the
  pinch that split the old fill into two unconnected pieces.
- Step around C37/C38/C13 (3V3 regulator caps stay on the main pour).
Outline edit only (no parts or tracks move). One-shot; run with KiCad's python, then refill zones."""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
ISLAND = [(53.55, 46.2), (75.1, 46.2), (75.1, 67.2), (74.1, 68.2), (67.2, 68.2), (67.2, 74.1), (46.2, 74.1),
          (46.2, 53.55), (52.0, 53.55), (53.55, 52.0)]
CUTOUT = [(76.1, 40.82), (76.1, 67.614), (74.514, 69.2), (68.2, 69.2), (68.2, 75.1)]   # island offset by 1.0 mm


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
redraw(isl, ISLAND)
isl.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
m = pts(main)
i, j = m.index((76.11, 40.82)), m.index((39.86, 75.1))
assert i < j, (i, j)
redraw(main, m[:i] + CUTOUT + m[j:])
b.Save(PATH)
print('island + moat redrawn')
