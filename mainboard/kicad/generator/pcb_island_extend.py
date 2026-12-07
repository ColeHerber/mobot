"""Mainboard: widen the IMU island F.Cu GND pour ('3v3 imu') so heater R16/R17 sit fully on island copper.
Outline edit only (no parts or tracks move). One-shot; run with KiCad's python, then refill zones.
Right: pocket to x 76.8 between y 53.4 and 62.4 (stops short of SW2). Left: fills the notch above R16 while
staying >= 0.25 mm off H2's GND pad (r 3.2 at 50,50) so the island doesn't sink heat into the mounting hole.
"""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
OLD = [(46.974, 54.687), (46.55, 74.32), (67.2, 74.69), (67.35, 69.85), (69.014, 68.233), (73.879, 68.22),
       (75.277, 46.46), (56.63, 45.99), (53.038, 53.954)]
NEW = [(51.2, 53.45), (46.2, 53.45), (46.2, 74.32), (67.2, 74.69), (67.35, 69.85), (69.014, 68.233), (73.879, 68.22),
       (74.25, 62.4), (76.8, 62.4), (76.8, 53.4), (74.83, 53.4), (75.277, 46.46), (56.63, 45.99), (53.038, 53.954)]

b = pcbnew.LoadBoard(PATH)
z = [z for z in b.Zones() if z.GetZoneName() == '3v3 imu' and z.GetNetname() == 'GND'][0]
ol = z.Outline()
cur = [(round(T(ol.Outline(0).CPoint(i).x), 3), round(T(ol.Outline(0).CPoint(i).y), 3))
       for i in range(ol.Outline(0).PointCount())]
assert cur == OLD, cur
ol.RemoveAllContours()
ol.NewOutline()
for x, y in NEW:
    ol.Append(mm(x), mm(y))
b.Save(PATH)
print('island outline widened')
