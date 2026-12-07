"""Mainboard: carry the IMU island's 1.0 mm moat through all four layers (thermal isolation of the heated island).
- In1/B.Cu: 'GND_Center' (which filled under and around the island) is reshaped to the island outline; the main GND
  pour already has the matching cut-out on every layer, so a 1.0 mm moat opens on In1/B.Cu too.
- In2: the island's +3V3_IMU plane is trimmed to the island outline (nothing outside uses +3V3_IMU).
- Signal bridge: one In1 GND strip across the moat on the right (y 51.7-66.9), where every SPI/INT/CS/SYNC/EXTRESN
  and HEATER_PWM trace crosses, so they keep a return path. Power bridge: the existing 2 mm F.Cu GND track at the
  bottom left (next to the +5V heater feed on In2) stays as the heater return.
Run after pcb_pour_round.py. One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
b = pcbnew.LoadBoard(PATH)
isl = [z for z in b.Zones() if z.GetZoneName() == '3v3 imu' and z.GetNetname() == 'GND'][0]
o = isl.Outline().Outline(0)
ISL = [(o.CPoint(i).x, o.CPoint(i).y) for i in range(o.PointCount())]


def redraw(z, pts):
    ol = z.Outline(); ol.RemoveAllContours(); ol.NewOutline()
    for x, y in pts:
        ol.Append(x, y)


gc = [z for z in b.Zones() if z.GetZoneName() == 'GND_Center'][0]
v3 = [z for z in b.Zones() if z.GetZoneName() == 'small3v3 backup imu' and z.GetNetname() == '+3V3_IMU'
      and b.GetLayerName(z.GetLayer()) == 'In2.Cu' and z.GetLayerSet().Seq().size() == 1][0]
redraw(gc, ISL)
redraw(v3, ISL)
br = pcbnew.ZONE(b)
br.SetLayer(pcbnew.In1_Cu); br.SetNet(b.FindNet('GND')); br.SetZoneName('island signal bridge')
br.SetAssignedPriority(12); br.SetPadConnection(gc.GetPadConnection())
br.SetMinThickness(gc.GetMinThickness())
br.SetThermalReliefGap(gc.GetThermalReliefGap()); br.SetThermalReliefSpokeWidth(gc.GetThermalReliefSpokeWidth())
ol = br.Outline(); ol.NewOutline()
for x, y in ((74.6, 51.7), (76.6, 51.7), (76.6, 66.9), (74.6, 66.9)):
    ol.Append(mm(x), mm(y))
b.Add(br)
# H2 (top-left mount, GND) sits in the island's notch and was only reached through the In1/B.Cu plane: tie it to the
# island with one thin F.Cu trace (keeps it grounded without sinking real heat into the screw)
t = pcbnew.PCB_TRACK(b)
t.SetStart(pcbnew.VECTOR2I(mm(51.697), mm(51.697))); t.SetEnd(pcbnew.VECTOR2I(mm(53.2), mm(53.2)))
t.SetWidth(mm(0.25)); t.SetLayer(pcbnew.F_Cu); t.SetNet(b.FindNet('GND')); b.Add(t)
b.Save(PATH)
print('moat on all layers; In1 signal bridge added')
