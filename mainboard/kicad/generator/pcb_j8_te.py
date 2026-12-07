"""Mainboard: swap J8 (camera FPC) from Molex 200528-0150 (Mouser-only) to TE 1-84952-5 (Digi-Key by the piece,
leads out the back = hand-solderable). Same bottom-contact pinout. The TE's 2 mm pads are placed over the old pad
centres so every trace still lands; its deeper body overhangs the right board edge by ~2.4 mm.
One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
NEW = pcbnew.FootprintLoad('/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints/Connector_FFC-FPC.pretty',
                           'TE_1-84952-5_1x15-1MP_P1.0mm_Horizontal')
b = pcbnew.LoadBoard(PATH)
old = [f for f in b.GetFootprints() if f.GetReference() == 'J8'][0]
assert old.GetFPID().GetLibItemName() == 'Molex_200528-0150_1x15-1MP_P1.00mm_Horizontal'
oldpads = {p.GetNumber(): (T(p.GetPosition().x), T(p.GetPosition().y), p.GetNet()) for p in old.Pads()}
NEW.SetFPID(pcbnew.LIB_ID('Connector_FFC-FPC', 'TE_1-84952-5_1x15-1MP_P1.0mm_Horizontal'))
b.Add(NEW)
NEW.SetReference('J8'); NEW.SetValue(old.GetValue())
NEW.SetPath(old.GetPath()); NEW.SetSheetname(old.GetSheetname()); NEW.SetSheetfile(old.GetSheetfile())
for name, val in (('DigiKey_PN', 'A101391CT-ND'), ('MPN', '1-84952-5'), ('Manufacturer', 'TE Connectivity')):
    NEW.SetField(name, val); NEW.GetField(name).SetLayer(pcbnew.F_Fab); NEW.GetField(name).SetVisible(False)
NEW.SetOrientationDegrees(old.GetOrientationDegrees())
NEW.SetPosition(old.GetPosition())
# shift so pad 1 lands on the old pad 1 centre
p1 = [p for p in NEW.Pads() if p.GetNumber() == '1'][0]
dx = mm(oldpads['1'][0]) - p1.GetPosition().x
dy = mm(oldpads['1'][1]) - p1.GetPosition().y
NEW.SetPosition(pcbnew.VECTOR2I(NEW.GetPosition().x + dx, NEW.GetPosition().y + dy))
r = NEW.Reference(); r.SetPosition(old.Reference().GetPosition()); r.SetTextAngle(old.Reference().GetTextAngle())
r.SetLayer(old.Reference().GetLayer()); r.SetVisible(old.Reference().IsVisible())
r.SetTextSize(old.Reference().GetTextSize()); r.SetTextThickness(old.Reference().GetTextThickness())
NEW.Value().SetVisible(old.Value().IsVisible())
for p in NEW.Pads():
    if p.GetNumber() in oldpads and p.GetNumber() != 'MP':
        p.SetNet(oldpads[p.GetNumber()][2])
        assert abs(T(p.GetPosition().x) - oldpads[p.GetNumber()][0]) < 0.12 and abs(T(p.GetPosition().y) - oldpads[p.GetNumber()][1]) < 0.01
b.Remove(old)
b.Save(PATH)
print('J8 -> TE 1-84952-5 at', round(T(NEW.GetPosition().x), 3), round(T(NEW.GetPosition().y), 3), NEW.GetOrientationDegrees())
