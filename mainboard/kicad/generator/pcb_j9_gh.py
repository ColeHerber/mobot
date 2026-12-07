"""Mainboard: swap J9 (CAM TRIG) from vertical JST-SH to horizontal JST-GH (SM02B-GHS-TB), same spot and side,
opening toward the bottom board edge. Footprint swap only: tracks and neighbours are left for hand fitting.
One-shot; run with KiCad's python, then refill."""
import sys
import pcbnew

PATH = sys.argv[1]
NEWFP = pcbnew.FootprintLoad('/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints/Connector_JST.pretty',
                             'JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal')
b = pcbnew.LoadBoard(PATH)
old = [f for f in b.GetFootprints() if f.GetReference() == 'J9'][0]
assert old.GetFPID().GetLibItemName() == 'JST_SH_BM02B-SRSS-TB_1x02-1MP_P1.00mm_Vertical'
NEWFP.SetFPID(pcbnew.LIB_ID('Connector_JST', 'JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal'))
b.Add(NEWFP)
NEWFP.SetReference('J9'); NEWFP.SetValue(old.GetValue())
NEWFP.SetPath(old.GetPath()); NEWFP.SetSheetname(old.GetSheetname()); NEWFP.SetSheetfile(old.GetSheetfile())
NEWFP.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(90.09), pcbnew.FromMM(106.9)))   # MP pads stay 0.4 mm off the bottom edge
NEWFP.SetOrientationDegrees(0)                                                   # opening faces the bottom edge
nets = {p.GetNumber(): p.GetNet() for p in old.Pads()}
for p in NEWFP.Pads():
    if p.GetNumber() in nets:
        p.SetNet(nets[p.GetNumber()])
b.Remove(old)
b.Save(PATH)
print('J9 -> JST GH horizontal')
