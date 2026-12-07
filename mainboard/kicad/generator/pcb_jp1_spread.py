"""Mainboard: swap JP1 to the spread-pad power jumper (VBAT and 5V pads 4.4 mm apart, so one blob can't short them).
One-shot; run with KiCad's python, then refill. Keeps JP1's path, nets and the SERVO/VBAT/+5V traces.
"""
import sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
NEWFP = pcbnew.FootprintLoad(PATH.rsplit('/', 1)[0] + '/mobot.pretty', 'SolderJumper_3_Power_Spread')

b = pcbnew.LoadBoard(PATH)
old = [f for f in b.GetFootprints() if f.GetReference() == 'JP1'][0]
assert old.GetFPID().GetLibItemName() == 'SolderJumper_3_Power_P2.3mm'
NEWFP.SetFPID(pcbnew.LIB_ID('mobot', 'SolderJumper_3_Power_Spread'))
b.Add(NEWFP)
NEWFP.SetReference('JP1'); NEWFP.SetValue(old.GetValue())
NEWFP.SetPath(old.GetPath()); NEWFP.SetSheetname(old.GetSheetname()); NEWFP.SetSheetfile(old.GetSheetfile())
NEWFP.SetPosition(V(57.5, 95.9))             # pad 2 spans y 94.2-97.6 (servo trace at 96.97), pad 1 at 99.0, pad 3 at 92.8
NEWFP.SetLayerAndFlip(pcbnew.B_Cu)
nets = {p.GetNumber(): p.GetNet() for p in old.Pads()}
for p in NEWFP.Pads():
    p.SetNet(nets[p.GetNumber()])
b.Remove(old)
# the +5V feed used to start at the old pad 3 (57.5, 94.67), which is now inside pad 2: start it at the new pad 3
n = 0
for t in b.GetTracks():
    if t.GetClass() != 'PCB_VIA' and t.GetNetname() == '+5V' and t.GetLayer() == pcbnew.B_Cu:
        for get, put in ((t.GetStart, t.SetStart), (t.GetEnd, t.SetEnd)):
            p = get()
            if abs(T(p.x) - 57.5) < 0.01 and abs(T(p.y) - 94.67) < 0.01:
                put(V(57.5, 92.8)); n += 1
assert n == 1, n
b.Save(PATH)
print('JP1 -> SolderJumper_3_Power_Spread')
