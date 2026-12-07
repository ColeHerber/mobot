"""Mainboard: raise the thermal-via drills built into U2 (TPSM33620, 0.25 mm) and U3 (ESP32-S3-WROOM-1, 0.2 mm) to
0.254 mm, OSH Park's 4-layer minimum. Pad sizes unchanged (rings 0.123 / 0.173 mm). One-shot; KiCad's python."""
import sys
import pcbnew

PATH = sys.argv[1]
D = pcbnew.FromMM(0.254)
b = pcbnew.LoadBoard(PATH)
n = 0
for f in b.GetFootprints():
    if f.GetReference() in ('U2', 'U3'):
        for p in f.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and p.GetDrillSize().x < D:
                p.SetDrillSize(pcbnew.VECTOR2I(D, D)); n += 1
b.Save(PATH)
print('drills raised:', n)
