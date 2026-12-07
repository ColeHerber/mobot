"""Mainboard: widen thermal-relief spokes on every zone from 0.30 to 0.50 mm (gap stays 0.25 mm).
Per-pad overrides from pcb_thermals.py (J1/J2 2.0 mm, J10 0.6 mm) are left alone.
One-shot; run with KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
b = pcbnew.LoadBoard(PATH)
n = 0
for z in b.Zones():
    if z.GetThermalReliefSpokeWidth() < pcbnew.FromMM(0.5):
        z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.5)); n += 1
# SW2 pad 2 sits where only one 0.5 mm spoke reaches the IMU-island GND pour: keep it at 0.3 mm (2 spokes fit)
sw2 = [f for f in b.GetFootprints() if f.GetReference() == 'SW2'][0]
for p in sw2.Pads():
    if p.GetNumber() == '2':
        p.SetLocalThermalSpokeWidthOverride(pcbnew.FromMM(0.3))
b.Save(PATH)
print('zones widened:', n)
