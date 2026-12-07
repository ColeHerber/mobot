"""Mainboard zone / thermal-relief policy. Idempotent. Run with KiCad's bundled python, then refill:

  PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
  $PY generator/pcb_thermals.py mobot_mainboard.kicad_pcb
  kicad-cli pcb drc --refill-zones --save-board mobot_mainboard.kicad_pcb

Policy (PLAN.md, "Copper pours and thermal reliefs"):
  * Planes (the four big zones: GND all layers, island GND on F.Cu, island GND on B.Cu/In1,
    +3V3_IMU on In2) use thermal reliefs: 0.25 mm gap, 0.30 mm spokes (>= 0.254 mm zone min width).
  * Pad pours (every other zone: the small copper shapes that join a regulator, its diode, inductor
    and caps, or a decoupling cap to its pin) are solid: they exist to carry current/heat pad to pad.
  * Pad overrides inside the planes:
      solid  - exposed/thermal pads, regulator power pins, power diodes, inductor, 1206/1210
               power-path caps, SCH16T HEATSINK pins, mounting holes (+ existing via-in-pad arrays),
               and GND pins where 2 spokes cannot fit (STARVED below; checked by DRC).
      wide   - hand-soldered THT power connectors keep reliefs with wide spokes.
      default- everything else (0402/0603/0805 passives, IC signal/supply pins, connectors).
"""
import sys
import pcbnew

PATH = sys.argv[1]
mm = pcbnew.FromMM
FULL, THERMAL = pcbnew.ZONE_CONNECTION_FULL, pcbnew.ZONE_CONNECTION_THERMAL
ALL = None
PLANE_AREA_MM2 = 400        # zones with a bigger outline bbox are planes; smaller ones are pad pours

SOLID = {
    'U1': ['EPAD', '2', '7', '8'],          # TPS54360B: PowerPAD, VIN, GND, SW
    'U2': ['4', '10'],                       # TPSM33620: VOUT and GND power pads (+ their via arrays)
    'U3': ['41'],                            # ESP32-S3 exposed GND pad
    'U6': ['1', '24'],                       # SCH16T HEATSINK pins: heater -> island -> die path
    'D1': ALL, 'D2': ALL, 'D4': ALL, 'D5': ALL, 'L1': ALL,
    'C1': ALL, 'C2': ALL, 'C6': ALL, 'C7': ALL, 'C8': ALL,      # buck input / output (1206)
    'C39': ALL, 'C40': ALL, 'C41': ALL, 'C42': ALL,             # servo VBAT bulk (1210)
    'H1': ALL, 'H2': ALL, 'H3': ALL, 'H4': ALL,
}
# GND pads in a plane where neighbouring copper leaves room for < 2 spokes (DRC starved_thermal)
STARVED = {
    'U6': ['9', '16'], 'U8': ['40'], 'J3': ['A1', 'A12', 'B1', 'B12'], 'C20': ['2'], 'C27': ['2'],
}
WIDE = {'J1': (2.0, 0.3), 'J2': (2.0, 0.3), 'J10': (0.6, 0.25)}   # ref: (spoke mm, gap mm)

b = pcbnew.LoadBoard(PATH)
for z in b.Zones():
    bb = z.Outline().BBox()
    area = pcbnew.ToMM(bb.GetWidth()) * pcbnew.ToMM(bb.GetHeight())
    plane = area > PLANE_AREA_MM2
    z.SetPadConnection(THERMAL if plane else FULL)
    z.SetThermalReliefGap(mm(0.25))
    z.SetThermalReliefSpokeWidth(mm(0.30))
    print('%-6s %-14s %-26s %s' % ('plane' if plane else 'pour', z.GetNetname(), z.GetZoneName()[:26],
                                   'thermal' if plane else 'solid'))

n = {'solid': 0, 'wide': 0}
for f in b.GetFootprints():
    ref = f.GetReference()
    for p in f.Pads():
        num = p.GetNumber()
        sel = [d for d in (SOLID, STARVED) if ref in d and (d[ref] is ALL or num in d[ref])]
        if sel:
            p.SetLocalZoneConnection(FULL); n['solid'] += 1
        elif ref in WIDE:
            spoke, gap = WIDE[ref]
            p.SetLocalZoneConnection(THERMAL)
            p.SetLocalThermalSpokeWidthOverride(mm(spoke))
            p.SetThermalGap(mm(gap)); n['wide'] += 1
print('pad overrides:', n)
b.Save(PATH)
