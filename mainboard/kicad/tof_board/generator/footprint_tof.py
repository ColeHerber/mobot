"""VL53L9CX footprint (DS14879 Rev 9, Fig. 25 substrate pads, mirrored to top view) + body STEP.

Run: python3 -I generator/footprint_tof.py   -> vl53l9.pretty/ST_VL53L9CX_OLGA42.kicad_mod, 3d/VL53L9CX.step
Origin = module centre. A1 top-left (top view). Pads are the substrate pads 1:1.
"""
import os, sys, uuid
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, '..', 'generator'))
import stepbox

NAME = 'ST_VL53L9CX_OLGA42'
W, H, Z = 12.83, 6.10, 4.64
ROW_Y, COL_X = 2.39, 5.5525
pads = []                                     # (name, x, y, w, h, thermal)
for k in range(2, 12):
    x = -4.275 + (k - 2) * 0.95
    pads += [('A%d' % k, x, -ROW_Y, 0.60, 0.88, False), ('E%d' % k, x, ROW_Y, 0.60, 0.88, False)]
for r, y in (('A', -ROW_Y), ('E', ROW_Y)):
    pads += [('%s1' % r, -COL_X, y, 1.255, 0.88, False), ('%s12' % r, COL_X, y, 1.255, 0.88, False)]
for r, y in (('B', -1.125), ('C', 0.0), ('D', 1.125)):
    pads += [('%s1' % r, -COL_X, y, 1.255, 0.60, False), ('%s12' % r, COL_X, y, 1.255, 0.60, False)]
for i, x in enumerate((-3.021, -1.812, -0.604, 0.604, 1.813, 3.021)):
    pads += [('B%d' % (i + 4), x, -0.7205, 1.008, 1.225, True), ('D%d' % (i + 4), x, 0.7045, 1.008, 1.225, True)]
assert len(pads) == 42


def u():
    return '(uuid "%s")' % uuid.uuid4()


def line(x0, y0, x1, y1, layer, w):
    return ('\t(fp_line (start %.4f %.4f) (end %.4f %.4f) (stroke (width %.3f) (type solid)) (layer "%s") %s)'
            % (x0, y0, x1, y1, w, layer, u()))


def rect(x0, y0, x1, y1, layer, w):
    return [line(x0, y0, x1, y0, layer, w), line(x1, y0, x1, y1, layer, w),
            line(x1, y1, x0, y1, layer, w), line(x0, y1, x0, y0, layer, w)]


L = ['(footprint "%s"' % NAME, '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "10.0")',
     '\t(layer "F.Cu")',
     '\t(descr "ST VL53L9CX dToF module, OLGA 42 pads, 12.83x6.10x4.64 mm, DS14879 Rev 9 Fig. 25")',
     '\t(tags "VL53L9CX ToF lidar OLGA")',
     '\t(property "Reference" "REF**" (at 0 -4.3 0) (layer "F.SilkS") %s (effects (font (size 1 1) (thickness 0.15))))' % u(),
     '\t(property "Value" "VL53L9CX" (at 0 4.3 0) (layer "F.Fab") %s (effects (font (size 1 1) (thickness 0.15))))' % u(),
     '\t(property "Datasheet" "https://www.st.com/resource/en/datasheet/vl53l9cx.pdf" (at 0 0 0) (layer "F.Fab") (hide yes) %s (effects (font (size 1 1))))' % u(),
     '\t(property "Description" "" (at 0 0 0) (layer "F.Fab") (hide yes) %s (effects (font (size 1 1))))' % u(),
     '\t(attr smd)']
hw, hh = W / 2, H / 2
L += rect(-hw, -hh, hw, hh, 'F.Fab', 0.1)
L.append(line(-hw, -hh + 1.0, -hw + 1.0, -hh, 'F.Fab', 0.1))
s = 0.15
L += rect(-hw - s, -hh - s, hw + s, hh + s, 'F.SilkS', 0.12)
L.append('\t(fp_circle (center %.3f %.3f) (end %.3f %.3f) (stroke (width 0.25) (type solid)) (fill yes) (layer "F.SilkS") %s)'
         % (-hw - 0.6, -hh - 0.6, -hw - 0.45, -hh - 0.6, u()))
L += rect(-hw - 0.25, -hh - 0.25, hw + 0.25, hh + 0.25, 'F.CrtYd', 0.05)
L.append('\t(fp_text user "${REFERENCE}" (at 0 0 0) (layer "F.Fab") %s (effects (font (size 1 1) (thickness 0.15))))' % u())
for name, x, y, w, h, th in pads:
    extra = ' (zone_connect 2)' if th else ''
    L.append('\t(pad "%s" smd rect (at %.4f %.4f) (size %.3f %.3f) (layers "F.Cu" "F.Mask" "F.Paste")%s %s)'
             % (name, x, y, w, h, extra, u()))
L.append('\t(model "${KIPRJMOD}/3d/VL53L9CX.step" (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))')
L.append(')')

os.makedirs(os.path.join(HERE, 'vl53l9.pretty'), exist_ok=True)
with open(os.path.join(HERE, 'vl53l9.pretty', NAME + '.kicad_mod'), 'w') as f:
    f.write('\n'.join(L) + '\n')
os.makedirs(os.path.join(HERE, '3d'), exist_ok=True)
stepbox.write(os.path.join(HERE, '3d', 'VL53L9CX.step'), 'VL53L9CX',
              [((-hw, -hh, 0.0, hw, hh, Z), (0.12, 0.12, 0.13))])
print('wrote', NAME, len(pads), 'pads')
