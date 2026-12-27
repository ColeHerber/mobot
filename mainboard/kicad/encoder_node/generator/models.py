"""Project footprints + 3D models for U1 and U2.

KiCad 10.0.9 ships no STEP file for these two stock footprints. This copies the footprints into
encoder_node.pretty and builds simple body + terminal models from the datasheet dimensions.
Needs cadquery:  pip install cadquery  (in a venv), then  python3 generator/models.py
"""
import os, re
import cadquery as cq

OUT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STOCK = os.environ.get('KICAD_FOOTPRINT_DIR', '/usr/share/kicad/footprints')


def box(x, y, z, sx, sy, sz):
    return cq.Workplane('XY').box(sx, sy, sz, centered=(True, True, False)).translate((x, y, z))


def package(name, w, h, height, pitch, per_side, sides, term_l, term_w, pad=None):
    """Leadless package: w (x) by h (y). sides from 'LBRT'. Pin 1 is at the top of the left side."""
    terms = []
    for side in sides:
        for i in range(per_side):
            off = (i - (per_side - 1) / 2) * pitch
            if side in 'LR':
                x = (w - term_l) / 2 * (-1 if side == 'L' else 1)
                terms.append(box(x, off, 0, term_l, term_w, 0.2))
            else:
                y = (h - term_l) / 2 * (-1 if side == 'B' else 1)
                terms.append(box(off, y, 0, term_w, term_l, 0.2))
    if pad:
        terms.append(box(0, 0, 0, pad[0], pad[1], 0.2))
    body = box(0, 0, 0.02, w, h, height - 0.02)
    for t in terms:
        body = body.cut(t)
    dot = cq.Workplane('XY').circle(0.2).extrude(0.02).translate((-w / 2 + 0.55, h / 2 - 0.55, height - 0.02))
    body = body.cut(dot)

    asm = cq.Assembly(name=name)
    asm.add(body, name='body', color=cq.Color(0.12, 0.12, 0.12))
    metal = terms[0]
    for t in terms[1:]:
        metal = metal.union(t)
    asm.add(metal, name='terminals', color=cq.Color(0.8, 0.8, 0.82))
    asm.add(dot, name='pin1', color=cq.Color(0.9, 0.9, 0.9))
    os.makedirs(os.path.join(OUT, '3d'), exist_ok=True)
    asm.export(os.path.join(OUT, '3d', name + '.step'))


def footprint(lib, name, model):
    s = open(os.path.join(STOCK, lib + '.pretty', name + '.kicad_mod'), encoding='utf-8').read()
    s, n = re.subn(r'\(model "[^"]+"', '(model "${KIPRJMOD}/3d/%s.step"' % model, s)
    assert n == 1, name
    os.makedirs(os.path.join(OUT, 'encoder_node.pretty'), exist_ok=True)
    open(os.path.join(OUT, 'encoder_node.pretty', name + '.kicad_mod'), 'w', encoding='utf-8').write(s)


# ST DS14720 Table 69 (UFQFPN28): 4 x 4 x 0.55, pitch 0.5, terminal 0.25 x 0.4
package('UFQFPN28_4x4', 4.0, 4.0, 0.55, 0.5, 7, 'LBRT', 0.4, 0.25)
footprint('Package_DFN_QFN', 'QFN-28_4x4mm_P0.5mm', 'UFQFPN28_4x4')
# TI DMT0014B (VSON-14): 3 x 4.5 x 0.9, pitch 0.65, terminal 0.3 x 0.4, thermal pad 1.6 x 4.2
package('TI_DMT0014B_VSON14', 3.0, 4.5, 0.9, 0.65, 7, 'LR', 0.4, 0.3, pad=(1.6, 4.2))
footprint('Package_SON', 'VSON-14-1EP_3x4.45mm_P0.65mm_EP1.6x4.2mm', 'TI_DMT0014B_VSON14')

with open(os.path.join(OUT, 'fp-lib-table'), 'w') as f:
    f.write('(fp_lib_table\n\t(version 7)\n\t(lib (name "encoder_node") (type "KiCad") '
            '(uri "${KIPRJMOD}/encoder_node.pretty") (options "") (descr "Encoder node footprints"))\n)\n')
