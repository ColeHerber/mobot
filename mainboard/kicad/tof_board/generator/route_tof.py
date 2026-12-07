# Copper for build_tof_pcb.py (Pi camera footprint, 4-layer; exec'd there: b, nets, mm, V, T, pcbnew in scope).
# F: parts + routing + GND pour. In1: GND (+ one short H_XSHUT hop). In2: +3.3V plane (+ one +1V8 trace).
# B: J1 (TE 1-84952-5; its pad row sits under the sensor's lower rows), MIPI/host hops, +1V2, SYNC.
FP = {f.GetReference(): f for f in b.GetFootprints()}
LAYER = {'F': pcbnew.F_Cu, 'B': pcbnew.B_Cu, 'I1': pcbnew.In1_Cu, 'I2': pcbnew.In2_Cu}


def P(s):
    if isinstance(s, tuple):
        return s
    ref, num = s.split('.')
    for p in FP[ref].Pads():
        if p.GetNumber() == num:
            return (T(p.GetPosition().x), T(p.GetPosition().y))
    raise KeyError(s)


def tr(net, pts, layer='F', w=0.2):
    pts = [P(p) for p in pts]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(V(x0, y0)); t.SetEnd(V(x1, y1)); t.SetWidth(mm(w)); t.SetLayer(LAYER[layer])
        t.SetNet(nets[net]); b.Add(t)


def via(net, x, y, d=0.5, drill=0.254):     # OSH Park 4-layer minimum drill is 10 mil
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(V(x, y)); v.SetWidth(mm(d)); v.SetDrill(mm(drill)); v.SetNet(nets[net])
    b.Add(v)


def drop(net, pad, x, y, w=0.25, pts=()):
    tr(net, [pad] + list(pts) + [(x, y)], 'F', w)
    via(net, x, y)


DP, PW = 0.2, 0.3     # MIPI (0.2 / 0.15 gap ~ 100 ohm over the 0.17 mm prepreg), local power

# ---------------------------------------------------------------- MIPI to J1 on the back. J1's pads (y 102.55-104.55)
# sit under the sensor's B/C rows, so signals reach them from below (edge side) and GND/DVDD/SYNC leave from above.
# Seen through the board J1's pins are mirrored, so each pair swaps sides.
tr('MIPI_CLK_P', ['U1.A8', (148.575, 105.77)], 'F', DP); via('MIPI_CLK_P', 148.575, 105.77)
tr('MIPI_CLK_P', [(148.575, 105.77), (149.0, 105.345), 'J1.9'], 'B', DP)
tr('MIPI_CLK_N', ['U1.A9', (147.625, 107.3), (150.0, 107.3), (150.0, 107.75)], 'F', DP); via('MIPI_CLK_N', 150.0, 107.75)
tr('MIPI_CLK_N', [(150.0, 107.75), 'J1.8'], 'B', DP)
tr('MIPI_D0_P', ['U1.A5', (151.425, 105.77)], 'F', DP); via('MIPI_D0_P', 151.425, 105.77)
tr('MIPI_D0_P', [(151.425, 105.77), (152.0, 105.2), (154.65, 105.2), (155.0, 104.85), 'J1.3'], 'B', DP)
tr('MIPI_D0_N', ['U1.A6', (150.475, 106.4), (156.3, 106.4), (156.3, 105.9)], 'F', DP); via('MIPI_D0_N', 156.3, 105.9)
tr('MIPI_D0_N', [(156.3, 105.9), (156.0, 105.6), 'J1.2'], 'B', DP)

# J1 ground pins: short stubs up to vias in the sensor's GND pads (pin 1 lands on the U1.C1 drop via)
for n, x in (('10', 148.0), ('7', 151.0), ('4', 154.0)):
    tr('GND', ['J1.' + n, (x, 101.95)], 'B', PW); via('GND', x, 101.95)
tr('GND', ['J1.1', (156.95, 102.469)], 'B', PW)
tr('+3.3V', ['J1.15', (143.0, 105.6), (142.3, 106.3), (142.3, 106.9)], 'B', 0.3); via('+3.3V', 142.3, 106.9)

# ---------------------------------------------------------------- U5: sensor side (F) and host side (vias -> J1, B)
tr('SDA', ['U1.A12', (144.447, 105.6), (144.3, 105.9), 'U5.13'])
tr('SCL', ['U1.A11', (145.725, 105.3), (144.8, 106.25), 'U5.12'])
tr('INTR', ['U1.A10', (146.675, 105.6), (145.8, 106.4), 'U5.10'])
for pin, net, vx, vy, jp, jx in (('2', 'H_SDA', 144.0, 111.1, '14', 144.0), ('3', 'H_SCL', 144.8, 111.35, '13', 145.0),
                                 ('5', 'H_INTR', 145.6, 111.1, '12', 146.0)):
    tr(net, ['U5.' + pin, (vx, vy)]); via(net, vx, vy)
    tr(net, [(vx, vy), (jx, vy - 0.3), (jx, 107.6), 'J1.' + jp], 'B')
via('+3.3V', 142.9, 108.45); tr('+3.3V', [(142.9, 108.45), (143.3, 108.85), 'U5.1'], 'F', 0.25); tr('+3.3V', ['U5.1', 'C12.1'], 'F', 0.25)
tr('+3.3V', ['U5.8', (147.4, 108.4)], 'F', 0.25); via('+3.3V', 147.4, 108.4)
tr('GND', ['U5.7', (146.0, 108.6)], 'F', 0.25); drop('GND', 'U5.7', 147.8, 109.5)
tr('GND', ['C12.2', 'C13.2'], 'F', 0.25)
via('+1V8', 142.93, 107.65); tr('+1V8', ['U5.14', 'C13.1'], 'F', 0.25)   # via between U5.14 and C13.1, not in the pad
drop('+3.3V', 'C2.1', 138.85, 108.7, 0.4)

# ---------------------------------------------------------------- left strip: SYNC pull-down, XSHUT divider
tr('SYNC_IN', ['U1.D12', (143.3, 101.344), 'R3.1'])
drop('GND', 'R3.2', 141.7, 100.09)
tr('XSHUT', ['U1.B12', (143.3, 103.594), 'R5.1']); tr('XSHUT', [(143.3, 103.594), 'R4.2'])
drop('GND', 'R5.2', 141.7, 102.04)
# H_XSHUT: J1.11 is boxed in by the I2C fan on F and the host lanes on B, so it hops on In1 (static enable line)
tr('H_XSHUT', ['R4.1', (141.85, 105.2)]); via('H_XSHUT', 141.85, 105.2)
tr('H_XSHUT', [(141.85, 105.2), (142.5, 105.85), (146.7, 105.85), (146.95, 106.1)], 'I1')
via('H_XSHUT', 146.95, 106.1); tr('H_XSHUT', [(146.95, 106.1), 'J1.11'], 'B')
# SYNC to J2 (bottom right): via in the pocket under the module, In2 hop under the sensor (the back there is the
# heatsink pad), up through a via right of the sensor
tr('SYNC_IN', ['U1.D12', (145.6, 100.98)], 'F', 0.2); via('SYNC_IN', 145.6, 100.98)
tr('SYNC_IN', [(145.6, 100.98), (145.88, 100.7), (158.45, 100.7)], 'I2'); via('SYNC_IN', 158.45, 100.7)
tr('SYNC_IN', [(158.45, 100.7), (158.45, 104.55), (157.475, 105.525), 'J2.1'])
drop('GND', 'J2.2', 158.725, 109.1)

# ---------------------------------------------------------------- sensor rails
drop('+3.3V', 'U1.B1', 157.85, 103.594, 0.4)
drop('+3.3V', 'U1.D1', 156.95, 101.344, 0.4)
drop('GND', 'U1.C1', 156.95, 102.469, 0.4)
tr('+2V8', ['U1.E7', (149.525, 99.2), 'C18.1'], 'F', PW); tr('+2V8', ['U1.E6', (150.475, 99.2), 'C18.1'], 'F', PW)
tr('+1V8', ['U1.E8', 'C19.1'], 'F', PW)
tr('Net-(U1-VSS{slash}VPP)', ['U1.E5', 'R1.1'], 'F', PW)
for ref, x in (('C19', 148.575), ('C18', 150.0), ('R1', 151.425)):
    drop('GND', ref + '.2', x, 96.7)
tr('GND', ['U1.E9', 'U1.E10'], 'F', 0.2); drop('GND', 'U1.E10', 146.6, 99.1)
tr('GND', ['U1.E2', 'U1.E1'], 'F', 0.3); drop('GND', 'U1.E4', 152.5, 99.1)
# DVDD (+1V2): via in the pocket under the module -> B (above the J1 pads) -> C20 -> U4
tr('+1V2', ['U1.C12', (145.6, 101.95)], 'F', 0.3); via('+1V2', 145.6, 101.95)
tr('+1V2', [(145.6, 101.95), (143.9, 101.95), (143.9, 99.0), (148.4, 94.5), (148.4, 94.3)], 'B', 0.3)
via('+1V2', 148.4, 94.3); tr('+1V2', [(148.4, 94.3), 'C20.1'], 'F', 0.3)
tr('+1V2', [(148.4, 94.3), (151.3, 94.3), (152.6, 93.0), (152.6, 90.2)], 'B', 0.3); via('+1V2', 152.6, 90.2)
tr('+1V2', [(152.6, 90.2), 'U4.5'], 'F', 0.3); tr('+1V2', ['U4.5', 'C11.1'], 'F', 0.3)

# ---------------------------------------------------------------- clock
tr('Net-(Y1-OUT)', ['Y1.3', (146.125, 97.0), (145.725, 97.4), 'R2.1'])
tr('AP_CLK', ['R2.2', 'U1.E11'])
tr('GND', ['Y1.2', (143.9, 97.1)], 'F', PW); via('GND', 143.9, 97.1)
tr('+1V8', ['Y1.1', 'Y1.4'], 'F', 0.2)

# ---------------------------------------------------------------- +1V8: U3 -> C8 -> Y1 / C21 -> C19 ; In2 trace -> U5
tr('+1V8', ['U3.5', (146.5, 89.95), (146.5, 91.275), 'C8.1'], 'F', PW)
via('+1V8', 147.55, 92.2); tr('+1V8', ['C8.1', (147.55, 92.2)], 'F', PW)
via('+1V8', 147.6, 96.3); tr('+1V8', [(147.6, 96.3), 'C21.1'], 'F', PW)
tr('+1V8', ['C21.1', (146.9, 95.48), (146.4, 95.0), 'Y1.4'], 'F', 0.25)
tr('+1V8', [(147.6, 96.3), (147.3, 96.6), (147.3, 98.58), 'C19.1'], 'F', PW)
tr('+1V8', [(147.55, 92.2), (147.6, 92.25), (147.6, 96.3), (143.4, 100.5), (143.4, 107.2), (142.93, 107.65)], 'I2', 0.3)
tr('GND', ['C21.2', (146.9, 93.9)], 'F', 0.25)

# ---------------------------------------------------------------- +2V8: U2 -> C5 -> C18
tr('+2V8', ['U2.5', (154.0, 93.6), 'C5.1', (153.0, 95.6), (149.29, 95.6), (149.29, 98.58), 'C18.1'], 'F', PW)

# ---------------------------------------------------------------- LDO blocks
drop('+3.3V', 'U3.1', 142.3, 89.6); drop('+3.3V', 'U3.3', 142.3, 92.3); drop('GND', 'U3.2', 144.6, 90.9)
drop('+3.3V', 'C6.1', 141.9, 95.2); drop('GND', 'C6.2', 141.9, 93.4)
tr('Net-(U3-BP)', ['U3.4', (145.42, 92.4), 'C7.1']); drop('GND', 'C7.2', 146.9, 93.9)
drop('GND', 'C8.2', 148.4, 89.6)
tr('+3.3V', ['U4.1', 'C9.1'], 'F', 0.25); drop('+3.3V', 'C9.1', 148.1, 88.7)
drop('+3.3V', 'U4.3', 148.5, 92.75); drop('GND', 'U4.2', 150.5, 91.8)
tr('Net-(U4-BP)', ['U4.4', 'C10.1']); drop('GND', 'C10.2', 152.6, 94.9)
drop('GND', 'C20.2', 150.1, 95.0)
tr('GND', ['C11.2', 'C4.2'], 'F', 0.25); drop('GND', 'C11.2', 153.8, 89.6)
tr('Net-(U2-BP)', ['U2.4', 'C4.1'])
drop('+3.3V', 'U2.1', 157.7, 93.3); tr('+3.3V', [(157.7, 93.3), 'C3.1'], 'F', 0.25)
drop('+3.3V', 'U2.3', 157.8, 90.65); drop('GND', 'U2.2', 155.7, 91.6)
drop('GND', 'C3.2', 159.3, 95.6); drop('GND', 'C5.2', 154.5, 96.9)
drop('+3.3V', 'C16.1', 155.6, 95.5); drop('GND', 'C16.2', 158.2, 97.3)
drop('GND', 'C17.2', 156.9, 99.0); drop('+3.3V', 'C17.1', 153.9, 99.0)
drop('+3.3V', 'C1.1', 161.5, 99.0); drop('GND', 'C1.2', 161.5, 95.8)

# ---------------------------------------------------------------- thermal vias: two in each D-row thermal pad (D4-D9; the
# lower one in D8/D6 is the J1 ground drop at y 101.95) plus one in the GND pad E1. The B-row thermal pads sit over
# J1's pin row on the back, so they can't take vias. All land in the back heatsink pad and the In1 GND plane.
for x in (146.975, 149.395, 151.815, 153.025):
    via('GND', x, 101.42); via('GND', x, 102.1)
for x in (148.185, 150.605):
    via('GND', x, 101.38)
via('GND', 155.555, 100.08)

# ---------------------------------------------------------------- test-pad vias (the other test pads sit on existing vias)
via('+2V8', 151.0, 95.6)                       # on the C5 -> C18 trace
via('AP_CLK', 145.725, 99.35)                  # on the R2 -> U1.E11 trace

# ---------------------------------------------------------------- GND stitching
for x, y in ((150.0, 111.3),):
    via('GND', x, y)
