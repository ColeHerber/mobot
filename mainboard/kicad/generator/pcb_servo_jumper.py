"""Mainboard: JP1 servo V+ select (VBAT / +5V) on B.Cu next to J10. One-shot; run with KiCad's python:
  $PY generator/pcb_servo_jumper.py mobot_mainboard.kicad_pcb   then refill zones.
"""
import re, sys
import pcbnew

PATH = sys.argv[1]
mm, T = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
SCH = PATH.replace('.kicad_pcb', '.kicad_sch')
m = re.search(r'\(lib_id "Jumper:SolderJumper_3_Open"\).*?\(uuid "([^"]+)"\)', open(SCH).read(), re.S)
JP_UUID = m.group(1)
JPFP = pcbnew.FootprintLoad(PATH.rsplit('/', 1)[0] + '/mobot.pretty' if '/' in PATH else 'mobot.pretty',
                            'SolderJumper_3_Power_P2.3mm')

b = pcbnew.LoadBoard(PATH)
fps = {f.GetReference(): f for f in b.GetFootprints()}
assert 'JP1' not in fps
servo = pcbnew.NETINFO_ITEM(b, 'SERVO_V+')
b.Add(servo)
net = {n: b.FindNet(n) for n in ('VBAT', '+5V')}
net['SERVO_V+'] = servo


def near(a, x, y, tol=0.01):
    return abs(T(a.x) - x) < tol and abs(T(a.y) - y) < tol


# footprint first (SWIG wrappers break after track removal)
JPFP.SetFPID(pcbnew.LIB_ID('mobot', 'SolderJumper_3_Power_P2.3mm'))
b.Add(JPFP)
JPFP.SetReference('JP1')
JPFP.SetValue('SERVO V+ SEL')
JPFP.SetPath(pcbnew.KIID_PATH('/' + JP_UUID))
JPFP.SetSheetname('/')
JPFP.SetSheetfile('mobot_mainboard.kicad_sch')
JPFP.SetPosition(V(57.5, 96.97))
JPFP.SetLayerAndFlip(pcbnew.B_Cu)
for p in JPFP.Pads():
    p.SetNet(net[{'1': 'VBAT', '2': 'SERVO_V+', '3': '+5V'}[p.GetNumber()]])
for p in fps['J10'].Pads():
    if p.GetNumber() in ('5', '8', '11'):
        p.SetNet(servo)

KEEP_SERVO = [((49.49, 89.93), (49.49, 95.89)), ((49.6, 90.27), (49.6, 96.97))]
DEAD = [((49.49, 95.89), (52.28, 98.68)), ((49.6, 96.97), (54.48, 101.85)), ((54.48, 101.85), (56.6, 101.85))]
done = 0
for t in list(b.GetTracks()):
    if t.GetClass() == 'PCB_VIA' or t.GetNetname() != 'VBAT':
        continue
    s, e = t.GetStart(), t.GetEnd()
    seg = lambda a, c: (near(s, *a) and near(e, *c)) or (near(s, *c) and near(e, *a))
    if any(seg(a, c) for a, c in DEAD):
        b.Remove(t); done += 1
    elif any(seg(a, c) for a, c in KEEP_SERVO):
        t.SetNet(servo); done += 1
assert done == 5, done


def track(pts, n, w):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(V(x0, y0)); t.SetEnd(V(x1, y1)); t.SetWidth(mm(w)); t.SetLayer(pcbnew.B_Cu)
        t.SetNet(net[n]); b.Add(t)


track([(49.6, 96.97), (57.5, 96.97)], 'SERVO_V+', 1.5)
track([(57.5, 99.27), (57.5, 100.95), (56.6, 101.85)], 'VBAT', 2.0)
track([(57.5, 94.67), (57.5, 86.285), (55.7138, 84.4988)], '+5V', 1.0)
b.Save(PATH)
print('JP1 placed; servo V+ bus split')
