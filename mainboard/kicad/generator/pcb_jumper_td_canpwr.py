"""Mainboard: (1) no teardrops on solder jumpers (CAN_TERM, JP1): a teardrop is exposed copper inside the jumper's
mask opening and narrowed the CAN_TERM gap; (2) sync CAN0/CAN1 pin 1 to the schematic's new CAN_PWR net (DroneCAN
pin 1 passed straight between the two ports, not tied to the board). Routing CAN_PWR is left to the layout.
One-shot; KiCad's python, then refill + DRC."""
import sys
import pcbnew

PATH = sys.argv[1]
b = pcbnew.LoadBoard(PATH)
jumpers = [f for f in b.GetFootprints() if 'jumper' in str(f.GetFPID().GetLibItemName()).lower()]
names = [f.GetReference() for f in jumpers]
jp = [(p.GetBoundingBox(), p.GetNetname()) for f in jumpers for p in f.Pads()]     # collect before any removal (SWIG)
for f in jumpers:
    for p in f.Pads():
        p.SetTeardropsEnabled(False)
can1 = [p for f in b.GetFootprints() if f.GetReference() in ('CAN0', 'CAN1') for p in f.Pads() if p.GetNumber() == '1']
dead = [z for z in b.Zones() if z.IsTeardropArea() and any(z.GetBoundingBox().Intersects(bb) and z.GetNetname() == n
                                                           for bb, n in jp)]
net = b.FindNet('CAN_PWR')
if net is None:
    net = pcbnew.NETINFO_ITEM(b, 'CAN_PWR'); b.Add(net)
assert len(can1) == 2, len(can1)
for p in can1:
    p.SetNet(net)
for z in dead:
    b.Remove(z)
gone = len(dead)
b.Save(PATH)
print('jumpers:', names, 'teardrops removed:', gone, '| CAN pin 1 -> CAN_PWR')
