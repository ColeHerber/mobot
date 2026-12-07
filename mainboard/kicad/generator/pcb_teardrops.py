"""Turn on teardrops (curved) for every pad and via on a board, except solder jumpers (forced off). The fillets themselves are built by KiCad on the
next zone refill (GUI 'B', or kicad-cli pcb drc --refill-zones --save-board), clipped to clearance like any pour.
Usage (KiCad's python):  $PY pcb_teardrops.py board.kicad_pcb [board2.kicad_pcb ...]"""
import sys
import pcbnew


def enable(item):
    item.SetTeardropsEnabled(True)
    item.SetTeardropCurved(True)
    item.SetTeardropPreferZoneConnections(True)   # skip pads already fed by a pour (thermal spokes stay clean)
    item.SetTeardropAllowSpanTwoTracks(True)


for path in sys.argv[1:]:
    b = pcbnew.LoadBoard(path)
    n = 0
    for f in b.GetFootprints():
        # never on solder jumpers: a teardrop is exposed copper inside the jumper's mask opening and narrows the gap
        if 'jumper' in str(f.GetFPID().GetLibItemName()).lower():
            for p in f.Pads():
                p.SetTeardropsEnabled(False)
            continue
        for p in f.Pads():
            if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH:
                enable(p); n += 1
    for t in b.GetTracks():
        if t.GetClass() == 'PCB_VIA':
            enable(t); n += 1
    b.Save(path)
    print(path, 'teardrops enabled on', n, 'pads/vias')
