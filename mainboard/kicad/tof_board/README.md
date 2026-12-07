# VL53L9CX ToF sub-board

Dec 6, 2026 · KiCad 10 · **OSH Park 4-layer, Raspberry Pi camera footprint** · lives inside the mainboard project folder so it shows up in the same KiCad project tree.

A drop-in replacement for the Arducam OV9281 camera board (Raspberry-Pi-footprint version), built around the ST **VL53L9CX** 2.3k-zone dToF 3D lidar (54 × 42 zones, 55° × 42° FoV, 5 cm–8.8 m, up to 100 Hz).

**Either the camera or the ToF board is connected, not both.** The ESP32-P4 has one MIPI CSI port. This board uses the same cable and connectors as the camera:

| | ToF board | Mainboard |
|---|---|---|
| J1: 15-pin 1.0 mm Pi camera FPC (TE 1-84952-5, bottom contact, leads stick out behind the body so it can be hand-soldered), **back side** like camera boards | 2/3 D0_N/P, 8/9 CLK_N/P, 11 XSHUT, 12 INTR, 13 SCL, 14 SDA, 15 +3.3V, GND 1/4/7/10 | J8. Pin 11 = CAM_PWR_EN (drives XSHUT). Pin 12 is not connected on the mainboard, so wire it to a P4 GPIO if you want INTR. |
| J2: JST-GH 2-pin horizontal (SM02B-GHS-TB), top side, opening toward the FPC edge | 1 SYNC_IN, 2 GND (1.2 k to GND on board; with mainboard R32 1 k in series that makes 1.8 V. Keep mainboard R33 unfitted) | J9 CAM TRIG (also JST-GH horizontal). Use a straight 2-pin GH cable. |

The sensor sends full-rate data over 1-lane MIPI CSI-2 (1 Gbps). I²C is control only.

## Files
- `vl53l9_tof.kicad_sch` / `.pdf`: schematic (ERC clean).
- `vl53l9_tof.kicad_pcb`: 4-layer layout. DRC shows 0 errors and 0 unconnected, and schematic parity is clean. Remaining notes: J1's courtyard overlaps the lower two holes. The copper is 0.38 mm apart and the connector body clears the hole ring, so standoffs on the back must be Ø3.7 mm or smaller. There's also one silk overlap at J2.
- `vl53l9.pretty/ST_VL53L9CX_OLGA42`: footprint from DS14879 Rev 9 Fig. 25, mirrored to top view. The pads match the substrate pads 1:1; the 12 thermal pads join GND through the F.Cu pour. Each D-row thermal pad (D4–D9) has two 0.254 mm GND vias, and E1 has one; they run to the back heatsink pad and the In1 plane. OSH Park can't fill vias, so a little solder wicks into them during reflow. Use a normal paste amount; don't add extra.
- `3d/VL53L9CX.step` is a body-only box: it doesn't model the lens windows, because the datasheet doesn't make the Rx/Tx orientation certain.
- `renders/`: 3D renders (top, bottom, iso).
- `tof_assembly_top.pdf`: assembly drawing with every reference designator. The passives are 0402/0603 parts on a 25 mm board, so their refs are kept off the silkscreen.
- `tof_DigiKey_BOM.csv` / `tof_DigiKey_QuickAdd.txt`: stock checked Dec 6, all in stock, ≈ $210 for 3 boards. All lines come from Digi-Key, J1 included.
- `generator/`:
  - `design_tof.py` (schematic)
  - `footprint_tof.py` (footprint + STEP)
  - `build_tof_pcb.py` + `route_tof.py` (the whole layout)

  All of them make new UUIDs. **Once anything has been edited by hand in KiCad, edit in KiCad and don't rerun these.**

## Board
- **Outline:** Raspberry Pi Camera Module 2 (RPI-CAM-V2_1 drawing). 25 × 23.862 mm with 2 mm corner radii, and four plated Ø2.2 mm holes tied to GND on a 21 × 12.5 mm grid. The copper ring is 3.2 mm across, smaller than the stock 4.4 mm pad, which would overhang the edge 2 mm away; 0.4 mm of edge clearance remains, 2 mm in from the sides at 2 mm and 14.5 mm from the top edge. The VL53L9CX sits **exactly at the lens position**, on the centreline 9.462 mm above the FPC edge.
- **4 layers:** F.Cu carries the parts, routing and a GND pour. In1 is solid GND. In2 is the +3.3V plane, with one +1V8 trace. B.Cu holds J1 and a few hops.
- **Sides:** every component is on the top **except J1**, which sits on the back like on camera boards. J1's pad row sits right under the sensor's lower rows, so ground, DVDD and SYNC leave the pads from above, while MIPI and I²C come in from below. H_XSHUT takes one short hop on In1. A top-side J1 would leave 1 mm between the sensor's pads and the connector's, so the sensor would have to move ≈ 1.6 mm off the lens position.
- **MIPI:** 0.2 mm traces at 0.15 mm gap (≈ 100 Ω over the 0.17 mm prepreg).
  - Seen through the board, J1's pins are mirrored, so each pair swaps sides. P drops to B.Cu right under the sensor. N runs a short F.Cu lane, then drops beside its J1 pin.
  - J1's ground pins tie into a bar under the connector body.
- **Level shifting:**
  - **U5** (PI4ULS3V204, 3.5 mm TQFN) handles SDA, SCL and INTR.
  - **XSHUT** uses a divider (1 k series + 1.2 k): the P4's 3.3 V CAM_PWR_EN becomes 1.8 V. The sensor stays off until the P4 drives it high, like a camera's power enable.
  - **SYNC** uses 1.2 k to GND (see the J2 row above).
  - The sensor-side I²C pull-ups are the translator's internal 10 k; the host side keeps the mainboard's 2.2 k.
- **Supplies:**
  - VBAT_LDD/VBAT_RX are on the 3.3 V plane.
  - AVDD 2.8 V (U2) is the driver default. Running AVDD from 3.3 V instead would be one setting in ST's driver init plus removing U2 and its caps.
  - IOVDD 1.8 V (U3). DVDD 1.2 V (U4) reaches the sensor through a via under the module, with C20 on that path.
- **TQFN exposed pad:** tied to GND (pin 7). The datasheet doesn't specify it.
- **Test pads (back, TP1–TP6):** GND, 3V3, 2V8, 1V8, 1V2 and CLK (AP_CLK), each 1.0 mm and labelled on the back silkscreen. Each pad sits on a via of its own net, so nothing extra is assembled; they're excluded from the BOM. Probe SYNC at J2 pin 1. The sensor-side I²C, INTR and XSHUT run only on the front, so probe I²C on the mainboard side.
- **Heatsink pad (back):** 9.85 × 2.8 mm of bare GND copper (no solder mask) under the sensor's upper half, for an optional stick-on or clamped heatsink. The lower half is J1's pin row. 13 GND vias (0.254 mm) tie the sensor to it and to the In1 GND plane: two in each D-row thermal pad and one in E1. SYNC runs on In2 under this area instead of on the back. The B-row thermal pads sit over J1's pins, so they can't take vias.
- **3D models:** U5 uses `3d/TQFN-14-1EP_3.5x3.5mm.step`, a generated body with leads. Y1 uses KiCad's Seiko Epson SG210 2.5 × 2.0 mm model, because KiCad 10 doesn't ship the ECS-2520MV model.

## Open items
1. **E5:** DS14879 Rev 9 lists it as VSS, but ST's STEVAL-VL53L9 calls it VPP and leaves it open. R1 (0R) follows the datasheet; leave it unpopulated to match ST's board.
2. **INTR** reaches J1 pin 12, which isn't connected on the mainboard. The sensor works without it (autonomous or SYNC-triggered mode).
3. **3.3 V current:** typical ≈ 0.2 A, worst case ≈ 0.7 A with peaks, all through one FPC pin. The 10 µF and 22 µF caps on board carry the VCSEL peaks.
4. **FPC cable:** use the same type of cable that works with the Arducam, since the connectors match.
5. **Check before fab:** have a second person verify the VL53L9CX footprint against Fig. 25 and ST's TN1579. Then print it 1:1 and compare it with a real part.
