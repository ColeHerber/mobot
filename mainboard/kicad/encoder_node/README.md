# CAN FD magnetic encoder node

Sub-project of the mainboard: **schematic only, no PCB yet**. Open `encoder_node.kicad_pro`.
PDF: [`encoder_node.pdf`](encoder_node.pdf). Regenerate with `python3 generator/design.py`
(this overwrites the schematic and symbol library, so hand edits are lost).

## Footprints and 3D models

All footprints are KiCad stock except U1 and U2, which are copies in `encoder_node.pretty` pointing at
models in `3d/`, because KiCad 10.0.9 ships no STEP file for them. Those two models are simple
body-and-terminal shapes built from the ST and TI package dimensions by `generator/models.py`.
H1/H2 (holes) and TP1-TP5 (bare pads) have no model by design.

## Layout constraints (for the PCB)

- 16 x 16 mm board, two M2.5 mounting holes (H1, H2) on one diagonal.
- **U3 (AS5047P) alone on the back, centered.** The magnet axis goes over the package center.
- Everything else on the front. Each part has a `Side` field.

- Front courtyards, holes included, total about 203 of 256 mm2 (79 %): placement and routing will be tight.
- Hole centers about 5.5 mm from board center in X and Y keep their courtyards clear of U3.

## Parts

| Ref | Part | Footprint (KiCad stock unless noted) |
|---|---|---|
| U1 | STM32C092GBU6 | `encoder_node:` QFN-28 4x4 P0.5 (no exposed pad) |
| U2 | TCAN11623DMTRQ1 | `encoder_node:` VSON-14 3x4.5, thermal pad to GND |
| U3 | AS5047P-ATSM | TSSOP-14 |
| Y1 | ECS-400-8-37B2-CWY-TR, 40 MHz crystal, 8 pF load | Crystal 2016 4-pad, pads 2 and 4 to GND |
| J1 | SM04B-GHS-TB | JST GH horizontal |
| C1-C3, C5, C6 | 100 nF 0402: MCU VDD, NRST, encoder, VSUP (50 V), VIO | |
| C9, C10 | 8.2 pF C0G 0402, crystal load | |
| C7 | 4.7 uF 0603, 3V3 (at U2 pin 8) | |
| C8 | 10 uF 0603, VFLT (at U2 pin 3) | |
| R1 | 120 R 0603, **DNP** (fit only at a bus end) | |
| TP1-TP5 | SWDIO, SWCLK, NRST, 3V3, GND | 1 mm pad |

The 0603 size for C7 and C8 was my choice. Pick 10 V or higher for both.

## Pin map

| MCU pin | Signal | MCU pin | Signal |
|---|---|---|---|
| 1 PC14, 2 PC15 | 40 MHz crystal (OSC_IN, OSC_OUT) | 12 PA6 | ENC_MISO |
| 3 VDD | 3V3 | 13 PA7 | ENC_MOSI |
| 4 VSS | GND | 14 PB0 | CAN_RX (FDCAN1) |
| 5 PF2 | NRST | 15 PB1 | CAN_TX (FDCAN1) |
| 10 PA4 | ENC_CS | 20 PA13 | SWDIO |
| 11 PA5 | ENC_SCK | 21 PA14 | SWCLK (also BOOT0) |

**J1:** 1 VIN, 2 CANH, 3 CANL, 4 GND.

## Datasheet conflicts and open items

One part was changed from the request: the ECS-TXO-2016 TCXO and its 100 nF (C4) were replaced by a
crystal and two load capacitors. These are the points to know about.

1. **Clock.** The crystal sits on PC14/PC15 (pins 1 and 2). RM0490 confirms that packages under 48 pins
   always map the HSE there. Use HSE crystal mode (not bypass); no 32 kHz crystal is possible.
   ST limits the crystal's critical transconductance to 1.5 mA/V. From the datasheet maximums
   (40 ohm, 3 pF shunt, 8 pF load) this crystal gives 1.22 mA/V, so **do not substitute a crystal
   without rechecking**. Its range is -30 to 85 C.
2. **J1 order.** The request listed VIN, GND, CANH, CANL. J1 uses the DroneCAN order above instead,
   to match `CAN0`/`CAN1` on the mainboard, so a straight cable works.
3. **Mainboard CAN is classic only.** ESP32-S3 TWAI + SN65HVD232 cannot receive CAN FD frames.
   On that bus this node must send classic CAN. The mainboard also only passes pin 1 through between
   `CAN0` and `CAN1`, so VIN has to be fed in from outside.
4. **MCU decoupling.** ST asks for 100 nF + 4.7 uF at VDD. The only 4.7 uF (C7) is shared with the
   regulator output, so keep U1 and U2 close.
5. **AS5047P.** The pin table asks for 1 uF on VDD3V3, but that is for 5 V mode. In 3.3 V mode the
   datasheet shows 100 nF (C3). Place it at pins 11/12. The datasheet also forbids floating digital
   inputs; CSn/CLK/MOSI float while the MCU is in reset (no pull resistors fitted).
6. **No protection on VIN or the bus.** No TVS/ESD parts, as requested. Reverse polarity on VIN will
   also damage U2 (VSUP minimum is -0.3 V).
7. **U2 sleep.** nSLP is tied to 3V3. After a lasting fault (thermal, 3V3 short) U2 can still drop to
   sleep, which turns 3V3 off until CAN wake-up traffic or a power cycle.
8. **U2 nRST** is left unconnected (it has an internal pull-up). Wiring it to MCU NRST would reset the
   MCU on 3V3 undervoltage; it was not requested, so it is not wired.
9. **Heat.** At 28 V the linear regulators in U2 can dissipate on the order of 1-2 W (estimate).
   Give the thermal pad vias and copper.
10. **Crystal layout.** Put Y1, C9 and C10 right at pins 1 and 2. 8.2 pF assumes about 4 pF of stray
    capacitance per side. The stock 2016 footprint matches the ECS land pattern to within 0.05 mm.

## Sources

- [TCAN11623-Q1, SLLSF83B](https://www.ti.com/lit/ds/symlink/tcan11623-q1.pdf)
- [STM32C092, DS14720](https://www.st.com/resource/en/datasheet/stm32c092gb.pdf)
- [STM32C0 reference manual, RM0490](https://www.st.com/resource/en/reference_manual/rm0490-stm32c0-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
- [AS5047P](https://www.infineon.com/row/public/documents/24/49/infineon-as5047p-datasheet-en.pdf)
- [ECS ECX-1637B2 crystal](https://ecsxtal.com/store/pdf/ECX-1637B2.pdf)
- [JST GH](https://www.jst-mfg.com/product/pdf/eng/eGH.pdf)

Symbols: `Device`, `Connector`, `Device:Crystal_GND24` and power symbols are KiCad stock. `AS5047P`
is stock `AS5047D` (same pinout) renamed, with pin 12 made passive for 3.3 V mode. KiCad 10.0.9 has
no STM32C092 or TCAN11623 symbol, so those two are drawn from the datasheet pin tables.
