# Pendubot controller electronics

Designed on a computer only. Never ordered, built or tested.

Open `pendubot_controller.kicad_pro` in KiCad 10, then the schematic or the board. `pendubot_controller_schematic.pdf` shows the same six pages.

## Status (2026-12-28)
| Step | Status |
|---|---|
| 10.1 Parts and requirements | Done: `parts_list.csv`, `PIN_MAP.md`, `POWER_DESIGN.md` |
| 10.2 Schematic | Done, revised with a bigger power stage and D-sub connectors. KiCad's electrical rules check shows 0 errors. In KiCad 10.0.0 it also shows 9 harmless warnings that Q1 to Q9 differ from that version's library copy (0 warnings in 10.0.9). This does not prove the circuit works |
| 10.3 PCB layout | Done: 100 x 100 mm square, 4 copper layers, every connection routed |
| 10.4 Board checks and exports | Done: KiCad's design rules check shows 0 errors, 0 unconnected items and 0 differences from the schematic. KiCad 10.0.0 also gives 1 harmless warning that U2 differs from its library copy. The rule for ground heat-relief spokes was lowered from 2 to 1, because two ground pins of J3 have room for only one on the top layer. Files are in `exports/` |

## What the board does
- Takes 24 V through a fuse, an ideal diode, a surge clamp and a hot-swap switch that limits inrush and current.
- Measures its own supply current, voltage and power (INA238).
- Burns the arm's returned energy in an external brake resistor, without firmware.
- Drives a 3-phase brushless motor (example: Anaheim BLY343D-48V-1000) with a TI DRV8323RS and six 60 V transistors. 3 N m needs 9.4 A, which is above the motor's 2.40 N m continuous rating, so it is for short bursts.
- Reads two Omron E6B2-CWZ1X encoders and the motor's Hall sensors.
- Runs on an STM32F407VGT6, with USB-C, debug and serial connectors.
- Connects to the arm with three D-subs, sized by current: 5W5 with 40 A contacts (motor, brake), 26-pin (encoders), 9-pin (Hall sensors, emergency stop). Pinouts are in `PIN_MAP.md`.
- Has an emergency stop input for a normally closed switch. An open switch or a broken wire stops the motor.

## Board layout
- Layers: top (parts and signals), ground, 3.3 V and motor supply, bottom (signals).
- Top edge: 24 V input and the motor D-sub. Bottom edge: encoder and Hall D-subs. Right edge: USB-C.
- The four 3 mm mounting holes are on a 90 mm square, 5 mm from the edges.
- The tracks were routed by a script and checked with KiCad's rules. Temperature rise, switching noise and USB signal quality were not simulated.

## Assumed or not checked
- 24 V supply, 5 mohm shunts, filter values and the fuse rating are design choices.
- The motor sheet's back-EMF (22 V/kRPM, 0.210 V s/rad) does not match its torque constant (0.320). The reason is unknown.
- The encoder 5 V supply gives at most 600 mA. The encoders can use 320 mA of that.
- The DRV8323RS thermal pad: KiCad's footprint has 5.15 mm. TI also draws a 48-pin package of this size with a 5.6 mm pad, and no source readable here says which one this part uses. Check the drawing at the end of TI's datasheet.
- The 5W5 footprint was made from the dimension text of NorComp's drawing. The contact positions agree with another published 5W5 footprint to about 0.2 mm. The drawing's image was not seen.
- The 26-pin and 9-pin D-subs use KiCad's standard footprints. The hole spacing agrees with Amphenol's table for the 26-pin, but the distance from the pins to the board edge differs between makers.
- Not opened: the datasheets for the Zener-type surge clamp, B5819W, SS16, USBLC6, the thermistors, the ferrite bead and the buttons. Their footprints are KiCad's standard ones for the package.

## Files
`exports/` has the layout PDF, pictures, a 3D model (STEP), the board files (gerbers and drill) and part positions. In the 3D model, the motor D-sub is a simple stand-in shape with an assumed height, and the four shunt resistors (RS1 to RS4) are missing because KiCad has no model for them. C1 and C2 stand about 10 mm above the board in the model, but the real parts may be up to 27 mm tall by the distributor's listing, so leave room for that.

`pendubot.kicad_sym` and `pendubot.pretty` hold the parts that KiCad's own library lacks.
