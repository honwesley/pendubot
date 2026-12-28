# Pendubot controller electronics

Designed on a computer only. Never ordered, built or tested.

Open `pendubot_controller.kicad_pro` in KiCad 10, then the schematic. `pendubot_controller_schematic.pdf` shows the same five pages.

## Status (2026-12-28)
| Step | Status |
|---|---|
| 10.1 Parts and requirements | Done: `parts_list.csv`, `PIN_MAP.md` |
| 10.2 Schematic | Done. KiCad's electrical rules check shows 0 errors. In KiCad 10.0.0 it also shows 6 harmless warnings that Q1 to Q6 differ from that version's library copy (0 warnings in 10.0.9). This does not prove the circuit works |
| 10.3 PCB layout | Not done. There is no board file here |
| 10.4 Board checks and exports | Not started |

## What the board does
- Takes 24 V, protected by a fuse, a reverse-polarity transistor and a surge clamp.
- Drives a 3-phase brushless motor (example: Anaheim BLY343D-48V-1000) with a TI DRV8323RS and six 60 V transistors. 3 N m needs 9.4 A, which is above the motor's 2.40 N m continuous rating, so it is for short bursts.
- Reads two Omron E6B2-CWZ1X encoders and the motor's Hall sensors.
- Runs on an STM32F407VGT6, with USB-C, debug and serial connectors.
- Has an emergency stop input for a normally closed switch. An open switch or a broken wire stops the motor.

## Assumed or not checked
- 24 V supply, 5 mohm shunts, filter values and the fuse rating are design choices.
- The motor sheet's back-EMF (22 V/kRPM, 0.210 V s/rad) does not match its torque constant (0.320). The reason is unknown.
- The 5 V supply gives at most 600 mA. The encoders can use 320 mA of that, and about 150 mA for the rest is an estimate.
- Not opened: the datasheets for the Zener diode D6, B5819W, SS16, AP2112K, USBLC6, 74LVC1G08, the thermistor, ferrite bead, buttons and connectors. Check them before relying on those parts.
- Check the DRV8323RS thermal pad size against its KiCad footprint (5.15 mm) before layout.

## Continue with the layout
Target: 80 x 80 mm, 4 layers, M3 holes on a 70 mm square, as in `cad/`. In KiCad, open the PCB editor and choose Tools > Update PCB from Schematic. Keep the motor current paths wide and short, and give the shunts separate sense tracks.
