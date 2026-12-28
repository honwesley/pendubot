# Pendubot CAD

Solid model for the simulation project. **It is for modeling only and will not be built**, so no real part numbers are needed. The link sizes are given. Almost everything else is **an assumption**, chosen so the mechanism fits together. The motor, encoders and coupling are stand-in shapes, not real products. The controller board is the finished design from `pcb/`, which is also designed only and never built.

## Open it in Onshape
The stand changed on 2026-12-28 (taller post, larger base, many new parts), so import the whole assembly again as a new document and redo the groups and mates below. Nothing from an older import can be kept.

1. On the Documents page: **Create > Import files**, pick `step/pendubot_assembly.step`.
2. Choose **Import to a single document**. Leave **Y Axis Up** off and **Import appearances** on.
3. You get one top assembly with three subassemblies: `stand_and_motor`, `link1_group`, `link2_group`.

STEP brings in solid shapes, not a feature history or mates. The imported subassemblies are not rigid either, so group them first. With groups and two Revolute mates, both joints swing in Wesley's Onshape (2026-12-27).

**1. Group each subassembly.** Do this in all three tabs: `stand_and_motor`, `link1_group` and `link2_group`. Open the tab, select every part and add a **Group**. If you skip this, the hub or the motor moves on its own when you drag the arm.

**2. Fix the stand.** In the top assembly, right-click `stand_and_motor` and choose **Fix**.

**3. Add two Revolute mates in the top assembly:**

| Joint | First pick | Second pick | Offset |
|---|---|---|---|
| Shoulder | Front circle of `shoulder_hub`, seen through the hole at the bottom of link 1 | Front pilot face of `motor_body_PLACEHOLDER` | 47 mm |
| Elbow | Front circle of the gold disc (`elbow_shaft`), seen through the hole at the bottom of link 2 | Rear end of `encoder2_PLACEHOLDER` | 108.35 mm |

The offsets are calculated from `build_cad.py` and keep the parts where they were built. The sign Onshape needs was not recorded, so if a part jumps along the shaft, flip the mate direction or the sign of the offset. The offsets change if you change the hub, elbow, encoder or motor dimensions in `build_cad.py`.

The model is posed upright, so both mates start at q1 = q2 = 0. Positive angles tip the arm toward +X, as in `matlab/params.m`. If Onshape counts the other way, flip the mate axis.

If `electronics_box` does not look clear, right-click it in the Parts list of its Part Studio, choose **Edit appearance** and move the **Part transparency** slider until the board shows. The assembly follows the Part Studio. Whether Onshape keeps the transparency on import has not been tested.

`step/pendubot_onshape.step` is Wesley's export from Onshape. **It is out of date: it still has the first, shorter stand.** After the new import has its mates, export the top assembly as STEP over it. Running `build_cad.py` does not update it.

Single parts are in `step/parts/`. Quantities are in `parts_list.csv`.

## Where the dimensions come from
| Item | Value | Status |
|---|---|---|
| Links | 2 in wide, 1/4 in thick, 6061-T6 | Given |
| Link length | 11 in **between joint centers**, 13 in overall with rounded ends | Given, but read this way to match `l1` in `params.m` and your plant sketch |
| Direct drive, encoder on each joint, encoder 2 on link 1 through a flexible coupling | | Given (layout only) |
| Link hole pattern | 24 mm center hole, 4 x M4 flat-head on a 36 mm circle, both ends | **Assumed** |
| Motor | NEMA 34 face (86 mm square, 69.6 mm hole spacing, 73 mm pilot), 14 mm shaft, 90 mm body | **Placeholder** |
| Encoders | 36 mm diameter, 30 mm long, 6 mm shaft | **Placeholder** |
| Coupling | 19 mm diameter, 25 mm long, 8 to 6 mm bore | **Placeholder** |
| Elbow | 8 mm shaft in two 688 bearings (8 x 16 x 5 mm), 8 mm gap between links | **Assumed** |
| Stand | 3 in square tube, 480 x 440 x 12.7 mm base, axis 750 mm above base | **Assumed** |
| Controller board | 100 x 100 mm, four 3 mm holes on a 90 mm square | From the finished KiCad design in `pcb/` |
| Board position | On 12 mm standoffs on the base, right of the post | **Assumed** |
| Clear box | 108 x 108 mm outside, 45.5 mm tall, 2 mm clear acrylic, four M3 screws | **Assumed** |
| Motor wires | 2.5 mm phase wires, 1.2 mm Hall wires, routes, tray and plugs | **Assumed**, for looks |
| Battery | 145 x 50 x 50 mm, 6S 22.2 V 5000 mAh, 765 g | Example: [Turnigy pack](https://hobbyking.com/en_us/turnigy-5000mah-6s-20c-lipo-pack-w-xt-90.html) |
| Battery tray, straps, inline plug | | **Assumed** |
| Accessory plate | 200 x 100 x 6 mm, 32 M4 holes every 25 mm | **Assumed** |
| Emergency stop | 40 mm button and 91.5 mm total height, modeled on the Schneider XALK178. 68 mm square box is assumed | **Assumed** |
| Brake resistor and heat sink | 46 x 30 mm, generic 50 W shape | **Assumed** |
| Post cap, gussets, feet | | **Assumed** |

Every number is tagged GIVEN, STD or ASSUMED at the top of `build_cad.py`.

## Stand height and base
The shoulder is now 750 mm above the base (it was 620 mm). The stretched arm reaches 584.2 mm. The tallest item on the base, the emergency stop button, is 91.5 mm. That leaves **74.3 mm between them** when the arm hangs straight down. Anything placed on the base can be up to about 160 mm tall and still miss the arm.

The base grew from 400 x 380 mm to 480 x 440 mm. Tipping during fast swings was not analyzed.

![The base](images/base.png)

## What is on the base
- **Battery bay (left):** an example 6-cell lithium pack in a tray with two straps, wired through an inline plug to the board's 24 V input. A full pack is about 25.2 V, inside the board's limits in `pcb/POWER_DESIGN.md`. It takes the place of a 24 V supply. No charger or low-battery alarm is included.
- **Accessory plate (front):** M4 holes every 25 mm for external things. The base between the plate and the battery is free too.
- **Emergency stop (front left):** wired to J4.
- **Brake resistor (back right):** on a heat sink, wired to J2.
- **"Pendubot" text (front right):** raised 0.8 mm.

The links, joints and motor did not change, so the simulation is not affected.

## Controller board
The board comes from `pcb/exports/pendubot_controller.step`. To keep the CAD file small, parts under about 9 mm² are left out and the chips are plain blocks. The full board model stays in `pcb/exports/`.

- **Which way it faces:** the 24 V input and motor connector face the back, the encoder and Hall connectors face the front, and USB-C faces the right edge of the base.
- **Clearance to the arm:** the lowest point of the arm is 120 mm above the top of the clear box.
- **Gap to the post bracket:** 8 mm.
- **Limits from the board model:** the motor D-sub is a stand-in with an assumed height, the four shunt resistors are missing, and C1 and C2 may be up to 27 mm tall, against about 10 mm in the model.

![Controller board on the base](images/board.png)

## Wires (for looks)
The motor, Hall and encoder 1 wires run up the right side of the post in an open cable tray. All wires are fixed to the stand and do not move with the arm. The closest wire is 90 mm from any moving part, at any joint angles.

| Wire | Color | From |
|---|---|---|
| Phase A, B, C | Yellow, red, black | Motor connector J2 |
| Hall supply, A, B, C, ground | Red, blue, green, white, black | Hall connector J4 |
| Encoder 1, emergency stop | Gray | J3, J4 |
| Battery + and - | Red, black | J1 |
| Brake resistor | Red (24 V side), brown (switched side) | J2 |

The motor and Hall colors are from the Anaheim Automation datasheet of the example motor (BLY343D-48V-1000). It lists a second, white-striped lead for each phase, which is not drawn. The other colors are assumed. The cable to encoder 2 is not drawn, because it would have to move with the arm. Where the wires enter the motor is a guess, because the motor is a stand-in shape.

## Clear box
`electronics_box` covers the board and is 85% transparent in the STEP file. It has openings for the 24 V input, the three D-subs and the USB-C. There is 30 mm of room above the board for C1 and C2. To reach the buttons, the debug pins or the screws of the 24 V terminal, the box has to come off. Its estimated mass is 65 g, on the stand, so the link masses do not change.

Not modelled: the encoder 2 cable, strain relief, encoder 1 mounting screws, motor rotor. Threaded holes are drawn at tap-drill size, so Onshape will report small overlaps where screws engage. Strength and tipping were not analyzed, because this will not be built.

## Mass properties (estimates, not measurements)
From handbook densities. Inertia is about the center of mass, on the joint axis direction. The distance is from the driving joint. The controller board sits on the base, so changing it did not change these numbers. `link1_group` includes encoder 2, its mount and the shoulder hub, but not the motor shaft or rotor.

| | Mass (kg) | Center of mass (m) | Inertia (kg m^2) |
|---|---|---|---|
| Link 1 group | 0.5765 | 0.1467 | 0.008302 |
| Link 2 group | 0.3449 | 0.1051 | 0.003331 |
| `params.m` placeholder, each link | 0.2433 | 0.1397 | 0.0016 |

With these numbers, holding the arm straight out sideways takes about 2.1 N m, against 1.3 N m with the placeholders and the assumed 3 N m limit. These values were not copied into `params.m`. If you use them in the simulation, label them as estimates from an assumed CAD design, not measured hardware.

STEP carries no material here. In Onshape, assign 6061-T6 to the aluminum parts before reading mass from it.

## Change a dimension
Edit the number at the top of `build_cad.py`, then run it. It reads the board from `../pcb/exports/`, so that folder must be there.
```bash
pip install cadquery
python build_cad.py
```
This rewrites the STEP files and both CSV files. The table above does not update itself.
