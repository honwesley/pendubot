# Pendubot CAD

Solid model for the simulation project. **It is for modeling only and will not be built**, so no real part numbers are needed. The link sizes are given. Almost everything else is **an assumption**, chosen so the mechanism fits together. The motor, encoders, coupling and board are stand-in shapes, not real products.

## Open it in Onshape
1. On the Documents page: **Create > Import files**, pick `step/pendubot_assembly.step`.
2. Choose **Import to a single document**. Leave **Y Axis Up** off.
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

`step/pendubot_onshape.step` is Wesley's export from Onshape after adding the mates. It has all 95 solids, with the arm bent instead of upright. Running `build_cad.py` does not update it.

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
| Stand | 3 in square tube, 400 x 380 x 12.7 mm base, axis 620 mm above base | **Assumed** |
| Controller board | 80 x 80 mm blank | **Placeholder** |

Every number is tagged GIVEN, STD or ASSUMED at the top of `build_cad.py`.

Not modelled: wiring, strain relief, power supply, encoder 1 mounting screws, motor rotor. Threaded holes are drawn at tap-drill size, so Onshape will report small overlaps where screws engage. Strength and tipping were not analyzed, because this will not be built.

## Mass properties (estimates, not measurements)
From handbook densities. Inertia is about the center of mass, on the joint axis direction. The distance is from the driving joint. `link1_group` includes encoder 2, its mount and the shoulder hub, but not the motor shaft or rotor.

| | Mass (kg) | Center of mass (m) | Inertia (kg m^2) |
|---|---|---|---|
| Link 1 group | 0.5765 | 0.1467 | 0.008302 |
| Link 2 group | 0.3449 | 0.1051 | 0.003331 |
| `params.m` placeholder, each link | 0.2433 | 0.1397 | 0.0016 |

With these numbers, holding the arm straight out sideways takes about 2.1 N m, against 1.3 N m with the placeholders and the assumed 3 N m limit. These values were not copied into `params.m`. If you use them in the simulation, label them as estimates from an assumed CAD design, not measured hardware.

STEP carries no material here. In Onshape, assign 6061-T6 to the aluminum parts before reading mass from it.

## Change a dimension
Edit the number at the top of `build_cad.py`, then run:
```bash
pip install cadquery
python build_cad.py
```
This rewrites the STEP files and both CSV files. The table above does not update itself.
