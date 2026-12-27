# Pendubot CAD

First-draft solid model. The link sizes are yours. Almost everything else was chosen so the mechanism fits together, and is **an assumption until you replace it**.

## Open it in Onshape
1. On the Documents page: **Create > Import files**, pick `step/pendubot_assembly.step`.
2. Choose **Import to a single document**. Leave **Y Axis Up** off.
3. You get one top assembly with three subassemblies: `stand_and_motor`, `link1_group`, `link2_group`.

STEP brings in solid shapes, not a feature history or mates. To make the arm swing:
1. If a subassembly's parts drag apart, open it, select all its parts and add a **Group**.
2. In the top assembly, right-click `stand_and_motor` and choose **Fix**.
3. **Shoulder:** Revolute mate between the rear circular edge of `shoulder_hub` and the edge of the large hole on the front of `motor_plate`. Offset 4 mm.
4. **Elbow:** Revolute mate between the edge of the gold `elbow_shaft` flange that faces link 1 and the center hole on the front face of the link 1 `link`. Offset 2 mm.
5. If a part jumps, flip the mate direction or the sign of the offset.

The model is posed upright, so both mates start at q1 = q2 = 0. Positive angles tip the arm toward +X, as in `matlab/params.m`. If Onshape counts the other way, flip the mate axis.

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

Not modelled: wiring, strain relief, power supply, encoder 1 mounting screws, motor rotor. Threaded holes are drawn at tap-drill size, so Onshape will report small overlaps where screws engage. No strength or tipping analysis has been done. Bolt the base down.

## Mass properties (estimates, not measurements)
From handbook densities. Inertia is about the center of mass, on the joint axis direction. The distance is from the driving joint. `link1_group` includes encoder 2, its mount and the shoulder hub, but not the motor shaft or rotor.

| | Mass (kg) | Center of mass (m) | Inertia (kg m^2) |
|---|---|---|---|
| Link 1 group | 0.5765 | 0.1467 | 0.008302 |
| Link 2 group | 0.3449 | 0.1051 | 0.003331 |
| `params.m` placeholder, each link | 0.2433 | 0.1397 | 0.0016 |

With these numbers, holding the arm straight out sideways takes about 2.1 N m, against 1.3 N m with the placeholders and the assumed 3 N m limit. `params.m` was not changed. Swap in the real motor-side and encoder parts before using these values there.

STEP carries no material here. In Onshape, assign 6061-T6 to the aluminum parts before reading mass from it.

## Change a dimension
Edit the number at the top of `build_cad.py`, then run:
```bash
pip install cadquery
python build_cad.py
```
This rewrites the STEP files and both CSV files. The table above does not update itself.
