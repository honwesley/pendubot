# Unfinished drafts for 11.1 (Simscape model) and 11.2 (link stress check)

**Finished on 2026-12-28. This folder only keeps the old drafts, and its numbers are out of date.** The final files:
- 11.1: `simulink/build_simscape_model.m`, `simulink/test_simscape.m`, `simulink/simscape_video.m`, `cad/export_simscape.py`
- 11.2: `matlab/link_loads.m`, `matlab/joint_forces.m`, `matlab/params_cad.m`, `cad/link_fea.py`
- Results: `simscape_*`, `link_loads*` and `link_fea*` in `results/`

The final stress check includes a fall with the motor off, which the draft below left out. Its peak is 11.3 MPa, not 3.4 MPa.

---

**Old status: drafts, not results.** Work stopped here on 2026-12-27. Nothing in this folder has been run in MATLAB. The `.m` files ran in Octave and the `.py` files ran in Python. Every load comes from the simulated motion and every part size is assumed. Nothing was measured or built.

## 11.2 Stress check: nearly done
**Files**
- `link_loads.m`: runs the LQR swing-up, finds the joint forces, and does the hand calculation. Run this first. Needs `joint_forces.m`, `params_cad.m` and the project's `matlab/` folder (it adds that itself).
- `link_fea.py`: finite element run on `cad/step/parts/link.step`, using `link_loads.csv`. Install steps are at the top of the file.
- `params_cad.m`: `params()` with the CAD mass estimates. The project's results do not use it.

**Results so far (Octave and Python)**

| Masses | In-plane bending, hand / FE | Out-of-plane bending, hand / FE | Peak at a screw hole, FE | 240 MPa yield / peak |
|---|---|---|---|---|
| Solid bar | 1.10 / 1.10 MPa | 0.72 / 0.72 MPa | 3.4 MPa | about 70 |
| CAD estimate | 1.08 / 1.08 MPa | 0.42 / 0.42 MPa | 2.5 MPa | about 95 |

The hand and FE columns compare the middle of the link. The out-of-plane part comes from link 2 sitting 14.35 mm in front of link 1, which the starting plan in HANDOFF 11.2 leaves out.

**Checked**
- The force calculation balances the motor torque to about 1e-14 N m.
- The Octave swing-up settles at 2.28 s, the same as in Wesley's MATLAB.
- The peak changed about 1% on the last mesh refinement.

**Not checked or left out**
- Not run in MATLAB.
- Only the LQR swing-up from hanging. No free fall, other controllers, impacts or fatigue.
- The largest loads are applied together as constants, which should overestimate the stress away from the holes.
- Screw contact and preload are not modelled. End loads are spread over the hole walls.
- Only link 1. The elbow shaft, hub and screws were not checked.
- Yield (240 MPa minimum) is a published 6061-T6 value from Wikipedia. Confirm it with a better source.

**To finish:** run `link_loads` in MATLAB, compare with `link_loads.csv` here, rerun `link_fea.py` if the loads differ, then move the files into `matlab/` and `cad/`.

## 11.1 Simscape model: planned, not written
There is no Simscape model or build script yet. Only the layout below was checked: `frame_check_mujoco.py` rebuilds it in another physics engine (MuJoCo), and a 2 s fall matches the project's equations to about 5e-8, with both mass sets. That checks axes, signs and inertias. It says nothing about Simscape itself.

**Layout that matches the project's angles**
1. World frame: Z up, gravity `[0 0 -p.g]`.
2. Shoulder frame: a Rigid Transform from World, 90 deg about **-X**. Its +Z axis is now the motor axis.
3. Shoulder Revolute Joint turns about that +Z. Its angle is `q1`: zero straight up, positive clockwise seen from the front.
4. Link 1 points along **-Y** of its own frame. Center of mass at `[0 -p.r1 0]`.
5. Elbow frame: translate `[0 -p.l1 0]`. The second Revolute Joint's angle is `q2`. Center of mass of link 2 at `[0 -p.r2 0]`.
6. Moments of inertia about each center of mass: `[I 0.05*I I]` with `I = p.I1` or `p.I2`. Only the third one affects the motion.
7. Shoulder damping `p.b1` is in N m/(rad/s). The Revolute Joint block's default unit is N m/(deg/s), so change it.

**Suggestions, not tried**
- Use File Solid blocks for the CAD shapes only, and set the masses from `params()`. Otherwise Simscape adds the CAD mass as well.
- MathWorks says File Solid loads a STEP assembly as one rigid body, so use one file each for the stand, link 1 and link 2. `cad/build_cad.py` already splits the parts that way in `groups()`, but does not export those three files yet.
- Compare the 2 s fall with `pendubot_dynamics.m` first, then add the controller, then record the video with `smwritevideo`.
