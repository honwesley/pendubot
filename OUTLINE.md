# Pendubot outline

**How to use this:** give `HANDOFF.md` and the repo to your LLM, then say "start at 1.1". Work down this list. ✅ means Wesley already finished it. You run the MATLAB code and paste the results back.

Simulation and modeling only. Nothing gets built or bought.

**1. Set up**
- 1.1 Clone repo, check toolboxes
- 1.2 Learn the angle convention
- 1.3 Rerun existing tests

**2. Parameters** (all assumed, none measured)
- ✅ 2.1 Masses: solid-bar estimates
- ✅ 2.2 Torque limit and friction: assumed
- 2.3 Optional: try the draft CAD masses (`cad/CAD_NOTES.md`), then retest

**3. Swing-up and balance**
- ✅ 3.1 Swing-up in MATLAB
- ✅ 3.2 Build it in Simulink
- ✅ 3.3 Tune the switching

**4. LQR**
- ✅ 4.1 Check the linear model
- ✅ 4.2 Choose Q and R
- ✅ 4.3 Balance and disturbance tests

**5. Other controllers**
- ✅ 5.0 Shared controller code
- ✅ 5.1 PID
- ✅ 5.2 Fuzzy
- ✅ 5.3 NMPC

**6. Compare**
- 6.1 Same tests for all four (written, run `compare_controllers`)
- 6.2 Metrics (same script)
- 6.3 Added-mass sweep

**7. Publish**
- 7.1 Final videos (animation script works)
- 7.2 Final README results

**Get from Wesley:** repo access.
