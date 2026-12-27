# Pendubot outline

**How to use this:** give `HANDOFF.md` and the repo to your LLM, then say "start at 1.1". Work down this list. ✅ means Wesley already finished it. You run the MATLAB code and paste the results back.

Simulation and modeling only. Nothing gets built or bought.

**Next up:** do section 1 on your computer, then go to 7.1. Sections 2 to 6 are done.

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
- ✅ 6.1 Same tests for all four
- ✅ 6.2 Metrics
- ✅ 6.3 Added-mass sweep

**7. Publish**
- 7.1 Final videos (animation script works)
- 7.2 Final README results

**8. Beyond the simulation** (all required, on hold until Wesley says to resume)
- 8.1 Sensor noise and a state estimator
- 8.2 Motor and encoder models
- 8.3 Friction and time delay tests
- 8.4 Controller in C, tested against MATLAB (barely started)
- 8.5 C code on a simulated microcontroller (after 8.4)
- 8.6 Controller PCB in KiCad, schematic and layout only (parts chosen)
- 8.7 3D model in Simscape Multibody from the CAD (planned out)
- 8.8 Stress check of the links (first results)
- 8.9 Automatic tests on GitHub
- 8.10 MATLAB app with sliders

**9. Launch video** (always last)
- 9.1 Script and shot list
- 9.2 Make the video

**Get from Wesley:** repo access.
