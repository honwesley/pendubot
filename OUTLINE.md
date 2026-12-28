# Pendubot outline

**Joyce, how to use this:** give `HANDOFF.md` and the repo to your LLM, then say "start at 1.1". Work down this list. ✅ means Wesley already finished it. You run the MATLAB code and paste the results back.

Simulation and modeling only. Nothing gets built or bought.

**Done:** sections 2 to 7 and 10. **Left:** sections 8, 9 and 11 to 14.

**Start here:** do section 1 on your computer, then go to 8.1. Skip section 10, because Wesley is doing it.

**1. Set up**
- 1.1 Clone repo, check toolboxes
- 1.2 Learn the angle convention
- 1.3 Run `quick_check` in MATLAB, about a minute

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
- ✅ 7.1 Final videos (`make_videos`)
- ✅ 7.2 Final README results

Sections 8 to 13 are all required and all done on a computer.

**8. Realistic simulation** (Wesley)
- 8.1 Sensor noise and a state estimator
- 8.2 Motor and encoder models
- 8.3 Friction and time delay tests

**9. Embedded code** (Joyce)
- 9.1 Controller in C, tested against MATLAB
- 9.2 C code on a simulated microcontroller

**10. Electronics** (Wesley)
- ✅ 10.1 Parts and requirements
- ✅ 10.2 Schematic (`pcb/`)
- ✅ 10.3 PCB layout
- ✅ 10.4 Board checks and exports

**11. 3D model and stress** (Joyce)
- 11.1 3D model in Simscape Multibody from the CAD
- 11.2 Stress check of the links

**12. Tools** (Joyce)
- 12.1 Automatic tests on GitHub
- 12.2 MATLAB app with sliders

**13. MuJoCo simulation** (Joyce)
- 13.1 Build the arm in MuJoCo
- 13.2 Check it against the MATLAB plant
- 13.3 Run the controllers in it
- 13.4 Record a video

**14. Launch video** (always last)
- 14.1 Script and shot list
- 14.2 Make the video

**Get from Wesley:** repo access.
