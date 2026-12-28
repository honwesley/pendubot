# Pendubot outline

**Joyce, how to use this:** give `HANDOFF.md` and the repo to your LLM, then say which part to start, such as "start at 13.1". ✅ means it's done. You run the MATLAB code and paste the results back.

Simulation and modeling only. Nothing gets built or bought.

**Done:** sections 2 to 8, 10, 12, 13.1 to 13.3 and 15. **Left:** 9, 11, 13.4, 14 and 16 to 19.

**Who does what now**
- **Joyce:** 13.4 and three small fixes (section 13 of `HANDOFF.md`), then 9, 11 and 14. If you haven't done section 1 on your computer yet, do that first.
- **Wesley:** sections 16 to 19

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
- ✅ 8.1 Sensor noise and a state estimator
- ✅ 8.2 Motor and encoder models
- ✅ 8.3 Friction and time delay tests
- ✅ 8.4 Everything at once
- ✅ 8.5 Wrong parameters: vary masses, lengths and friction
- ✅ 8.6 Recovery map: which starting angles each controller can save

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

**12. Tools** (Wesley)
- ✅ 12.1 Automatic tests on GitHub
- ✅ 12.2 MATLAB app with sliders (`pendubot_app`)

**13. MuJoCo simulation** (Joyce)
- ✅ 13.1 Build the arm in MuJoCo
- ✅ 13.2 Check it against the MATLAB plant
- ✅ 13.3 Run the controllers in it (repeat after 9.1)
- 13.4 Record a video

**14. Reinforcement learning controller** (Joyce, needs 13)
- 14.1 Training setup in the MuJoCo model
- 14.2 Train it to balance, then to swing up
- 14.3 Compare it with the other four

**15. Web demo** (Wesley, [live here](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html))
- ✅ 15.1 Match it to the final controllers (`web/`)
- ✅ 15.2 Test it and publish

**16. Poster and slides** (Wesley, started with placeholders)
- 16.1 One-page poster (`poster/`)
- 16.2 Slides (`slides/`)

**17. Report** (Wesley, `report/` already covers sections 2 to 8, 10 and 12)
- 17.1 Add the results from sections 9, 11, 13 and 14
- 17.2 Update the summary, limits and open items
- 17.3 Final read-through and PDF

**18. Final check and release** (Wesley)
- 18.1 Same test in MATLAB, Simulink, Simscape, MuJoCo and C
- 18.2 Run everything from a fresh download
- 18.3 Tag version 1.0 on GitHub

**19. Launch video** (Wesley, always last)
- 19.1 Script and shot list
- 19.2 Make the video

**Get from Wesley:** repo access.
