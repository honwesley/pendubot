# Pendubot outline

**Joyce, how to use this:** give `HANDOFF.md` and the repo to your LLM, then say which part to start, such as "start at 9.1". ✅ means it's done. You run the MATLAB code and paste the results back.

Simulation and modeling only. Nothing gets built or bought.

**New since 2026-12-29**
- The model has elbow friction and a gentler swing-up. All MATLAB and MuJoCo results are redone.
- The C code is tested again with the new constants.
- The tuned gains are faster: a typical swing-up takes 1.0 to 1.6 s. The slowest LQR run takes 6.4 s.
- Everything ran from a fresh download: 23 of 23 scripts passed.
- The poster, slides, report and launch video are made.

**Done:** 2 to 14, 16, 17.1, 17.2, 18.1 to 18.3 and 19.

**Left**
- **15:** put the new web demo on the live site
- **17.3:** Wesley reads the report
- **18.4:** tag version 1.0
- **20.1:** add the launch video and final write-up to the portfolio

**Who does what now**
- **Joyce:** all your sections are done. If you haven't done section 1 on your computer yet, do that.
- **Wesley:** the four things under "Left"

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
- ✅ 9.1 Controller in C, tested against MATLAB
- ✅ 9.2 C code on a simulated microcontroller
- **To repeat the tests:** run `check_section9` in `firmware/matlab`. NMPC is still too slow for the chip's 1 ms step.
- **Constants:** all in [`docs/CONTROLLER_CONSTANTS.md`](docs/CONTROLLER_CONSTANTS.md). Final. The C headers, one per controller, are in `firmware/tuned/`.

**10. Electronics** (Wesley)
- ✅ 10.1 Parts and requirements
- ✅ 10.2 Schematic (`pcb/`)
- ✅ 10.3 PCB layout
- ✅ 10.4 Board checks and exports

**11. 3D model and stress** (Wesley)
- ✅ 11.1 3D model in Simscape Multibody from the CAD
- ✅ 11.2 Stress check of the links

**12. Tools** (Wesley)
- ✅ 12.1 Automatic tests on GitHub
- ✅ 12.2 MATLAB app with sliders (`pendubot_app`)

**13. MuJoCo simulation** (Joyce, video by Wesley)
- ✅ 13.1 Build the arm in MuJoCo
- ✅ 13.2 Check it against the MATLAB plant
- ✅ 13.3 Run the controllers in it
- ✅ 13.4 Record a video (`results/mujoco_swingup.mp4`)

**14. Reinforcement learning controller** (Wesley)
- ✅ 14.1 Training setup in the MuJoCo model
- ✅ 14.2 Train it to balance, then to swing up
- ✅ 14.3 Compare it with the other four (ideal conditions)
- ✅ 14.4 Run it through the section 8 tests

**15. Web demo** (Wesley, [live here](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html))
- ✅ 15.1 Match it to the final controllers (`web/`)
- ✅ 15.2 Test it and publish
- **Left:** the new version is ready in `web/`. The live site may still show the older model until Wesley installs it.

**16. Poster and slides** (Wesley)
- ✅ 16.1 One-page poster (`poster/`)
- ✅ 16.2 Slides (`slides/`). Slides 23 and 24 get a small update once the new web demo is live.

**17. Report** (Wesley, [PDF](report/REPORT.pdf))
- ✅ 17.1 Add the results from 9, 14.4, 18.1 to 18.3 and the rerun
- ✅ 17.2 Update the summary, limits and open items
- 17.3 Final read-through and PDF. The PDF is made, only Wesley's read-through is left.

**18. Final check and release** (Wesley)
- ✅ 18.1 Tune the controllers and rerun the comparison, with the faster gains
- ✅ 18.2 Same test in MATLAB, Simulink, Simscape, MuJoCo and C
- ✅ 18.3 Run everything from a fresh download
- 18.4 Tag version 1.0 on GitHub

**19. Launch video** (Wesley)
- ✅ 19.1 Script and shot list (`video/SCRIPT.md`)
- ✅ 19.2 Make the video: 15 seconds, for the portfolio. The file is on Wesley's Mac, not on GitHub.

**20. Publish** (Wesley, always last)
- 20.1 Portfolio: the video and the final write-up
