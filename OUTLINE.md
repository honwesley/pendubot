# Pendubot outline

**Joyce, how to use this:** give `HANDOFF.md` and the repo to your LLM, then say which part to start, such as "start at 9.1". ✅ means it's done. You run the MATLAB code and paste the results back.

**Phase 1 (sections 1 to 20):** simulation and modeling only. Done, version 1.0.

**Phase 2 (sections 21 to 36):** build the real arm and compare it with the simulation. Planned, nothing bought or built yet.

**New since 2026-12-29**
- The model has elbow friction and a gentler swing-up. All MATLAB and MuJoCo results are redone.
- The C code is tested again with the new constants.
- The tuned gains are faster: a typical swing-up takes 1.0 to 1.6 s. The slowest LQR run takes 6.4 s.
- Everything ran from a fresh download: 23 of 23 scripts passed.
- The poster, slides, report and launch video are made, and all four are on the [portfolio page](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html).
- The live web demo runs the new model.

**Done:** 2 to 20. This is version 1.0.

**Next:** 21, the decisions to make before buying anything. 2.3 is now part of it.

**Who does what now**
- **Joyce:** all your phase 1 sections are done. If you haven't done section 1 on your computer yet, do that.
- **Wesley:** all your phase 1 sections are done.
- **Phase 2:** nobody is assigned yet, see 21.1.

**1. Set up**
- 1.1 Clone repo, check toolboxes
- 1.2 Learn the angle convention
- 1.3 Run `quick_check` in MATLAB, about a minute

**2. Parameters** (all assumed, none measured)
- ✅ 2.1 Masses: solid-bar estimates
- ✅ 2.2 Torque limit and friction: assumed
- 2.3 Try the draft CAD masses (`cad/CAD_NOTES.md`), then retest. Needed before buying the motor, see 21.3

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
- The live site runs the new version, with the new friction and swing-up.

**16. Poster and slides** (Wesley)
- ✅ 16.1 One-page poster (`poster/`)
- ✅ 16.2 Slides (`slides/`)

**17. Report** (Wesley, [PDF](report/REPORT.pdf))
- ✅ 17.1 Add the results from 9, 14.4, 18.1 to 18.3 and the rerun
- ✅ 17.2 Update the summary, limits and open items
- ✅ 17.3 Final read-through and PDF

**18. Final check and release** (Wesley)
- ✅ 18.1 Tune the controllers and rerun the comparison, with the faster gains
- ✅ 18.2 Same test in MATLAB, Simulink, Simscape, MuJoCo and C
- ✅ 18.3 Run everything from a fresh download
- ✅ 18.4 Tag version 1.0 on GitHub (`v1.0`)

**19. Launch video** (Wesley)
- ✅ 19.1 Script and shot list (`video/SCRIPT.md`)
- ✅ 19.2 Make the video: 15 seconds, for the portfolio. It is on the portfolio page, not in this repo.

**20. Publish** (Wesley, last part of phase 1)
- ✅ 20.1 [Portfolio page](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html): the video, the final write-up, the report, the poster and the slides

---

# Phase 2: build the real arm

**Rules**
- Work in order. Each **Gate** has to pass before the next section starts.
- Film and photograph as you go (section 35). Some shots can't be repeated.
- Label every result as measured or simulated.
- Only run the motor with a second person there, the emergency stop in reach, and nobody inside the arm's circle.

**21. Decide before buying**
- 21.1 Agree who does what, the budget and a target date
- 21.2 Find a place to build and run it, with a scope, a bench supply and soldering tools
- 21.3 Rerun the simulation with the CAD masses (2.3). They are 0.58 and 0.34 kg, against 0.24 kg each in the simulation
- 21.4 Size the motor from that rerun. Holding the CAD arm out sideways takes about 2.1 N·m, and the example motor is rated for 2.40 N·m continuous
- 21.5 Ask the motor maker why its back-EMF and torque constant don't match
- 21.6 Choose the real motor, encoders and coupling, and check that they are in stock
- 21.7 Decide how encoder 2's cable crosses the shoulder: a slip ring, or a cable loop with a limit on link 1's turns
- 21.8 Choose the first power source. A current-limited bench supply is safer than the battery for early tests
- 21.9 Write down what counts as success, such as 9 of 10 swing-ups and 60 s of balancing
- 21.10 List the hazards: moving arm, stored energy, hot resistor, battery fire
- **Gate:** the simulation swings up with the CAD masses and the chosen motor's limits

**22. Finish the mechanical design**
- 22.1 Replace the placeholder motor, encoders and coupling in the CAD with the real ones
- 22.2 Check every fit: shafts, bearings, screw lengths, tool access
- 22.3 Add what is missing: encoder 2's cable, strain relief, encoder 1's screws
- 22.4 Check tipping during fast swings, and decide on clamps or added weight
- 22.5 Repeat the stress check with the new masses, and add the shaft, the hub and a sudden stop
- 22.6 Design a guard or a marked keep-out circle. The arm reaches 584 mm from the shoulder
- 22.7 Make drawings with tolerances for the machined parts
- 22.8 Print or laser-cut a cheap test version, and check the fit by hand

**23. Review the board before ordering**
- 23.1 Have someone else review the schematic and layout
- 23.2 Check the DRV8323RS thermal pad size in TI's datasheet
- 23.3 Print the board at 1:1 and lay the real connectors on it, the 5W5 D-sub first
- 23.4 Open the datasheets not read yet: surge clamp, B5819W, SS16, USBLC6, thermistors, ferrite bead, buttons
- 23.5 Check Q8's safe operating area for the startup inrush
- 23.6 Check the trace widths and heating at 9.4 A
- 23.7 Check that every important signal has a test point
- 23.8 Check that the capacitors fit under the clear box. They can be 27 mm tall, with 30 mm of room
- 23.9 Fix what the review finds, rerun KiCad's checks and export new files
- **Gate:** the review is done, with no open problems

**24. Order parts**
- 24.1 Turn `pcb/parts_list.csv` and `cad/parts_list.csv` into one order list with part numbers, prices, stock and links
- 24.2 Pick replacements for parts that are out of stock
- 24.3 Order the boards (usually 5 at least) and a solder stencil
- 24.4 Order the electronic parts, with spares of the small ones, the transistors and the driver chip
- 24.5 Order the motor, both encoders and the coupling
- 24.6 Order the aluminum, bearings, shafts, collars, screws and feet
- 24.7 Order the D-sub plugs, wire, crimps, heat-shrink and cable ties
- 24.8 Order the emergency stop, fuses, brake resistor and heat sink
- 24.9 Order the battery, a balance charger, a low-voltage alarm and a fire-safe bag, if using a battery
- 24.10 Order an ST-Link debugger and an STM32F407 development board, to start on the code early
- 24.11 Order missing tools: flux, solder paste, tweezers, safety glasses
- 24.12 Track what has arrived, and check each part against the list

**25. Make the mechanical parts**
- 25.1 Cut and drill both links
- 25.2 Machine the hub, elbow shaft and bearing housing
- 25.3 Make the motor plate, back plate and encoder plate
- 25.4 Cut and drill the post and base
- 25.5 Print or cut the trays, clear box and covers
- 25.6 Deburr everything and measure the important sizes
- 25.7 Weigh every part and compare it with the CAD

**26. Solder the board**
- 26.1 Inspect the bare boards, and check for shorts between power and ground
- 26.2 Practice on a spare board or scrap
- 26.3 Solder the logic supplies first (5 V and 3.3 V), then test them alone (27.2)
- 26.4 Solder the microcontroller, crystal, USB and debug connector
- 26.5 Solder the input protection: ideal diode, hot swap, surge clamp
- 26.6 Solder the motor driver, transistors and shunt resistors
- 26.7 Solder the brake circuit
- 26.8 Solder the D-subs and large capacitors last
- 26.9 Inspect under a microscope for bridges, dry joints and backward parts
- 26.10 Check every supply for shorts again before power

**27. Test the board on the bench, no motor**
- 27.1 Power up through a current-limited supply, starting at a low limit
- 27.2 Measure 5 V, 3.3 V and the encoder 5 V, with and without load
- 27.3 Test the input: reversed supply, start at about 19.1 V, stop at about 17.1 V, cut-off at about 32.2 V
- 27.4 Connect the debugger and blink the LEDs
- 27.5 Test the USB, serial port and start button
- 27.6 Read the supply monitor and compare it with a multimeter
- 27.7 Talk to the motor driver over SPI and read its fault pin
- 27.8 Scope the six motor signals and check the dead time
- 27.9 Test the emergency stop: pressed, unplugged and with a cut wire. Each one must stop the motor signals
- 27.10 Test the brake circuit: on near 28.0 V, off near 26.5 V, resistor temperature safe
- 27.11 Scope the ringing at the transistors and adjust the snubbers
- 27.12 Log every problem and fix for board version 2
- **Gate:** all supplies are correct, and the emergency stop works every time

**28. Write the hardware code**
- 28.1 Start on the development board: clock, 1 kHz timer, serial logging
- 28.2 Read both encoders, with the right direction and 8000 counts per turn
- 28.3 Set the zero. The encoders only count changes, so start hanging still, or use the index pulse
- 28.4 Write the speed estimate (Kalman filter) and check it against the simulation
- 28.5 Read the phase currents and remove their offsets
- 28.6 Write the motor code: Hall sensors, switching, then current control
- 28.7 Turn a torque command into a current, and limit it
- 28.8 Add the safety limits: torque, speed, link 1's turns, temperature, voltage, lost encoder
- 28.9 Add a watchdog that turns the motor off if the code hangs
- 28.10 Add the states: off, ready, swing-up, balance, fault
- 28.11 Connect the finished C controllers from `firmware/src/`, with the fast look-ahead
- 28.12 Measure the time of each 1 ms step on the real chip
- 28.13 Send logs to the computer: angles, speeds, torque, current, voltage, mode
- 28.14 Try NMPC in the background, with a new plan every 10 ms
- 28.15 Trip every safety limit on purpose

**29. Test the motor and encoders alone**
- 29.1 Bolt the motor down, with nothing on the shaft
- 29.2 Check the phase and Hall order at low current
- 29.3 Spin it slowly both ways, and check that positive is the same direction as in the simulation
- 29.4 Tune the current control and scope the step response
- 29.5 Measure the real torque constant with a lever arm and a scale
- 29.6 Measure the back-EMF, to settle the mismatch from 21.5
- 29.7 Measure cogging and friction torque
- 29.8 Measure the delay from command to torque. The simulation assumed 2 ms
- 29.9 Run at the expected load and log the temperature
- 29.10 Turn each encoder by hand through a known angle, and check for missed counts with the motor running
- **Gate:** torque follows the command in both directions, within the limits

**30. Build the arm**
- 30.1 Build the base, post and motor mount, then check that the post is square
- 30.2 Mount the motor, hub and encoder 1
- 30.3 Fit the elbow bearings and shaft, and check that link 2 swings freely
- 30.4 Fit encoder 2 and its coupling, and check the alignment
- 30.5 Mount the board, brake resistor, emergency stop and clear box
- 30.6 Make and label every cable, then check each pin with a multimeter
- 30.7 Route the cables with strain relief, and turn the arm by hand through its full range
- 30.8 Use threadlocker, and mark the screws so a loose one shows
- 30.9 Clamp the base down and set up the guard
- 30.10 Check that the arm clears everything on the base
- **Gate:** the arm turns freely by hand, no cable pulls, and the emergency stop is in reach

**31. Measure the real arm**
- 31.1 Weigh each link with everything attached
- 31.2 Find each center of mass by balancing it
- 31.3 Find each inertia by timing small swings
- 31.4 Measure the friction of both joints from free swings that die out
- 31.5 Measure the dry friction at the elbow. In simulation, 3 mN·m was enough to stop every controller from settling within 2°
- 31.6 Put the measured values in a new parameter file, and keep the assumed ones
- 31.7 Let the real arm fall with the motor off, and compare its angles with the simulation
- 31.8 Adjust the model until it predicts a fall it was not fitted to
- 31.9 Retune all four controllers for the measured arm, and rerun the simulation tests
- **Gate:** the simulation predicts the real fall well enough to trust the new gains

**32. First moves**
- 32.1 Write a start checklist and a stop checklist
- 32.2 Run the controllers with the motor off, and check the torque they ask for
- 32.3 Hold link 1 still at low torque
- 32.4 Move link 1 slowly through small angles
- 32.5 Hold the arm upright by hand and let LQR balance it, at a low torque limit
- 32.6 Raise the limit in steps until it balances alone
- 32.7 Balance for 10 s, then 60 s, then 10 minutes, and watch the temperatures
- 32.8 Push link 2 gently with a soft stick
- 32.9 Try swing-up at low torque without the switch to balance
- 32.10 First full swing-up and balance with LQR
- 32.11 Repeat with PID and fuzzy
- 32.12 Try NMPC, on the chip or from a computer
- **Gate:** LQR swings up and balances 9 times out of 10

**33. Test all controllers on the real arm**
- 33.1 Write the test plan first: same tests, same limits and number of runs for each controller
- 33.2 Mix the order of the controllers, so a warm motor doesn't favor one
- 33.3 Swing-up from hanging, at least 20 runs each
- 33.4 Balance from a 5° start
- 33.5 The same push on link 2 every time, from a small pendulum or a dropped weight
- 33.6 Larger leans, up to 30°, to see if NMPC still recovers when the others fall
- 33.7 Unknown weights on the tip: 0.05, 0.1 and 0.2 kg
- 33.8 Extra delay, added in the code
- 33.9 Default gains against tuned gains
- 33.10 Battery against bench supply, and a low battery
- 33.11 A long run: at least 100 swing-ups, then check screws, bearings and cables
- 33.12 Optional: the learned controller, after training it again on the measured arm

**34. Compare with the simulation**
- 34.1 Run the simulation from the same starts with the measured values
- 34.2 Plot real and simulated angles and torque together
- 34.3 Compare success rates, times and peak torque for each controller
- 34.4 Check if the ranking is the same as in simulation
- 34.5 Find what causes the largest differences: friction, delay, flex or the motor
- 34.6 Repeat the tests that disagree
- 34.7 Save all raw logs, also from failed runs
- 34.8 List the changes for version 2 of the board and the arm

**35. Videos and photos**
- 35.1 Set up a fixed camera spot, a plain background and good light
- 35.2 Unboxing and all parts laid out
- 35.3 Time-lapse of soldering, with microscope close-ups
- 35.4 First power-up of the board
- 35.5 Scope screens: motor signals, current step, brake circuit
- 35.6 Machining and time-lapse of the full assembly
- 35.7 First motor spin and first hand-held balance
- 35.8 First successful swing-up, uncut, with sound
- 35.9 The best failures and what fixed them
- 35.10 Slow motion of the swing-up and the catch (240 fps)
- 35.11 Side by side: the real arm and the simulation from the same start
- 35.12 Side by side: all four controllers on the real arm
- 35.13 Push test and added weight test
- 35.14 Emergency stop demo
- 35.15 Live plot of the angles and torque next to the arm
- 35.16 Explainer, 2 to 3 minutes: what it is, how it works, what we learned
- 35.17 Build video, 5 to 10 minutes, from the first sketch to the first balance
- 35.18 Short vertical clips, 15 to 30 s each
- 35.19 New 15 second launch video with the real arm
- 35.20 Good photos: full arm, board, elbow, both of us with it
- 35.21 Back up all raw footage, and note the date and test for each clip

**36. Write it up and release version 2.0**
- 36.1 Write a build guide: parts, cost, assembly, wiring, mistakes to avoid
- 36.2 Write the safety and operating instructions
- 36.3 Add the hardware results to the report
- 36.4 Update the README, poster and slides
- 36.5 Publish the final board, CAD, firmware and logs in the repo
- 36.6 Update the portfolio page: real photos, videos and measured results
- 36.7 Check that nothing still says "simulation only" where it is no longer true
- 36.8 Tag `v2.0` on GitHub
- 36.9 Show it to people: a class, a club or a project fair
