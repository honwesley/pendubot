# Pendubot simulation handoff

## Outline

**1. Set up**
- 1.1 Clone and check toolboxes
- 1.2 Learn the convention
- 1.3 Rerun existing tests

**2. Real parameters**
- 2.1 CAD values
- 2.2 Motor and friction
- 2.3 Retest

**3. Swing-up and balance**
- 3.1 Run the MATLAB version
- 3.2 Build it in Simulink
- 3.3 Tune the switching

**4. LQR**
- 4.1 Check the linear model
- 4.2 Choose Q and R
- 4.3 Balance and disturbance tests

**5. Other controllers**
- 5.1 PID
- 5.2 Fuzzy
- 5.3 NMPC

**6. Compare**
- 6.1 Same tests for all four
- 6.2 Metrics
- 6.3 Added-mass sweep

**7. Publish**
- 7.1 Animation and video
- 7.2 README results

**Ask Wesley** only for CAD access, the motor model, and anything that changes the convention.

## Where things stand

| Part | Status |
|---|---|
| Parameters, dynamics, energy, validation | Done, passed in Wesley's MATLAB R2026b |
| Simulink plant | Done, passed in Wesley's Simulink |
| Swing-up, switching and LQR functions in `matlab/` | Written, tested in Octave only |
| Controller block in Simulink | Not started, recipe in 3.2 |
| PID, fuzzy, NMPC, metrics, video | Not started |

Every number below marked **reference** came from Octave with placeholder masses. Use them to check your work. Do not publish them, and expect them to change once CAD values go in.

---

## 1. Set up

### 1.1 Clone and check toolboxes
```bash
git clone https://github.com/honwesley/pendubot.git
cd pendubot
```
In MATLAB run `ver`. You need Simulink now, Control System Toolbox for section 3 on, Fuzzy Logic Toolbox for 5.2, and Model Predictive Control plus Optimization Toolbox for 5.3. The model was saved in R2026b, so an older release may not open it. In that case run `build_plant_model(true)`, which rebuilds it from code and replaces any hand edits.

After each finished step:
```bash
git pull
git add .
git commit -m "Say what you did"
git push
```
You need collaborator access to push. Ask Wesley if it is refused.

### 1.2 Learn the convention
- `q1`: link 1 angle from vertically **up**. `q2`: link 2 angle **relative** to link 1.
- Positive rotates from up toward +x (clockwise).
- `x = [q1; q2; q1dot; q2dot]`. Upright is all zeros, hanging is `q1 = pi`.
- Motor torque `tau` acts on joint 1 only.
- Use SI units and radians in code. Use degrees only in plots.
- Put the convention at the top of every new file. Ignore the angles in portfolio Figure 2, which use a different convention.

Equations are in `docs/derivation.md`. Check them by hand where you want to.

### 1.3 Rerun existing tests
```matlab
cd matlab
validate_plant            % 6 PASS lines
cd ../simulink
init_pendubot             % always run this before opening the model by hand
test_simulink_plant       % 3 PASS lines
```
**Done when:** all nine lines say PASS on your computer.

---

## 2. Real parameters

### 2.1 CAD values
Replace the six `TODO CAD` lines in `matlab/params.m`:

| Value | Meaning | Unit |
|---|---|---|
| `m1`, `m2` | Mass of everything that moves with that link | kg |
| `r1` | Motor shaft to link 1 center of mass | m |
| `r2` | Elbow pin to link 2 center of mass | m |
| `I1`, `I2` | Inertia about that link's **own center of mass**, about the axis parallel to the joints | kg·m² |

- Assign the material (6061-T6) in CAD first.
- Link 1 includes encoder 2, its mount, the coupling and the elbow hardware fixed to it.
- CAD often reports inertia about the part origin. Pick the one at the center of mass. CAD in g·mm² needs a factor of 1e-9 to get kg·m².
- `l1` must be the shaft-to-pin distance, not the overall bar length. It is set to 11 in now, so check it. `l2` does not affect the motion, only drawings and the tip-mass test in 6.3.
- Change `p.massSource` to say where the values came from and the date.

**Sanity check:** a plain bar gives 0.243 kg, 0.140 m and 0.00158 kg·m² per link. Real values should be the same order of magnitude.

### 2.2 Motor and friction
- `p.tauMax = 3` is an assumption. Replace it from the motor datasheet and note whether it is peak or continuous torque.
- `p.b1 = 0.002` and `p.b2 = 0` are assumptions. Leave them until there is hardware to measure.

### 2.3 Retest
Rerun everything in 1.3. **Done when:** it all passes and the printed mass source is no longer PLACEHOLDER. Until then you can keep going with placeholders, but do not publish results.

---

## 3. Swing-up and balance

### 3.1 Run the MATLAB version
```matlab
cd matlab
check_swingup
```
- `swingup_control.m` picks a link 1 acceleration that pushes the energy toward its upright value, then computes the torque for it.
- `controller_params.m` holds every gain. The LQR gain is recomputed from `params.m`.
- `hybrid_controller.m` switches between the two using `V = z'*P*z`, a measure of distance from upright. It starts balancing below `Vcatch = 40` and gives up above `Vlose = 120`.

**Reference:** from hanging, both links stay within 2 deg from about 3.8 s, with 13 mode switches and torque hitting the 3 N·m limit.

### 3.2 Build it in Simulink
1. Save a copy of `pendubot_plant.slx` as `pendubot_closed_loop.slx` in `simulink/`. Keep the original for the plant test.
2. Add this line at the end of `init_pendubot.m`: `c = controller_params(p);`
3. Save this as `simulink/sfun_pendubot_controller.m`. It follows the two existing `sfun_` files but **has not been run in Simulink yet**:

```matlab
function sfun_pendubot_controller(block)
% Input x. Output [tau; mode]. Parameters p, c. Convention: see params.m.
setup(block);
end

function setup(block)
block.NumDialogPrms     = 2;
block.DialogPrmsTunable = {'Nontunable', 'Nontunable'};
block.NumInputPorts     = 1;
block.NumOutputPorts    = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions        = 4;
block.InputPort(1).DatatypeID        = 0;
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).SamplingMode      = 'Sample';
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 2;
block.OutputPort(1).DatatypeID       = 0;
block.OutputPort(1).Complexity       = 'Real';
block.OutputPort(1).SamplingMode     = 'Sample';
block.SampleTimes = [block.DialogPrm(1).Data.Ts 0];    % runs at 1 kHz
block.RegBlockMethod('PostPropagationSetup', @memory);
block.RegBlockMethod('InitializeConditions', @start);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function memory(block)
block.NumDworks = 1;
block.Dwork(1).Name            = 'mode';
block.Dwork(1).Dimensions      = 1;
block.Dwork(1).DatatypeID      = 0;
block.Dwork(1).Complexity      = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function start(block)
block.Dwork(1).Data = 0;                               % start in swing-up
end

function outputs(block)
[tau, mode] = hybrid_controller(block.InputPort(1).Data, block.Dwork(1).Data, ...
    block.DialogPrm(1).Data, block.DialogPrm(2).Data);
block.OutputPort(1).Data = [tau; mode];
end

function update(block)
block.Dwork(1).Data = block.OutputPort(1).Data(2);
end
```

4. In the new model, delete `tau_cmd`. Add a **Level-2 MATLAB S-Function** block with name `sfun_pendubot_controller` and parameters `p, c`.
5. Wire Plant output `x` to the controller, and the controller to a 2-output Demux. Send output 1 to `Torque limit`. Send output 2 to a new scope input and a To Workspace block called `mode_log`, format Timeseries.
6. Run it:
```matlab
init_pendubot
x0 = p.x0_hang;
out = sim('pendubot_closed_loop', 'StopTime', '8');
```

**Done when:** Simulink reaches and holds upright, with timing close to `check_swingup`. Swing-up is very sensitive, so small differences are normal.

### 3.3 Tune the switching
The controller sometimes catches too early, fails and tries again. That is why there are 13 switches. For example, a 26 deg start on link 1 has `V = 39`, just under `Vcatch`, but balancing cannot recover from it. In `controller_params.m`, try different `Vcatch` values from many starts, not just one.

**Reference**, 14 random starts near hanging, 8 s each:

| `Vcatch` | Balanced by 8 s | Total switches | Median time to stay within 2 deg |
|---|---|---|---|
| 10 | 14 of 14 | 32 | 4.35 s |
| 20 | 11 of 14 | 100 | 4.27 s |
| 40 (current) | 14 of 14 | 142 | 2.06 s |

Lower values switch less but take longer. With only 14 starts these are rough, so rerun with more. Tune this again after the CAD values go in.

---

## 4. LQR

### 4.1 Check the linear model
```matlab
p = params();
[A, B] = pendubot_linearize(p);
rank(ctrb(A, B))          % must be 4
eig(A)                    % two positive values: unstable upright
```
**Reference:** rank 4, and `A` matches a numerical derivative of `pendubot_dynamics` to about 3e-10. Open-loop eigenvalues are 13.53, 5.06, -5.09 and -13.68.

### 4.2 Choose Q and R
Current values are `Q = diag([10 40 1 1])` and `R = 2`, from the portfolio demo.

**Reference:** `K = [-29.311 -25.212 -6.466 -3.422]`, with `tau = -K*x`. Closed-loop eigenvalues are -172.8, -6.03 ± 0.22i and -3.85.

Raise an angle weight for tighter angles, or raise `R` for less torque. Record what you tried and why you kept the final choice.

### 4.3 Balance and disturbance tests
1. **Balance:** set `x0 = p.x0_balance` (5 deg on link 1) and run 5 s.
2. **Impulse:** set `x0 = p.x0_upright`. Replace the `Disturbance` constant with `[0; d2]`, where `d2` is 0.05 N·m from 1.0 s to 1.1 s. Two Step blocks subtracted make this pulse, and a Mux adds the zero for joint 1.
3. **Limit:** increase the starting angle until it fails.

**Reference for LQR:** the 5 deg test settles within 2 deg in 0.87 s with 2.56 N·m peak torque. The pulse peaks at 7.0 deg on link 1 and 10.2 deg on link 2. Balancing alone, with switching turned off, recovers from 25 deg on link 1 and fails from 26 deg.

**Done when:** you have plots of both tests in `results/`.

---

## 5. Other controllers

Give every controller the same input `z` (angles wrapped to ±pi) and the same torque limit. Add `c.kind = 'lqr'` to `controller_params.m`, then switch on it where `hybrid_controller.m` computes `tau = -c.K*z`. Swing-up and capture stay the same for all four.

### 5.1 PID
A PID on link 1 alone cannot hold up link 2. Use two loops added into one torque: one on link 1's angle, one on link 2's **absolute** angle.
```matlab
a1 = z(1);  a2 = z(1) + z(2);  w1 = z(3);  w2 = z(3) + z(4);
I  = max(-0.5, min(0.5, I + a1*p.Ts));     % integral with anti-windup clamp
tau = -(-3.2789*a1 - 2.58753*w1 - 25.21231*a2 - 3.42211*w2 - 2.0*I);
```
The gains are from the portfolio demo. `I` needs its own memory, like `mode` in 3.2: add a second Dwork, and reset it to 0 whenever balancing starts.

**Reference:** the 5 deg test settles in 2.53 s. It is slower than LQR because the integral term decays slowly.

### 5.2 Fuzzy
Start with two inputs built from the state, five labels each (NB, NS, ZE, PS, PB) and 25 rules:
```matlab
e  = -(c.K(1)*z(1) + c.K(2)*z(2))/30;      % combined angle error, limited to +-1
de = -(c.K(3)*z(3) + c.K(4)*z(4))/30;      % combined rate error, limited to +-1
```
Build it with `mamfis`, `addMF` and `addRule`, evaluate with `evalfis`, and multiply the output by 30.

**Important:** do not copy the portfolio demo's fuzzy controller. With its evenly spaced triangles, product rule and evenly spaced outputs, the math reduces to exactly the LQR law near upright. In the tests here it gave the same numbers as LQR, so the comparison would mean nothing. Make it truly different, for example with narrower sets near zero, or outputs that grow faster than linearly.

`evalfis` is slow at 1 kHz. If runs take too long, precompute a 2-D lookup table with `interp2`, and say so in the results.

### 5.3 NMPC
Use `nlmpc(4, 4, 1)` from Model Predictive Control Toolbox. These are starting values, **not tested**:

| Setting | Start with |
|---|---|
| Sample time | 0.02 s (hold torque between solves) |
| Prediction horizon | 25 steps (0.5 s) |
| Control horizon | 5 |
| Torque limits | ± `p.tauMax` |
| Stage cost | same `Q` and `R` as LQR |
| Terminal cost | `z'*P*z`, with `P` from `controller_params` |

- The state function is `pendubot_dynamics(x, u, p)`. Pass `p` as a model parameter, or wrap it in a function handle.
- The terminal cost needs `Optimization.CustomCostFcn` with `Optimization.ReplaceStandardCost = true`.
- Run `validateFcns` before the first simulation.
- Start each solve from the previous solution.
- Get the 5 deg balance test working in a plain MATLAB loop before moving to Simulink.
- Log solve time and exit flag at every step. If a solve fails, use the LQR torque and count it.

**Done when:** all three pass the 5 deg test and the pulse test.

---

## 6. Compare

### 6.1 Same tests for all four
Write one script, `run_experiments.m`, that loops over controllers and tests:

| Test | Start | Disturbance | Length |
|---|---|---|---|
| Balance | 5 deg on link 1 | none | 5 s |
| Pulse | upright | 0.05 N·m on joint 2, 1.0 to 1.1 s | 5 s |
| Swing-up | hanging | none | 10 s |

Save each run to a `.mat` file in `results/` so plots can be redone without rerunning.

### 6.2 Metrics
The 2 deg band is a choice. Keep it the same for everyone and state it.

| Metric | Definition |
|---|---|
| Settling time | Last time either angle is outside ±2 deg |
| Overshoot | Largest swing past upright, opposite the starting side |
| Steady-state error | Mean absolute angle over the last 1 s |
| Peak deflection | Largest absolute angle after the pulse starts |
| Recovery time | From pulse end until both angles stay within ±2 deg |
| Peak and RMS torque | Of the limited torque, over the full run |
| Compute cost | Median and worst time per controller call, from `tic`/`toc` |

If a run never settles, write "did not settle". Never leave out failed runs. Compute times are from a laptop, not the motor board, so label them that way.

**Reference check for your metrics code** (LQR, PID):

| | LQR | PID |
|---|---|---|
| 5 deg settling time | 0.87 s | 2.53 s |
| 5 deg peak, link 1 / link 2 | 10.4 / 12.6 deg | 10.7 / 12.7 deg |
| 5 deg peak torque | 2.56 N·m | 2.49 N·m |
| Pulse peak, link 1 / link 2 | 7.0 / 10.2 deg | 7.7 / 10.4 deg |
| Pulse recovery time | 0.75 s | 2.04 s |

### 6.3 Added-mass sweep
Put a mass `m` at the tip of link 2, but keep the controller designed for the original `p`:
```matlab
pt = p;                              % true plant; controller keeps p
pt.a = p.a + m*p.l1^2;
pt.d = p.d + m*p.l2^2;
pt.h = p.h + m*p.l1*p.l2;
pt.p = p.p + m*p.l1*p.g;
pt.s = p.s + m*p.l2*p.g;
```
In the Simulink model, change the `Dynamics` and `Energy` block parameter from `p` to `pt`. Set `pt = p` in `init_pendubot.m` for normal runs.

Sweep 0, 0.025, 0.05, 0.1 and 0.2 kg, then go up until each controller fails. **Reference:** LQR and PID both still pass the 5 deg test at 0.2 kg. Test swing-up too, since its energy target will be wrong.

**Done when:** you have one results table and one plot per test comparing all four.

---

## 7. Publish

### 7.1 Animation and video
Start with 2D. This uses the logged state and records a 30 fps video:
```matlab
t = out.x_log.Time;  X = squeeze(out.x_log.Data);
if size(X,2) ~= 4, X = X.'; end
v = VideoWriter(fullfile('..','results','pendubot'), 'MPEG-4');
v.FrameRate = 30;  open(v);
fig = figure('Color', 'w');
for tk = 0:1/30:t(end)
    x  = interp1(t, X, tk);
    e  = p.l1*[sin(x(1)), cos(x(1))];              % elbow
    e2 = e + p.l2*[sin(x(1)+x(2)), cos(x(1)+x(2))]; % tip
    plot([0 e(1) e2(1)], [0 e(2) e2(2)], '-o', 'LineWidth', 5);
    axis equal; axis([-0.6 0.6 -0.6 0.6]); title(sprintf('t = %.2f s', tk));
    drawnow; writeVideo(v, getframe(fig));
end
close(v);
```
Then add angle and torque plots beside the arm with a moving time marker. Make one video per controller, with swing-up, balance and the pulse. If a file is over 100 MB, GitHub refuses it, so shorten or compress it.

### 7.2 README results
Add how to run it, the block diagram, one comparison plot, the video, and the results table. Use only numbers from your own MATLAB runs with CAD masses. State the torque limit, the 2 deg band, and which values are still assumptions.

**Done when:** someone new can clone the repo and reproduce the table from the README.

---

## If something breaks

| Problem | Fix |
|---|---|
| `Undefined 'p'` or `'x0'` in Simulink | Run `init_pendubot` |
| Model won't open | `build_plant_model(true)` |
| `lqr` not found | Install Control System Toolbox |
| Arm falls right away | Check the sign: `tau = -K*z`, not `+K*z` |
| Arm spins near upright | Wrap the angles before using `K` |
| Results differ on long falls | Normal, the free motion is very sensitive |
