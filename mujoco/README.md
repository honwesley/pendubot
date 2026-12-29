# MuJoCo simulation

The same arm as in `matlab/`, built in MuJoCo, with the project's four controllers running in it. Simulation only. The masses, friction and 3 N·m torque limit are assumed, as in `matlab/params.m`.

Run every command from the repo folder, not from `mujoco/`.

## Set up once

You need Python 3 and a C compiler. On a Mac, `xcode-select --install` gives you the compiler.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install mujoco numpy pillow imageio imageio-ffmpeg
gcc -O2 -shared -fPIC -DPB_DOUBLE -Ifirmware/src firmware/src/pendubot_control.c -lm -o mujoco/libpendubot.so
```

The last line builds the C controllers. Run it again whenever `firmware/src/` changes. Git ignores the built file, because it only works on the kind of computer that built it. In a new terminal, run the `source` line again. These commands are for Mac and Linux. Windows has not been tried.

## Run the checks

```bash
python mujoco/check_plant.py          # accelerations and a 2 s fall against MATLAB
python mujoco/check_lqr.py            # LQR balance from 5 deg
python mujoco/run_controllers.py      # swing-up with all four controllers
python mujoco/check_disturbance.py    # push on link 2 with all four controllers
```

Each one prints PASS or FAIL and exits with an error if anything fails. Only the last two need the C library.

To look at the arm, run `python mujoco/view_model.py`. On a Mac, use `mjpython` instead of `python`.

## Record the video

```bash
python mujoco/record_video.py
```

This saves [`results/mujoco_swingup.mp4`](../results/mujoco_swingup.mp4): all four controllers swing up, balance and take a push on link 2, in real time. It first checks the swing-up times against MATLAB and saves nothing if they don't match. It needs the C library. On Linux without a screen, put `MUJOCO_GL=egl` in front of the command.

The video is a simulation with assumed masses, friction and torque limit, and the controllers are the C code in `firmware/`.

## Update the MATLAB numbers

After changing `params.m` or `controller_params.m`, run this in MATLAB from the `matlab` folder:

```matlab
export_mujoco_reference
```

It rewrites the three files in `reference/`: `accelerations.csv`, `free_fall.csv` and `lqr_gain.csv`. The masses, friction and torque limit in `pendubot.xml`, the gains in `firmware/src/pendubot_gains.h` and the expected times in the Python scripts do not update by themselves.

The controllers come from the C code in `firmware/`. Build the library and run the checks again whenever that code or its gains change.
