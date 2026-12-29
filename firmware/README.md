# Controller in C: UNFINISHED DRAFT

A starting point for sections 9.1 and 9.2 of [HANDOFF.md](../HANDOFF.md), stopped on 2026-12-27. The controllers are written. The MATLAB check, the emulator comparison and the board firmware are not. Simulation only: nothing here has run on real hardware.

## What is here

| Path | What it is |
|---|---|
| `src/pendubot_control.c`, `.h` | Swing-up, switching, LQR, PID, fuzzy and NMPC, translated from `matlab/hybrid_controller.m` and the functions it calls. Same state and sign convention. |
| `src/pendubot_gains.h` | Gains and constants. Generated, do not edit. **This copy came from Octave, not MATLAB.** |
| `matlab/export_gains.m` | Writes `pendubot_gains.h` from `params.m` and `controller_params.m` |
| `host/pendubot_host.c` | Runs the C code on a computer: `replay` for recorded states, `sim` for a closed loop |
| `compare_with_octave/` | The random-state comparison below |
| `stm32/` | Register addresses, startup code and linker file for the STM32F407VG. No drivers and no main program yet. |
| `emulator_smoke_test/` | A small program that calls the controller 12 times on an emulated chip |

The code uses `float`, because the chip has single-precision hardware. Building with `-DPB_DOUBLE` uses `double`, which separates translation mistakes from rounding.

## What was checked

All reference values came from the project's `.m` files run in **Octave**. None of this has been run in MATLAB.

**Random states**, one controller step each. The chosen mode was the same every time.

| Controller | States | Largest torque difference, `double` | Largest, `float` |
|---|---|---|---|
| LQR | 1000 | 5.8e-15 N·m | 4.8e-06 N·m |
| PID | 1000 | 3.6e-15 N·m | 6.4e-06 N·m |
| Fuzzy | 1000 | 4.4e-15 N·m | 4.3e-06 N·m |
| NMPC | 240 | 1.6e-11 N·m | 0.017 N·m |

NMPC differs more in `float`. Its optimizer works from small differences between simulations, so rounding probably shifts the plan. It needs its own, looser limit.

**Swing-up from hanging**, the `float` C controller with a `double` plant in C, 10 s. Time until both links stay within 2 deg:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| C code | 2.28 s | 5.39 s | 1.32 s | 1.99 s |
| MATLAB, from the main README | 2.28 s | 5.39 s | 1.32 s | 2.01 s |

**Emulator:** Renode 1.16.1 runs the code on a Cortex-M4 with STM32F407 memory addresses and prints over an emulated serial port. The torques were not compared with a reference.

## What was not done

- `export_gains.m` and the comparison have not been run in MATLAB
- Controller memory over a recorded run was not compared step by step
- No recorded states sent to the emulated chip, and no 1 kHz timer
- No encoder, speed estimate, motor, emergency stop or serial command code

## The speed problem

At 168 MHz the chip has 168,000 clock cycles per 1 ms control step. The emulator counted about this many instructions:

| Work | Instructions | Available |
|---|---|---|
| Normal step, balance or swing-up | 500 to 1,500 | 168,000 |
| Look-ahead before switching to balance (`can_balance`) | 275,000 (LQR), 279,000 (PID), 384,000 (fuzzy) | 168,000 |
| One NMPC solve | 4.9 million | 1.68 million, one solve per 10 ms |

These are instruction counts from a few example states, not timing. A real chip usually needs at least one cycle per instruction, so **the look-ahead and NMPC do not fit as written.**

Ideas, none tried:
- **Look-ahead:** use a larger prediction step than 2 ms, or spread the work over several control steps. Then repeat the random-start test, because it changes when the arm switches.
- **NMPC:** fewer torque blocks, fewer optimizer steps or a larger prediction step. Or keep NMPC off the chip and say why.

## Run it

Gains, in MATLAB from `firmware/matlab`:
```matlab
export_gains
```

C code on a computer, from `firmware/`. This needs a C compiler. On a Mac, `clang` from Apple's Command Line Tools should work in place of `gcc`, but only `gcc` on Linux was tried.
```bash
gcc -std=c99 -O2 -Isrc host/pendubot_host.c src/pendubot_control.c -lm -o host/pendubot_float
gcc -std=c99 -O2 -DPB_DOUBLE -Isrc host/pendubot_host.c src/pendubot_control.c -lm -o host/pendubot_double
```
Then, from `firmware/compare_with_octave`, run `make_reference.m` (about 90 s in Octave) and `python3 compare.py`, which needs NumPy.

Emulator, from `firmware/`, with the Arm GNU toolchain and Renode installed. Linker notes about `_close_r` and similar are harmless.
```bash
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2 -ffunction-sections \
  -std=gnu99 -Isrc -Istm32 -nostartfiles --specs=nosys.specs -T stm32/stm32f407vg.ld -Wl,--gc-sections \
  stm32/startup.c emulator_smoke_test/main.c src/pendubot_control.c -lm -o emulator_smoke_test/smoke.elf
renode --disable-xwt --console --plain emulator_smoke_test/smoke.resc
```
It writes `out.txt`: 12 pairs of lines, the instruction count and the torque, both in hex.

## Next steps

1. Run `export_gains` in MATLAB and check that the numbers match the Octave copy.
2. Write a MATLAB script that repeats the comparison. It can call the compiled program with `system()`, so `mex` and full Xcode are not needed.
3. Decide what to do about the speed problem.
4. Send the recorded states to the emulated chip over serial, step on a 1 kHz timer, and compare the torques.

Match the pin map and motor driver to the board in section 10 before writing any drivers. The board plan is an STM32F407VGT6.


## Section 9 validation update

- MATLAB gains regenerated and all eight host comparison tests passed on Mac.
- All four C controllers passed nominal swing-up validation.
- All 240 randomized look-ahead simulations passed.
- Prefix reuse produced bit-identical results on 240 NMPC
  reference states and the nominal closed-loop trajectory.
- Reduced NMPC iterations from three to one.
- One-iteration NMPC passed 20/20 randomized starts.

| NMPC metric | Three iterations | One iteration |
|---|---:|---:|
| Nominal settling (s) | 2.003 | 2.027 |
| Median random settling (s) | 2.251 | 2.195 |
| Worst random settling (s) | 4.432 | 4.640 |
| Mean RMS torque (Nm) | 0.738672 | 0.706695 |

Renode NMPC capture instruction-equivalent counts:

| Build | Count |
|---|---:|
| Original | 5171523 |
| Fast look-ahead | 4951296 |
| Prefix reuse | 3836511 |
| One iteration | 1453662 |

Total reduction: approximately 71.9%.

Optional optimizations are controlled by PB_FAST_LOOKAHEAD,
PB_MEDIUM_LOOKAHEAD, PB_NMPC_REUSE_PREFIX and PB_NMPC_ONE_ITER.
Default controller behavior remains unchanged. The optimized
look-ahead variants change the effective predicted PID integration rate.

Run final validation:

    python3 host/check_push.py
    python3 emulator_replay/check.py

UART replay uses 28-byte little-endian input frames and four
hexadecimal output words: torque, mode, timer tick and DWT count.
The timer variant uses a 1 kHz SysTick interrupt to process
available recorded frames. NMPC is excluded from synchronous
timer execution due to computational cost.

Limitations: emulator counts are not measured hardware cycles.
This is a recorded-state smoke test, not continuous closed-loop
hardware control. Physical timing, motor and encoder validation
remain outstanding. Linux NMPC reference error exceeded the
provisional 0.03 Nm tolerance; the threshold has not been relaxed.
UART and timer replay passed local Renode validation on macOS.
Serial: 42/42 frames, maximum torque error 0.021939516 Nm.
Timer: 36/36 frames, maximum torque error 8.3446503e-7 Nm.
Maximum timer emulated count: 80472.
Single-precision serial validation passed with -ffp-contract=off.
No tolerance increase or double-precision fallback was required.
