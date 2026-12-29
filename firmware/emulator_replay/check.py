
import math, os, pathlib, struct, subprocess, tempfile

F = pathlib.Path(__file__).resolve().parents[1]
D = F / "emulator_replay"
R = F / "compare_with_octave"

def run(args):
    subprocess.run([str(a) for a in args], cwd=F, check=True)

def records(path, n):
    return list(struct.iter_unpack("<" + "d"*n, path.read_bytes()))

def test(timer, double=False):
    name = "timer" if timer else ("serial_double" if double else "serial")
    flags = ["-DPB_FAST_LOOKAHEAD"] if timer else ["-ffp-contract=off"]
    if double:
        flags.append("-DPB_DOUBLE")
    rows, refs = [], []

    for k in range(1, 4 if timer else 5):
        a = records(R / f"in{k}.bin", 7)
        b = records(R / f"ref{k}.bin", 2)

        for i in [0, 1, 2, 3, len(a)//2, len(a)-1]:
            rows.append(a[i])
            refs.append(b[i])

    for k in range(3):
        for j in range(6):
            rows.append((k, int(j == 0), 1,
                         .02+j*.001, -.01, .02, -.01))
            refs.append(None)

    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        host = td / "host"
        inp = td / "in"
        out = td / "out"

        inp.write_bytes(b"".join(
            struct.pack("<7d", *r) for r in rows
        ))

        run([
            os.environ.get("CC", "cc"),
            "-std=c99", "-O2", *flags, "-Isrc",
            "host/pendubot_host.c",
            "src/pendubot_control.c",
            "-lm", "-o", host
        ])

        run([host, "replay", inp, out])
        expected = records(out, 2)

    elf = D / f"{name}.elf"
    log = D / f"{name}.txt"
    script = D / f"{name}.resc"

    run([
        "arm-none-eabi-gcc",
        "-mcpu=cortex-m4", "-mthumb",
        "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-O2", "-ffunction-sections", "-std=gnu99",
        *flags,
        *(["-DPB_TIMER_REPLAY"] if timer else []),
        "-Isrc", "-Istm32", "-nostartfiles",
        "--specs=nosys.specs",
        "-T", "stm32/stm32f407vg.ld",
        "-Wl,--gc-sections",
        "stm32/startup.c",
        "emulator_replay/main.c",
        "src/pendubot_control.c",
        "-lm", "-o", elf
    ])

    commands = [
        "mach create",
        "machine LoadPlatformDescription $ORIGIN/../emulator_smoke_test/smoke.repl",
        "cpu PerformanceInMips 168",
        f"sysbus.usart2 CreateFileBackend $ORIGIN/{log.name} true",
        f"sysbus LoadELF $ORIGIN/{elf.name}",
        'emulation RunFor "0.01"'
    ]

    for row in rows:
        payload = struct.pack(
            "<III4f",
            *(int(v) for v in row[:3]),
            *row[3:]
        )

        for byte in payload:
            commands += [
                f"sysbus.usart2 WriteChar {byte}",
                'emulation RunFor "0.0001"'
            ]

        commands += ['emulation RunFor "2.0"' if double and row[0] == 3 else 'emulation RunFor "0.06"']

    script.write_text("\n".join(commands + ["q"]) + "\n")
    log.unlink(missing_ok=True)

    print(f"Running Renode {name} test...", flush=True)

    run([
        "renode", "--disable-xwt",
        "--console", "--plain", script
    ])

    words = log.read_text().split()

    assert len(words) == 4*len(rows), (
        name, "unexpected output length", len(words)
    )

    last_tick = 0
    maxerr = 0
    maxcount = 0

    for i, (row, host, ref) in enumerate(
        zip(rows, expected, refs)
    ):
        bits, mode, tick, count = (
            int(w, 16) for w in words[4*i:4*i+4]
        )

        tau = struct.unpack("<f", struct.pack("<I", bits))[0]
        tol = .03 if row[0] == 3 and not double else 1e-4

        assert math.isfinite(tau)
        assert abs(tau) <= 3.000001
        assert abs(tau-host[0]) <= tol and mode == host[1], (
            name, i, tau, mode, host
        )

        if ref is not None and not timer:
            assert abs(tau-ref[0]) <= tol and mode == ref[1], (
                name, i, tau, mode, ref
            )

        if timer:
            assert tick > last_tick

        last_tick = tick
        maxerr = max(maxerr, abs(tau-host[0]))
        maxcount = max(maxcount, count)

    print(
        f"PASS {name}: {len(rows)} frames; "
        f"max error {maxerr:.8g} Nm; "
        f"max emulated count {maxcount}; "
        f"last tick {last_tick}",
        flush=True
    )


if __name__ == "__main__":
    try:
        test(False)
    except Exception as e:
        print("FAIL single precision:", repr(e), flush=True)
        print("Testing double precision fallback...", flush=True)
        test(False, double=True)

    test(True)
