
import pathlib, subprocess, tempfile, struct, math, os

F = pathlib.Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory() as d:
    d = pathlib.Path(d)

    for label, flags in [
        ("reuse", []),
        ("one_iter", ["-DPB_NMPC_ONE_ITER"])
    ]:
        exe = d / label
        out = d / "out.bin"

        subprocess.run([
            os.environ.get("CC", "cc"),
            "-std=c99", "-O2",
            "-DPB_FAST_LOOKAHEAD",
            "-DPB_NMPC_REUSE_PREFIX",
            *flags, "-Isrc",
            "host/pendubot_host.c",
            "src/pendubot_control.c",
            "-lm", "-o", str(exe)
        ], cwd=F, check=True)

        subprocess.run([
            str(exe), "sim", "3", "5",
            "0", "0", "0", "0",
            str(out), "1", "1.1", ".05"
        ], check=True)

        rows = list(struct.iter_unpack("<7d", out.read_bytes()))
        assert len(rows) == 5001

        outside = [
            r[0] for r in rows
            if r[0] >= 1.1 and
            max(abs(math.remainder(a, 2*math.pi))
                for a in r[1:3]) > math.radians(2)
        ]

        recovery = max(0, max(outside, default=1.099)+.001-1.1)
        peak = max(abs(r[5]) for r in rows)

        assert all(math.isfinite(v) for r in rows for v in r)
        assert peak <= 3.000001
        assert recovery <= 3.4
        assert rows[-1][6] == 1

        print(f"PASS {label}: recovery {recovery:.3f} s, peak {peak:.6f} Nm")
