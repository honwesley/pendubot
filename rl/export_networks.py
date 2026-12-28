"""Write each trained network to rl/networks/<name>.csv for MATLAB, one number per line."""
from pathlib import Path

import numpy as np

here = Path(__file__).resolve().parent
(here / "networks").mkdir(exist_ok=True)
for f in sorted((here / "runs").glob("*/policy.npz")):
    n = np.load(f)
    v = np.concatenate([n[k].ravel() for i in (1, 2, 3) for k in (f"W{i}", f"b{i}")])
    out = here / "networks" / f"{f.parent.name}.csv"
    np.savetxt(out, v, fmt="%.9g")
    print(out.name, v.size, "numbers")
