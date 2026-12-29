"""Stress colors for shot 5: writes stress.npz, von Mises stress [MPa] on the surface of link 1.

    pip install cadquery gmsh scikit-fem meshio scipy matplotlib
    python make_stress.py        # uses cad/link_fea.py with the loads in results/link_loads.csv, solid-bar masses

The mesh is the 0.5 mm one from section 11.2. Points are in mm in the pose of parts.npz.
"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import link_fea
link_fea.read_loads(); m, _, out = link_fea.solve(float(sys.argv[1]) if len(sys.argv) > 1 else 0.5); vm = out["solid bar"]["vm"]
node = np.zeros(m.p.shape[1]); cnt = np.zeros_like(node)
for i in range(4): np.add.at(node, m.t[i], vm); np.add.at(cnt, m.t[i], 1)
node /= cnt; f = m.facets[:, m.boundary_facets()].T; used, t = np.unique(f, return_inverse=True); t = t.reshape(f.shape)
x, y, z = m.p[:, used]                                 # CAD part frame: +y down the drawing, front face at z = -T
v = np.stack([x, z, -y], 1); print("bounds", v.min(0), v.max(0), "peak", out["solid bar"]["peak"], "shown", node[used].max())
a, b, c = (v[t[:, i]] for i in range(3)); n = np.cross(b-a, c-a); mid = (a+b+c)/3; own = m.p[:, m.t[:, m.f2t[0, m.boundary_facets()]]].mean(1).T
own = np.stack([own[:, 0], own[:, 2], -own[:, 1]], 1); flip = np.einsum("ij,ij->i", n, mid-own) < 0; t[flip] = t[flip][:, ::-1]
np.savez_compressed(os.path.join(HERE, "stress.npz"), v=v.astype(np.float32), t=t.astype(np.int32), s=node[used].astype(np.float32), peak=out["solid bar"]["peak"])
