"""Section 11.2. Finite element stress check of the CAD link (linear elastic, 3D, quadratic tetrahedra).

    pip install cadquery gmsh scikit-fem meshio scipy matplotlib
    python link_fea.py          # reads ../results/link_loads.csv, writes link_fea.csv and link_fea.png there

Loads are the largest values found by matlab/link_loads.m, all applied at once and constant along
the link, so this is on the safe side. Each end load is spread over the four screw holes and the
center hole, where the hub and elbow housing really hold the link. The two ends balance, so no
artificial clamp is needed. Material: 6061-T6, E = 69 GPa, nu = 0.33 (handbook), yield 240 MPa minimum.
"""
import csv, os, sys, tempfile
import numpy as np, gmsh, meshio
import skfem as fem
from skfem.helpers import ddot, trace, sym_grad, eye
from scipy.sparse.linalg import splu
try: from pypardiso import spsolve as fast          # optional, much faster (Intel only)
except Exception: fast = None

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "..", "results")
E, NU, SY = 69e3, 0.33, 240.0                       # MPa
LCC, W, T, PILOT, M4, BC = 279.4, 50.8, 6.35, 24.0, 4.5, 36.0
#          N      N*mm in plane, out of plane, twist
CASES = {"solid bar": None, "CAD estimate": None}
def read_loads():
    f = os.path.join(RES, "link_loads.csv")
    for r in csv.DictReader(open(f)):
        CASES[r["masses"]] = [float(r["axial_N"]), 1e3*float(r["in_plane_Nm"]), 1e3*float(r["out_of_plane_Nm"]), 1e3*float(r["twist_Nm"])]

def mesh(hole):
    """hole = element size at the holes [mm]"""
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(os.path.join(HERE, "step", "parts", "link.step")); gmsh.model.occ.synchronize()
    curves = [c for d, c in gmsh.model.getEntities(1) if gmsh.model.getType(1, c) == "Circle"
              and max(np.subtract(gmsh.model.getBoundingBox(1, c)[3:], gmsh.model.getBoundingBox(1, c)[:3])) < 26]
    fld = gmsh.model.mesh.field
    d = fld.add("Distance"); fld.setNumbers(d, "CurvesList", curves); fld.setNumber(d, "Sampling", 60)
    th = fld.add("Threshold")
    for k, v in (("InField", d), ("SizeMin", hole), ("SizeMax", 5), ("DistMin", 0.4), ("DistMax", 7)): fld.setNumber(th, k, v)
    fld.setAsBackgroundMesh(th)
    for o in ("MeshSizeExtendFromBoundary", "MeshSizeFromPoints", "MeshSizeFromCurvature"): gmsh.option.setNumber("Mesh."+o, 0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10); gmsh.model.mesh.generate(3)
    v = gmsh.model.getEntities(3); gmsh.model.addPhysicalGroup(3, [x[1] for x in v])
    f = os.path.join(tempfile.mkdtemp(), "m.msh"); gmsh.option.setNumber("Mesh.MshFileVersion", 2.2); gmsh.write(f); gmsh.finalize()
    m = meshio.read(f); t = m.get_cells_type("tetra"); used, inv = np.unique(t, return_inverse=True)
    return fem.MeshTet(m.points[used].T, inv.reshape(t.shape).T)

def solve(hole):
    m = mesh(hole)
    ib = fem.Basis(m, fem.ElementVector(fem.ElementTetP2()), intorder=2)
    lam, mu = E*NU/((1+NU)*(1-2*NU)), E/(2*(1+NU))
    K = fem.BilinearForm(lambda u, v, w: ddot(lam*eye(trace(sym_grad(u)), 3) + 2*mu*sym_grad(u), sym_grad(v))).assemble(ib)
    fc = m.boundary_facets(); mid = m.p[:, m.facets[:, fc]].mean(axis=1)
    F = []
    for y0 in (0.0, -LCC):                                # shoulder end, elbow end
        near = np.hypot(mid[0], mid[1]-y0) < PILOT/2+0.05
        for a in (45, 135, 225, 315):
            cx, cy = BC/2*np.cos(np.radians(a)), y0+BC/2*np.sin(np.radians(a))
            near |= np.hypot(mid[0]-cx, mid[1]-cy) < 4.6
        nrm_ok = (np.abs(mid[2]) > 1e-3) & (np.abs(mid[2]+T) > 1e-3)      # hole walls, not the flat faces
        fb = fem.FacetBasis(m, ib.elem, facets=fc[near & nrm_ok], intorder=4)
        # traction = a + b x r, chosen so its resultant is exactly the wanted force and moment
        c = np.array([0, y0, -T/2])
        cols = []
        for k in range(6):
            a, b = np.zeros(3), np.zeros(3); (a if k < 3 else b)[k % 3] = 1
            def tract(v, w, a=a, b=b):
                r = [w.x[i]-c[i] for i in range(3)]
                q = [a[0]+b[1]*r[2]-b[2]*r[1], a[1]+b[2]*r[0]-b[0]*r[2], a[2]+b[0]*r[1]-b[1]*r[0]]
                return sum(q[i]*v.value[i] for i in range(3))
            cols.append(fem.LinearForm(tract).assemble(fb))
        F.append((np.array(cols).T, c))
    X = ib.doflocs
    comp = np.zeros(ib.N, int)
    for i in range(3):
        for d in (ib.nodal_dofs, ib.edge_dofs): comp[d[i]] = i
    def rigid(c):                                          # rigid motions about c, to take resultants
        R = np.zeros((ib.N, 6)); r = X - c[:, None]
        for i in range(3): R[comp == i, i] = 1
        for k in range(3):
            b = np.eye(3)[k]; cr = np.cross(b, r.T).T
            for i in range(3): R[comp == i, 3+k] = cr[i, comp == i]
        return R
    R0 = rigid(np.array([0, -LCC/2, -T/2]))
    # The loads balance, so holding 6 values at 3 points only stops free drifting. It adds no force.
    vt = ib.nodal_dofs; pk = lambda x, y: np.argmin(np.hypot(m.p[0]-x, m.p[1]-y)+np.abs(m.p[2]))
    n1, n2, n3 = pk(-15, -LCC/2), pk(15, -LCC/2), pk(0, -LCC/2-40)
    D = np.array([vt[0,n1], vt[1,n1], vt[2,n1], vt[1,n2], vt[2,n2], vt[2,n3]])
    free = np.setdiff1d(np.arange(ib.N), D); A = K.tocsr()[free][:, free]
    inv = (lambda B: fast(A, B)) if fast else (lambda B, lu=splu(A.tocsc()): lu.solve(B))
    out = {}
    unit = np.eye(4)
    U = []
    for u4 in unit:                                        # unit axial, in plane, out of plane, twist
        w = np.array([0, -u4[0], 0,  u4[2], u4[3], u4[1]])  # at the elbow end; link points along -y
        f = np.zeros(ib.N)
        for sgn, (B, c) in ((-1, F[0]), (1, F[1])): f += B @ np.linalg.solve(rigid(c).T @ B, sgn*w)
        res = R0.T @ f; assert np.abs(res).max() < 1e-6*max(1, np.abs(w).max()), res
        U.append(f)
    Fu = np.array(U).T; U = np.zeros_like(Fu); U[free] = inv(Fu[free])
    assert np.abs((K @ U - Fu)[D]).max() < 1e-5        # the held points carry no load
    def stress(u):
        e = sym_grad(ib.interpolate(u)); return lam*np.einsum('ij,kl->ijkl', np.eye(3), np.einsum('iikl->kl', e)) + 2*mu*e
    XQ = np.asarray(ib.global_coordinates())
    for name, L in CASES.items():
        s = stress(U @ np.array(L))
        vm = np.sqrt(.5*((s[0,0]-s[1,1])**2+(s[1,1]-s[2,2])**2+(s[2,2]-s[0,0])**2)+3*(s[0,1]**2+s[1,2]**2+s[0,2]**2))
        # mid-span: fit s_yy = a + b*x + c*z near the middle, then evaluate at the corner of the section
        k = np.abs(XQ[1]+LCC/2) < 25
        co = np.linalg.lstsq(np.c_[np.ones(k.sum()), XQ[0][k], XQ[2][k]+T/2], s[1,1][k], rcond=None)[0]
        kk = np.unravel_index(vm.argmax(), vm.shape)
        out[name] = dict(ax=abs(co[0]), inp=abs(co[1])*W/2, oop=abs(co[2])*T/2, peak=vm.max(), at=XQ[:, kk[0], kk[1]], vm=vm.max(axis=1))
    return m, ib.N, out

if __name__ == "__main__":
    read_loads(); rows = []; sizes = [float(a) for a in sys.argv[1:]] or [1.1, 0.75, 0.5, 0.35]
    for h in sizes:
        m, n, out = solve(h)
        for name, o in out.items():
            N, Mi, Mo, Tq = CASES[name]
            rows.append([name, h, m.t.shape[1], n, N/(W*T), o["ax"], 6*Mi/(T*W**2), o["inp"], 6*Mo/(W*T**2), o["oop"], o["peak"], SY/o["peak"]])
            print(name, h, m.t.shape[1], n, *(round(float(v), 3) for v in rows[-1][4:]), "peak at", o["at"].round(1), flush=True)
    with open(os.path.join(RES, "link_fea.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow("masses,hole_element_mm,elements,unknowns,axial_hand_MPa,axial_FE_MPa,in_plane_hand_MPa,in_plane_FE_MPa,out_of_plane_hand_MPa,out_of_plane_FE_MPa,peak_von_Mises_MPa,yield_over_peak".split(","))
        for r in rows: w.writerow(r[:4]+[f"{v:.4g}" for v in r[4:]])
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 1, figsize=(10, 5.2), constrained_layout=True)
    for ax, (name, o) in zip(axs, out.items()):
        # highest stress through the thickness, seen from the front
        c = m.p[:, m.t].mean(axis=1); o_ = np.argsort(o["vm"])
        size = np.clip(4*(np.abs(np.linalg.det((m.p[:, m.t[1:]]-m.p[:, m.t[:1]]).transpose(2, 0, 1)))/6)**(2/3), 3, 60)
        s = ax.scatter(-c[1][o_], c[0][o_], c=o["vm"][o_], s=size[o_], cmap="viridis", vmin=0, vmax=o["peak"], linewidths=0)
        ax.set_aspect("equal"); ax.set_ylabel("mm"); fig.colorbar(s, ax=ax, label="von Mises [MPa]")
        ax.set_title(f"Link 1, {name} masses: peak {o['peak']:.1f} MPa (yield {SY:.0f} MPa)")
    axs[1].set_xlabel("mm from the motor shaft")
    fig.savefig(os.path.join(RES, "link_fea.png"), dpi=140)
