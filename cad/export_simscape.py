"""Export the CAD for the Simscape model (section 11.1).

    pip install cadquery
    python export_simscape.py       # writes step/simscape/*.step, *.stl and parts.csv

Uses the parts and positions in build_cad.py. Simscape loads a file as one body with one color,
so each body (stand, link1, link2) is split into one STEP file per color. The files are for looks
only (simulink/simscape_video.m draws the STL files): simulink/build_simscape_model.m takes the masses from params.m.

Coordinates [mm]: origin on the joint axis, link along -y, joint axis along +z. link2's origin is the elbow.
"""
import collections, csv, glob, os
import cadquery as cq
import build_cad as b

out = os.path.join(b.HERE, "step", "simscape")
os.makedirs(out, exist_ok=True)
for f in glob.glob(os.path.join(out, "*.st*")): os.remove(f)      # old files, all made by this script
solid = {}
rows = []
for body, group in (("stand", "stand_and_motor"), ("link1", "link1_group"), ("link2", "link2_group")):
    by_color = collections.OrderedDict()
    for n, loc in b.groups()[group]:
        solid.setdefault(n, b.PARTS[n][0]().val())
        by_color.setdefault(b.COLN.get(n, b.COL[b.PARTS[n][2]]), []).append(solid[n].moved(loc))
    for i, (col, shapes) in enumerate(by_color.items(), 1):
        name = f"{body}_{i:02d}.step"
        shape = shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound(shapes)
        cq.exporters.export(cq.Workplane(obj=shape), os.path.join(out, name), opt={"write_pcurves": False})
        cq.exporters.export(cq.Workplane(obj=shape), os.path.join(out, name[:-5]+".stl"), tolerance=0.4, angularTolerance=0.4)
        rows.append([name, body, *col[:3], col[3] if len(col) > 3 else 1])
with open(os.path.join(out, "parts.csv"), "w", newline="") as fh:
    w = csv.writer(fh); w.writerow(["file", "body", "red", "green", "blue", "opacity"]); w.writerows(rows)
print(f"{len(rows)} shapes in {out}")
