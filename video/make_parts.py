"""Turn the CAD model and the KiCad board into parts.npz and board_top.png for scene.py.

    pip install cadquery pillow      (and gerbv, for the board picture)
    python make_parts.py             # only needed again if cad/ or pcb/ changes

parts.npz holds triangles in mm. Origin at the shoulder, +X right, +Z up, the arm in front (-Y), posed upright.
Each part has a name, a group (stand, link1, link2, board) and one color per triangle.
"""
import glob, json, os, subprocess, sys, tempfile, zipfile
import numpy as np
from PIL import Image
from step_mesh import tess
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
G = {"stand_and_motor": "stand", "link1_group": "link1", "link2_group": "link2"}

def pack(faces):
    V, T, C, n = [], [], [], 0
    for c, v, t in faces:
        V.append(v); T.append(t+n); C += [c or (.6, .6, .6)]*len(t); n += len(v)
    V, T, C = np.vstack(V), np.vstack(T), np.round(np.array(C), 3)
    q, inv = np.unique(np.round(V*200).astype(np.int32), axis=0, return_inverse=True)     # 5 micron grid
    T = inv.ravel()[T]; ok = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
    pal, ci = np.unique(C[ok], axis=0, return_inverse=True)
    return q, T[ok].astype(np.int32), pal.astype(np.float32), ci.ravel().astype(np.uint8)

out, meta = {}, []
def add(name, group, faces):
    if not faces: return
    k = len(meta); out[f"v{k}"], out[f"t{k}"], out[f"p{k}"], out[f"c{k}"] = pack(faces); meta.append([name, group])

cad = tess(os.path.join(ROOT, "cad/step/pendubot_assembly.step"), 0.08, 0.17)
groups = []                                        # the file lists stand, link 1, link 2 in that order
for names, faces in cad:
    if names[1] not in groups: groups.append(names[1])
    n = names[-1].split("|")[0]
    if n.startswith("board_") and "standoff" not in n or n == "controller_pcb": continue      # detailed board below
    add(n, ["stand", "link1", "link2"][groups.index(names[1])], faces)
assert len(groups) == 3, groups
for names, faces in tess(os.path.join(ROOT, "pcb/exports/pendubot_controller.step"), 0.04, 0.3):
    ref = next((n for n in names[1:] if not n.startswith("=>") and "|" not in n), None) or names[1].split("|")[0]
    if "_PCB" in names[-1]: ref = "PCB"
    add("board_"+ref, "board", [(c, v+[-5, 260, -738], t) for c, v, t in faces])              # same place as in build_cad.py
out["meta"] = np.array(json.dumps(meta)); np.savez_compressed(os.path.join(HERE, "parts.npz"), **out)
print(len(meta), "parts,", sum(len(out[f"t{k}"]) for k in range(len(meta))), "triangles")

# Board picture: red = copper, green = openings in the solder mask, blue = white print. 100 x 100 mm.
d = tempfile.mkdtemp(); zipfile.ZipFile(os.path.join(ROOT, "pcb/exports/pendubot_controller_gerbers.zip")).extractall(d)
edge = glob.glob(d+"/*Edge_Cuts*")[0]; N = 4096; ch = []
for layer in ("F_Cu", "F_Mask", "F_Silkscreen"):
    p = os.path.join(d, layer+".png")
    subprocess.run(["gerbv", "-x", "png", "-D", "1200", "-B", "0", "-b", "#000000", "-f", "#FFFFFF", "-f", "#000000",
                    "-o", p, glob.glob(d+f"/*{layer}.*")[0], edge], check=True, stderr=subprocess.DEVNULL)
    im = Image.open(p).convert("L"); print(layer, im.size); ch.append(im)
W = 100/25.4*1200
boxes = [((im.size[0]-W)/2, (im.size[1]-W)/2, (im.size[0]+W)/2, (im.size[1]+W)/2) for im in ch]
Image.merge("RGB", [im.crop([round(b) for b in bx]).resize((N, N), Image.LANCZOS) for im, bx in zip(ch, boxes)]).save(os.path.join(HERE, "board_top.png"), optimize=True)
