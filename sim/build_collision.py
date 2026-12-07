"""Collision geometry for self-contact: convex pieces that hug each part.
Shin skin + rings: 3-degree slices (each nearly flat, so its hull is exact to ~0.01 mm).
Everything else: CoACD convex decomposition."""
import os, sys, io, contextlib, math, glob
import numpy as np, trimesh, coacd
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "cad"))
sys.argv = ["x", os.path.join(HERE, "_cad_out")]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
from manifold3d import Manifold
coacd.set_log_level("error")
OUT = os.path.join(HERE, "meshes", "col"); os.makedirs(OUT, exist_ok=True)
for f in glob.glob(os.path.join(OUT, "shin_*.stl")): os.remove(f)

O_KNEE = (M.AX, 0, M.KNZ)
shin = M.shin
wing = M.wing_zone()
outer = shin ^ wing
core = shin - wing
def hull_save(man, name):
    t = M.to_trimesh(man.translate([-O_KNEE[0], -O_KNEE[1], -O_KNEE[2]]))
    if len(t.vertices) < 4: return 0
    t.convex_hull.export(os.path.join(OUT, name)); return 1
n = 0; vol_h = 0.0
CLIP = M.cylz(M.RO, 0.0, M.ZH, seg=256) ^ M.sector(0.0, M.RO + 5, M.HALF, -1, 300)   # convex: keeps every hull inside the leg's can outline
def add_hull(man, core_piece=False):
    global n, vol_h
    if core_piece: man = man ^ M.xmore(M.X_IN)   # the core (not the rings) has a flat inner face at x = 16
    man = man ^ CLIP                     # CoACD's voxel preprocessing inflates pieces by ~0.3 mm; clip them back
    if man.volume() < 0.3: return
    t = M.to_trimesh(man)
    h = t.convex_hull; vol_h += h.volume
    h.apply_translation([-O_KNEE[0], -O_KNEE[1], -O_KNEE[2]]); h.export(os.path.join(OUT, f"shin_{n:02d}.stl")); n += 1
def coacd_parts(man, thr=0.03, mx=24):
    t = M.to_trimesh(man); t.merge_vertices()
    for v, f in coacd.run_coacd(coacd.Mesh(t.vertices, t.faces), threshold=thr, max_convex_hull=mx, preprocess_resolution=60):
        yield Manifold.hull_points(np.asarray(v))
shell = outer ^ (M.cylz(M.RO + 1, -10, 200) - M.cylz(M.RO - M.SKIN - 0.31, -11, 201))
inner = outer - shell
# 1) outer skin shell: 3-degree angular slices, full height (thin, so each hull is exact)
for side in (+1, -1):
    edges = np.arange(M.WING_A - 0.5, M.HALF + 3.01, 3.0)
    for k in range(len(edges) - 1):
        lo, hi = edges[k], edges[k + 1]
        sl = M.sector(0.5, M.RO + 5, (hi - lo) / 2, -400, 400).rotate([0, 0, side * (lo + hi) / 2])
        for comp in (shell ^ sl).decompose(): add_hull(comp)
# 2) rings and the foot block inside the wing zone, and 3) the solid core: convex decomposition
for comp in inner.decompose():
    for h in coacd_parts(comp, 0.03, 16): add_hull(h)
for h in coacd_parts(core, 0.02, 48): add_hull(h, core_piece=True)
print("shin collision hulls:", n, " hull/mesh volume:", round(vol_h / shin.volume(), 3))

# rev 4.0: coxa and thigh pieces (CoACD), in their joint frames
for f in glob.glob(os.path.join(OUT, "coxa_*.stl")) + glob.glob(os.path.join(OUT, "thigh_*.stl")): os.remove(f)
for name, part, org in (("coxa", M.coxa, (M.YAWX, 0, M.ZH)), ("thigh", M.thigh, (M.AX, 0, M.HIPZ))):
    k = 0
    for h in coacd_parts(part, 0.03, 24):
        h = h ^ M.cylz(M.RO, -10, 400, seg=256)
        if h.volume() < 0.3: continue
        t = M.to_trimesh(h).convex_hull; t.apply_translation([-org[0], -org[1], -org[2]])
        t.export(os.path.join(OUT, f"{name}_{k:02d}.stl")); k += 1
    print(name, "collision hulls:", k)
