"""Printability check for every CanBot part, in the orientation it is exported in.

Wall thickness (shape-diameter style): from evenly sampled surface points a small cone
of rays is cast inward and the median distance to the opposite surface is taken.
  * walls  (thickness measured sideways in the print):  >= 1.2 mm (3 lines @ 0.4 nozzle),
    1.6 mm recommended for load-bearing walls
  * skins  (thickness measured vertically in the print): >= 0.8 mm (4 layers @ 0.2)
Overhangs: down-facing surface steeper than 45 deg from vertical that is not on the bed.
Flat (horizontal) down-facing areas are reported separately: they print as bridges and
are fine when anchored on two opposite sides and <= ~15 mm long.
Usage: python printability.py [part ...]
"""
import sys, io, contextlib, math
ARGS = sys.argv[1:]
import numpy as np
import trimesh
OUTDIR = "_out/cb_print"
import os; os.makedirs(OUTDIR, exist_ok=True)
sys.argv = ["x", OUTDIR]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M

WALL_MIN, WALL_REC, SKIN_MIN = 1.2, 1.6, 0.8
OVH = math.cos(math.radians(44))   # flag faces more than ~46 deg from vertical (45-deg chamfers print fine)

def tm(m):
    t = M.to_trimesh(m); t.merge_vertices(); return t

def thickness(t, n=8000, seed=1):
    pts, fi = trimesh.sample.sample_surface_even(t, n, seed=seed)
    nrm = t.face_normals[fi]
    a = np.where(np.abs(nrm[:, [0]]) < 0.9, np.array([[1, 0, 0]]), np.array([[0, 1, 0]]))
    u = np.cross(nrm, a); u /= np.linalg.norm(u, axis=1)[:, None]; v = np.cross(nrm, u)
    s, c = math.sin(math.radians(15)), math.cos(math.radians(15))
    dists = []
    for d in [-nrm] + [-(c * nrm) + s * (du * u + dv * v) for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1))]:
        loc, ri, _ = t.ray.intersects_location(pts - nrm * 1e-3, d, multiple_hits=False)
        dd = np.full(len(pts), np.inf); dd[ri] = np.linalg.norm(loc - pts[ri], axis=1)
        dists.append(dd)
    return pts, nrm, np.median(np.vstack(dists), axis=0)

def edge_info(t, feat_deg=35.0, knife_deg=120.0, step=0.3):
    """Distance from points to feature edges, and acute convex ('knife') edges."""
    from scipy.spatial import cKDTree
    ang = np.degrees(t.face_adjacency_angles)
    E = t.face_adjacency_edges
    V = t.vertices
    feat = ang > feat_deg
    samp = []
    for a, b in E[feat]:
        p, q = V[a], V[b]; L = np.linalg.norm(q - p); k = max(2, int(L / step) + 1)
        samp.append(p + np.linspace(0, 1, k)[:, None] * (q - p))
    tree = cKDTree(np.vstack(samp)) if samp else None
    knife = feat & t.face_adjacency_convex & (ang > knife_deg)
    kl = np.linalg.norm(V[E[knife][:, 0]] - V[E[knife][:, 1]], axis=1) if knife.any() else np.zeros(0)
    kc = (V[E[knife][:, 0]] + V[E[knife][:, 1]]) / 2 if knife.any() else np.zeros((0, 3))
    return tree, kc, kl, ang[knife] if knife.any() else np.zeros(0)

def clusters(pts, vals, sel, grid=2.5, minN=3):
    if not sel.any(): return []
    out = {}
    for k, p, d in zip(map(tuple, np.floor(pts[sel] / grid).astype(int)), pts[sel], vals[sel]):
        e = out.setdefault(k, [np.zeros(3), 0, 9e9]); e[0] += p; e[1] += 1; e[2] = min(e[2], d)
    seen, groups = set(), []
    for c0 in out:
        if c0 in seen: continue
        stack, g = [c0], []; seen.add(c0)
        while stack:
            c = stack.pop(); g.append(c)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        nb = (c[0] + dx, c[1] + dy, c[2] + dz)
                        if nb in out and nb not in seen: seen.add(nb); stack.append(nb)
        N = sum(out[c][1] for c in g)
        if N >= minN:
            groups.append((sum(out[c][0] for c in g) / N, N, min(out[c][2] for c in g)))
    return sorted(groups, key=lambda g: g[2])

def overhangs(t):
    v = t.vertices; n = t.face_normals; a = t.area_faces
    fz = v[t.faces][:, :, 2]
    on_bed = fz.max(axis=1) < 0.25
    steep = (n[:, 2] < -OVH) & (n[:, 2] > -0.985) & ~on_bed
    flat = (n[:, 2] <= -0.985) & ~on_bed
    return t.triangles_center, a, steep, flat, on_bed

ORIENT = {
    "as exported": [0, 0, 0], "flipped": [180, 0, 0],
    "on +X": [0, -90, 0], "on -X": [0, 90, 0], "on +Y": [90, 0, 0], "on -Y": [-90, 0, 0],
}

def analyse(name, m, rot, note, compare=True):
    mp = m.rotate(rot); mp = mp.translate([0, 0, -mp.bounding_box()[2]])
    t = tm(mp)
    pts, nrm, D = thickness(t)
    tree, kc, kl, kang = edge_info(t)
    near_edge = (tree.query(pts)[0] < 0.5) if tree is not None else np.zeros(len(pts), bool)
    fin = np.isfinite(D) & ~near_edge           # face interiors only (corners fool the probe)
    vertical = np.abs(nrm[:, 2]) > 0.8          # thickness measured vertically -> layers
    bad_wall = fin & ~vertical & (D < WALL_MIN)
    weak_wall = fin & ~vertical & (D >= WALL_MIN) & (D < WALL_REC)
    bad_skin = fin & vertical & (D < SKIN_MIN)
    print(f"\n=== {name}: {note}  (vol {t.volume/1000:.2f} cm3, watertight {t.is_watertight}, "
          f"{(t.bounds[1]-t.bounds[0]).round(1)} mm)")
    print(f"  walls < {WALL_MIN}: {100*bad_wall.mean():.2f}% of surface | {WALL_MIN}-{WALL_REC}: {100*weak_wall.mean():.2f}% "
          f"| skins < {SKIN_MIN}: {100*bad_skin.mean():.2f}%")
    flagged = []
    for c, N, mn in clusters(pts, D, bad_wall)[:6]:
        print(f"   THIN WALL  {mn:.2f} mm at print ({c[0]:.1f},{c[1]:.1f},{c[2]:.1f})  [{N} samples]"); flagged.append(list(c) + [1.2, "#e11d48"])
    for c, N, mn in clusters(pts, D, bad_skin)[:4]:
        print(f"   THIN SKIN  {mn:.2f} mm at print ({c[0]:.1f},{c[1]:.1f},{c[2]:.1f})  [{N} samples]"); flagged.append(list(c) + [1.2, "#f59e0b"])
    if len(kl):
        g = clusters(kc, kl, np.ones(len(kl), bool), grid=3.0, minN=1)
        tot = kl.sum()
        print(f"  knife edges (<60 deg, convex): {tot:.1f} mm total")
        for c, N, mn in sorted(g, key=lambda x: -x[1])[:5]:
            L = kl[np.all(np.abs(kc - c) < 6, axis=1)].sum()
            if L > 0.5:
                print(f"   KNIFE EDGE ~{L:.1f} mm near print ({c[0]:.1f},{c[1]:.1f},{c[2]:.1f})"); flagged.append(list(c) + [1.0, "#7c3aed"])
    import json; json.dump(flagged, open(f"{OUTDIR}/flags_{name}.json", "w"))
    ctr, area, steep, flat, bed = overhangs(t)
    print(f"  bed contact {area[bed].sum():.0f} mm2 | steep overhang {area[steep].sum():.0f} mm2 | flat bridges {area[flat].sum():.0f} mm2")
    for sel, label in ((steep, "OVERHANG"), (flat, "BRIDGE")):
        g = clusters(ctr, area, sel, grid=2.0, minN=1)
        g = [(c, sum(area[sel][np.all(np.floor(ctr[sel] / 2.0) == np.floor(c / 2.0), axis=1)]), mn) for c, N, mn in g]
        big = []
        # area per cluster
        keys = np.floor(ctr[sel] / 2.0).astype(int)
        for c, N, _ in clusters(ctr, area, sel, grid=2.0, minN=1):
            pass
        cl = {}
        for k, p, a_ in zip(map(tuple, keys), ctr[sel], area[sel]):
            e = cl.setdefault(k, [np.zeros(3), 0.0]); e[0] += p * a_; e[1] += a_
        # merge neighbours
        seen = set()
        for k0 in cl:
            if k0 in seen: continue
            st, grp = [k0], []; seen.add(k0)
            while st:
                k = st.pop(); grp.append(k)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for dz in (-1, 0, 1):
                            nb = (k[0] + dx, k[1] + dy, k[2] + dz)
                            if nb in cl and nb not in seen: seen.add(nb); st.append(nb)
            A = sum(cl[k][1] for k in grp); P = sum(cl[k][0] for k in grp) / max(A, 1e-9)
            pk = np.array([k for k in grp]) * 2.0
            ext = pk.max(0) - pk.min(0) + 2.0
            if A > 2.0: big.append((A, P, ext))
        for A, P, ext in sorted(big, key=lambda x: -x[0])[:6]:
            print(f"   {label:8s} {A:6.1f} mm2 at z={P[2]:.1f} (x {P[0]:.1f}, y {P[1]:.1f}), span ~{ext[0]:.0f} x {ext[1]:.0f} mm")
    if compare:
        row = []
        for on, r in ORIENT.items():
            q = m.rotate(rot).rotate(r); q = q.translate([0, 0, -q.bounding_box()[2]])
            tq = tm(q); _, a_, st_, fl_, bd_ = overhangs(tq)
            row.append(f"{on}: ovh {a_[st_].sum():.0f}/bridge {a_[fl_].sum():.0f}/bed {a_[bd_].sum():.0f}")
        print("  alternatives -> " + " | ".join(row))
    return dict(bad_wall=float(bad_wall.mean()), bad_skin=float(bad_skin.mean()))

if __name__ == "__main__":
    want = ARGS or None
    items = dict(M.PRINT)
    if want and "coupons" in want:          # rev 3.5: fit-test and tolerance-sweep coupons
        items, want = dict(M.COUPONS), None
    for name, (m, rot, note) in items.items():
        if name == "deck_ring_template": continue
        if want and not any(w in name for w in want): continue
        analyse(name, m, rot, note)
