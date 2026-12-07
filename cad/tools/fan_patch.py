"""Close the single small hole OCP leaves in the SC09 top case (one face skipped: 'null triangulation') with a fan.
usage: python fan_patch.py in.stl out.stl"""
import sys, numpy as np, trimesh
from collections import Counter
t = trimesh.load(sys.argv[1]); t.merge_vertices(digits_vertex=4)
fe = np.vstack([t.faces[:, [0, 1]], t.faces[:, [1, 2]], t.faces[:, [2, 0]]])
key = lambda a, b: (min(a, b), max(a, b))
cnt = Counter(key(a, b) for a, b in fe)
nxt = {a: b for a, b in fe if cnt[key(a, b)] == 1}
start = next(iter(nxt)); loop = [start]; v = nxt[start]
while v != start: loop.append(v); v = nxt[v]
ci = len(t.vertices)
V = np.vstack([t.vertices, t.vertices[loop].mean(0)])
F = np.vstack([t.faces, [[loop[(i + 1) % len(loop)], loop[i], ci] for i in range(len(loop))]])
out = trimesh.Trimesh(V, F, process=False); print("watertight", out.is_watertight); out.export(sys.argv[2])
