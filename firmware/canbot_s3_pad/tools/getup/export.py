import sys, os, json; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from blind import *
X = np.array(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "best.json")))["x"])
print("STAR", np.round(STAR, 1).tolist())
fr, dts = decode(X); print("dts", np.round(dts, 3).tolist(), "cum", np.round(np.cumsum(dts), 3).tolist())
for f in fr: print(np.round(role_pose(f, 0, 1), 1).tolist())   # up = leg 0 (A): A=up, B=d1 (+yaw), C=d2 (-yaw)
F = STAR.copy(); F[1] = F[2] = 0; print("fold A", np.round(safe_pose(F),1).tolist())
