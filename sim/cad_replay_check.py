"""Replay simulated joint angles through the exact CAD collision checker (the sim itself ignores
leg-leg and leg-hub contact)."""
import sys, io, contextlib, numpy as np, json
sys.path.insert(0, "..")
from canbot_sim import *
from getup_search import decode
import os; cwd = os.getcwd(); os.chdir("..")
with contextlib.redirect_stdout(io.StringIO()):
    import check_clearance as C
os.chdir(cwd)
M = C.M

def collisions(q):        # q: 9 joint angles (deg) in sim order
    poses = [(q[3*i], q[3*i+1], q[3*i+2]) for i in range(3)]
    legs = [C.leg(a, *p) for a, p in zip(M.LEG_ANGLES, poses)]
    bad = []
    for i, L in enumerate(legs):
        for a, b in [("coxa", "thigh"), ("thigh", "shin"), ("coxa", "shin")]:
            v = (L[a] ^ L[b]).volume()
            if v > 0.5: bad.append((f"L{i} {a}-{b}", v))
        for k in L:
            v = (L[k] ^ C.hub).volume()
            if v > 0.5: bad.append((f"L{i} {k}-hub", v))
    for i in range(3):
        for j in range(i + 1, 3):
            for a in legs[i]:
                for b in legs[j]:
                    v = (legs[i][a] ^ legs[j][b]).volume()
                    if v > 0.5: bad.append((f"L{i}{a}-L{j}{b}", v))
    return bad

def record(kind, roll0=0, ad=1):
    r = Robot(); qs = []
    if kind == "getup":
        F, T = decode(np.load("getup_best.npy")); r.reset_lying(roll0, ad); t0 = r.d.time; d0 = r.down_angle()
        while r.d.time - t0 < T[-1] + 1.5:
            t = r.d.time - t0; r.step(safe_pose(roles_to_legs(d0, keyframe_pose(t, F, T))) if t < T[-1] + 0.2 else STAND)
            if int(round(t * 1000)) % 25 == 0: qs.append(r.joint_deg())
    else:
        P = json.load(open("paddle_best.json")); p = dict(ext=P["ext"], yaw=P["yaw"], T=P["T"])
        r.reset_lying(roll0, ad); t0 = r.d.time; st = {}
        while r.d.time - t0 < 3.0:
            t = r.d.time - t0; r.step(paddle_pose(t, r.down_angle(), p, st))
            if int(round(t * 1000)) % 25 == 0: qs.append(r.joint_deg())
    return qs

if __name__ == "__main__":
    for kind, cases in (("getup", [(0, 1), (40, 1), (80, -1), (200, -1)]), ("paddle", [(0, 1), (60, -1)])):
        for roll0, ad in cases:
            qs = record(kind, roll0, ad); worst = []
            for k, q in enumerate(qs):
                b = collisions(q)
                if b: worst.append((round(k * 0.025, 3), max(b, key=lambda x: x[1])))
            print(kind, roll0, ad, f"{len(qs)} frames,", "no collisions" if not worst else f"{len(worst)} colliding frames, e.g. {worst[:3]}", flush=True)
