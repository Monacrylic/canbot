"""Feedback getup under worse conditions: 12 lying angles x 2 sides each, 3 A buck."""
import sys, numpy as np, json
from multiprocessing import Pool
import getup_feedback as G
from canbot_sim import Robot
CASES = {"nominal": {}, "servos 85%": dict(torque=0.85), "mass +10%": dict(mass=1.1), "floor mu 0.3": dict(friction=0.3), "floor mu 1.0": dict(friction=1.0)}
def make(case):
    def R(*a, **k):
        r = Robot(*a, **k)
        r.m.actuator_forcerange[:] *= case.get("torque", 1.0)
        if "friction" in case: r.m.geom_friction[0, 0] = case["friction"]
        r.m.body_mass[:] *= case.get("mass", 1.0); r.m.body_inertia[:] *= case.get("mass", 1.0)
        return r
    return R
def one(args):
    name, rr, a = args
    G.Robot = make(CASES[name]); x = np.load("getup_fb_best.npy")
    res = G.trial(x, rr, a, buck=3.0); return name, res["ok"], res["tries"]
if __name__ == "__main__":
    jobs = [(n, rr, a) for n in CASES for a in (1, -1) for rr in range(0, 360, 30)]
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 2) as p: R = p.map(one, jobs)
    out = {}
    for n in CASES:
        rs = [r for r in R if r[0] == n]; out[n] = f"{sum(r[1] for r in rs)}/{len(rs)} (retries {np.mean([r[2] for r in rs]):.2f})"
    print(json.dumps(out, indent=1))
