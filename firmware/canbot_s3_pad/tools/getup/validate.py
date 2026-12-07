import sys, os, json; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from blind import *
import blind
from multiprocessing import Pool
X = np.array(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "best.json")))["x"])
CASES = {"nominal": {}, "grip 0.4": dict(fr=0.4), "grip 1.2": dict(fr=1.2), "delay 20ms": dict(lat=0.02),
         "mass +15%": dict(ms=1.15), "servos 80%": dict(tq=0.8), "3A supply": dict(buck=3.0), "6A": dict(buck=6.0)}
def mk(c):
    def R():
        r = Robot(latency_s=c.get("lat", 0.004)); r.m.geom_friction[:, 0] *= c.get("fr", 1.0)
        r.m.body_mass[:] *= c.get("ms", 1.0); r.m.actuator_forcerange[:] *= c.get("tq", 1.0)
        r.supply.i_max = c.get("buck", 10.0); return r
    return R
def one(a):
    name, rr, ad = a
    log = []
    res = trial(X, rr, ad, robot_fn=mk(CASES[name]), log=log)
    return name, rr, ad, res["ok"], res["up"] == res["true_up"], round(float(res["upright"]), 2), len(log)
if __name__ == "__main__":
    jobs = [(n, rr, ad) for n in CASES for ad in (1, -1) for rr in range(0, 360, 30)]
    with Pool(11) as p: R = p.map(one, jobs)
    for n in CASES:
        rs = [r for r in R if r[0] == n]
        print(f"{n:12s} up {sum(r[3] for r in rs)}/{len(rs)}  classifier right {sum(r[4] for r in rs)}/{len(rs)}  fails {[(r[1], r[2], r[5]) for r in rs if not r[3]][:5]}")
