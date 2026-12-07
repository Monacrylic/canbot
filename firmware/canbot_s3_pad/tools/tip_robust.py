import sys, os, json, itertools, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tip_eval
from tip_search import pose_fn, frames
from tip_eval import Robot
from multiprocessing import Pool

CASES = [dict(fr=f, lat=l, ms=m, buck=b) for f in (0.4, 0.8, 1.2) for l in (0.004, 0.02) for m in (0.85, 1.15) for b in (3.0, 6.0)]
class PRobot(Robot):
    def __init__(self, fr=1.0, lat=0.004, ms=1.0, buck=3.0, **kw):
        super().__init__(latency_s=lat, **kw)
        self.m.geom_friction[:, 0] *= fr
        self.m.body_mass[:] *= ms
        self.supply.i_max = buck
def one(args):
    x, c = args
    tip_eval.Robot = lambda **kw: PRobot(**c)
    r = tip_eval.run(pose_fn(np.array(x)), secs=frames(np.array(x))[2] + 2.5)
    return r["up_end"] < 0.3, r["vmin"]
if __name__ == "__main__":
    cands = json.load(open(sys.argv[1]))
    with Pool(10) as p:
        for name, x in cands.items():
            res = p.map(one, [(x, c) for c in CASES])
            ok = sum(r[0] for r in res)
            fails = [CASES[i] for i, r in enumerate(res) if not r[0]]
            print(name, f"{ok}/{len(CASES)}", "vmin", round(min(r[1] for r in res), 2), "fails:", fails[:4])
