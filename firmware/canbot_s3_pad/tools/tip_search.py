import sys, os, time, json, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tip_eval import run, keyframe_pose, safe_pose, STAND, CAN

# x = [t1, a1l, a1k, b1l, b1k, by1,  t2, a2l, a2k, b2l, b2k, by2,  t3, a3l, a3k, b3l, b3k]
LO = np.array([0.15,  0,  0,  0,  0,-25, 0.05,  0,  0,  0,  0,-25, 0.05,  0,  0,  0,  0])
HI = np.array([1.00,120,120,120,120, 25, 0.50,120,120,120,120, 25, 0.60,120,120,120,120])

def leg(l, k, y=0.0):
    k = min(max(k, 0), 120); l = min(max(l, 0), 120); l = min(l, k + 40)
    return [y, l, k]
def frame(al, ak, bl, bk, by):
    return safe_pose(np.array(leg(al, ak) + leg(bl, bk, by) + leg(bl, bk, -by)))
def frames(x):
    x = np.clip(x, LO, HI)
    t1, t2, t3 = x[0], x[0] + x[6], x[0] + x[6] + x[12]
    F = [STAND, frame(*x[1:6]), frame(*x[7:12]), frame(*x[13:17], 0.0)]
    T = [0, t1, t2, t3]
    return F, T, t3
def pose_fn(x):
    F, T, t3 = frames(x)
    def f(t):
        if t < t3 + 0.6: return keyframe_pose(t, F, T)
        return keyframe_pose(t - t3 - 0.6, [F[-1], CAN], [0, 0.4])
    return f
def score(x, **kw):
    try:
        r = run(pose_fn(x), secs=frames(x)[2] + 2.5, **kw)
    except Exception as e:
        return 9.0, {}
    s = r["up_end"] + (1.0 if r["vmin"] < 4.0 else 0) + 0.3 * max(0.0, 4.4 - r["vmin"]) + 0.1 * frames(x)[2]
    return s, r

def evals(xs):
    from multiprocessing import Pool
    with Pool(max(1, os.cpu_count() - 2)) as p: return p.map(score, xs)

if __name__ == "__main__":
    rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
    t0 = time.time()
    xs = [LO + (HI - LO) * rng.random(len(LO)) for _ in range(int(sys.argv[2]) if len(sys.argv) > 2 else 64)]
    res = evals(xs)
    best = sorted(zip([r[0] for r in res], range(len(xs))))[:8]
    print("random phase", time.time() - t0)
    for s, i in best: print(round(s, 3), res[i][1], np.round(xs[i], 2).tolist())
    # local refine around the best
    bx, bs = xs[best[0][1]], best[0][0]; sig = 0.15
    for it in range(int(sys.argv[3]) if len(sys.argv) > 3 else 10):
        cand = [np.clip(bx + sig * (HI - LO) * rng.standard_normal(len(LO)), LO, HI) for _ in range(os.cpu_count() - 2)]
        rr = evals(cand)
        for c, (s, r) in zip(cand, rr):
            if s < bs: bs, bx = s, c; print(it, round(s, 3), r)
        sig *= 0.85
    print("BEST", bs, json.dumps(np.round(bx, 3).tolist()))
    print("time", time.time() - t0)
