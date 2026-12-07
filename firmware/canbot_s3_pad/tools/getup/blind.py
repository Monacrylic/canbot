"""Blind get-up: no IMU. STAR (staggered) -> classify from servo loads -> (fix one-leg state) -> role keyframes -> STAND."""
import sys, os, json, time, numpy as np
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "sim")   # the repo's sim/ folder
sys.path.insert(0, SIM); os.chdir(SIM)
from canbot_sim import Robot, CAN, STAND, safe_pose, keyframe_pose
E, STG = 80.0, 0.8
K = 3
MARGIN = float(os.environ.get('MARGIN', 5))
def star(t):
    out = np.zeros(9)
    for i in range(3):
        u = min(max((t - i * STG) / 0.5, 0), 1); u = u * u * (3 - 2 * u); out[3*i+1] = out[3*i+2] = E * u
    return safe_pose(out)
STAR = star(99)

def decode(x):
    x = np.asarray(x, float); fr = []
    for k in range(K):
        ul, uk, dy, dl, dk = x[6*k:6*k+5]
        fr.append((np.clip(ul, 0, 120), np.clip(uk, 0, 120), np.clip(dy, -25, 25), np.clip(dl, 0, 120), np.clip(dk, 0, 120)))
    dts = [0.15 + abs(x[6*k+5]) for k in range(K)]
    return fr, dts
def role_pose(f, up, mirror):
    ul, uk, dy, dl, dk = f
    out = np.zeros(9)
    d1, d2 = (up + 1) % 3, (up + 2) % 3
    out[3*up:3*up+3] = [0, min(ul, uk + 40), uk]
    out[3*d1:3*d1+3] = [dy, min(dl, dk + 40), dk]
    out[3*d2:3*d2+3] = [-dy, min(dl, dk + 40), dk]
    return safe_pose(out)

def run_until(r, fn, secs):
    t0 = r.d.time
    while r.d.time - t0 < secs: r.step(fn(r.d.time - t0))

def settle_and_classify(r, log):
    run_until(r, star, 2 * STG + 1.5)
    for attempt in range(3):
        L = r.read_servos()["load_pct"].reshape(3, 3)
        log.append(L.round().astype(int).tolist())
        if np.abs(L[:, 2]).max() >= 45:                       # one leg propping it up: fold it, re-extend
            dn = int(np.argmax(np.abs(L[:, 2]))); F = STAR.copy(); F[3*dn+1] = F[3*dn+2] = 0
            F[3*((dn + 1 + attempt) % 3)] = 20.0           # swing a neighbour to pick a side (other one next time)
            run_until(r, lambda t: keyframe_pose(t, [STAR, F], [0, 0.5]), 2.0)
            run_until(r, lambda t: keyframe_pose(t, [F, STAR], [0, 0.5]), 1.5)
            continue
        lf = L[:, 1]; top = int(np.argmax(lf)); others = np.delete(lf, top)
        if lf[top] - others.max() >= MARGIN: return top   # top leg: its lift load is the highest
        return None
    return None

def trial(x, roll, ad, robot_fn=Robot, log=None):
    log = [] if log is None else log
    r = robot_fn(); r.reset_lying(roll_deg=roll, axis_dir=ad)
    up = settle_and_classify(r, log)
    if up is None: return dict(ok=False, upright=r.upright(), up=None, true_up=None)
    # which leg is truly up (sim truth) for checking the classifier
    true_up = int(np.argmin([np.cos(np.radians(th - r.down_angle())) for th in (30, 150, 270)]))
    fr, dts = decode(x)
    frames = [STAR] + [role_pose(f, up, ad) for f in fr]
    times = np.concatenate([[0], np.cumsum(dts)])
    run_until(r, lambda t: keyframe_pose(t, frames, times), times[-1] + 0.2)
    run_until(r, lambda t: keyframe_pose(t, [frames[-1], STAND], [0, 0.6]), 1.6)
    return dict(ok=bool(r.upright() > 0.95 and r.hub_height() > 50), upright=r.upright(), hub=r.hub_height(), up=up, true_up=true_up,
                vmin=r.supply.v_min)

STARTS = [(30, 1), (150, 1), (270, 1), (30, -1), (150, -1), (270, -1)]
def _one(a):
    x, roll, ad = a
    try: res = trial(x, roll, ad)
    except Exception: return -1.0
    return res["upright"] + 0.01 * min(res.get("hub", 0), 61) + 0.5 * res["ok"]
def search(gens, x0=None, sigma=None, seed=1):
    import cma
    from multiprocessing import Pool
    rng = np.random.default_rng(seed)
    if x0 is None:
        x0 = np.concatenate([np.concatenate([rng.uniform(20, 100, 2), [0], rng.uniform(20, 100, 2), [0.4]]) for _ in range(K)])
    es = cma.CMAEvolutionStrategy(x0, sigma or 25, {"popsize": 20, "maxiter": gens, "seed": seed, "verbose": -9,
                                                   "CMA_stds": [1, 1, 0.5, 1, 1, 0.012] * K})
    best = (1e9, None); t0 = time.time()
    with Pool(11) as p:
        while not es.stop():
            X = es.ask(); S = p.map(_one, [(x, rr, a) for x in X for rr, a in STARTS])
            F = [-float(np.mean(S[i*len(STARTS):(i+1)*len(STARTS)])) for i in range(len(X))]
            es.tell(X, F); i = int(np.argmin(F))
            if F[i] < best[0]: best = (F[i], np.array(X[i]))
            print(f"gen {es.countiter} best {best[0]:.3f} {time.time()-t0:.0f}s", flush=True)
            if best[0] < -1.95: break
    return best
if __name__ == "__main__":
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "best.json")
    f, x = search(int(sys.argv[1]), seed=int(sys.argv[2]))
    json.dump(dict(score=f, x=x.tolist()), open(out, "w")); print("BEST", f, np.round(x, 2).tolist())
