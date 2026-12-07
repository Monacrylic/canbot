"""CMA-ES search for a getup sequence (lying on the side -> standing), with the real servo limits,
latency and the CAD collision band. Keyframes are given per role: the lowest leg, the next leg
counter-clockwise, the next one after that."""
import numpy as np, math, json, sys, time, os
import cma
from multiprocessing import Pool
from canbot_sim import *
from getup_eval import getup_trial

K = 3
ROLLS = [(r, a) for a in (1, -1) for r in (0, 40, 80)]
def decode(x):
    x = np.asarray(x)
    kf = x[:27].reshape(K, 3, 3)          # keyframe, role, (yaw, lift, knee)
    lifts = np.clip(kf[:, :, 1] * 125, 0, JOINT_MAX); knees = np.clip(kf[:, :, 2] * 125, 0, JOINT_MAX)   # rev 3.6: 120 deg servo
    yaws = np.clip(kf[:, :, 0] * 30, -30, 30) * (lifts >= 30)
    dts = 0.25 + np.abs(x[27:30]) * 1.0
    frames = [np.zeros(9)]
    for k in range(K):
        frames.append(np.stack([yaws[k], lifts[k], knees[k]], 1).reshape(-1))
    times = np.concatenate([[0], np.cumsum(dts)])
    return frames, times

def make_seq(x):
    frames, times = decode(x)
    def seq(t, down0):
        return roles_to_legs(down0, keyframe_pose(t, frames, times))
    return seq, times[-1]

def score(x):
    seq, T = make_seq(x)
    s = 0.0; oks = 0
    for roll, ad in ROLLS:
        r = getup_trial(seq, roll, axis_dir=ad, secs=min(T, 3.5) + 0.2, hold=1.5)
        s += r["upright"] + 0.01 * min(r["hub_mm"], 61) - 0.002 * r["sat"] - 0.02 * max(r["self_N"] - 2.0, 0); oks += r["ok"] and r["self_N"] < 5
    return -(s / len(ROLLS)) - 0.5 * oks / len(ROLLS)

def search(maxiter=80, x0=None, sigma=0.3, procs=None, seed=1, log=print, stop_score=-2.08):
    """One CMA-ES run. Returns (best_x, best_score)."""
    procs = procs or max(1, (os.cpu_count() or 2) - 0)
    if x0 is None:
        x0 = np.concatenate([np.random.default_rng(seed).uniform(0.2, 0.8, 27), [0.5, 0.5, 0.5]])
    es = cma.CMAEvolutionStrategy(x0, sigma, {"popsize": max(16, 2 * procs), "maxiter": maxiter, "seed": seed, "verbose": -9})
    best = (1e9, None); t0 = time.time()
    with Pool(procs) as pool:
        while not es.stop():
            X = es.ask(); F = pool.map(score, X); es.tell(X, F)
            i = int(np.argmin(F))
            if F[i] < best[0]: best = (F[i], np.array(X[i]))
            log(f"gen {es.countiter:3d}  best {best[0]:.3f}  gen-best {F[i]:.3f}  {time.time()-t0:.0f}s")
            if best[0] < stop_score: break
    return best[1], best[0]

def validate(x, step_deg=30):
    """Success count over lying angles every step_deg, both mirror orientations, with self-collision."""
    seq, T = make_seq(x); ok = 0; n = 0
    for ad in (1, -1):
        for roll in range(0, 360, step_deg):
            r = getup_trial(seq, roll, axis_dir=ad, secs=min(T, 3.5) + 0.2)
            ok += r["ok"] and r["self_N"] < 5; n += 1
    return ok, n

def save(x, path="getup_best"):
    np.save(path + ".npy", x)
    frames, times = decode(x)
    json.dump({"times_s": times.tolist(), "frames_deg_by_role": [f.round(1).tolist() for f in frames]}, open(path + ".json", "w"), indent=1)

if __name__ == "__main__":
    import os
    x0 = np.load("getup_best.npy") if os.path.exists("getup_best.npy") else None
    x, f = search(int(sys.argv[1]) if len(sys.argv) > 1 else 40, x0, 0.15 if x0 is not None else 0.3)
    save(x); print("saved; best", f, "validation", validate(x))
