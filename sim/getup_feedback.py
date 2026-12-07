"""Getup that uses the SCS0009's feedback (rev 4.1).

The ES9051 getup played fixed keyframes on a timer. With bus servos and the IMU the firmware can do more:
  1. ALIGN   (IMU)            paddle-roll until the robot lies at the angle the move works best from
  2. MOVE    (position)       go through the keyframes, but only start the next one when every servo reports that it
                              has arrived (within TOL_DEG), with a timeout
  3. ABORT   (load+position)  if a servo sits at full load and doesn't arrive, fold back to can mode and try again
  4. CHECK   (IMU)            upright? then stand; otherwise retry (max RETRIES)

Parameters x (31 numbers): 3 keyframes x 3 roles x (yaw, lift, knee), 3 minimum move times, 1 lying-angle offset.

  python getup_feedback.py search [gens]     CMA-ES search (all cores), writes getup_fb_best.npy/.json
  python getup_feedback.py validate          success from 24 lying angles, with the 3 A and a 10 A buck
"""
import os, sys, json, time, math
import numpy as np
from canbot_sim import *

HERE = os.path.dirname(os.path.abspath(__file__))
K = 3
TOL_DEG, ARRIVE_TIMEOUT, STALL_LOAD = 8.0, 0.8, 95
RETRIES = 4
ALIGN_TOL, ALIGN_TIMEOUT = 8.0, 5.0
PADDLE = json.load(open(os.path.join(HERE, "paddle_best.json")))
PADDLE = dict(ext=PADDLE["ext"], yaw=PADDLE["yaw"], T=PADDLE["T"])


def decode(x):
    x = np.asarray(x, float)
    kf = x[:27].reshape(K, 3, 3)
    lifts = np.clip(kf[:, :, 1] * 125, 0, JOINT_MAX); knees = np.clip(kf[:, :, 2] * 125, 0, JOINT_MAX)
    yaws = np.clip(kf[:, :, 0] * 30, -YAW_MAX, YAW_MAX) * (lifts >= 30)          # no yaw while folded
    frames = [np.stack([yaws[k], lifts[k], knees[k]], 1).reshape(-1) for k in range(K)]
    dts = 0.2 + np.abs(x[27:30]) * 1.0
    offset = float(np.clip(x[30], -1, 1) * 60)                                    # deg from the nearest leg
    return frames, dts, offset


def rel_to_nearest_leg(down_deg):
    rel = [((th - down_deg + 180) % 360 - 180) for th in LEG_DEG]
    i = int(np.argmin(np.abs(rel))); return -rel[i]     # >0: lowest point is past the leg (ccw)


class FeedbackGetup:
    """The firmware state machine. Call it every step with the robot; returns the joint goals (deg)."""
    def __init__(self, x, retries=RETRIES):
        self.retries = retries
        self.frames, self.dts, self.offset = decode(x)
        self.state, self.t0, self.tries, self.mem = "ALIGN", None, 0, {}
        self.log = []

    def go(self, s, t):
        self.log.append((round(t, 2), s)); self.state, self.t0, self.mem = s, t, {}

    def __call__(self, r):
        t = r.d.time
        if self.t0 is None: self.t0 = t; self.align_dir = 1.0; self.err0 = None
        dt = t - self.t0; s = self.state
        if s == "ALIGN":
            err = rel_to_nearest_leg(r.down_angle()) - self.offset
            err = (err + 60) % 120 - 60                                  # three legs: the pattern repeats every 120 deg
            if abs(err) < ALIGN_TOL or dt > ALIGN_TIMEOUT:
                self.go("SETTLE", t); return CAN
            if "e0" not in self.mem: self.mem["e0"], self.mem["t"] = abs(err), t
            elif t - self.mem["t"] > 0.8:                              # wrong way? flip the paddle direction
                if abs(err) > self.mem["e0"]: self.align_dir *= -1
                self.mem["e0"], self.mem["t"] = abs(err), t
            p = dict(PADDLE, yaw=PADDLE["yaw"] * self.align_dir * (1 if err > 0 else -1))
            return paddle_pose(dt, r.down_angle(), p, self.mem.setdefault("pad", {}))
        if s == "SETTLE":
            if dt > 0.5: self.down0 = r.down_angle(); self.k = 0; self.go("MOVE", t); self.start = CAN.copy()
            return CAN
        if s == "MOVE":
            target = safe_pose(roles_to_legs(self.down0, self.frames[self.k]))
            u = min(dt / self.dts[self.k], 1.0); u = u * u * (3 - 2 * u)
            goal = self.start + u * (target - self.start)
            if u >= 1.0:
                fb = r.read_servos()
                arrived = np.all(np.abs(fb["pos_deg"] - target) < TOL_DEG)
                stalled = np.any((np.abs(fb["load_pct"]) >= STALL_LOAD) & (np.abs(fb["pos_deg"] - target) >= TOL_DEG))
                waited = dt - self.dts[self.k]
                if arrived or (waited > ARRIVE_TIMEOUT and not stalled):
                    self.start = target; self.k += 1
                    if self.k == K: self.go("STAND", t)
                    else: self.t0 = t
                elif waited > ARRIVE_TIMEOUT:                              # stuck at full load: give up this try
                    self.go("ABORT", t)
            return goal
        if s == "STAND":
            if dt > 1.0: self.go("CHECK", t)
            return STAND
        if s == "ABORT":
            if dt > 0.8: self.go("CHECK", t)
            return CAN
        if s == "CHECK":
            if r.upright() > 0.95: self.go("DONE", t); return STAND
            self.tries += 1
            if self.tries > self.retries: self.go("FAILED", t); return CAN
            self.go("ALIGN", t); return CAN
        return STAND if s == "DONE" else CAN


def trial(x, roll0, axis_dir, buck=I_BUCK, secs=30.0, retries=RETRIES):
    r = Robot(); r.supply.i_max = buck; r.reset_lying(roll_deg=roll0, axis_dir=axis_dir)
    g = FeedbackGetup(x, retries); t0 = r.d.time; selfF = 0.0; n = 0; t_done = None
    while r.d.time - t0 < secs and g.state not in ("FAILED",):
        r.step(g(r)); n += 1
        if n % 10 == 0: selfF = max(selfF, self_contact_force(r))
        if g.state == "DONE" and t_done is None: t_done = r.d.time - t0
        if t_done is not None and r.d.time - t0 > t_done + 1.0: break
    ok = bool(r.upright() > 0.95 and r.hub_height() > 50)
    return dict(ok=ok, upright=r.upright(), hub_mm=r.hub_height(), self_N=selfF, tries=g.tries,
                t=round(r.d.time - t0, 1), v_min=r.supply.v_min, log=g.log)


ROLLS = [(rr, a) for a in (1, -1) for rr in (0, 40, 80)]
BUCK_SEARCH = 10.0

def _score_one(args):
    x, rr, a = args
    res = trial(x, rr, a, buck=BUCK_SEARCH, secs=10.0, retries=0)      # one attempt: retries only add robustness later
    return res["upright"] + 0.01 * min(res["hub_mm"], 61) + 0.5 * res["ok"] - 0.02 * max(res["self_N"] - 5, 0) - 0.05 * res["tries"]

def search(gens=60, x0=None, sigma=0.3, seed=1, procs=None):
    import cma
    from multiprocessing import Pool
    procs = procs or (os.cpu_count() or 2)
    if x0 is None:
        x0 = np.concatenate([np.random.default_rng(seed).uniform(0.2, 0.8, 27), [0.5, 0.5, 0.5], [0.0]])
    es = cma.CMAEvolutionStrategy(x0, sigma, {"popsize": max(16, 2 * procs), "maxiter": gens, "seed": seed, "verbose": -9})
    best = (1e9, None); t0 = time.time()
    with Pool(procs) as pool:
        while not es.stop():
            X = es.ask()
            S = pool.map(_score_one, [(x, rr, a) for x in X for rr, a in ROLLS])
            F = [-float(np.mean(S[i * len(ROLLS):(i + 1) * len(ROLLS)])) for i in range(len(X))]
            es.tell(X, F); i = int(np.argmin(F))
            if F[i] < best[0]: best = (F[i], np.array(X[i])); save(best[1], os.path.join(HERE, "getup_fb_search"))   # rev 5.0: keep the best so far
            print(f"gen {es.countiter:3d} best {best[0]:.3f} gen-best {F[i]:.3f} {time.time() - t0:.0f}s", flush=True)
    return best[1], best[0]

def _val_one(args):
    x, rr, a, buck = args
    res = trial(x, rr, a, buck=buck); return res["ok"], res["ok"] and res["self_N"] < 5, res["tries"], res["v_min"]

def validate(x, buck=I_BUCK, procs=None):
    from multiprocessing import Pool
    with Pool(procs or (os.cpu_count() or 2)) as pool:
        R = pool.map(_val_one, [(x, rr, a, buck) for a in (1, -1) for rr in range(0, 360, 30)])
    return dict(ok=sum(r[0] for r in R), clean=sum(r[1] for r in R), n=len(R),
                mean_retries=round(float(np.mean([r[2] for r in R])), 2), rail_min_V=round(min(r[3] for r in R), 2))

def save(x, path=os.path.join(HERE, "getup_fb_best")):
    np.save(path + ".npy", x); frames, dts, off = decode(x)
    json.dump({"lying_offset_deg": off, "min_move_s": dts.round(2).tolist(),
               "frames_deg_by_role_down_left_right": [f.round(1).tolist() for f in frames]}, open(path + ".json", "w"), indent=1)

if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "validate"
    if cmd == "search":
        x0 = np.load(sys.argv[3]) if len(sys.argv) > 3 else None
        x, f = search(int(sys.argv[2]) if len(sys.argv) > 2 else 60, x0, 0.15 if x0 is not None else 0.3)
        save(x); print("saved, score", f)
    x = np.load(os.path.join(HERE, "getup_fb_best.npy"))
    for b in (I_BUCK, 10.0):
        print(f"buck {b} A:", validate(x, buck=b))
