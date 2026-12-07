"""Leave this running overnight:  python run_overnight.py --hours 8

Repeats CMA-ES getup searches (self-collision on, real servo limits), checks every result from
24 lying angles, keeps the best one in getup_best.npy/.json, and finally renders canbot_demo.mp4.
Safe to stop with Ctrl-C at any time: the best result so far is already saved.
Progress is written to overnight.log.
"""
import os, sys, time, argparse, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); os.chdir(HERE); sys.path.insert(0, HERE)
from getup_search import search, validate, save

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--hours", type=float, default=8.0)
    ap.add_argument("--procs", type=int, default=None); ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--gens", type=int, default=120, help="generations per CMA-ES run")
    a = ap.parse_args()
    logf = open("overnight.log", "a")
    def log(msg):
        line = time.strftime("%H:%M:%S ") + msg; print(line, flush=True); logf.write(line + "\n"); logf.flush()
    end = time.time() + a.hours * 3600
    best_x, best_ok, best_f = None, -1, 1e9
    if os.path.exists("getup_best.npy"):
        best_x = np.load("getup_best.npy"); best_ok = validate(best_x)[0]; log(f"starting point: {best_ok}/24 lying angles")
    run = 0
    try:
        while time.time() < end and best_ok < 24:
            run += 1
            refine = best_x is not None and run % 3 != 0          # 2 of 3 runs refine the best, 1 explores from scratch
            log(f"run {run}: {'refining best' if refine else 'fresh start'}")
            x, f = search(maxiter=a.gens, x0=best_x if refine else None, sigma=0.12 if refine else 0.3,
                          procs=a.procs, seed=run, log=lambda m: log("  " + m) if m.split()[1].isdigit() and int(m.split()[1]) % 10 == 0 else None)
            ok, n = validate(x)
            log(f"run {run}: score {f:.3f}, works from {ok}/{n} lying angles (best so far {best_ok}/24)")
            if ok > best_ok or (ok == best_ok and f < best_f):
                best_x, best_ok, best_f = x, ok, f; save(x); log(f"  -> new best saved to getup_best.npy ({ok}/24, score {f:.3f})")
    except KeyboardInterrupt:
        log("stopped by user")
    log(f"finished: best getup works from {best_ok}/24 lying angles")
    if best_x is not None and not a.no_video:
        log("rendering canbot_demo.mp4 ...")
        import demo
        res = demo.run(os.path.join(HERE, "canbot_demo.mp4"))
        log("demo: " + json.dumps({k: res[k] for k in ("retries", "final_upright", "duration_s")}))

if __name__ == "__main__":
    main()
