Tip-over search in the rev 5.0 MuJoCo sim (6 Dec 2026). Needs: pip install mujoco numpy
The scripts use the MuJoCo sim in this repo's sim/ folder
(SIM at the top of tip_eval.py).
  python tip_eval.py                         old tip_pose: rocks back upright (matches the real robot)
  python tip_search.py <seed> <n> <iters>    random + local search over 3 keyframes (A, and B/C mirrored)
  python tip_robust.py <abs path>/cands.json 24 variations: floor grip, bus delay, mass, supply
The firmware's TIP_FULL (X button) is candidate "r3" in cands.json: 24/24, peak 4.6 A, rail >= 4.9 V.
