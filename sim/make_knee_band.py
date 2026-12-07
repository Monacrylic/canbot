"""Rebuild knee_band.json from the CAD: for each lift (0..120 step 10), the contiguous knee range
(step 5) in which all three legs, folding together (yaw 0), clear the hub, their own coxas and each other."""
import sys, os, io, contextlib, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
os.chdir(os.path.join(HERE, "..", "cad"))
with contextlib.redirect_stdout(io.StringIO()):
    import check_clearance as C
band = {}
for lift in range(0, 121, 10):
    ok = []
    for knee in range(0, 121, 5):
        legs = [C.leg(a, 0, lift, knee) for a in C.M.LEG_ANGLES]
        L = legs[0]
        bad = max((L["shin"] ^ C.hub).volume(), (L["shin"] ^ L["coxa"]).volume(), (L["thigh"] ^ C.hub).volume(),
                  max((legs[0][a] ^ legs[1][b]).volume() for a in ("thigh", "shin") for b in ("thigh", "shin")),
                  max((legs[0][a] ^ legs[2][b]).volume() for a in ("thigh", "shin") for b in ("thigh", "shin")))
        ok.append(bad <= 0.3)
    # largest contiguous run of ok knees
    best, cur = (0, -1), None
    for i, o in enumerate(ok):
        if o and cur is None: cur = i
        if (not o or i == len(ok) - 1) and cur is not None:
            end = i if o else i - 1
            if end - cur > best[1] - best[0]: best = (cur, end)
            cur = None
    band[str(lift)] = [best[0] * 5, best[1] * 5] if best[1] >= 0 else [0, 0]
    print(lift, band[str(lift)], flush=True)
json.dump(band, open(os.path.join(HERE, "knee_band.json"), "w"))
