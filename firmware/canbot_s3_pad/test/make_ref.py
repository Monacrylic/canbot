# Makes ref47.txt / ref50.txt for gait_check.cpp from the laptop's canbot_bus.py (pip install pyserial):
#   cp <laptop>/canbot_bus.py cb47.py
#   sed -e 's/G_L1, G_L2 = G_HIPZ - G_KNZ, G_KNZ/G_L1, G_L2 = G_HIPZ - G_KNZ, 40.0/' \
#       -e 's/_SL = _SK = math.radians(85)/_SL, _SK = math.radians(80), math.radians(90)/' cb47.py > cb50.py
#   python make_ref.py
import sys, importlib
for rev in ("47", "50"):
    cb = importlib.import_module("cb" + rev)
    with open(f"ref{rev}.txt", "w") as f:
        for gname, fn in (("ripple", cb.gait_angles), ("level", cb.gait_angles_level)):
            for w in (0.0, 0.3, 1.0):
                for d in (1, -1):
                    for i in range(40):
                        ph = i / 40
                        a = fn(ph, w, d)
                        f.write(f"{gname} {ph} {w} {d} " + " ".join(f"{a[L][j]:.9f}" for L in "ABC" for j in range(3)) + "\n")
    print(rev, cb.G_RF, cb.G_HB, cb.G_L2)
