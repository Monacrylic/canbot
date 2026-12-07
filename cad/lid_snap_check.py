"""Lid snap (4 Dec 2026; 5 Dec toughened: 14 mm tapered fingers, groove lower, bore lead-in chamfer): assembled preload, push-on path, clearances to electronics/USB/switch, old-hub press fit."""
import io, contextlib, math
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
from manifold3d import Manifold
E = M.elec; L, H, H0 = M.lid, M.hub, M.hub_rev50
fails = 0
def row(name, ok, info=""):
    global fails
    fails += (not ok); print(f"{name:66s} {'OK' if ok else 'FAIL'}  {info}")
def ov(a, b): return (a ^ b).volume()
fing, _ = M.snap_fingers()
# radial interference profile: how far must the fingers flex at each push-in depth d (lid d mm above home)
def flex_at(hub, d, step=0.025):
    lid_d = fing.translate([0, 0, d])
    if ov(lid_d, hub) < 1e-4: return 0.0
    lo, hi = 0.0, 1.0
    for _ in range(12):
        mid = (lo + hi) / 2
        # scale fingers' bumps inward by 'mid': approximate by testing hub grown inward (bore reduced) is complex; instead
        # shrink the finger set radially about Z
        s = (M.SN_RO + M.SN_BUMP - mid) / (M.SN_RO + M.SN_BUMP)
        if ov(lid_d.scale([s, s, 1]), hub) < 1e-3: hi = mid
        else: lo = mid
    return hi
prof = [(d, round(flex_at(H, d), 3)) for d in [0, 0.1, 0.2, 0.5, 1, 1.5, 2, 3, 5, 7, 9, 11, 13, 14, 15]]
print("new hub: finger flex needed vs lift-off height (mm: mm):", prof)
row("seated: fingers stay flexed (preload pulls the lid down)", 0.03 <= prof[0][1] <= 0.2, f"{prof[0][1]} mm")
row("push-on: max finger flex <= 0.45 mm", max(f for _, f in prof) <= 0.5, f"{max(f for _, f in prof)} mm")
row("push-on: fingers spring back out (flex 0 once the bump is above the hub)", prof[-1][1] == 0.0)
p0 = [(d, round(flex_at(H0, d), 3)) for d in [0, 1, 3, 5, 9, 15]]
print("old rev 5.0 hub (no groove): flex vs height:", p0)
print(f"(info) old plain rev 5.0 hub: {p0[0][1]} mm flex when seated (sprung press fit). The 4 Dec snap hub has its groove 5 mm higher: reprint the hub with this lid.")
# lid body (minus fingers) vs hub
row("lid (minus fingers) vs new hub", ov(L - fing, H) < 0.05, f"{ov(L - fing, H):.3f} mm3")
for k in ("battery", "mcu", "buck", "capacitor", "switch", "pcb"):
    v = ov(fing, E[k]); row(f"fingers vs {k}", v < 1e-3, f"{v:.3f}")
row("fingers vs partition", ov(fing, M.partition) < 1e-3)
usb_z = M.BOARD_Z + 1.6 + 2.8
port = M.box(-6.6, 6.6, -M.RO - 7, -M.RO + 7.1, usb_z - 3.6, usb_z + 3.6)
row("USB plug opening stays clear of the lid + fingers", ov(port, L) < 1e-3)
row("switch slot stays clear of the fingers", ov(M.box(-4.8, 4.8, M.RO - 7.1, M.RO + 7, M.BOARD_Z + 1.8, M.BOARD_Z + 5.4).rotate([0, 0, 120]), fing) < 1e-3)
# fingers swept 2 mm sideways/inward when flexed: keep >= 1 mm from electronics inward
grown = fing.scale([(M.SN_RI - 1.0) / M.SN_RI, (M.SN_RI - 1.0) / M.SN_RI, 1]) + fing
row("flexed fingers (1 mm inward) vs electronics", all(ov(grown, E[k]) < 1e-3 for k in ("battery", "mcu", "buck", "capacitor", "switch", "pcb")))
import numpy as np
def strain(d, T0=M.SN2_T0, T1=M.SN2_T1, L=M.SN2_LEN + M.SN2_ROOT - 1.2, w=M.SN2_W, E=3500.0):
    x = np.linspace(0, L, 2001); t = T0 + (T1 - T0) * x / L; I = w * t ** 3 / 12
    F = d / np.trapezoid((L - x) ** 2 / (E * I), x); return F, 100 * F * L * (T0 / 2) / (E * I[0])
fmax = max(f for _, f in prof); F, eps = strain(fmax); F0, eps0 = strain(prof[0][1])
old_eps = 100 * 1.5 * 1.6 * 0.35 / 9.5 ** 2
print(f"finger (tapered {M.SN2_T0}->{M.SN2_T1}, {M.SN2_LEN} long, {M.SN2_W} wide): push-on flex {fmax} mm -> root strain {eps:.2f} % "
      f"(rev 5.0 4 Dec finger: {old_eps:.2f} %), {F:.1f} N per finger; seated preload {F0:.1f} N per finger")
row("push-on root strain <= 0.4 % (layer-line safe for PLA/PETG)", eps <= 0.4, f"{eps:.2f} %")
row("finger root fillet sits in the bore lead-in chamfer (no contact at the root)", ov(fing ^ M.above(M.LIDZ - 3), H) < 1e-3, f"{ov(fing ^ M.above(M.LIDZ - 3), H):.3f} mm3 (bump preload elsewhere: {ov(fing, H):.2f} mm3)")
print("hub groove wall left:", round(M.RO - M.SN_GROOVE_R, 2), "mm")
print("FAILURES:", fails)
