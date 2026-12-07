"""Static fit + assembly check (rev 4.0, Feetech SCS0009 from the Onshape model): every servo, horn, dowel pin and electronic part against
the printed parts around it, the assembly paths (servo slides into its pocket along -Y, horn goes
in from outside), and the horns over each joint's full range."""
import sys, io, contextlib
sys.argv = ["x", "_out/cb_fit"]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
from manifold3d import Manifold

def about_y(m, c, deg): return m.translate([-c[0], 0, -c[1]]).rotate([0, deg, 0]).translate([c[0], 0, c[1]])
hip_c, knee_c = (M.AX, M.HIPZ), (M.AX, M.KNZ)
sh, sk, sy = M.servo_hip, M.servo_knee, M.servo_yaw
yaw_all = lambda m: M.U(*[m.rotate([0, 0, a]) for a in M.LEG_ANGLES])
TOL = 0.3   # mm3
rows = []
def chk(name, a, b):
    v = (a ^ b).volume(); rows.append((name, v)); return v
def worst(name, vals):
    rows.append((name, max(vals)))

def pin(z0):   # printed 3 mm pivot pin in place
    return M.make_pivot_pin(z0)

# ---- the REAL servo (meshes from the STEP model), in servo-local coordinates
import trimesh, numpy as np, os
from manifold3d import Mesh
_SD = os.path.join(os.path.dirname(os.path.abspath(M.__file__)), "servo_step")
def _load(f):
    # rev 4.1: Sid's OFFICIAL SC09 STEP, one PLY per solid in servo-local mm (see CONTEXT.md), unioned here
    import glob
    from manifold3d import OpType
    ms = []
    for fn in sorted(glob.glob(os.path.join(_SD, f, "*.ply"))):
        t = trimesh.load(fn, process=False)
        ms.append(Manifold(Mesh(vert_properties=np.ascontiguousarray(t.vertices, np.float32), tri_verts=np.ascontiguousarray(t.faces, np.uint32))))
    return Manifold.batch_boolean(ms, OpType.Add)
REAL = _load("sc09_official_parts")
assert REAL.volume() > 2000 and REAL.status().name == "NoError", "real servo mesh failed to load"
# the STEP has no cable: the lead leaves the far-end notch, turns in the end bay and runs flat (2.7 x 0.9, on edge) through
# the inner wall to the leg's inner face
_lx = M.SV_LEAD_X
REAL_LEAD = M.servo_local(horn=False)["lead"] + M.box(_lx - 0.6, _lx + 0.6, -(M.AX - M.X_IN) - 1.0, 0.0, -M.SV_H + 1.4, -M.SV_H + 4.1)
chk("model envelope contains the real servo (STEP)", REAL - (M.servo_local(horn=False)["case"] + M.servo_local(horn=False)["boss"] + M.cylz(0.85, -1, 7, seg=24)), M.box(-50, 50, -50, 50, -50, 50))
real = {k: M.place(REAL, mat) for k, mat in (("hip", M.M_HIP), ("knee", M.M_KNEE), ("yaw", M.M_YAW))}
real_lead = {k: M.place(REAL_LEAD, mat) for k, mat in (("hip", M.M_HIP), ("knee", M.M_KNEE))}
# insertion: hip (along -Y) the lead lies in the far-wall groove (1.0 x 2.7 ribbon); knee (along -Z, far end first) it leads
_ribbon = M.box(-M.FAR - 1.15, -M.FAR - 0.15, -1.35, 1.35, -M.SV_H + M.SV_LEAD_Z0, -M.SV_H + M.SV_LEAD_Z1)
stub = {"hip": M.place(_ribbon, M.M_HIP), "knee": M.place(M.servo_local(horn=False)["lead"], M.M_KNEE)}
real_lead["yaw"] = M.place(M.servo_local(horn=False)["lead"], M.M_YAW)     # yaw leads go straight up to the deck
# ---- rev 4.1: the REAL stock SC09 cross horn (Sid's SC09_ARM.step) with three arms cut at r 3.25, horn-local frame
_h = trimesh.load(os.path.join(_SD, "sc09_horn_1arm_local.stl")); _h.merge_vertices()
REAL_HORN = Manifold(Mesh(vert_properties=np.asarray(_h.vertices, np.float32), tri_verts=np.asarray(_h.faces, np.uint32)))
chk("horn model contains the REAL stock horn, 1 arm (STEP)", REAL_HORN - M.horn_local(), M.box(-50, 50, -50, 50, -50, 50))
rows.append((f"horn model vs REAL arm volume {M.horn_local().volume():.1f} / {REAL_HORN.volume():.1f} mm3 (info)", 0))
rhorn = {k: M.place(REAL_HORN.rotate([0, 0, deg]).translate([0, 0, M.HORN_Z]), mat)
         for k, mat, deg in (("hip", M.M_HIP, M.HIP_HORN_DEG), ("knee", M.M_KNEE, M.KNEE_HORN_DEG), ("yaw", M.M_YAW, M.YAW_HORN_DEG))}
# rev 4.3: the arm slots are line-to-line with the REAL arm (HORN_ARM_CLR 0.00, from Sid's FIT_SWEEP_horn_arm print), so the
# horn checks below use the REAL horn + the screw-head envelope. The model horn (0.03 envelope) is reported as info only.
_hs = M.cylz(M.HORN_SCREW_R, M.HORN_H - M.HORN_COLLAR_H, M.HORN_H + M.HORN_SCREW_OUT, seg=32)
fh = {k: M.place((REAL_HORN + _hs).rotate([0, 0, deg]).translate([0, 0, M.HORN_Z]), mat)
      for k, mat, deg in (("hip", M.M_HIP, M.HIP_HORN_DEG), ("knee", M.M_KNEE, M.KNEE_HORN_DEG), ("yaw", M.M_YAW, M.YAW_HORN_DEG))}
# ---- servos in their pockets (rev 3.5: crush ribs squeeze the case on purpose; reported below, everything else must clear)
pocket_squeeze = {}
for nm, sv, part_r in (("hip", sh, M.thigh), ("knee", sk, M.shin)):
    zs = M.HIPZ if nm == "hip" else M.KNZ
    pr = M.pocket_ribs(zs) if nm == "hip" else M.pocket_ribs_z(zs)
    part = part_r - pr
    chk(f"{nm}: REAL servo (STEP) vs its pocket (ribs apart)", real[nm] + real_lead[nm], part)
    chk(f"{nm}: model servo (case+ears+step+spline+lead) vs its pocket (ribs apart)", sv["case"] + sv["boss"] + sv["lead"], part)
    if nm == "hip":
        worst(f"{nm}: servo goes in along -Y through the open face (path, ribs apart)",
              [((real[nm] + stub[nm]).translate([0, d, 0]) ^ part).volume() for d in range(0, 31)])   # (the flat lead run is threaded through its channel first)
    else:   # rev 3.8: one-piece shin, the knee servo drops in from above
        worst(f"{nm}: servo drops in from above, far end first (path, ribs apart)",
              [((real[nm] + stub[nm]).translate([0, 0, d]) ^ part).volume() for d in range(0, 61)])
    chk(f"{nm}: pocket ribs touch only the case (not ears, lead, step)", real_lead[nm] + (real[nm] - M.place(M.box(-M.FAR - 0.01, M.SV_SHAFT + 0.01, -6.1, 6.1, -M.SV_H - 0.01, M.SV_EAR_Z0 - 0.01), M.M_HIP if nm == "hip" else M.M_KNEE)), pr)
    rows.append((f"{nm}: 4 pocket ribs attached to the walls (part is one piece)", 0 if len(part_r.decompose()) == 1 else 99))
    rib_hits = [(r ^ real[nm]).volume() for r in pr.decompose()]
    rows.append((f"{nm}: every pocket rib grips the REAL case", 0 if min(rib_hits) > 0.05 else 99))
    pocket_squeeze[nm] = (pr ^ real[nm]).volume()
    ey = M.SV_FACE + M.SV_EAR_Z1                       # top of the ear plate
    ledge = M.SV_FACE + M.SV_EAR_Z0 - M.CLR             # the ledge it sits on
    # rev 4.4: screwdriver paths are 7.8 mm (Sid's did not fit the 5 mm hole); both ears are screwed down now
    seat = part + (M.knee_post if nm == "knee" else Manifold())
    for ear, hx in (("far", M.SV_HOLES[0]), ("near", M.SV_HOLES[1])):
        via = " (through the shin skin)" if (nm == "knee" and ear == "far") else (" (through the horn window, before the thigh)" if nm == "knee" else "")
        chk(f"{nm}: {ear}-ear screw: 7.8 mm screwdriver (4 mm tip below the case top) from +Y" + via,
            M.cyly(M.SD_R, M.SV_FACE + 0.5, 45, M.AX, zs + hx) + M.cyly(2.0, ey + 1.6, M.SV_FACE + 0.6, M.AX, zs + hx), seat)
        chk(f"{nm}: {ear}-ear screw lands on solid " + ("ledge" if ear == "far" else ("post" if nm == "knee" else "boss")) + " (5 mm of thread)",
            M.cyly(1.0, ledge - 5.0, ledge - 0.05, M.AX, zs + hx) - (seat + M.cyly(0.81, ledge - 6, ledge + 0.1, M.AX, zs + hx)), M.box(-50, 80, -80, 80, -10, 200))
    # rev 4.4: the lead's plug (8 x 4.6 x 13) lies in the end bay and slides out through the inner wall along -X
    zf = zs - M.FAR - M.CLR; ph = M.PASS_H_KNEE if nm == "knee" else M.PASS_H_HIP
    yb = M.C_LO + M.FLOOR; yt = M.SV_FACE + M.SV_EAR_Z0 - M.CLR - 8.0; yc = (yb + yt) / 2
    plug = M.box(M.X_IN + 0.2, M.X_IN + 0.2 + M.PLUG_L, yc - M.PLUG_W / 2, yc + M.PLUG_W / 2, zf - ph + 0.2, zf - ph + 0.2 + M.PLUG_T)
    worst(f"{nm}: lead plug 8 x 4.6 x 13 slides out through the inner wall (path)", [(plug.translate([-d, 0, 0]) ^ part).volume() for d in range(0, 16)])
# ---- rev 4.4: the knee servo's near-ear post (separate part, slides down a dovetail after the servo is in)
post = M.knee_post
chk("knee post vs shin (dovetail, 0.15 per side)", post, M.shin)
chk("knee post vs REAL knee servo + lead", post, real["knee"] + real_lead["knee"])
worst("knee post slides down its dovetail from above, servo in (path)", [(post.translate([0, 0, d]) ^ (M.shin + real["knee"])).volume() for d in range(0, 31)])
rows.append(("knee post: the dovetail holds it (0.3 towards +Y hits the shin)", 0 if (post.translate([0, 0.3, 0]) ^ M.shin).volume() > 0.05 else 99))
rows.append(("hip: near-ear boss is solid under the ear (0.3 lower ear hits it)", 0 if (real["hip"].translate([0, -0.3 - M.CLR, 0]) ^ M.thigh).volume() > 0.05 else 99))
# rev 3.4: retaining walls + crush ribs. The ribs squeeze the case on purpose (reported below); everything else must clear.
yribs = yaw_all(M.place(M.yaw_ribs(), M.M_YAW))
hub_nr = M.hub - yribs
chk("yaw: REAL servos (STEP) vs hub (walls, saddles; ribs apart)", yaw_all(real["yaw"] + real_lead["yaw"]), hub_nr)
chk("yaw: model servos vs hub (ribs apart)", yaw_all(sy["case"] + sy["boss"] + sy["lead"]), hub_nr)
worst("yaw: servo drops in from above between the walls (path)",
      [(yaw_all((real["yaw"] + real_lead["yaw"]).translate([0, 0, d])) ^ hub_nr).volume() for d in range(0, 26)])
chk("yaw: walls leave the leg-lead column (r 10, floor to deck) clear", M.cylz(8.0 * M.S, M.ZH + 2.0, M.DECK_Z), M.hub)
chk("yaw: walls stay inside the can outline", M.hub - M.cylz(M.RO, 0, 200), M.box(-80, 80, -80, 80, 0, 200))
chk("yaw: three servos clear each other", real["yaw"].rotate([0, 0, 120]) + real["yaw"].rotate([0, 0, 240]), real["yaw"])
for k, hx in enumerate(M.SV_HOLES):
    top = M.YAW_FACE - M.SV_EAR_Z0
    drv = M.place(M.cylz(2.0, -60, M.SV_EAR_Z0 - 0.0, x=hx), M.M_YAW) ^ M.box(-80, 80, -80, 80, top + 1.4, M.DECK_Z - 0.01)
    chk(f"yaw: ear screw {k + 1}: 4 mm screwdriver path from above (deck off)", yaw_all(drv), M.hub + yaw_all(real["yaw"]))
chk("yaw: servo tops clear the ring board", yaw_all(real["yaw"]), M.elec["pcb"])
# ---- horns in their holders, and the assembly path (horn pushed in from outside, +Y)
chk("hip horn (REAL arm) vs coxa", fh["hip"], M.coxa)
chk("knee horn (REAL arm) vs thigh", fh["knee"], M.thigh)
worst("hip horn goes in from outside (path)", [(fh["hip"].translate([0, d, 0]) ^ M.coxa).volume() for d in range(0, 30)])
worst("knee horn goes in from outside through the shin's horn window, knee straight (path)",
      [(fh["knee"].translate([0, d, 0]) ^ (M.thigh + M.shin)).volume() for d in range(0, 30)])
for nm, hn, holder in (("hip", fh["hip"], M.coxa), ("knee", fh["knee"], M.thigh)):
    rows.append((f"{nm} horn: arm seats on a step in the ear (0.3 further in hits it)", 0 if (hn.translate([0, -0.3, 0]) ^ holder).volume() > 0.05 else 99))
chk("yaw horn (REAL arm) vs coxa", fh["yaw"], M.coxa)
worst("yaw horn goes into the coxa from below (path)", [(fh["yaw"].translate([0, 0, -d]) ^ M.coxa).volume() for d in range(0, 16)])
for nm, hn, holder in (("hip", sh["horn"], M.coxa), ("knee", sk["horn"], M.thigh), ("yaw", sy["horn"], M.coxa)):
    rows.append((f"{nm} horn: model envelope (+0.03) vs line-to-line arm slot {(hn ^ holder).volume():.1f} mm3 (info)", 0))
rows.append(("yaw: coxa hangs on the horn (lip over the arm plate: 0.3 lower hits it)", 0 if (M.coxa.translate([0, 0, -0.3]) ^ sy["horn"]).volume() > 0.05 else 99))
chk("yaw horn screw: 2.5 mm screwdriver from below, through the coxa (before the thigh)",
    M.cylz(1.25, M.ZC - 40, M.YAW_FACE - M.HORN_Z - M.HORN_H - 0.05, x=M.YAWX), M.coxa)
chk("yaw horns vs hub floor", yaw_all(sy["horn"] + rhorn["yaw"]), M.hub)
chk("hip horn vs yaw horn", sh["horn"], sy["horn"])
chk("coxa vs hub (0.1 mm running gap)", M.U(*[M.coxa.rotate([0, 0, a]) for a in M.LEG_ANGLES]), M.hub)
worst("thigh+servo slides up between the coxa ears (path)",
      [((M.thigh + sh["case"] + sh["boss"]).translate([0, 0, -d]) ^ M.coxa).volume() for d in range(0, 31)])
worst("shin (one piece) + servo slides up between the thigh ears, spline up the groove (path)",
      [((M.shin + sk["case"] + sk["boss"]).translate([0, 0, -d]) ^ M.thigh).volume() for d in range(0, 31)])
# ---- printed pivot pins
crush = {}
for nm, z0, moving, holder, sv in (("hip", M.HIPZ, M.thigh, M.coxa, sh), ("knee", M.KNZ, M.shin, M.thigh, sk)):
    chk(f"{nm} pin vs moving part (2.8 running section in the 3.3 hole)", pin(z0), moving)
    chk(f"{nm} pin tip vs servo case", pin(z0), sv["case"])
    ribs = (pin(z0) ^ holder).volume()                     # intended: the crush ribs
    unintended = (pin(z0) ^ (holder - M.cyly(M.PIN_HOLE_D / 2 + 0.01, -50, 50, M.AX, z0))).volume()
    chk(f"{nm} pin head seats in its counterbore", pin(z0) - M.cyly(M.PIN_HOLE_D / 2 + 0.01, -50, 50, M.AX, z0), holder)
    crush[nm] = ribs
# ---- rev 3.5 servo-pocket sweep coupon: every channel takes the REAL servo, touching it only at the ribs
gapw, wall, back = M.SV_W + 2 * M.CLR, 2.0, 3.0
for i, sq in enumerate(M.POCKET_SWEEP):
    x0 = wall + i * (gapw + wall)
    sv_c = M.place(REAL, [[0, 1, 0, x0 + gapw / 2], [0, 0, 1, back + 0.3 + M.SV_H], [1, 0, 0, 16.0]])   # bottom against the back wall
    chan = M.POCKET_SWEEP_COUPON ^ M.box(x0 - 0.01, x0 + gapw + 0.01, back + 0.01, 40, -1, 20)
    hit = (sv_c ^ M.POCKET_SWEEP_COUPON).volume()
    rows.append((f"servo sweep channel {i + 1} ({sq:.2f} squeeze): only the ribs touch the REAL servo ({hit:.2f} mm3)",
                 ((sv_c ^ (M.POCKET_SWEEP_COUPON - chan)).volume())))
# ---- access from outside with the robot assembled in can mode (neighbour legs and hub included)
leg0 = M.LEG_ANGLES[0]
others = M.U(*[(M.coxa + M.thigh + M.shin).rotate([0, 0, a - leg0]) for a in M.LEG_ANGLES[1:]]) + M.hub.rotate([0, 0, -leg0])
def access(name, tool, parts):
    chk(name, tool, parts + others)
cyl = lambda r, y0, y1, z: M.cyly(r, y0, y1, M.AX, z)
# rev 3.8: the shin is one piece. Knee: through its pin hole / horn window, leg in can mode (knee straight, the horn-fitting
# pose). Hip: done before the shin goes on, so its paths are checked without the shin.
for nm, z0 in (("knee", M.KNZ), ("hip", M.HIPZ)):
    holder, horn = (M.thigh, sk["horn"]) if nm == "knee" else (M.coxa, sh["horn"])
    parts = (M.shin + M.thigh + M.coxa) if nm == "knee" else (M.thigh + M.coxa)
    tag = "through the shin's skin" if nm == "knee" else "before the shin"
    access(f"{nm} pin: 7 mm finger/pliers path from -Y ({tag})", cyl(3.5, -45, -M.EAR - 0.05, z0), parts)
    access(f"{nm} horn: path from +Y ({tag}; holder checked above)", M.U(*[horn.translate([0, d, 0]) for d in range(0, 31, 2)]), parts - holder)
    access(f"{nm} horn screw: 5 mm screwdriver from +Y ({tag})", cyl(2.5, M.EAR + 0.05, 60, z0), parts)
chk("shin (one piece) stays inside the can outline", M.shin, M.box(-80, 80, -80, 80, -1, 200) - M.cylz(M.RO + 0.02, -2, 201))
# ---- over each joint's range
worst("hip horn vs lifting thigh + servo, 0-120 deg", [(sh["horn"] ^ about_y(M.thigh + M.BODY_ONLY(sh), hip_c, -a)).volume() for a in range(0, 121, 5)])
worst("knee horn vs folding shin + post + servo, 0-120 deg", [(sk["horn"] ^ about_y(M.shin + M.knee_post + M.BODY_ONLY(sk), knee_c, a)).volume() for a in range(0, 121, 5)])
worst("knee post + ear screw heads vs thigh, knee 0-120 deg", [(about_y(M.knee_post + sk["heads"], knee_c, a) ^ M.thigh).volume() for a in range(0, 121, 4)])
worst("hip ear screw heads vs coxa, lift 0-120 deg", [(about_y(sh["heads"], hip_c, -a) ^ M.coxa).volume() for a in range(0, 121, 4)])
worst("yaw horn vs hip ear screw heads, lift 0-120 deg", [((sy["horn"] + rhorn["yaw"]) ^ about_y(sh["heads"], hip_c, -a)).volume() for a in range(0, 121, 4)])
_body = lambda nm: real[nm] - M.slab_y(M.SV_FACE + M.SV_STEP + 0.02, 400)    # real case + ears + step (not the coaxial boss/spline)
worst("hip: REAL servo vs coxa, lift 0-120 deg", [(about_y(_body("hip"), hip_c, -a) ^ M.coxa).volume() for a in range(0, 121, 4)])
worst("knee: REAL servo vs thigh, knee 0-120 deg", [(about_y(_body("knee"), knee_c, a) ^ M.thigh).volume() for a in range(0, 121, 4)])
worst("hip: REAL lead stub vs coxa, lift 0-120 deg", [(about_y(real_lead["hip"], hip_c, -a) ^ M.coxa).volume() for a in range(0, 121, 4)])
worst("knee: REAL lead stub vs thigh, knee 0-120 deg", [(about_y(real_lead["knee"], knee_c, a) ^ M.thigh).volume() for a in range(0, 121, 4)])
worst("hip pin vs lifting thigh, 0-120 deg", [(pin(M.HIPZ) ^ about_y(M.thigh, hip_c, -a)).volume() for a in range(0, 121, 10)])
worst("yaw horn vs lifting thigh + REAL hip servo, 0-120 deg", [((sy["horn"] + rhorn["yaw"]) ^ about_y(M.thigh + _body("hip") + real_lead["hip"], hip_c, -a)).volume() for a in range(0, 121, 4)])
worst("knee horn (REAL) vs folding shin + REAL servo, 0-120 deg", [(rhorn["knee"] ^ about_y(M.shin + _body("knee"), knee_c, a)).volume() for a in range(0, 121, 4)])
def yawed(m, a): return m.translate([-M.YAWX, 0, 0]).rotate([0, 0, a]).translate([M.YAWX, 0, 0])
worst("yawing coxa (+-30 deg) vs hub + REAL yaw servo", [(yawed(M.coxa, a) ^ (M.hub + real["yaw"])).volume() for a in range(-30, 31, 5)])
worst("yawing horn (+-30 deg) vs hub and the other legs' coxas + horns", [(yawed(sy["horn"] + rhorn["yaw"], a) ^ (M.hub + M.U(*[(M.coxa + sy["horn"]).rotate([0, 0, b]) for b in (120, 240)]))).volume() for a in range(-30, 31, 5)])
# ---- electronics
E = M.elec
chk("ring board vs hub", E["pcb"], M.hub)
chk("ring board vs yaw servos", E["pcb"], yaw_all(real["yaw"]))
chk("XIAO vs hub", E["mcu"], M.hub)
chk("buck vs hub", E["buck"], M.hub)
chk("buck vs battery / XIAO / capacitor", E["buck"], E["battery"] + E["mcu"] + E["capacitor"])
chk("yaw leads (up from the case bottoms) clear the ring board", yaw_all(real_lead["yaw"]), E["pcb"])
chk("XIAO vs ring board", E["mcu"], E["pcb"])
chk("battery vs hub", E["battery"], M.hub)
chk("battery vs lid", E["battery"], M.lid)
chk("battery vs XIAO", E["battery"], E["mcu"])
chk("capacitor vs battery", E["capacitor"], E["battery"])
chk("switch vs hub", E["switch"], M.hub)
chk("switch vs yaw servos", E["switch"], yaw_all(real["yaw"]))
if getattr(M, "LID_SNAP", False):   # 4 Dec: the snap fingers press 0.1 into the groove's top face on purpose (preload); see lid_snap_check.py
    chk("lid (minus snap fingers) vs hub", M.lid - M.snap_fingers()[0], M.hub)
else:
    chk("lid vs hub", M.lid, M.hub)
# rev 5.0: partition (drops onto the deck ledge), ring board on its posts, real-size buck / cap / battery envelope
P = M.partition
chk("partition vs hub (sits on the deck ledge)", P, M.hub)
worst("partition drops in from above (path)", [(P.translate([0, 0, d]) ^ M.hub).volume() for d in range(1, 45)])
chk("partition vs yaw servos (REAL) + leads", P, yaw_all(real["yaw"] + real_lead["yaw"]))
chk("partition vs ring board", P, E["pcb"])
chk("partition vs lid", P, M.lid)
chk("ring board vs hub", E["pcb"], M.hub)
chk("ring board vs lid", E["pcb"], M.lid)
chk("buck (25.4 sq) vs XIAO / cap / board", E["buck"], E["mcu"] + E["capacitor"] + E["pcb"])
chk("board parts vs battery shelf zone", E["buck"] + E["capacitor"] + E["mcu"], M.box(-50, 50, -50, 50, M.BOARD_Z + 1.6 + 10.0, 300))
chk("battery (57 x 31 x 14) + 1.6 shelf vs lid/hub", E["battery"] + M.box(-15.5, 15.5, -28.5, 28.5, M.BOARD_Z + 1.6 + 10.0, M.BOARD_Z + 1.6 + 11.6), M.lid + M.hub)
chk("keyhole open over the centre (r 6) and the slot", M.cylz(6.0, M.DECK_Z - 2, M.BOARD_Z + 1.7) + M.box(-6.0, 6.0, -16.5, 0, M.DECK_Z - 2, M.BOARD_Z + 1.7), P + E["pcb"])
chk("USB port below the lid spigot", M.box(-6.6, 6.6, -M.RO - 7, -M.RO + 7.1, M.BOARD_Z + 1.6 + 2.8 - 3.6, M.BOARD_Z + 1.6 + 2.8 + 3.6), M.lid)

bad = 0
for n, v in rows:
    ok = v <= TOL; bad += (not ok)
    print(f"{n:52s} {'OK' if ok else 'OVERLAP %.1f mm3' % v}")
print("FAILURES:", bad)
crush["yaw ribs (12)"] = (yribs ^ yaw_all(real["yaw"])).volume()
for x in M.YAW_RIB_X:   # squeeze per side on the REAL case where the ribs are
    bb = (REAL ^ M.box(x - 0.2, x + 0.2, -8, 8, -14.0, -8.0)).bounding_box()
    print(f"yaw rib at x {x:+.1f}: real case {bb[4] - bb[1]:.2f} wide, rib tips {2 * (M.SV_W / 2 + M.CLR + 0.05 - M.YAW_RIB_H):.2f} apart"
          f" -> squeeze {(bb[4] - bb[1]) / 2 - (M.SV_W / 2 + M.CLR + 0.05 - M.YAW_RIB_H):.2f} per side")
crush.update({f"{k} pocket ribs (4)": v for k, v in pocket_squeeze.items()})
bb = (REAL ^ M.box(-16, 3, -8, 8, -19, -6)).bounding_box()
tips = 2 * (M.SV_W / 2 + M.CLR - (M.SV_W / 2 + M.CLR - (M.SV_W_REAL / 2 - M.POCKET_SQUEEZE)))
print(f"leg pocket ribs: real case {bb[4] - bb[1]:.2f} wide, pocket {M.SV_W + 2 * M.CLR:.2f}, rib tips {tips:.2f} apart -> squeeze {((bb[4] - bb[1]) - tips) / 2:.2f} per side")
print("intended crush-rib interference (mm3):", {k: round(v, 2) for k, v in crush.items()})

