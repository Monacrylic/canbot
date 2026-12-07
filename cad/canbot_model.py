"""CanBot rev 5.0 parametric model (rev 5.0: shorter shin, taller electronics bay with a partition; rev 4.7 joints)
rev 4.4 base (rev 4.0 base) (1 L "king" can, Ø84.1 x 204.8 mm; Feetech SCS0009 bus servos). Units: mm, Z up.

Every leg is modelled in its own frame (leg 0 points along +X); the assembly
rotates copies by 30/150/270 deg. Parts are exported both in print/world
coordinates and in joint-local frames for the web viewer.
"""
import math, json, os, sys
import numpy as np
import trimesh
from manifold3d import Manifold, CrossSection, JoinType, OpType

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- dimensions
# rev 4.0: the leg/hub LAYOUT is the rev 3.10 layout scaled by S = 84.1 / 66.2 (1 L king can: Ø84.1 x 204.8, two can
# makers' spec sheets agree). Servo, horn, pin, clearance and wall sizes are NOT scaled (they are real parts / print rules).
S      = 84.1 / 66.2
# rev 5.0 (30 Nov 2026, Sid): no longer tied to a real can. The SHIN is shortened from the bottom (knee axis to floor
# SHIN_L, was 65.7) and the electronics bay on top grows by ELEC_ADD. Internally every height keeps its rev 4.7 value and
# the new floor sits at Z0 = KNZ - SHIN_L; the exported assembly, viewer and sim are shifted down by Z0 (floor at 0).
SHIN_L   = float(os.environ.get("CANBOT_SHIN", 40.0))
ELEC_ADD = float(os.environ.get("CANBOT_ELEC_ADD", 8.0))
H      = 204.8 + ELEC_ADD   # lid top (internal frame); rev 4.7: 1 L king can height
RO     = 42.05      # can radius (Ø84.1)
RI     = 18.4 * S   # inner radius of the can wall
X_IN   = 16.0 * S   # leg parts and coxa have a FLAT inner face here (no knife edges where bands meet a curve)
AX     = 24.5 * S   # radius of every hinge axis (31.1): 2 mm+ outer skin round the 12.1 mm SCS0009
XM     = AX         # (old name, still used by the check scripts)
HALF   = 58.0       # each leg spans 116 deg, 4 deg seams
ZH     = 107.2 * S  # hub bottom
ZCT    = ZH - 0.1   # coxa top: bears on the hub floor (0.1 running gap, PTFE tape)
HIPZ   = 93.7 * S   # hip-lift axis
KNZ    = 51.7 * S   # knee axis
ZC     = 88.7 * S   # coxa block bottom
YAWX   = 22.0 * S   # yaw axis radius
YAW_PSI = 75.0      # yaw servos turned 75 deg off radial (pinwheel): the 32.5 mm ear plates clear each other and the wall
LIDZ   = 141.0 * S + 9.4  # hub body / lid split (rev 5.0: +9.4, above the moved USB port and the lid spigot)
Z0     = KNZ - SHIN_L   # rev 5.0: floor (bottom of the shin) in the internal frame
CAN_H  = H - Z0         # rev 5.0: overall height
SKIN   = 2.4        # shin wing skin thickness
KNUCKLE = 10.0      # knuckle radius around each hinge axis (rev 4.0: the SCS0009 near end is 5.95 from the shaft)
KN_TOP = 7.0        # knuckle top is cut flat here (servo near end at +5.95 + clearance)
KN_CLR = 0.4        # running clearance around a knuckle
R_EAR  = 12.4 * S   # holder ears are full discs of this radius around the axis
R_NARROW = 13.0 * S # moving parts stay inside the centre band within this radius
R_SLIDE = 18.6 * S  # ...and over the whole servo length, so the servo can slide in from the +Y face
SEG    = 128

# rev 4.1: FEETECH SCS0009 / Waveshare SC09 from the OFFICIAL STEP Sid uploaded (8 Nov, SC09-SERVO.step ->
# servo_step/sc09_official_local.stl). Rev 4.0 used Pollen Robotics' Onshape model; the official one differs in three ways:
# the gearbox step is a D shape (Ø12 round end at the shaft + a box back to x -9.2), the lead leaves the FAR END face
# near the bottom (not the bottom face), and the case is 0.06 taller. Ears sit 0.1 further towards the far end.
# Servo-local frame: origin on the shaft axis at the case top (under the gearbox step), shaft +Z, near end +X.
SV_L, SV_W, SV_H = 23.3, 12.1, 21.51     # case: length, width, height (top of the full-length case)
SV_SHAFT = 5.95                          # shaft centre to the near end of the case
SV_STEP  = 3.8                           # gearbox step on the case top: D shape, Ø12 round end at the shaft...
SV_STEP_R = 6.0
SV_STEP_X0 = -9.25                       # ...plus a full-width box back to x -9.21 (official STEP)
SV_NUB = (-7.3, 2.95, 0.3)               # low nub on the step round the spline: x from -7.3, half-width 2.95, 0.3 tall
SV_BOSS_R, SV_BOSS = 6.0, 0.0            # (kept for the old code paths: no second boss)
SV_SPLINE_R = 2.0                        # output spline Ø3.9-4.0, 20 teeth, M2 screw bore
SV_TOP   = SV_STEP + 3.2                 # spline tip above the case top (7.0; the caliper says 6.1: model keeps the larger)
SV_EAR_X0, SV_EAR_X1 = -21.95, 10.55     # mounting-ear plate (32.5 mm), full case width, round ends (official STEP; the SCS0009 v9 STEP agrees within 0.2)
SV_EAR_Z0, SV_EAR_Z1 = -4.65, -3.05      # ...1.6 mm thick, 3.05 mm below the case top (rev 4.3: the SCS0009 v9 STEP agrees: 16.8-18.4 above its bottom, top 21.45)
SV_HOLES = (-19.95, 8.55)                # Ø2.0 mounting holes (far, near): 28.5 apart (official STEP; the v9 STEP has Ø2.25, 28.0 apart)
SV_HOLE_D = 2.0
# rev 4.1: the lead leaves the FAR END face through a 4.5 x 5 notch, 0.5-5.5 mm above the case bottom (official STEP)
SV_LEAD_Y, SV_LEAD_Z0, SV_LEAD_Z1 = 2.25, 0.5, 5.5   # half-width; height range above the case bottom
SV_LEAD_OUT = 3.0                                     # envelope for the lead's first bend beyond the end face
END_BAY = 3.0                                         # pocket space beyond the far end for that bend
SV_LEAD_X = -(SV_L - SV_SHAFT) - 0.25 - END_BAY / 2   # where the lead turns towards the leg's inner face (servo-local x)
SV_LEAD_Z = -SV_H                        # (old name)
CLR      = 0.25                          # pocket clearance per side
SV_W_REAL      = 12.1                    # the real case width (caliper 12.1; caliper-check yours)
POCKET_SQUEEZE = 0.30                    # rib squeeze per side on the real case (rev 3.7: Sid's FIT_SWEEP_servo_pocket, channel 3)
POCKET_RIB_X   = (-15.5, 2.0)            # rib stations along the case (servo-local x: near the far end and near the shaft)
LEAD_BAY = 1.59                          # rev 4.1: gap under the servo (2.5 in rev 4.0, when the lead left the bottom face). Now only
                                         # spacing: it keeps EAR (the leg's width) unchanged while the stock horn needs 0.85 more

# rev 4.1: the STOCK SC09 horn (Sid's SC09_ARM.step: cross, disc and double arm; servo_step/sc09_horn_cross_local.stl).
# The cross is used with THREE ARMS SNIPPED OFF flush with the hub (stubs <= 3.3 from the centre): one arm keeps the proven
# single-arm pockets and the knee window in the shin wing small. Its splined bore is 2.55 deep and the spline sticks up 2.9
# past the step's nub, so the horn rests on the spline tip, 0.65 above the step. Horn-local frame: servo face at z 0.
HORN_Z  = SV_TOP - 2.5                   # rev 4.3: 4.5: horn's servo-side face (single arm's splined bore is 2.5 deep, bottoms on the spline tip)
HORN_HUB_R, HORN_HUB_H = 2.95, 1.8       # hub tube (splined bore), servo side (rev 4.3 single arm: 1.8)
HORN_PLATE_T = 1.5                       # arm plate, on the outer end of the hub
HORN_ARM_W, HORN_ARM_W_TIP, HORN_ARM_L = 5.92, 4.6, 17.3  # rev 4.3 single arm (half of Feetech ONEARM): 5.92 wide at the centre, 4.6 at r 15, round end at r 17.3
HORN_STUB_R = 2.96                       # rev 4.3: round back of the single arm = the hub (other arm cut flush)
HORN_COLLAR_R, HORN_COLLAR_H = 2.95, 0.6 # collar round the screw-head recess, outermost
HORN_H = HORN_HUB_H + HORN_PLATE_T + HORN_COLLAR_H   # 3.9 overall (rev 4.3 single arm)
HORN_SCREW_R, HORN_SCREW_OUT = 1.75, 1.05  # horn screw head envelope above the horn's outer end (rev 4.3: 1.05 keeps T_HORN_EAR 4.95, so EAR is unchanged)
# Tangential (Y) layout of every leg hinge, shaft along +Y (rev 4.1):
#  idle ear 3.4 | 0.4 | moving part: 2.0 floor, 1.59 gap, 0.25, servo 21.51 + step 3.8, 0.3 | 0.4 | horn ear 4.95 (horn on the spline)
T_IDLE, FLOOR = 3.4, 2.0
T_HORN_EAR = HORN_Z + HORN_H + HORN_SCREW_OUT - (SV_STEP + 0.3 + 0.4)   # rev 4.1: 4.95 (screw head flush with the ear's outer face)
EAR     = (T_IDLE + 0.4 + FLOOR + LEAD_BAY + CLR + SV_H + SV_STEP + 0.3 + 0.4 + T_HORN_EAR) / 2   # 19.33
WING_Y  = EAR + 0.4                     # ... shin wings live at |y| >= WING_Y (0.4 gap)
EN_HI   = -EAR + T_IDLE                 # idle ear ends
C_LO    = EN_HI + 0.4                   # moving part starts (its 2.0 mm floor carries the pin)
SV_FACE = C_LO + FLOOR + LEAD_BAY + CLR + SV_H   # servo case top (spline side)
C_HI    = SV_FACE + SV_STEP + 0.3       # moving part ends 0.3 past the gearbox boss
EP_LO   = C_HI + 0.4                    # horn ear starts
HORN_CLR = 0.12                          # hub-hole clearance per side (the spline centres the horn; this hole carries no torque)
HORN_ARM_CLR = 0.00                      # rev 4.3: arm-slot clearance per side, from Sid's FIT_SWEEP_horn_arm print (1 dot = 0.00 fits best with the single arm)
HIP_HORN_DEG, KNEE_HORN_DEG, YAW_HORN_DEG = -27.0, 4.0, 179.0   # arm direction about each shaft (servo-local; see servo_local)
assert abs(EAR - EP_LO - T_HORN_EAR) < 1e-9
# rev 3.1: printed 3 mm pivot pins (no steel dowel). Pressed into the idle ear over 3 crush ribs,
# running in a 3.3 mm hole in the moving part's floor. Head sits in a counterbore on the ear's outer face.
PIN_D, BUSH_D = 3.0, 3.3
PIN_HOLE_D, PIN_RIB = 3.2, 0.175        # ear hole and rib height: ribs leave a 2.85 mm bore that crushes onto the pin
HEAD_D, HEAD_T, CB_D, CB_T = 5.8, 1.2, 6.2, 1.4
PIN_TIP_Y = C_LO + FLOOR - 0.1          # rev 4.0: pin ends 0.1 inside the floor (the lead bay is above it)
WING_A = math.degrees(math.asin(WING_Y / (RO - SKIN)))   # shin wings are cut on radial planes (31.4 deg)

# ---------------------------------------------------------------- primitives
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def cylz(r, z0, z1, x=0, y=0, seg=SEG, r2=None):
    return Manifold.cylinder(z1 - z0, r, r if r2 is None else r2, seg).translate([x, y, z0])

def cyly(r, y0, y1, x, z, seg=96):
    # cylinder along +Y
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])

def sector(ri, ro, half, z0, z1, n=120):
    a = np.radians(np.linspace(-half, half, n))
    pts = [(ro * math.cos(t), ro * math.sin(t)) for t in a]
    pts += [(ri * math.cos(t), ri * math.sin(t)) for t in a[::-1]]
    return CrossSection([pts]).extrude(z1 - z0).translate([0, 0, z0])

def xz_prism(cs, y0, y1):
    """Extrude a CrossSection drawn in (X, Z) along +Y from y0 to y1."""
    return cs.extrude(y1 - y0).rotate([90, 0, 0]).translate([0, y1, 0])

BIG = 400
def slab_y(y0, y1):   return box(-BIG, BIG, y0, y1, -BIG, BIG)
def below(z):         return box(-BIG, BIG, -BIG, BIG, -BIG, z)
def above(z):         return box(-BIG, BIG, -BIG, BIG, z, BIG)
def xless(x):         return box(-BIG, x, -BIG, BIG, -BIG, BIG)
def xmore(x):         return box(x, BIG, -BIG, BIG, -BIG, BIG)
def rho_hip(r):       return cyly(r, -BIG, BIG, AX, HIPZ)
def rho_knee(r):      return cyly(r, -BIG, BIG, AX, KNZ)

FULL  = slab_y(-EAR, EAR)
CEN   = slab_y(C_LO, C_HI)
EARS  = slab_y(EP_LO, EAR) + slab_y(-EAR, EN_HI)
GAPCEN = slab_y(EN_HI, EP_LO)            # centre band + both running gaps

def U(*ms):
    out = ms[0]
    for m in ms[1:]:
        out = out + m
    return out

def teardrop_y(r, x0, z0, up=True):
    """Hole along Y with a 45-degree peak so it prints without support (peak towards +Z or -Z)."""
    s = 1 if up else -1
    c = CrossSection.circle(r, 72) + CrossSection([[(-r * 0.7071, s * r * 0.7071), (0, s * r * 1.4142), (r * 0.7071, s * r * 0.7071)][::s]])
    return xz_prism(c.translate([x0, z0]), -BIG, BIG)

def leg_wall(z0, z1):
    """Can-wall sector with a flat inner face at X_IN."""
    return sector(1.0, RO, HALF, z0, z1) ^ xmore(X_IN)

def wing_zone():
    """|phi| >= WING_A: where the shin's outer skin lives (radial edges, no acute wedge)."""
    return sector(0.5, RO + 5, HALF + 5, -BIG, BIG) - sector(0.5, RO + 6, WING_A, -BIG, BIG)

def gable_y(z_eave, x_lo=X_IN, x_hi=RO, flat=3.0, slope=1.4):
    """Region below a pointed roof, extruded along Y. The roof has flat 3 mm eaves where it meets the
    inner and outer faces (90-degree edges, no knife edge) and ~55-degree slopes (no support)."""
    a, b = x_lo + flat, x_hi - flat
    xm = (a + b) / 2; h = (b - a) / 2 * slope
    c = CrossSection([[(x_lo - 8, z_eave - 80), (x_hi + 8, z_eave - 80), (x_hi + 8, z_eave), (b, z_eave),
                       (xm, z_eave + h), (a, z_eave), (x_lo - 8, z_eave)]])
    return xz_prism(c, -BIG, BIG)

def halfspace_xz(nx, nz, px, pz):
    """Points with (nx, nz) . (p - P0) > 0 (normal in the XZ plane), as a big solid."""
    ang = math.degrees(math.atan2(nx, nz))          # rotate +Z onto (nx, nz)
    return Manifold.cube([2 * BIG, 2 * BIG, BIG], True).translate([0, 0, BIG / 2]).rotate([0, ang, 0]).translate([px, 0, pz])

def chamfered_ring(r_in, z0, z1):
    """Inward ring on the can skin whose underside is a 45-degree cone (prints without support)."""
    drop = (RO - SKIN) - r_in
    return cylz(RO - 0.01, z0 - drop, z1) - cylz(RO - SKIN, z0 - drop - 0.01, z0, r2=r_in) - cylz(r_in, z0 - 0.01, z1 + 0.01)

# ---------------------------------------------------------------- servo
def servo_local(horn=True, horn_deg=0.0):
    """SCS0009 envelope (Onshape model + caliper data). Origin on the shaft axis at the case top; shaft +Z; near end +X."""
    x0, x1 = -(SV_L - SV_SHAFT), SV_SHAFT
    body = box(x0, x1, -SV_W / 2, SV_W / 2, -SV_H, 0)                  # (the real case tapers 0.3 above the ears: conservative)
    ears = box(SV_EAR_X0, SV_EAR_X1, -SV_W / 2, SV_W / 2, SV_EAR_Z0, SV_EAR_Z1)
    for hx in SV_HOLES:
        ears = ears - cylz(SV_HOLE_D / 2 - 0.05, SV_EAR_Z0 - 1, SV_EAR_Z1 + 1, x=hx, seg=24)
    step = cylz(SV_STEP_R, -0.01, SV_STEP, seg=64) + box(SV_STEP_X0, 0, -SV_W / 2, SV_W / 2, -0.01, SV_STEP)   # rev 4.1: D-shaped step
    boss = cylz(SV_NUB[1], SV_STEP - 0.01, SV_STEP + SV_NUB[2], seg=48) + box(SV_NUB[0], 0, -SV_NUB[1], SV_NUB[1], SV_STEP - 0.01, SV_STEP + SV_NUB[2])
    spline = cylz(SV_SPLINE_R, SV_STEP + SV_BOSS - 0.01, SV_TOP, seg=24)
    lead = box(x0 - SV_LEAD_OUT, x0 + 0.01, -SV_LEAD_Y, SV_LEAD_Y, -SV_H + SV_LEAD_Z0, -SV_H + SV_LEAD_Z1)   # rev 4.1: far-end exit
    heads = U(*[cylz(2.0, SV_EAR_Z1 - 0.01, SV_EAR_Z1 + 1.6, x=hx, seg=24) for hx in SV_HOLES])   # rev 4.4: M2 pan heads on both ears
    parts = {"case": body + ears + step + boss, "boss": spline, "lead": lead, "heads": heads}
    if horn:   # rev 4.1: the stock SC09 cross horn trimmed to one arm, with its screw head
        hs = cylz(HORN_SCREW_R, HORN_H - HORN_COLLAR_H, HORN_H + HORN_SCREW_OUT, seg=32)
        parts["horn"] = (horn_local() + hs).rotate([0, 0, horn_deg]).translate([0, 0, HORN_Z])
    return parts

def horn_outline(clr=0.0):
    """Arm-plate outline of the trimmed stock cross horn (one arm along +x, stubs of the other three inside HORN_STUB_R),
    grown by clr."""
    rt = HORN_ARM_W_TIP / 2; xc = HORN_ARM_L - rt                    # tip circle centre (r 10)
    arm = CrossSection([[(0, -HORN_ARM_W / 2 - clr), (xc, -rt - clr), (xc, rt + clr), (0, HORN_ARM_W / 2 + clr)]])
    return U(CrossSection.circle(HORN_STUB_R + clr, 64), arm, CrossSection.circle(rt + clr, 48).translate([xc, 0]))

def horn_local():
    """Trimmed stock SC09 horn, servo face at z 0, outer (screw) end at z HORN_H, arm along +x."""
    e = 0.03                                # envelope: the 64-gon chords stay outside the real circles
    return U(cylz(HORN_HUB_R + e - 0.01, 0, HORN_HUB_H + 0.01, seg=64),
             horn_outline(e).extrude(HORN_PLATE_T + 0.02).translate([0, 0, HORN_HUB_H - 0.01]),
             cylz(HORN_COLLAR_R + e, HORN_HUB_H + HORN_PLATE_T - 0.01, HORN_H + 0.01, seg=64))

# rev 5.0 (2 Dec, Sid): a pry notch at the tip of the hip and knee horn arms (PRY_TIP_*). 5 Dec, Sid: wrong spot, the
# horn is hard to pull where its HUB grips the spline, so the notch moved to the arm ROOT, right beside the hub (PRY_HUB).
# It sits on the arm's local +y side (outward, towards the can wall: for the knee that is the side the shin's horn window
# already exposes), 3.6 wide along the arm (a 2-3 mm blade) from PRY_X0 out. It reaches PRY_UNDER under the arm edge, so
# the blade's tip touches the hub tube, and is open PRY_OPEN beyond the edge, through the ear's outer face, so the blade
# goes in at ~45 degrees. Its floor is PRY_D below the arm seat (0.6 of room under the arm plate; 1.2 mm of ear stays
# under the floor, above the 0.4 running gap). Lever: tip under the arm root, handle pushed down towards the ear face,
# pivoting on the notch's outer rim (1.8 mm of solid ear beyond it, loaded through the ear's 4.95 thickness).
PRY_W, PRY_IN = 3.6, 1.2
PRY_TIP_KNEE = (HORN_ARM_L + 1.0, 0.45)       # 2 Dec tip notch (knee): kept only for the shin's horn window, which is unchanged
PRY_X0, PRY_OPEN, PRY_D, PRY_RIM = 0.8, 3.2, 0.45, 1.6
def pry_outline(x_end, clr=0.0):
    """2 Dec tip notch outline (arm along +x). Only the shin window uses it now."""
    return CrossSection.square([x_end - (HORN_ARM_L - PRY_IN) + 2 * clr, PRY_W + 2 * clr]).translate([HORN_ARM_L - PRY_IN - clr, -PRY_W / 2 - clr])
def pry_hub_local(horn_deg):
    """5 Dec hub pry notch in servo-local coordinates (cut it from the horn ear, then clip it with pry_hub_clip()).
    In horn coordinates (arm along +x) it spans x PRY_X0..PRY_X0 + PRY_W and y 0..(arm edge + PRY_OPEN): under the arm
    root it runs right to the hub hole, so the blade tip reaches the hub tube; its floor is PRY_D under the arm seat. The
    hub-side wall leans out at 45 degrees towards the ear's outer face (a wider mouth for the blade, and in the coxa, which
    prints upside down, that wall would otherwise be a 27-degree-tilted ceiling)."""
    ye = HORN_ARM_W / 2 - (HORN_ARM_W - HORN_ARM_W_TIP) / 2 * (PRY_X0 + PRY_W) / (HORN_ARM_L - HORN_ARM_W_TIP / 2)   # arm edge at the notch's far side
    zf = HORN_Z + HORN_HUB_H - 0.15 - PRY_D
    x0, x1, h = PRY_X0, PRY_X0 + PRY_W, (EAR - SV_FACE) + 0.5 - zf   # up to 0.5 past the ear's outer face
    prof = CrossSection([[(x0, zf), (x1, zf), (x1, zf + h), (x0 - h, zf + h)]])          # (x, z) profile
    m = prof.extrude(ye + PRY_OPEN).transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]])   # extrude along y, (x, z) -> x, z
    return m.rotate([0, 0, horn_deg])
def pry_hub_clip():
    """Keep PRY_RIM of solid ear between the notch and the can's outer surface (the blade pivots on that rim)."""
    return cylz(RO - PRY_RIM, -BIG, BIG)

def horn_pocket_local(horn_deg, from_outside=True, peak=None, arm_clr=None):
    """Pocket for the horn in servo-local coordinates (shaft +z, horn from local z HORN_Z to HORN_Z + HORN_H).
    from_outside (hip, knee): the horn is pushed in along -z from outside the holder's ear. The hub hole runs right through;
    the arm-shaped part stops just short of the arm plate, so the arm seats on a step (axial stop, and the ear stays solid
    under the arm). Otherwise (yaw): the pocket is open towards +z (below the coxa), and the coxa keeps a lip over the arm
    plate, so the coxa hangs on the horn. peak: (dx, dy) unit vector in servo-local xy for a 45-degree print peak on the hub hole."""
    c = HORN_CLR
    top = HORN_Z + HORN_HUB_H - 0.15                       # where the arm-shaped part starts
    hub = CrossSection.circle(HORN_HUB_R + c, 64)
    if peak is not None:
        r = HORN_HUB_R + c; a = math.degrees(math.atan2(peak[1], peak[0]))
        hub = hub + CrossSection([[(r * 0.7071, -r * 0.7071), (r * 1.4142, 0), (r * 0.7071, r * 0.7071)]]).rotate(a)
    arm = horn_outline(HORN_ARM_CLR if arm_clr is None else arm_clr).rotate(horn_deg) + CrossSection.circle(HORN_HUB_R + c, 64)   # rev 3.9: arm slot tighter than the hub hole
    if from_outside:
        p = hub.extrude(40).translate([0, 0, HORN_Z - 0.5]) + arm.extrude(40).translate([0, 0, top])
        return p
    return hub.extrude(50).translate([0, 0, -10]) + arm.extrude(40).translate([0, 0, top])

def place(m, rows):
    return m.transform(rows)

# servo frames (3x4 row-major): local x -> world Z (length along the leg), local y -> world X, shaft -> +Y
M_HIP  = [[0, 1, 0, AX], [0, 0, 1, SV_FACE], [1, 0, 0, HIPZ]]   # in thigh (leg frame)
M_KNEE = [[0, 1, 0, AX], [0, 0, 1, SV_FACE], [1, 0, 0, KNZ]]    # in shin
YAW_FACE = ZH + SV_STEP + SV_NUB[2] + 0.1                                    # case top: the gearbox step passes through the hub floor, 0.1 above its underside
YAW_WALL_TOP = YAW_FACE + SV_H - 1.5                            # rev 4.0: walls up to 1.5 under the case bottom (the lead leaves the bottom, upwards)
_c, _s = math.cos(math.radians(YAW_PSI)), math.sin(math.radians(YAW_PSI))
M_YAW  = [[_c, _s, 0, YAWX], [_s, -_c, 0, 0], [0, 0, -1, YAW_FACE]]   # in hub: upside down, turned YAW_PSI off radial

FAR = SV_L - SV_SHAFT          # shaft to far end of the case (17.35)
LEAD_CH_W = 4.5                # rev 4.0: lead channel width (along the leg)
# rev 4.4 (20 Nov, Sid): the lead's PLUG would not pass the 7.6 x 3 hole through the inner wall. The passage now runs from the
# pocket floor up to 2 mm under the far-ear pilot (10.4 wide) and PASS_H along the leg. Plug envelope 8 x 4.6 x 13
# (2.5 mm-pitch 3-pin housing, as in connector_check.py).
PLUG_W, PLUG_T, PLUG_L = 8.0, 4.6, 13.0
SD_R = 3.9                             # rev 4.4: screwdriver shank radius the ear-screw openings take (shin skin was a 5 mm teardrop)
PASS_H_KNEE, PASS_H_HIP = 8.0, 5.6     # knee: the plug has to tip from the empty pocket into the bay; hip: it goes straight out
def pocket(z0, pass_h=END_BAY, ceil_clr=0.0):
    """Servo pocket in a moving part (rev 4.0, SCS0009). The servo goes in along -Y, bottom first, through the open +Y
    face; its far ear lands on a ledge and is screwed down through its own hole. The near ear sticks out through the open
    knuckle top. Under the servo is a 2.5 mm lead bay: the lead leaves the case bottom, bends flat and runs out through a
    channel in the inner wall to the leg's flat inner face (feed it through the channel before pushing the servo in)."""
    yb = C_LO + FLOOR                                                                # bay floor
    top = C_HI + 2
    w = SV_W / 2 + CLR
    p = box(AX - w, AX + w + ceil_clr, yb, top, z0 - FAR - CLR, z0 + 20)             # case (+ boss) and lead bay, open at the top (rev 4.5: knee outer wall + ceil_clr)
    ey = SV_FACE + SV_EAR_Z0 - CLR                                                   # ledge under the ear plate
    p = p + box(AX - w, AX + w, ey, WING_Y, z0 + SV_EAR_X0 - CLR, z0 + 20)           # ear plate drops in from +Y
    p = p + box(AX - w, RO + 2, C_HI, WING_Y, z0 + SV_EAR_X0 - CLR, z0 + 20)        # ...and out through the outer skin past the centre band
    p = p + cyly(0.8, ey - 6.0, ey + 0.01, AX, z0 + SV_HOLES[0], seg=24)             # pilot for the far-ear screw
    p = p + cyly(SD_R, SV_FACE + 0.5, WING_Y + 0.01, AX, z0 + SV_HOLES[0], seg=48)     # rev 4.4: 7.8 mm screwdriver shank down to the case top
    # rev 4.1: the lead leaves the far END face 0.5-5.5 above the case bottom. End bay beyond the far end for its bend, running
    # on through the inner wall to the leg's flat inner face (thread the lead through before the servo goes in) ...
    zf = z0 - FAR - CLR
    yt = SV_FACE - SV_H + SV_LEAD_Z1 + CLR
    yt = max(yt, SV_FACE + SV_EAR_Z0 - CLR - 6.0 - 2.0)                            # rev 4.4: plug passage, 2 mm under the far-ear pilot
    p = p + box(X_IN - 6, AX + SV_LEAD_Y + CLR, yb, yt, zf - max(pass_h, END_BAY), zf + 0.01)
    # ... and a 3.2 x 1.4 groove up the far wall, where the lead lies while the servo slides in along -Y
    p = p + box(AX - 1.6, AX + 1.6, yb, top, zf - 1.4, zf + 0.01)
    return p

def knee_lead_slot(z0):
    """rev 4.1: not needed any more. The knee servo drops into the shin far end first, so its lead (which leaves the far end)
    goes ahead of it into the end bay and out through the inner wall."""
    return Manifold()

def rib_y(x_wall, sx, y0, y1, zc, h):
    """Crush rib on a wall facing -sx*X (wall face at x_wall), running along Y from y0 to y1 (insertion from +Y).
    Cross-section: >= 1.3 mm base on the wall, 0.3 mm flat tip, ~45-degree flanks (prints on a vertical wall without
    support); the tip is shortened by h at both ends (45-degree lead-in)."""
    b = max(0.65, h + 0.2)             # flanks never flatter than 45 degrees
    pts = [(x_wall + sx * 0.01, y, zc + dz) for y in (y0, y1) for dz in (-b, b)] + \
          [(x_wall - sx * h, y, zc + dz) for y in (y0 + h, y1 - h) for dz in (-0.15, 0.15)]
    return Manifold.hull_points(pts)

def pocket_ribs(z0, squeeze=None):
    """rev 3.5: four crush ribs on the pocket's long side walls (two per wall, near the case ends). They run along the
    insertion direction over the full-width part of the case (below the ears), so the servo still slides in along -Y."""
    s = POCKET_SQUEEZE if squeeze is None else squeeze
    w = SV_W / 2 + CLR
    h = w - (SV_W_REAL / 2 - s)
    y0, y1 = SV_FACE - SV_H + 0.5, SV_FACE + SV_EAR_Z0 - 0.6
    return U(*[rib_y(AX + sx * w, sx, y0, y1, z0 + x, h) for sx in (-1, 1) for x in POCKET_RIB_X])

def rib_z(x_wall, sx, z0, z1, yc, h):
    """Vertical crush rib (along Z) on a wall facing -sx*X, for a servo that drops in from above: 45-degree lead-in at the top."""
    b = max(0.65, h + 0.2)
    pts = [(x_wall + sx * 0.01, yc + dy, z) for z in (z0, z1) for dy in (-b, b)] + \
          [(x_wall - sx * h, yc + dy, z) for z in (z0 + h, z1 - h) for dy in (-0.15, 0.15)]
    return Manifold.hull_points(pts)

POCKET_RIB_ZY = (-17.5, -9.0)            # rev 3.8 knee ribs: stations across the case height (servo-local z)
POCKET_RIB_ZY_44 = (-18.5, -14.5, -10.5, -6.5)   # rev 4.4: four ribs on the inner wall only, below the ears
# rev 4.5 (23 Nov, Sid): the rev 4.4 shin cracked when the knee servo was pushed in. 0.6 total squeeze from one side was too
# much, and the outer wall now prints as a supported ceiling, which sags into the pocket. The outer wall moves out 0.2 and the
# ribs squeeze 0.2 in total (FIT_TEST_knee_pocket checks it before a full shin).
# rev 5.0 (1 Dec, Sid): on the printed rev 4.5+ shin the knee ribs were still too tight and had to be sanded down.
# Squeeze 0.2 -> 0.0 (rib height 0.9 -> 0.7, the step the rev 4.5 notes named): the ribs now just touch the real case and
# the grip comes from the supported ceiling's sag. Too loose -> 0.1.
KNEE_CEIL_CLR, KNEE_RIB_SQUEEZE = 0.2, 0.0
def pocket_ribs_z(z0, squeeze=None):
    """rev 3.8: vertical crush ribs for the knee pocket (servo drops in from above), over the case length.
    rev 4.4: the shin prints on its inner face, so the pocket's outer wall is a supported ceiling. All four ribs are on the
    inner wall (the pocket's floor as printed) and take up the whole squeeze, pushing the case against the outer wall."""
    s = POCKET_SQUEEZE if squeeze is None else squeeze
    w = SV_W / 2 + CLR
    h = 2 * w + KNEE_CEIL_CLR - (SV_W_REAL - KNEE_RIB_SQUEEZE)
    return U(*[rib_z(AX - w, -1, z0 - FAR + 0.6, z0 + SV_SHAFT - 1.2, SV_FACE + yz, h) for yz in POCKET_RIB_ZY_44])

# rev 4.4 (20 Nov, Sid): the servo hung on its FAR ear screw only and rocked about it. Now the NEAR ear (beyond the shaft) is
# screwed down too. Hip (thigh): the servo goes in along -Y, so a solid boss under the near ear is part of the thigh. Knee
# (shin): the servo drops in from above through the space a boss would need, so the boss is a separate printed POST that
# slides down a dovetail in a floor block after the servo is in; the near-ear screw then goes through the ear into the post.
# Everything stays inside r NEAR_R round the joint axis (the thigh's outer-face trim radius below the hip), and the thigh /
# coxa are carved by the swept part as before.
NEAR_R = 9.0 * S                       # 11.43
NEAR_EY = SV_FACE + SV_EAR_Z0 - CLR    # top of the near-ear boss / post = the far-ear ledge height (4.92)
POST_Y0 = SV_FACE - SV_H - 0.3         # knee floor block top: 0.3 under the case's drop-in path (-11.99)
DT_A, DT_B, DT_D, DT_C = 1.5, 2.2, 1.3, 0.15   # dovetail: half-width at the mouth, at the root, depth, clearance per side
def near_ear_zone(z0, rho, y0, y1, r=NEAR_R):
    return box(AX - SV_W / 2 - CLR, AX + SV_W / 2 + CLR, y0, y1, z0 + SV_SHAFT + CLR, z0 + 20) ^ rho(r)
def near_pilot(z0):
    return cyly(0.8, NEAR_EY - 6.0, NEAR_EY + 0.01, AX, z0 + SV_HOLES[1], seg=24)
def dovetail(c, z0):
    """Dovetail along Z on the floor block's top face (mouth at POST_Y0, wider at the root), grown by c per side."""
    pts = [(AX - DT_A - c, POST_Y0 + 0.5), (AX - DT_A - c, POST_Y0), (AX - DT_B - c, POST_Y0 - DT_D - c),
           (AX + DT_B + c, POST_Y0 - DT_D - c), (AX + DT_A + c, POST_Y0), (AX + DT_A + c, POST_Y0 + 0.5)]
    return CrossSection([pts]).extrude(40).translate([0, 0, z0 + SV_SHAFT + CLR - 10])
def knee_floor_block(z0):
    return near_ear_zone(z0, rho_knee, C_LO, POST_Y0) - dovetail(DT_C, z0)
def make_knee_post(z0=None):
    """Separate post under the knee servo's near ear, in its assembled place (z0 = KNZ)."""
    z0 = KNZ if z0 is None else z0
    xw = SV_W / 2 + CLR - 0.15
    prof = CrossSection([[(AX - xw, NEAR_EY), (AX - xw, POST_Y0), (AX - DT_A, POST_Y0), (AX - DT_B, POST_Y0 - DT_D),
                          (AX + DT_B, POST_Y0 - DT_D), (AX + DT_A, POST_Y0), (AX + xw, POST_Y0), (AX + xw, NEAR_EY)]])
    post = prof.extrude(20 - SV_SHAFT - CLR).translate([0, 0, z0 + SV_SHAFT + CLR]) ^ rho_knee(NEAR_R)
    return post - near_pilot(z0)

def bushing(z0):     # pin runs in the moving part's 2 mm floor
    return cyly(BUSH_D / 2, C_LO - 1, SV_FACE - SV_H - CLR + 0.5, AX, z0, seg=40)

def pin_hole(z0):    # pin pressed into the idle ear over 3 crush ribs, head in a counterbore on the outer face
    c = CrossSection.circle(PIN_HOLE_D / 2, 48)
    for a in (60, 180, 300):        # one rib at the bottom, two up the sides (the top of a horizontal hole sags anyway)
        rib = CrossSection.square([0.8, 1.0], True).translate([0, -(PIN_HOLE_D / 2 - PIN_RIB + 0.5)]).rotate(a - 180)
        c = c - rib
    hole = xz_prism(c.translate([AX, z0]), -EAR - 1, EN_HI + 1)
    return hole + cyly(CB_D / 2, -EAR - 1, -EAR + CB_T, AX, z0, seg=56)

# rev 4.6 (25 Nov, Sid): the printed pins bound and the parts cracked (worst on the coxa). The pin holes run along Y, so every
# part prints them lying on their side, and their tops sag into ovals. In the coxa (printed upside down) one crush rib also sits
# at that sagging top. Sid has the parts printed, so ONLY THE PIN changes; the holes stay as they are:
#  * running section (in the moving part's 3.3 hole) is 2.8: 0.25 per side of play, enough for a sagged oval;
#  * ear section 2.95 with a 0.5 slot through it and the head, so it squeezes into a tight or oval ear hole instead of
#    splitting the ear; the slot stops 0.3 before the gap, so the shear plane is solid;
#  * 45-degree step between the two, 0.5 lead-in at the tip.
PIN_EAR_D, PIN_RUN_D, PIN_SLOT_W = 2.95, 2.8, 0.5
# rev 4.7 (26 Nov, Sid): the rev 4.6 pin works, but it snapped along a layer where the head meets the shank while being
# pressed in. Printed lying down, the round head stuck up 1.5 mm above the shank, and that flap was held by short layers only.
# Now the head is cut flat 0.15 above the shank's top (a 5.8 x 2.9 bar), so every head layer runs on into the shank; there is
# no slot; and the ear section is 2.85, line-to-line with the ribs' bore, so it pushes in with little force. The fillet under
# the head is only 0.15 (the existing holes have no chamfer). PIN_SWEEP offers ear sections 2.85 / 2.95 / 3.05.
PIN_EAR_D, PIN_FILLET = 3.05, 0.15     # 30 Nov: Sid's ear sweep, 3.05 held (2.85 too loose)
def make_pivot_pin(z0=0.0, run_d=None, slot=False, ear_d=None):
    """Printed pivot pin in its assembled position (axis along Y at (AX, z0))."""
    run_d = PIN_RUN_D if run_d is None else run_d
    y_head = -EAR + CB_T                                      # head bears on the counterbore floor
    y_step = EN_HI + 0.1                                      # ear section ends 0.1 into the gap
    re, rr = (PIN_EAR_D if ear_d is None else ear_d) / 2, run_d / 2
    prof = [(0, y_head - HEAD_T), (HEAD_D / 2, y_head - HEAD_T), (HEAD_D / 2, y_head), (re + PIN_FILLET, y_head), (re, y_head + PIN_FILLET), (re, y_step),
            (rr, y_step + (re - rr)), (rr, PIN_TIP_Y - 0.5), (rr - 0.5, PIN_TIP_Y), (0, PIN_TIP_Y)]
    pin = Manifold.revolve(CrossSection([prof]), 48)          # revolved about the profile's y axis (-> world Z) ...
    pin = pin.rotate([-90, 0, 0]).translate([AX, 0, z0])      # ... then turned onto Y
    if slot:
        pin = pin - box(AX - PIN_SLOT_W / 2, AX + PIN_SLOT_W / 2, y_head - HEAD_T - 1, EN_HI - 0.3, z0 - 5, z0 + 5)
    # 0.25 mm flat along one side: it lies on that flat when printed (layers along the pin = strong)
    pin = pin - box(AX - 5, AX + 5, -BIG, BIG, z0 - 5, z0 - PIN_D / 2 + 0.25)
    return pin - box(AX - 5, AX + 5, -BIG, BIG, z0 + re + 0.15, z0 + 5)          # rev 4.7: head cut flat just above the shank

def spline_groove(z0):
    """Groove on the horn ear's inner face, from the axis down to the ear's lower edge: the moving part slides up between
    the ears from below with its servo spline sticking out (rev 3.8: 0.5 per side, was 0.25). The horn goes on afterwards."""
    return box(AX - SV_SPLINE_R - 0.5, AX + SV_SPLINE_R + 0.5, EP_LO - 0.5, SV_FACE + SV_TOP + 0.2, z0 - 30, z0)

# ---------------------------------------------------------------- parts
R_SV_EAR = math.hypot(SV_EAR_X1, SV_W / 2)          # the servo's near ear sweeps this radius round its own axis (10.03)
def EAR_BAND(rho):
    """Smooth cylindrical clearance in a holder for the moving part's servo near ear (instead of a 3-degree-step scallop)."""
    return slab_y(SV_FACE + SV_EAR_Z0 - 0.4, SV_FACE + SV_EAR_Z1 + 0.4) ^ rho(R_SV_EAR + 0.45)

def make_coxa():
    block = leg_wall(ZC, ZCT) ^ FULL ^ cylz(19.8 * S, ZC - 20, ZCT + 5, x=YAWX)
    ears = rho_hip(R_EAR) ^ EARS ^ leg_wall(0, ZCT) ^ cylz(19.8 * S, 0, 400, x=YAWX)
    c = block + ears
    # centre band (+gaps): nothing below the hip axis, teardrop clearance round the thigh knuckle
    # (peak points model-down because the coxa prints top-face-down)
    # (flat roof: it is a floor when the coxa prints upside down, and leaves no sliver at the inner face)
    c = c - (GAPCEN ^ below(HIPZ + KNUCKLE + KN_CLR + 0.3))
    # 45-degree chamfer on the top-outer corner: the lifting thigh passes close here; no thin skin left
    # (35 deg from horizontal in the model = 55 deg from horizontal when printed upside down)
    c = c - halfspace_xz(math.cos(math.radians(35)), math.sin(math.radians(35)), AX + 4.0 * S, ZCT)
    # rev 3.8 yaw horn (real Emax single arm): the horn goes into the coxa from below, then coxa + horn go up onto the
    # spline together and the horn screw is driven from below (before the thigh goes in). The coxa keeps a 2.5 mm lip over
    # the arm plate, so it hangs on the horn; the arm points -Y (104 deg off the leg axis), clear of the hip servo's ear sweep.
    c = c - place(horn_pocket_local(YAW_HORN_DEG, from_outside=False), M_YAW)
    # (below the arm plate the hub hole came within 0.3 of the hip servo's ear-sweep band: widen that band to y 0 instead)
    c = c - (slab_y(0.0, SV_FACE + SV_EAR_Z0 - 0.3) ^ rho_hip(R_SV_EAR + 0.45))
    # hip: horn pocket through the +Y ear (arm 27 deg inward of straight up, under the coxa top), pin in the -Y ear
    c = c - place(horn_pocket_local(HIP_HORN_DEG, peak=(-1, 0)), M_HIP) - spline_groove(HIPZ) - pin_hole(HIPZ)
    c = c - EAR_BAND(rho_hip)                         # rev 3.2: smooth clearance for the hip servo's near ear
    # rev 5.0 (5 Dec): hip horn pry notch beside the horn hub (the 2 Dec one at the arm tip is gone)
    c = c - (place(pry_hub_local(HIP_HORN_DEG), M_HIP) ^ pry_hub_clip())
    return c

def make_thigh():
    base = leg_wall(KNZ - R_EAR, ZH - 0.6) ^ FULL
    t = base ^ (below(HIPZ) + rho_hip(KNUCKLE))
    t = t - (above(HIPZ - R_SLIDE) - CEN)                               # only the centre band near the hip (flat cut)
    t = t - (below(KNZ) - rho_knee(R_EAR)) - below(KNZ - 9.0 * S)          # knee ears: discs, flat 9 mm down (wide bed contact)
    t = t - (GAPCEN ^ gable_y(KNZ + KNUCKLE + KN_CLR + 0.4, x_hi=RO - 2.1))   # knee slot with a pointed roof (rev 3.2: eave starts 2.1 mm in, where the can wall curves away at |y| ~ 13)
    # inner face above the knee: the folding shin sweeps through here; give the cut a 55-degree
    # roof (rising inward) instead of the shin's 30-degree swept surface, keeping the knee ear discs
    ROOF_Z = KNZ + 13.2 * S; XR = 22.0 * S       # (meets the knee-slot gable exactly at x = 22; 1.4 mm above the shin's swept surface: room for the knee lead, which lies on this roof)
    roof = CrossSection([[(X_IN - 8, KNZ - 1), (XR, KNZ - 1), (XR, ROOF_Z), (X_IN - 8, ROOF_Z + 1.43 * (XR - (X_IN - 8)))]])
    t = t - (xz_prism(roof, -BIG, BIG) - (rho_knee(R_EAR) ^ EARS))
    # outer face just below the hip: trimmed to r <= 9.8 so that at full lift it passes under the
    # coxa's yaw-horn cup with a 1.5 mm skin to spare (was a 0.3 mm skin)
    wedge = CrossSection([[(0, 0), (40 * math.cos(math.radians(-42)), 40 * math.sin(math.radians(-42))),
                           (40, 0), (40 * math.cos(math.radians(95)), 40 * math.sin(math.radians(95)))]]).translate([AX, HIPZ])
    t = t - (xz_prism(wedge, -BIG, BIG) - rho_hip(9.0 * S))     # rev 3.2: 9.0 (the yaw cup moved in and down; keeps >1 mm of cup floor)
    t = t - ((xz_prism(wedge, -BIG, BIG) ^ slab_y(-2.6, 2.6)) - rho_hip(7.9 * S))   # rev 3.8: a 5 mm wide groove at r 7.9 so that at
    # high lift this face passes under the yaw horn's screw head (the real horn hangs 1.45 mm lower than the old model's)
    t = t - (CEN ^ above(HIPZ + KN_TOP))
    t = t - pocket(HIPZ, PASS_H_HIP) - bushing(HIPZ) + pocket_ribs(HIPZ)
    # rev 4.4: boss under the hip servo's near ear (keeps the 5 mm groove at r 7.9 S under the yaw horn screw head)
    t = t + (near_ear_zone(HIPZ, rho_hip, C_LO, NEAR_EY) - ((xz_prism(wedge, -BIG, BIG) ^ slab_y(-2.6, 2.6)) - rho_hip(7.9 * S))) - near_pilot(HIPZ)
    t = t - place(horn_pocket_local(KNEE_HORN_DEG, peak=(1, 0)), M_KNEE) - spline_groove(KNZ) - pin_hole(KNZ)   # rev 3.8: real horn
    t = t - (place(pry_hub_local(KNEE_HORN_DEG), M_KNEE) ^ pry_hub_clip())          # rev 5.0 (5 Dec): knee horn pry notch beside the hub
    t = t - EAR_BAND(rho_knee)                        # rev 3.2: smooth clearance for the knee servo's near ear
    return t

def make_shin_full():
    cen = leg_wall(Z0, KNZ + KNUCKLE + 1) ^ CEN ^ (below(KNZ) + rho_knee(KNUCKLE))
    wings = wing_zone()
    skin = sector(RO - SKIN, RO, HALF, Z0, ZH - 0.8) ^ wings
    body = leg_wall(Z0, max(KNZ - R_SLIDE, Z0 + 0.5)) ^ (slab_y(-WING_Y, WING_Y) + sector(RO - SKIN - 0.3, RO + 1, HALF, -BIG, BIG, n=97))
    rings = (chamfered_ring(RO - 5.0, ZH - 3.8, ZH - 0.8) + chamfered_ring(RO - 4.5, KNZ + 16 * S, KNZ + 18.5 * S))
    ring_a = math.degrees(math.asin((WING_Y + 0.2) / (RO - 4.5)))   # rings stop where their inner edge clears |y| = WING_Y
    rings = rings ^ sector(RI, RO + 1, HALF, Z0, ZH) - sector(0.5, RO + 6, ring_a, -BIG, BIG)
    # rev 3.1: solid root for each wing panel inside the can wall, beside the foot block
    root = (box(WROOT_X, RO + 1, WING_Y, RO + 1, Z0, max(WROOT_Z, Z0 + 8.0)) + box(WROOT_X, RO + 1, -RO - 1, -WING_Y, Z0, max(WROOT_Z, Z0 + 8.0))) ^ cylz(RO - 0.01, -1, 200) ^ sector(0.5, RO + 1, HALF, -1, 200)
    s = cen + body + skin + rings + root
    s = s - (CEN ^ above(KNZ + KN_TOP))
    s = s - pocket(KNZ, PASS_H_KNEE, KNEE_CEIL_CLR) - knee_lead_slot(KNZ) - bushing(KNZ) + pocket_ribs_z(KNZ)     # rev 3.8: the knee servo drops in from above (one-piece shin)
    s = s + knee_floor_block(KNZ)                                       # rev 4.4: the near-ear post's dovetail seat
    s = s - PAD_POCKET                                                  # TPU foot pad pocket
    return s

WROOT_X, WROOT_Z = 19.0 * S, 26.0 * S          # solid root of the shin's wing beside the foot block (rev 3.1-3.7: the panel root)
# rev 3.8: ONE-PIECE SHIN (no wing panels, dovetails or latches). The knee servo drops into its pocket from above; the knee
# pin, the knee horn and the far-ear screw go in through small openings in the shin's skin.
KNEE_ASM = 0.0                         # knee angle for fitting the knee horn: straight (at any other angle the window would
                                       # cut the wing in two). The servo is then at its knee-0 pulse (~1500 -+ 340 us), see ASSEMBLY.md
def radial_cut(cs_xz, side, r0=RO - SKIN - 0.6, r1=RO + 1.0, dz=0.2):
    """Opening in the curved skin with walls along the skin's normal (no knife edges): covers every point of the skin
    (r0..r1) whose (x, z) lies inside the (X, Z) region cs_xz, on the +Y (side 1) or -Y (side -1) wing. Built from
    radial sectors one 0.2 mm layer tall (so its sides step like the print layers do)."""
    parts = []
    z_lo, z_hi = cs_xz.bounds()[1], cs_xz.bounds()[3]
    for z in np.arange(z_lo - dz, z_hi + dz, dz):
        strip = cs_xz ^ CrossSection.square([4 * BIG, dz]).translate([-2 * BIG, z])
        for piece in strip.decompose():
            x0, _, x1, _ = piece.bounds()
            if not (-BIG < x0 < r1) or piece.area() < 1e-6: continue    # (empty pieces report infinite bounds)
            t1 = math.degrees(math.acos(max(-1.0, x0 / r1))) + 0.3       # widest angle: smallest x, largest r
            t0 = max(0.0, math.degrees(math.acos(min(1.0, x1 / r0))) - 0.3)
            half, mid = (t1 - t0) / 2, side * (t0 + t1) / 2
            parts.append(sector(r0, r1, half, z, z + dz, n=max(3, int(half))).rotate([0, 0, mid]))
    m = Manifold.batch_boolean(parts, OpType.Add)
    return m ^ (slab_y(WING_Y - 0.3, BIG) if side > 0 else slab_y(-BIG, -WING_Y + 0.3))   # wings only, never the centre band

def knee_access():
    """Openings in the shin's wings: horn window (+Y wing, horn outline + 0.3, at knee KNEE_ASM, running out through the
    wing's radial edge), pin hole (-Y wing, 7.2 mm) and far-ear screwdriver hole (+Y wing, 5 mm), all lined up with Y
    (the direction the parts and tools travel) and cut along the skin's normal. Round holes have 45-degree peaks (the
    shin prints upright)."""
    def xz(cs_local):          # servo-local (x along the leg, y radial) -> leg-frame (X, Z) at the knee
        return cs_local.transform([[0, 1, AX], [1, 0, KNZ]])
    win = xz(horn_outline(0.3).rotate(KNEE_HORN_DEG))            # (KNEE_ASM = 0: thigh and shin frames coincide)
    win = win + CrossSection.square([BIG, HORN_ARM_L + HORN_STUB_R + 1.5]).translate([AX, KNZ - HORN_STUB_R - 1.0])
    win = win + xz(pry_outline(PRY_TIP_KNEE[0], 0.3).rotate(KNEE_HORN_DEG))   # rev 5.0 (2 Dec, for the old tip notch; kept so the shin needs no reprint)
    def tear(r, x0, z0):
        return CrossSection.circle(r, 48).translate([x0, z0]) + CrossSection([[(x0 - r * 0.7071, z0 + r * 0.7071), (x0 + r * 0.7071, z0 + r * 0.7071), (x0, z0 + r * 1.4142)]])
    # rev 4.4 (20 Nov, Sid: the screwdriver did not fit the 5 mm hole): a 7.8 mm slot that runs out through the wing's
    # radial edge (the hole would have left a sliver there). 3.9 is the most that clears the spine (x <= SPINE_X).
    zs = KNZ + SV_HOLES[0]
    slot = CrossSection.circle(SD_R, 64).translate([AX, zs]) + CrossSection.square([BIG, 2 * SD_R]).translate([AX, zs - SD_R])
    # rev 4.4: the near-ear screw is driven through the horn window too; widen the window to the same 7.8 there
    near = CrossSection.circle(SD_R, 64).translate([AX, KNZ + SV_HOLES[1]])
    return radial_cut(win + slot + near, 1) + radial_cut(tear(3.6, AX, KNZ), -1)

# rev 3.10: SPINES behind the shin's skin openings. Sid's printed rev 3.8/3.9 shin snapped at the horn window: beside the
# window only a 2.4 mm skin strip ~3.5 mm wide (8.4 mm2) held the whole upper wing, for 18 mm (and the far-ear screwdriver
# hole made a second neck below it). Each spine fills the empty space between the skin and the centre band's side face,
# on the inner side of the opening (x <= SPINE_X, clear of the horn window by 0.75 and the pin hole by 0.4), from the
# solid wing root up past the stiffening ring. It stays at |y| >= WING_Y, where nothing else ever goes (the thigh, coxa,
# horn and pins live inside |y| <= 16.95; the horn screw head at 17.4 is inside the window), so no fit or clearance
# changes. 45-degree cone underside (prints without support) and a 45-degree taper on top (no sharp step in stiffness).
SPINE_X = AX - HORN_STUB_R - 0.3 - 0.8
SPINES = ((1, max(26.0 * S, Z0 + 4.0), 84.0 * S), (-1, max(38.0 * S, Z0 + 4.0), 80.0 * S))   # rev 5.0: never below the new floor       # (side, bottom, top): +Y horn-window wing, -Y pin-hole wing
def shin_spine(side, z0, z1):
    rs = RO - SKIN                                     # skin inner face
    blk = leg_wall(Z0 + 2.0, ZH - 3.0) ^ box(X_IN, SPINE_X, *((WING_Y, RO + 1) if side > 0 else (-RO - 1, -WING_Y)), Z0 + 2.0, ZH - 3.0)
    # rev 4.0: 45-degree end chamfers rising towards the centre band along Y (were cones about the can axis: at the 1.27x
    # scale those met the spine's side face at 57 degrees, a knife edge). A plane whose normal has no X part meets the
    # spine's X faces at 90 degrees and its inner Y face at 135 degrees.
    yf = RO + 0.5                                      # the chamfer starts outside the skin: no flap where it meets the skin
    def yz_prism(pts):                                 # polygon in (|y|, z), extruded along X, mirrored to this side
        c = CrossSection([[(side * y, z) for y, z in pts][::side]])
        return c.extrude(4 * BIG).transform([[0, 0, 1, -2 * BIG], [1, 0, 0, 0], [0, 1, 0, 0]])
    d = yf - WING_Y                                    # the planes pass through (WING_Y, z0) and (WING_Y, z1): same span at the inner edge
    z0, z1 = z0 - d, z1 + d
    blk = blk ^ cylz(RO - 0.5, max(Z0 + 2.0, z0 - 1), min(ZH - 3.0, z1 + 1))   # overlaps 1.9 mm into the skin, never reaches the outer face
    under = yz_prism([(yf + 50, z0 - 50), (yf - 60, z0 + 60), (yf - 60, -BIG), (yf + 50, -BIG)])   # below z = z0 + (yf - |y|)
    over = yz_prism([(yf + 50, z1 + 50), (yf + 50, BIG), (yf - 60, BIG), (yf - 60, z1 - 60)])       # above z = z1 - (yf - |y|)
    return blk - under - over

def seam_feet():
    """rev 4.4: the shin prints on its flat inner face. The wings' seam edges end 0.7 mm above that plane, so each gets a
    2 mm foot down to the bed (inside the leg's sector, under the skin)."""
    f = box(X_IN, X_IN + 2.0, 31.0, RO, Z0, ZH - 0.8) + box(X_IN, X_IN + 2.0, -RO, -31.0, Z0, ZH - 0.8)
    return f ^ leg_wall(Z0, ZH - 0.8) ^ cylz(RO - 0.01, -1, 200)

def make_shin():
    return ((make_shin_full() + seam_feet() + U(*[shin_spine(*a) for a in SPINES])) - knee_access()) ^ xmore(X_IN)

PAD_POCKET = sector(21.5 * S, RO - 3.0, 46, Z0 - 1, Z0 + 1.5, n=83) ^ xmore(X_IN + 2.0) ^ slab_y(-12.0 * S, 12.0 * S)   # rev 3.1: narrower, clear of the dovetails
def make_foot_pad():
    return sector(21.5 * S + 0.2, RO - 3.2, 45.5, Z0, Z0 + 1.5, n=83) ^ xmore(X_IN + 2.2) ^ slab_y(-12.0 * S + 0.2, 12.0 * S - 0.2)

LEG_ANGLES = [30.0, 150.0, 270.0]

YAW_WALL_T = 1.6   # rev 3.4: yaw-servo retaining walls (top stays under the lead exit at z 123.7)
YAW_SQUEEZE = POCKET_SQUEEZE              # rev 3.7: same printer, same squeeze as the leg pockets (rev 3.4 had 0.11)
YAW_RIB_X = (-15.5, 2.0)                  # crush ribs near both case ends
YAW_RIB_H = (SV_W / 2 + CLR + 0.05) - (SV_W_REAL / 2 - YAW_SQUEEZE)   # rib height into the 0.3 gap (0.64 at 0.30 squeeze)
def yaw_ribs():
    """Vertical crush ribs on the yaw walls' inner faces (servo-local frame), 45-degree tapers at both ends so they
    lead the case in and print without an overhang. They grip the full-width case above the ears."""
    yo = SV_W / 2 + CLR + 0.05
    z0, z1 = SV_EAR_Z0 - 0.4, YAW_FACE - YAW_WALL_TOP + 0.6        # local z: from just above the ears to under the wall top
    r = Manifold()
    for sy in (-1, 1):
        for x in YAW_RIB_X:
            y0, y1 = sy * (yo + 0.01), sy * (yo - YAW_RIB_H)
            pts = [(x + dx, y0, z) for dx in (-0.6, 0.6) for z in (z0, z1)] + \
                  [(x + dx, y1, z) for dx in (-0.2, 0.2) for z in (z0 - YAW_RIB_H, z1 + YAW_RIB_H)]
            r = r + Manifold.hull_points(pts)
    return r

DECK_Z = 170.0                 # deck ledge top (rev 3.2: +0.5, the real yaw servos are 0.4 taller in the hub). rev 5.0: the partition sits here
# rev 5.0 (Sid): a printed PARTITION between the yaw servos and the electronics. It drops onto the deck ledge, has a wire
# slot beside the centre (over the leg-lead column), three rim notches (yaw leads) and three posts that carry the ring board.
PART_T, PART_GAP = 1.6, 2.4    # partition thickness; gap under the ring board (solder joints, wires running to the notches)
BOARD_Z = DECK_Z + PART_T + PART_GAP   # ring board underside (rev 4.7: on the ledge at DECK_Z)
BOARD_R = 29.0 * S             # ring board radius (36.8, as rev 4.7)
POST_R_AT, POST_D = 34.0, 5.0
POST_ANG = (-90.0, 20.0, 160.0)
WIRE_SLOT = (-6.5, 6.5, -17.0, 0.0)    # x0, x1, y0, y1: keyhole from the centre (Ø13 round end) over the leg-lead column (r 10)
WIRE_R = 6.5
def wire_hole(z0, z1):
    return box(*WIRE_SLOT, z0, z1) + cylz(WIRE_R, z0, z1, seg=48)
def make_partition():
    r = RO - 1.6 - 0.3                         # 0.3 clearance in the hub bore
    p = cylz(r, DECK_Z, DECK_Z + PART_T, seg=128)
    p = p - wire_hole(DECK_Z - 1, DECK_Z + 3)                                                # centre hole + wire slot (one keyhole, no slivers)
    for a in LEG_ANGLES:                                                                    # rim notches for the yaw leads
        p = p - box(r - 4.0, r + 2, -3.5, 3.5, DECK_Z - 1, DECK_Z + 3).rotate([0, 0, a + 60])
    p = p - box(-5.5, 5.5, -RO - 7, -r + 3.0, DECK_Z - 1, DECK_Z + 3)                       # USB plug side: notch for the plug overmould
    for a in POST_ANG:
        c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
        post = cylz(POST_D / 2, DECK_Z + PART_T - 0.01, BOARD_Z, x=POST_R_AT * c, y=POST_R_AT * s_, seg=32)
        p = p + post - cylz(0.8, DECK_Z - 1, BOARD_Z + 1, x=POST_R_AT * c, y=POST_R_AT * s_, seg=16)   # M2 self-tapper pilot
    # 0.5 mm chamfer on the bottom edge (elephant's foot)
    p = p - (cylz(r + 2, DECK_Z - 0.01, DECK_Z + 0.5) - cylz(r - 0.5, DECK_Z - 0.01, DECK_Z + 0.5, r2=r))
    return p
def make_hub():
    wall = cylz(RO, ZH, LIDZ) - cylz(RO - 1.6, ZH + 2.0, LIDZ + 1)
    hub = wall
    hub = hub - cylz(8.0 * S, ZH - 1, ZH + 3)          # floor: central lead hole (all 6 leg leads)
    # rev 3.2 yaw cradles for the real ES9051: both ears screwed down onto posts (screws driven from above, before the
    # deck goes in); the gearbox step sits in a close-fitting hole through the floor, which locates the servo.
    hv = YAW_FACE - ZH - 1.5                          # servo-local z of a point 1.5 mm into the floor
    w = SV_W / 2 + CLR
    # rev 3.4: a retaining wall along each long side of the case, and a solid saddle under each ear in place of the
    # bare post. The walls take the yaw reaction torque and any rocking in bearing, so the ear screws only hold the
    # servo down. Crush ribs near the case ends take up the clearance (the servo still drops in from above).
    yo = w + 0.05                                     # walls' inner faces (0.3 clearance to the case)
    wz = YAW_FACE - YAW_WALL_TOP                      # servo-local z of the wall top
    keep = cylz(RO - 0.8, ZH - 1, LIDZ)               # anything that reaches the hub wall merges into it, never through it
    for a in LEG_ANGLES:
        loc = Manifold()
        for hx in SV_HOLES:
            loc = loc + cylz(2.0, SV_EAR_Z1, hv, x=hx, seg=40)
        for sy in (-1, 1):
            loc = loc + box(SV_EAR_X0 - 0.3, SV_EAR_X1 + 0.3, *sorted((sy * yo, sy * (yo + YAW_WALL_T))), wz, hv)
        loc = loc + box(SV_EAR_X0 - 0.3, -(SV_L - SV_SHAFT) - 0.3, -yo - YAW_WALL_T, yo + YAW_WALL_T, SV_EAR_Z1, hv) \
                  + box(SV_SHAFT + 0.3, SV_EAR_X1 + 0.3, -yo - YAW_WALL_T, yo + YAW_WALL_T, SV_EAR_Z1, hv)
        for hx in SV_HOLES:
            loc = loc - cylz(0.8, SV_EAR_Z1 - 0.01, SV_EAR_Z1 + 5.0, x=hx, seg=24)   # pilot for the ear screw
        hub = hub + (place(loc, M_YAW).rotate([0, 0, a]) ^ keep)
        cut = cylz(SV_STEP_R + 0.35, -0.5, SV_TOP + 3, seg=96) \
            + box(SV_STEP_X0 - 0.35, 0, -SV_W / 2 - 0.35, SV_W / 2 + 0.35, -0.5, SV_TOP + 3)   # rev 4.1: D-shaped step locates the servo
        env = box(-(SV_L - SV_SHAFT) - 0.3, SV_SHAFT + 0.3, -w - 0.05, w + 0.05, -SV_H - 0.3, 0.0) \
            + box(SV_EAR_X0 - 0.3, SV_EAR_X1 + 0.3, -w - 0.05, w + 0.05, SV_EAR_Z0 - 0.3, SV_EAR_Z1 - 0.01)   # servo envelope + ears
        hub = hub - place(cut + env, M_YAW).rotate([0, 0, a])
        hub = hub + place(yaw_ribs(), M_YAW).rotate([0, 0, a])
    # 45-degree bevel on the bottom outer edge: the thigh's outer face passes here at full (120 deg) lift
    BEV = 3.5 * S                                   # rev 4.0: scaled (rev 3.2: 3.5 mm (the moved hip/yaw axes swing the thigh 1.5 mm further out)
    hub = hub - (cylz(RO + 5, ZH - 1, ZH + BEV) - cylz(RO - BEV, ZH - 1.0, ZH + 0.0001) - cylz(RO - BEV, ZH, ZH + BEV, r2=RO))
    # 45-degree fillet inside the wall, parallel to the bevel: keeps the wall 1.6 thick where it meets the floor
    za = ZH + 1.9                                   # just inside the floor
    ra = RO - BEV - 1.6 * math.sqrt(2) + (za - ZH)  # fillet's inner radius there (1.6 mm normal to the bevel)
    zb = za + (RO - 1.6 - ra)                       # where it meets the wall's inner face
    hub = hub + (cylz(RO - 1.59, za, zb) - cylz(ra, za - 0.01, zb + 0.5, r2=ra + (zb + 0.5 - za + 0.01)))
    # deck ledge under the ring board
    hub = hub + (cylz(RO - 1.0, DECK_Z - 3.0, DECK_Z) - cylz(RO - 3.6, DECK_Z - 1.0, DECK_Z + 0.01)
                 - cylz(RO - 1.6, DECK_Z - 3.01, DECK_Z - 1.0, r2=RO - 3.6))   # 1 mm land + 45-deg underside
    # (rev 3.2: no ToF window or bracket below the deck: the yaw servos' ear plates now use that part of the wall)
    # rear USB-C port (theta = 270) and power switch slot (theta = 210)
    usb_z = BOARD_Z + 1.6 + 2.8                      # USB-C connector centre
    hub = hub - box(-6.6, 6.6, -RO - 7, -RO + 7.1, usb_z - 3.6, usb_z + 3.6)  # admits a typical 12 x 6.5 mm plug overmould
    hub = hub - box(-4.8, 4.8, RO - 7.1, RO + 7, BOARD_Z + 1.6 + 0.2, BOARD_Z + 1.6 + 3.8).rotate([0, 0, 120])   # switch slot, above the deck
    return hub

def make_lid():
    """Prints upside down: flat top on the bed, 1.6 mm walls, no overhang over 45 degrees."""
    zc0, zc1, rt = H - 12.2 * S, H - 3.6 * S, 27.4 * S        # rev 4.0: the rev 3 lid shape, scaled
    outer = U(cylz(RO, LIDZ, zc0), cylz(RO, zc0, zc1, r2=rt), cylz(rt, zc1, H))
    inner = U(cylz(RO - 1.6, LIDZ - 1, zc0), cylz(RO - 1.6, zc0, zc1, r2=rt - 1.6), cylz(rt - 1.6, zc1, H - 1.6))
    lid = outer - inner
    # engraved details on the top face (0.4 deep): rim groove and pull-tab outline
    lid = lid - (cylz(rt - 1.8, H - 0.4, H + 1) - cylz(rt - 2.4, H - 0.5, H + 1.1))
    tab = (CrossSection.circle(5.5, 40).translate([0, 4]) + CrossSection.square([7, 12], True).translate([0, -2]))
    tab_in = (CrossSection.circle(4.9, 40).translate([0, 4]) + CrossSection.square([6.4, 11.4], True).translate([0, -2]))
    lid = lid - (tab - tab_in).extrude(1).translate([0, 2, H - 0.4])
    lid = lid - (CrossSection.circle(2.8, 32).translate([0, 6])).extrude(1).translate([0, 0, H - 0.4])
    # spigot into the hub bore, joined to the skirt by a ledge with a 45-degree underside
    ledge = cylz(RO - 1.5, LIDZ, LIDZ + 1.7) - cylz(RO - 3.3, LIDZ - 0.01, LIDZ + 1.71, r2=RO - 1.6)
    spig = cylz(RO - 1.7, LIDZ - 4.0, LIDZ + 0.01) - cylz(RO - 3.3, LIDZ - 4.1, LIDZ + 0.1)
    return lid + ledge + spig

def make_deck_pcb():
    d = cylz(BOARD_R, BOARD_Z, BOARD_Z + 1.6, seg=96) - cylz(6.0, BOARD_Z - 1, BOARD_Z + 3)   # 12 mm lead hole (rev 5.0: + the keyhole below)
    d = d - box(-5.5, 5.5, -RO - 7, -BOARD_R + 1.0, BOARD_Z - 1, BOARD_Z + 3)   # USB notch clearance
    d = d - wire_hole(BOARD_Z - 1, BOARD_Z + 3)                                 # rev 5.0: same keyhole as the partition
    return d

# ---------------------------------------------------------------- electronics (vitamins)
def make_electronics():
    e = {}
    z0 = BOARD_Z + 1.6
    # XIAO ESP32S3 Plus 21 x 17.8, USB-C pointing at the rear port (-Y)
    dy = -(29.0 * S - 29.0)
    board = box(-8.9, 8.9, -29.9 + dy, -8.9 + dy, z0, z0 + 1.2)
    shield = box(-6.0, 6.0, -21.8 + dy, -10.8 + dy, z0 + 1.2, z0 + 3.4)
    usbc = box(-4.5, 4.5, -30.3 + dy, -23.3 + dy, z0 + 1.2, z0 + 4.4)
    e["mcu"] = board + shield + usbc
    # rev 4.0: 2S LiPo pouch (envelope 14 x 30 x 45, e.g. 7.4 V 450-600 mAh; check yours) on a shelf above the deck parts
    # rev 5.0: room for the REAL parts: 2S pack up to 57 x 31 x 14 on a 1.6 shelf 10 mm above the board (board parts <= 10 tall)
    e["battery"] = box(-15.5, 15.5, -28.5, 28.5, z0 + 11.6, z0 + 25.6)
    # rev 5.0: Pololu D42V55F6 (6 V 5.5 A), 25.4 x 25.4 (rev 4.7 CAD had 17.8 x 17.8)
    e["buck"] = box(-12.7, 12.7, 6.0, 31.4, z0, z0 + 6.0)
    cap = cylz(5.0, z0, z0 + 10.0, x=14.0, y=-22.0, seg=32)       # rev 5.0: 1000 uF 10 V low-ESR, 10 dia (8x10 or 10x16 lying down)
    e["capacitor"] = cap
    # slide switch (theta 210) on the ring board's rim; its lever pokes through the hub wall above the deck
    e["switch"] = box(-4.3, 4.3, 29.0 * S - 3.0, 29.0 * S + 1.0, z0 + 0.3, z0 + 3.7).rotate([0, 0, 120])
    e["pcb"] = make_deck_pcb()
    return e

# ---------------------------------------------------------------- build
coxa = make_coxa()
thigh = make_thigh()
shin = make_shin()                                   # rev 3.8: one piece
knee_post = make_knee_post()                         # rev 4.4: separate near-ear post (x3)
pivot_pin = make_pivot_pin()
pad = make_foot_pad()
hub = make_hub()
lid = make_lid()
elec = make_electronics()
partition = make_partition()
servo_hip   = {k: place(v, M_HIP) for k, v in servo_local(horn_deg=HIP_HORN_DEG).items()}
servo_knee  = {k: place(v, M_KNEE) for k, v in servo_local(horn_deg=KNEE_HORN_DEG).items()}
servo_yaw   = {k: place(v, M_YAW) for k, v in servo_local(horn_deg=YAW_HORN_DEG).items()}   # rev 3.8: arm points -Y (107 deg) in the coxa

# ---------------------------------------------------------------- swept-motion reliefs
KNEE_MAX, LIFT_MAX = 120.0, 120.0
INFL = 0.35          # running clearance left by the swept cuts

def about_y(m, p, deg):
    return m.translate([-p[0], 0, -p[1]]).rotate([0, deg, 0]).translate([p[0], 0, p[1]])
def about_z(m, x, deg):
    return m.translate([-x, 0, 0]).rotate([0, 0, deg]).translate([x, 0, 0])
def inflate(m, d=INFL):
    out = m
    for v in ([d, 0, 0], [-d, 0, 0], [0, d, 0], [0, -d, 0], [0, 0, d], [0, 0, -d]):
        out = out + m.translate(v)
    return out
def carve(target, m, fn, a0, a1, step=3.0):
    n = int(math.ceil((a1 - a0) / step)) + 1
    for i in range(n):
        target = target - fn(m, a0 + (a1 - a0) * i / (n - 1))
    return target

# 1) knee: the thigh gives way to the folding shin (+ its servo), with clearance
EAR_HEADS = U(*[cylz(2.0, SV_EAR_Z1 - 0.01, SV_EAR_Z1 + 1.6, x=hx, seg=24) for hx in SV_HOLES])   # rev 4.4: M2 pan heads on both ears (servo-local)
BODY_ONLY = lambda sv: sv["case"] + sv["heads"] - slab_y(SV_FACE + SV_STEP + 0.02, BIG)   # case + ears + step (+ ear screw heads), without the coaxial boss
import hashlib, pickle
_SRC = open(os.path.abspath(__file__), "rb").read()
_SRC = _SRC[:_SRC.index(b"# ---------- printable STLs")]
_HASH = hashlib.sha1(_SRC + f"{SHIN_L:.3f}/{ELEC_ADD:.3f}".encode()).hexdigest()[:12]   # rev 5.0: the env parameters change the carve
_CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), f".parts_cache_{SHIN_L:.1f}_{ELEC_ADD:.1f}.pkl")
def _to_arrays(m):
    mm = m.to_mesh(); return (np.asarray(mm.vert_properties)[:, :3].copy(), np.asarray(mm.tri_verts).copy())
def _from_arrays(a):
    from manifold3d import Mesh
    return Manifold(Mesh(vert_properties=np.asarray(a[0], dtype=np.float32), tri_verts=np.asarray(a[1], dtype=np.uint32)))
_cached = None
if os.path.exists(_CACHE):
    try:
        _c = pickle.load(open(_CACHE, "rb"))
        if _c.get("hash") == _HASH: _cached = _c
    except Exception:
        _cached = None
if _cached:
    thigh, coxa = _from_arrays(_cached["thigh"]), _from_arrays(_cached["coxa"])
else:
  thigh = carve(thigh, inflate(make_shin_full() + knee_post + BODY_ONLY(servo_knee)),   # same outside as the split shin, fewer triangles
                lambda m, a: about_y(m, (AX, KNZ), a), 0, KNEE_MAX)
# 2) hip: the coxa gives way to the lifting thigh (+ its servo)
  coxa = carve(coxa, inflate(thigh + BODY_ONLY(servo_hip)), lambda m, a: about_y(m, (AX, HIPZ), -a), 0, LIFT_MAX)
  pickle.dump({"hash": _HASH, "thigh": _to_arrays(max(thigh.decompose(), key=lambda m: m.volume())),
               "coxa": _to_arrays(max(coxa.decompose(), key=lambda m: m.volume()))}, open(_CACHE, "wb"))
  _c = pickle.load(open(_CACHE, "rb"))           # rev 3.5: use the float32 round trip on a fresh build too (same STLs either way)
  thigh, coxa = _from_arrays(_c["thigh"]), _from_arrays(_c["coxa"])
for _n, _m in (("thigh", thigh), ("coxa", coxa), ("shin", shin), ("hub", hub), ("lid", lid)):
    _p = sorted(x.volume() for x in _m.decompose())
    print(f"pieces {_n}: {len(_p)}  smallest dropped {[round(v, 2) for v in _p[:-1]]} mm3")
thigh = max(thigh.decompose(), key=lambda m: m.volume())
coxa = max(coxa.decompose(), key=lambda m: m.volume())
# (no simplify: it left micro non-manifold edges)

PARTS = {"coxa": coxa, "thigh": thigh, "shin": shin, "pivot_pin": pivot_pin, "foot_pad": pad, "hub": hub, "lid": lid}
for k, v in PARTS.items():
    print(f"{k:9s} vol {v.volume()/1000:7.2f} cm3  genus {v.genus()}  tris {v.num_tri()}")

def to_trimesh(m):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    return trimesh.Trimesh(v, f, process=False)

def save(m, path, on_bed=False):
    """Export an STL that reloads as ONE watertight body. STL stores float32, which can collapse vertices a few
    microns apart into non-manifold edges; if that happens, merge slivers at a slightly larger tolerance and retry."""
    for tol in (1e-4, 5e-4, 2e-3, 5e-3):
        mm = m.simplify(tol)
        t = to_trimesh(mm)                  # manifold mesh is already indexed and closed
        t.vertices = np.asarray(t.vertices, dtype=np.float64)
        if on_bed:                          # shift in float64 (shifting the float32 manifold collapsed near-coincident vertices)
            t.apply_translation([0, 0, -t.bounds[0][2]])
        t.export(path)
        r = trimesh.load(path)
        if r.is_watertight and len(r.split(only_watertight=False)) == len(mm.decompose()):   # (viewer meshes may hold several separate parts)
            return
    print("WARNING: not watertight after cleanup:", path)

# ---------- printable STLs, each already in its print orientation
# ---------- lid snap (4 Dec 2026, Sid: the rev 5.0 lid sits loose on its plain 4 mm spigot). Three spring fingers hang
# from the lid's spigot (at 60/180/300 deg, clear of the USB port at 270 and the switch at 210). Each has a bump on its
# tip that clicks into a ring groove inside the hub bore; the groove's 45-degree top face is set 0.1 into the bump, so
# the fingers stay slightly flexed and pull the lid down onto the hub (no rattle). Pull straight up to open: the bump
# and groove both have 45-degree release faces. In an OLD (no-groove) hub the same lid is a sprung press fit.
LID_SNAP = os.environ.get("CANBOT_LIDSNAP", "1") != "0"
SN_ANG = (60.0, 180.0, 300.0)
SN_RI, SN_RO = RO - 3.3, RO - 1.7         # finger = the spigot wall (38.75 .. 40.35), 1.6 thick
SN_W = 10.0                               # finger width (mm, at the outer face)
SN_SLOT = 0.8                             # slots either side, through the spigot ring, up to the ledge
SN_LEN = 9.0                              # finger hangs LIDZ .. LIDZ - 9 (flex length 9 -> ~1 % strain at 0.35 deflection)
SN_BUMP = 0.45                            # bump height over the finger face (bore 0.10 + 0.35 snap)
BORE = RO - 1.6                           # hub bore radius 40.45
SN_GROOVE_R = BORE + 0.55                 # groove depth 0.55 (hub wall 1.05 there)
def _rev(prof):
    return Manifold.revolve(CrossSection([prof]), 192)
def snap_fingers():
    hw = math.degrees(SN_W / 2 / SN_RO); hs = math.degrees((SN_W / 2 + SN_SLOT) / SN_RO)
    zb = LIDZ - SN_LEN
    # bump (r, z-LIDZ): 30-deg lead-in from the tip, flat, 45-deg release above
    z1 = -SN_LEN + 0.4; z2 = z1 + SN_BUMP / math.tan(math.radians(30)); z3 = -7.4; z4 = z3 + SN_BUMP
    k30, e = math.tan(math.radians(30)), 0.3      # ramps run 0.3 into the finger (no faces on its surface)
    bump = _rev([(SN_RI + 0.2, LIDZ + z1 - e * 1.733), (SN_RO - e, LIDZ + z1 - e * 1.733), (SN_RO + SN_BUMP, LIDZ + z2), (SN_RO + SN_BUMP, LIDZ + z3),
                 (SN_RO - e, LIDZ + z4 + e), (SN_RI + 0.2, LIDZ + z4 + e)])
    add, cut = Manifold(), Manifold()
    for a in SN_ANG:
        f = sector(SN_RI + 0.03, SN_RO - 0.03, hw, zb, LIDZ - 3.5, n=40) + (bump ^ sector(SN_RI, SN_RO + 1, hw - 0.4, zb, LIDZ, n=40))
        slots = sector(SN_RI - 0.5, SN_RO + 0.5, hs, LIDZ - 4.2, LIDZ + 0.5, n=40) - sector(SN_RI - 1, SN_RO + 1, hw, LIDZ - 5, LIDZ + 1, n=40)
        add = add + f.rotate([0, 0, a]); cut = cut + slots.rotate([0, 0, a])
    return add, cut
def snap_groove():
    # (r, z-LIDZ): flat floor at -9.0, full depth up to -7.7, then 45 deg up to the bore at -7.15 (0.1 into the bump)
    zb = -SN_LEN; zr = -7.7; zt = zr + (SN_GROOVE_R - BORE)
    return _rev([(BORE - 0.5, LIDZ + zb), (SN_GROOVE_R, LIDZ + zb), (SN_GROOVE_R, LIDZ + zr), (BORE - 0.3, LIDZ + zt + 0.3), (BORE - 0.5, LIDZ + zt + 0.3)])
def lid_pry_notch():
    # fingernail notch in the lid's bottom outer edge at the back (above the USB port): 8 wide, 0.8 tall, 0.8 deep
    return (sector(RO - 0.8, RO + 1, math.degrees(4.0 / RO), LIDZ - 0.01, LIDZ + 0.8, n=24)).rotate([0, 0, 270])
if LID_SNAP:
    lid_rev50 = lid; hub_rev50 = hub
    _add, _cut = snap_fingers()
    lid = (lid - _cut) + _add - lid_pry_notch()
    hub = hub - snap_groove()
    PARTS.update({"lid": lid, "hub": hub})
    for k in ("lid", "hub"):
        v = PARTS[k]; print(f"lidsnap {k:6s} vol {v.volume()/1000:7.2f} cm3  genus {v.genus()}  pieces {len(v.decompose())}")
# ---------- zip-tie grid (4 Dec 2026, Sid: "holes all over the place so I can use zip ties for mounting boards").
# Round 4.2 mm holes on an 8 mm square grid across the partition (takes 2.5 and 3.6 mm ties either way; 3.8 mm webs).
# A hole is kept only if it stays >= 1.5 mm from the keyhole, the yaw-lead and USB notches and the posts, and inside the
# deck ledge's land (r 38.45), so the rim still sits fully on the ledge. >= 8 mm of free space under the plate everywhere.
ZIPTIE = os.environ.get("CANBOT_ZIPTIE", "1") != "0"
ZT_D, ZT_PITCH, ZT_MIN_WEB = 4.2, 8.0, 1.5
def ziptie_holes():
    keep_out = wire_hole(DECK_Z - 2, DECK_Z + 4)
    r = RO - 1.6 - 0.3
    for a in LEG_ANGLES:
        keep_out = keep_out + box(r - 4.0, r + 2, -3.5, 3.5, DECK_Z - 2, DECK_Z + 4).rotate([0, 0, a + 60])
    keep_out = keep_out + box(-5.5, 5.5, -RO - 7, -r + 3.0, DECK_Z - 2, DECK_Z + 4)
    for a in POST_ANG:
        keep_out = keep_out + cylz(POST_D / 2, DECK_Z - 2, DECK_Z + 4, x=POST_R_AT * math.cos(math.radians(a)), y=POST_R_AT * math.sin(math.radians(a)), seg=32)
    holes = Manifold(); n = 0
    rmax = (RO - 3.6) - ZT_D / 2 - 1.0
    for i in range(-6, 7):
        for j in range(-6, 7):
            x, y = i * ZT_PITCH, j * ZT_PITCH
            if math.hypot(x, y) > rmax: continue
            probe = cylz(ZT_D / 2 + ZT_MIN_WEB, DECK_Z - 1, DECK_Z + 3, x=x, y=y, seg=32)
            if (probe ^ keep_out).volume() > 1e-6: continue
            holes = holes + cylz(ZT_D / 2, DECK_Z - 1, DECK_Z + PART_T + 1, x=x, y=y, seg=32); n += 1
    return holes, n
if ZIPTIE:
    partition_plain = partition
    _zh, ZT_N = ziptie_holes()
    partition = partition - _zh
    if "partition" in PARTS: PARTS["partition"] = partition
    print(f"ziptie partition: {ZT_N} holes, vol {partition.volume()/1000:.2f} cm3 (was {partition_plain.volume()/1000:.2f}), genus {partition.genus()}, pieces {len(partition.decompose())}")
# ---------- toughening (5 Dec 2026, Sid: the printed rev 5.0 hub's yaw-servo walls snapped off while pushing the servos in,
# "a very brittle joint", and the snap-lid fingers broke the moment the lid went on). Both parts print with their walls /
# fingers vertical, so any sideways push bends them ACROSS the layer lines, where PLA is weakest; and both had thin roots
# with sharp corners. Fit faces are unchanged (wall inner faces, crush ribs, saddles, bore, bump, preload); only material
# behind them and the finger's bending geometry change.
#  * yaw walls: 1.6 mm straight plate -> tapered 3.2 at the floor to 2.2 at the top, a 3 mm 45-deg fillet at the floor,
#    and a buttress fin behind each crush rib (where the case pushes), all clipped clear of the other servos' drop-in
#    paths, the leads, the leg-lead column and the ear-screw screwdriver paths.
#  * lid fingers: 9 mm long, 1.6 thick, square slot ends (~1.0 % strain, across layers) -> 14 mm long, tapered 1.5 -> 1.0,
#    8 mm wide, round-ended slots and a fillet at the root (~0.33 % strain). The groove moves down with the bump; same
#    0.45 bump, 0.35 snap, 0.1 preload. The hub bore gets a 0.6 mm lead-in chamfer so a tilted lid is guided in.
TOUGH = os.environ.get("CANBOT_TOUGH", "1") != "0"
YW_T0, YW_T1 = 3.2, 2.2          # yaw wall thickness at the floor / at the top (rev 5.0: 1.6 straight)
YW_FIL = 3.0                     # 45-deg fillet at the wall root, outer side
YW_FIN_X = (-15.5, -6.75, 2.0)   # buttress fins (servo-local x): behind both crush ribs and mid-case
YW_FIN_W, YW_FIN_OUT = 2.4, 5.0  # fin thickness along the case; how far it reaches out at the floor
def yaw_reinforce_local():
    yo = SV_W / 2 + CLR + 0.05
    zf = YAW_FACE - (ZH + 2.0)          # floor top (servo-local z, +2.2)
    hv = YAW_FACE - ZH - 1.5            # 1.5 into the floor
    wz = YAW_FACE - YAW_WALL_TOP        # wall top (-20.0)
    x0, x1 = SV_EAR_X0 - 0.3, SV_EAR_X1 + 0.3
    m = Manifold()
    for sy in (-1, 1):
        Y = lambda v: sy * v
        wall = Manifold.hull_points([(x, Y(y), z) for x in (x0, x1) for (y, z) in ((yo, hv), (yo + YW_T0, hv), (yo, wz), (yo + YW_T1, wz))])
        fil = Manifold.hull_points([(x, Y(y), z) for x in (x0, x1) for (y, z) in ((yo, hv), (yo + YW_T0 + YW_FIL, hv), (yo + YW_T0 + YW_FIL, zf),
                                                                                    (yo + YW_T0, zf - YW_FIL), (yo, zf - YW_FIL))])
        m = m + wall + fil
        for fx in YW_FIN_X:
            m = m + Manifold.hull_points([(fx + dx, Y(y), z) for dx in (-YW_FIN_W / 2, YW_FIN_W / 2)
                                          for (y, z) in ((yo, hv), (yo + YW_T0 + YW_FIN_OUT, hv), (yo + YW_T0 + YW_FIN_OUT, zf),
                                                         (yo + YW_T1 + 0.6, wz + 1.0), (yo, wz))])
    return m
def yaw_keepout_local(up=80.0):
    """What the reinforcement must never fill: this servo's (and, placed, every other servo's) drop-in path from above
    (case + ears + lead, inflated 0.3), and the 4 mm screwdriver paths to both ear screws (with 0.3 spare)."""
    w = SV_W / 2 + CLR + 0.05 + 0.3
    sv = servo_local(horn=False)
    lead_bb = sv["lead"].bounding_box()
    k = box(-(SV_L - SV_SHAFT) - 0.6, SV_SHAFT + 0.6, -w, w, -up, 0.0) \
        + box(SV_EAR_X0 - 0.6, SV_EAR_X1 + 0.6, -w, w, -up, SV_EAR_Z1 - 0.01) \
        + box(lead_bb[0] - 0.8, lead_bb[3] + 0.3, lead_bb[1] - 0.8, lead_bb[4] + 0.8, -up, lead_bb[5] + 0.8)
    for hx in SV_HOLES:
        k = k + cylz(2.3, -up, SV_EAR_Z0 + 0.01, x=hx, seg=32)
    return k
def yaw_reinforcement():
    add, ko = Manifold(), Manifold()
    for a in LEG_ANGLES:
        add = add + place(yaw_reinforce_local(), M_YAW).rotate([0, 0, a])
        ko = ko + place(yaw_keepout_local(), M_YAW).rotate([0, 0, a])
    ko = ko + cylz(8.0 * S + 0.6, ZH + 1.9, DECK_Z, seg=64)       # leg-lead column (r 10.2) + 0.6
    keep = cylz(RO - 0.8, ZH + 0.5, YAW_WALL_TOP + 0.01)
    return (add ^ keep) - ko
SN2_LEN = 14.0                   # finger: tip at LIDZ - 14 (rev 5.0: 9); flexes from the slot tops at LIDZ + 0.5
SN2_T0, SN2_T1 = 1.5, 1.0        # thickness at the root / at the bump (outer face stays on the spigot face, inner face tapers)
SN2_W = 8.0                      # width (rev 5.0: 10)
SN2_SLOT = 1.0                   # slot width each side; slot tops are round (no square corners at the root)
SN2_ROOT = 0.5                   # slots run this far up into the ledge
SN2_FIL = 0.5                    # 45-deg fillet on the finger's outer (tension) face at the root; sits in the hub's bore chamfer
def _sn2_bump_z():
    zb = LIDZ - SN2_LEN
    z1 = zb + 0.6; z2 = z1 + SN_BUMP / math.tan(math.radians(30)); z3 = z2 + 0.4; z4 = z3 + SN_BUMP
    return zb, z1, z2, z3, z4
def snap_fingers_v2():
    zb, z1, z2, z3, z4 = _sn2_bump_z()
    hw = math.degrees(SN2_W / 2 / SN_RO)
    hs = math.degrees(SN2_SLOT / 2 / SN_RO)
    zr = LIDZ + SN2_ROOT
    # tapered finger: revolve an (r, z) profile, trim to the finger's sector. Root: full spigot thickness from LIDZ - 1 up.
    prof = _rev([(SN_RO - SN2_T1, zb), (SN_RO - 0.03, zb), (SN_RO - 0.03, LIDZ - SN2_FIL), (SN_RO + SN2_FIL, LIDZ + 0.01),
                 (SN_RO + SN2_FIL, zr + 0.6), (SN_RI + 0.6 + SN2_ROOT, zr + 0.6), (SN_RI, LIDZ), (SN_RI, LIDZ - 1.0)])   # inner top follows the ledge's 45-deg underside
    e = 0.3      # bump: 30-deg lead-in from below, flat, 45-deg release above (0.45 tall, as rev 5.0)
    bump = _rev([(SN_RO - SN2_T1 + 0.05, z1 - e * 1.733), (SN_RO - e, z1 - e * 1.733), (SN_RO + SN_BUMP, z2), (SN_RO + SN_BUMP, z3),
                 (SN_RO - e, z4 + e), (SN_RO - SN2_T1 + 0.05, z4 + e)])
    add, cut = Manifold(), Manifold()
    for a in SN_ANG:
        f = (prof ^ sector(SN_RI - 1, SN_RO + 1, hw, zb - 0.1, zr + 0.5, n=48)) + (bump ^ sector(SN_RI - 1, SN_RO + 1, hw - 0.4, zb, LIDZ, n=48))
        cl = sector(SN_RI - 1.5, SN_RO + 0.02, hw + 2 * hs, LIDZ - 5, LIDZ - 0.05, n=48)          # old spigot here, replaced by finger + slots
        for sd in (-1, 1):
            ac = sd * (hw + hs)
            cl = cl + sector(SN_RI - 1.5, SN_RO + 0.02, hs + 0.1, LIDZ - 1, zr, n=8).rotate([0, 0, ac]) \
                    + Manifold.cylinder(SN_RO - SN_RI + 1.52, SN2_SLOT / 2, SN2_SLOT / 2, 24).rotate([0, 90, 0]).translate([SN_RI - 1.5, 0, zr]).rotate([0, 0, ac])
        add = add + f.rotate([0, 0, a]); cut = cut + cl.rotate([0, 0, a])
    return add, cut
def snap_groove_v2():
    zb, z1, z2, z3, z4 = _sn2_bump_z()
    zr = z3 - 0.3                       # 45-deg top face 0.1 into the bump's release face when seated (preload, as rev 5.0)
    zt = zr + (SN_GROOVE_R - BORE)
    return _rev([(BORE - 0.5, zb - 0.3), (SN_GROOVE_R, zb - 0.3), (SN_GROOVE_R, zr), (BORE - 0.3, zt + 0.3), (BORE - 0.5, zt + 0.3)])
def bore_chamfer(c=0.6):
    return _rev([(BORE - 0.5, LIDZ - c - 0.5), (BORE + c, LIDZ + 0.01), (BORE + c, LIDZ + 1), (BORE - 0.5, LIDZ + 1)])   # one 45-deg cone (no face on the bore)
if TOUGH:
    hub_lidsnap = hub; lid_lidsnap = lid
    YAW_ADD = yaw_reinforcement()
    hub = (hub_rev50 + YAW_ADD) - (snap_groove_v2() + bore_chamfer())
    _add2, _cut2 = snap_fingers_v2()
    lid = (lid_rev50 - _cut2) + _add2 - lid_pry_notch()
    snap_fingers = snap_fingers_v2; snap_groove = snap_groove_v2
    SN_LEN = SN2_LEN
    PARTS.update({"lid": lid, "hub": hub})
    for k in ("lid", "hub"):
        v = PARTS[k]; print(f"tough {k:6s} vol {v.volume()/1000:7.2f} cm3  genus {v.genus()}  pieces {len(v.decompose())}")
pdir = os.path.join(OUT, "print"); os.makedirs(pdir, exist_ok=True)
FLIP = [180, 0, 0]
PRINT = {   # name: (part, rotation, note)
    "hub_body":            (hub,  [0, 0, 0], "floor on the bed"),
    "lid":                 (lid,  FLIP,      "top face on the bed (upside down)"),
    "coxa_x3":             (coxa, FLIP,      "top (hub) face on the bed (upside down)"),
    "thigh_x3":            (thigh, [0, 0, 0], "upright, knee ears on the bed, hip knuckle up"),
    "shin_x3":             (shin, [0, -90, 0], "on its flat inner face, foot towards -X (rev 4.4: layers run along the leg; support the knee pocket's ceiling and the wing skins)"),
    "knee_post_x3":        (knee_post, [0, 0, 0], "standing on its bottom (case-side) face, dovetail vertical (rev 4.4)"),
    "pivot_pin_x6":        (pivot_pin.translate([-AX, 0, 0]), [0, 0, 0], "lying on its flat (rev 4.7: head cut flat too)"),
    "foot_pad_TPU_x3":     (pad,  [0, 0, 0], "flat"),
    "deck_ring_template":  (make_deck_pcb(), [0, 0, 0], "flat"),
    "partition":           (partition, [0, 0, 0], "flat side down, posts up (rev 5.0)"),
}
# ---------- fit-test coupons
POCKET_SWEEP = (0.10, 0.20, 0.30, 0.40)            # rev 3.5 pocket rib squeeze per side on the real 8.80 case, 1..4 dots (Sid: 3 fits)
def dots(n, x0, y0, z_top, pitch=1.6, r=0.45, depth=0.6):
    """n small dimples in a row along X on a top face (count = coupon index)."""
    return U(*[cylz(r, z_top - depth, z_top + 1, x=x0 + (i - (n - 1) / 2) * pitch, y=y0, seg=16) for i in range(n)])

def make_pocket_sweep():
    """U-channels as wide as the leg pockets, one per POCKET_SWEEP value, with the same ribs running along the insertion
    direction. Prints upright like the thigh; slide the servo in bottom first from the open end, as into the real pocket."""
    gap, wall, back, L, Hh = SV_W + 2 * CLR, 2.0, 3.0, 13.0, 10.0
    n = len(POCKET_SWEEP)
    m = box(0, n * (gap + wall) + wall, 0, L + back, 0, Hh)
    for i, sq in enumerate(POCKET_SWEEP):
        x0 = wall + i * (gap + wall)
        m = m - box(x0, x0 + gap, back, L + back + 1, -1, Hh + 1) - dots(i + 1, x0 + gap / 2, back / 2, Hh)
        h = gap / 2 - (SV_W_REAL / 2 - sq)
        for zc in (3.0, 7.0):
            m = m + rib_y(x0, -1, back, L + back, zc, h) + rib_y(x0 + gap, 1, back, L + back, zc, h)
    return m

POCKET_SWEEP_COUPON = make_pocket_sweep()

HORN_ARM_SWEEP = (0.00, 0.04, 0.08, 0.12)          # rev 3.9 arm-slot clearance per side, 1..4 dots (0.12 = rev 3.8, loose)
def make_horn_arm_sweep():
    """Four hip/knee-style horn pockets side by side, one per HORN_ARM_SWEEP value. Built in servo-local coordinates and
    turned like the thigh's knee ear as printed: shaft horizontal, arm pointing up, so the slot walls print the same way."""
    pitch, z_out = 9.0, HORN_Z + HORN_HUB_H + HORN_PLATE_T          # outer face flush with the arm plate's outer side
    n = len(HORN_ARM_SWEEP)
    m = Manifold()
    for i, c in enumerate(HORN_ARM_SWEEP):
        cell = box(-5.0, HORN_ARM_L + 2.5, -pitch / 2, pitch / 2, HORN_Z - 2.0, z_out)
        cell = cell - horn_pocket_local(0.0, peak=(1, 0), arm_clr=c)
        m = m + cell.translate([0, i * pitch, 0])
    m = m.transform([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]])     # local y -> X (row of cells), shaft -> Y, arm -> Z (up)
    top = HORN_ARM_L + 2.5
    for i in range(n):
        x0 = i * pitch
        m = m - dots(i + 1, x0, (HORN_Z - 2.0 + HORN_Z + HORN_HUB_H) / 2, top, pitch=1.4, r=0.4)
    return m

COUPONS = {   # name: (part, rotation, note)  (checked by printability.py with the argument "coupons")
    "FIT_SWEEP_servo_pocket":   (POCKET_SWEEP_COUPON, [0, 0, 0], "upright, channels open at the top"),
    "FIT_SWEEP_horn_arm":       (make_horn_arm_sweep(), [0, 0, 0], "upright, arm slots pointing up (like the thigh's knee ear)"),
    # rev 3.8: the real horn in its pockets. The thigh's knee horn ear, and the coxa's yaw-horn plate (prints upside down).
    "FIT_TEST_knee_horn_ear":   (thigh ^ box(X_IN - 1, RO, EP_LO - 1.0, EAR + 1, KNZ - 9.0 * S, KNZ + max(R_EAR, HORN_ARM_L) + 3.0), [0, 0, 0], "as the thigh, knee end down (rev 4.3: tall enough for the whole 17.3 arm slot)"),
    "FIT_TEST_yaw_horn":        (coxa ^ box(X_IN - 1, RO + 1, -15.0 * S, 7.5 * S, ZCT - 5.0, ZCT + 1), FLIP, "upside down, as the coxa"),
    "FIT_TEST_hip_pocket":      (thigh ^ box(10 * S, RO + 3, -EAR - 1, EAR + 1, HIPZ - 25.0, HIPZ + 12), [0, 0, 0], "as the thigh"),
    # rev 5.0: partition drop-in fit: a 10 mm slice of the hub wall round the deck ledge, and the partition's outer rim
    "FIT_TEST_partition_seat":  (hub ^ cylz(RO + 1, DECK_Z - 4.0, DECK_Z + 6.0), [0, 0, 0], "upright, as it sits in the hub (rev 5.0): the partition rim drops onto its ledge"),
    "FIT_TEST_partition_rim":   (partition ^ (cylz(RO, DECK_Z - 1, DECK_Z + PART_T + 0.01) - cylz(RO - 7.0, DECK_Z - 2, DECK_Z + 5)), [0, 0, 0], "flat (rev 5.0): drop it into the seat"),
    "FIT_TEST_knee_pocket":     (shin ^ box(X_IN, RO + 3, -WING_Y + 0.05, WING_Y - 0.05, KNZ - 28.0, KNZ + 12), [0, -90, 0], "on its inner face like the shin (rev 4.5): support the ceiling, push the knee servo in from above"),
}
if LID_SNAP:   # lid snap: top of the hub wall, and the lid's bottom band (skirt + ledge + fingers). 5 Dec: deeper for the 14 mm fingers
    _cz = 17.0 if TOUGH else 12.0
    COUPONS["FIT_TEST_lid_snap_hub"] = (hub ^ cylz(RO + 1, LIDZ - _cz, LIDZ + 1) - cylz(RO - 6, LIDZ - _cz - 1, LIDZ + 2), [0, 0, 0], "lid snap: upright like the hub; the groove is inside the top")
    COUPONS["FIT_TEST_lid_snap_lid"] = (lid ^ cylz(RO + 1, LIDZ - _cz, LIDZ + 4.0), FLIP, "lid snap: upside down like the lid; push it into FIT_TEST_lid_snap_hub until it clicks")
if TOUGH:     # 5 Dec: one yaw cradle (floor patch + walls + fins + saddles) to try a real servo in before printing the whole hub
    _yc = place(box(SV_EAR_X0 - 4.0, SV_EAR_X1 + 4.0, -15.0, 15.0, YAW_FACE - YAW_WALL_TOP - 1.0, YAW_FACE - ZH + 0.5), M_YAW).rotate([0, 0, LEG_ANGLES[0]])
    COUPONS["FIT_TEST_yaw_cradle"] = (hub ^ _yc, [0, 0, 0], "upright like the hub (floor on the bed): drop a yaw servo in, screw its ears down")
if __name__ == "__main__":
    for name, (m, rot, _) in PRINT.items():
        save(m.rotate(rot), f"{pdir}/{name}.stl", on_bed=True)
    for name, (m, rot, _) in COUPONS.items():
        save(m.rotate(rot), f"{pdir}/{name}.stl", on_bed=True)
    # pin fit coupon: an ear hole (ribs + counterbore) and a running hole, both horizontal as in the real parts
    pc = box(AX - 6, AX + 6, -EAR, EN_HI, -4, 6) + box(AX - 6, AX + 6, C_LO, C_LO + 2.0, -4, 6) + box(AX - 6, AX + 6, -EAR, C_LO + 2.0, -4, -2)
    pc = pc - pin_hole(0) - bushing(0)
    save(pc, f"{pdir}/FIT_TEST_pivot_pin.stl", on_bed=True)
    # rev 4.6: pin sweep, two pins each with a 2.7 / 2.8 / 2.9 running section, marked by 1 / 2 / 3 notches in the head rim
    sweep = []
    for i, d in enumerate((2.85, 2.95, 3.05)):      # rev 4.7: the EAR (press) section varies; running section 2.8
        pn = make_pivot_pin(0.0, ear_d=d)
        for k in range(i + 1):
            pn = pn - box(AX + 1.9 - 0.9 * k - 0.25, AX + 1.9 - 0.9 * k + 0.25, -EAR + CB_T - HEAD_T - 1, -EAR + CB_T - HEAD_T + 0.4, -5, 5)
        for j in range(2):
            sweep.append(pn.translate([0, 9.0 * (2 * i + j), 0]))
    save(U(*sweep).translate([-AX, 0, 0]), f"{pdir}/PIN_SWEEP_ear_2.85_2.95_3.05.stl", on_bed=True)

    # ---------- full assembly in can mode
    asm = []
    for a in LEG_ANGLES:
        R = lambda m: m.rotate([0, 0, a])
        asm += [R(coxa), R(thigh), R(shin), R(pad), R(pivot_pin.translate([0, 0, HIPZ])), R(pivot_pin.translate([0, 0, KNZ]))]
    asm += [hub, lid, partition]
    asm = [m.translate([0, 0, -Z0]) for m in asm]      # rev 5.0: floor at 0
    trimesh.util.concatenate([to_trimesh(m) for m in asm]).export(f"{OUT}/canbot_assembly_can_mode.stl")   # separate shells, no union

    # ---------- viewer meshes in joint-local frames
    vdir = os.path.join(OUT, "viewer"); os.makedirs(vdir, exist_ok=True)
    def vsave(name, m, origin):
        save(m.translate([-origin[0], -origin[1], -origin[2]]), f"{vdir}/{name}.stl")
    O_BODY = (0, 0, ZH); O_YAW = (YAWX, 0, ZH); O_HIP = (AX, 0, HIPZ); O_KNEE = (AX, 0, KNZ)
    vsave("hub", hub, O_BODY); vsave("lid", lid, O_BODY)
    vsave("coxa", coxa, O_YAW)
    vsave("thigh", thigh, O_HIP); vsave("shin", shin, O_KNEE); vsave("pad", pad, O_KNEE)
    vsave("servo_case_hip", servo_hip["case"] + servo_hip["boss"] + servo_hip["lead"], O_HIP)
    vsave("servo_horn_hip", servo_hip["horn"], O_HIP)
    vsave("servo_case_knee", servo_knee["case"] + servo_knee["boss"] + servo_knee["lead"], O_KNEE)
    vsave("servo_horn_knee", servo_knee["horn"], O_KNEE)
    yaw_case = U(*[(servo_yaw["case"] + servo_yaw["boss"]).rotate([0, 0, a]) for a in LEG_ANGLES])
    vsave("servo_case_yaw", yaw_case, O_BODY)
    vsave("servo_horn_yaw", servo_yaw["horn"], O_YAW)
    for k, m in elec.items():
        vsave("el_" + k, m, O_BODY)
    vsave("partition", partition, O_BODY)

    json.dump(dict(H=CAN_H, RO=RO, RI=RI, XM=XM, ZH=ZH - Z0, HIPZ=HIPZ - Z0, KNZ=KNZ - Z0, YAWX=YAWX, SHIN_L=SHIN_L, ELEC_ADD=ELEC_ADD,
                   Z0_internal=Z0, DECK_Z=DECK_Z - Z0, BOARD_Z=BOARD_Z - Z0, LIDZ=LIDZ - Z0,
                   LEG_ANGLES=LEG_ANGLES), open(f"{OUT}/dims.json", "w"), indent=1)

    print("done")
