"""Generate the CanBot MuJoCo model (canbot.xml) from the CAD meshes.

Frames match the CAD: Z up, leg A along +X (legs at 30/150/270 deg), metres in MJCF.
Joint conventions match the viewer and the firmware angles:
  yaw  +  = counter-clockwise seen from above          (hinge about +Z at the yaw axis)
  lift +  = foot swings outward / up from the can wall  (hinge about -Y at the hip axis)
  knee +  = shin folds inward                           (hinge about +Y at the knee axis)
All three are 0 in can mode.

rev 4.1: meshes from the rev 4.1 CAD (official SC09 STEP servo + trimmed stock horn), plus the real-world limits:
  - servo command window (the SCS0009's EEPROM angle limits): lift/knee 0-120 deg (the CAD's swept clearance),
    yaw +-25 deg (wire_check.py verifies the leg cables over yaw +-25; fit_check clears +-30)
  - leg cables as MuJoCo tendons, cut to wire_check's length (worst taut length + 10 % slack): a taut cable is a hard limit
  - servo sensors: position (0.29 deg steps), speed, load; IMU on the ring board; supply voltage in canbot_sim.py

Servo model (rev 4.0: Feetech SCS0009 serial bus servo at 6 V from a 2S LiPo + buck):
  stall torque 2.3 kg.cm = 0.226 N.m, no-load speed ~0.10 s/60 deg = 10.5 rad/s (check: published figures vary).
  A position actuator with a torque clamp, plus joint damping = stall/no-load-speed, reproduces
  the motor's linear torque-speed curve. Latency and deadband are added by the controller.
"""
import os, sys, json, shutil, math
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "cad")
sys.path.insert(0, CAD)
import io, contextlib
sys.argv = ["x", os.path.join(HERE, "_cad_out")]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M

MESH = os.path.join(HERE, "meshes"); os.makedirs(MESH, exist_ok=True)
mm = 1e-3

# ---------------------------------------------------------------- meshes in joint-local frames
def export(name, man, origin):
    t = M.to_trimesh(man.translate([-origin[0], -origin[1], -origin[2]])); t.merge_vertices()
    t.export(os.path.join(MESH, name + ".stl")); return t
O_BODY = (0, 0, M.ZH); O_YAW = (M.YAWX, 0, M.ZH); O_HIP = (M.AX, 0, M.HIPZ); O_KNEE = (M.AX, 0, M.KNZ)
sh, sk, sy = M.servo_hip, M.servo_knee, M.servo_yaw
T = {}
T["hub"]   = export("hub", M.hub, O_BODY)
T["lid"]   = export("lid", M.lid, O_BODY)
T["coxa"]  = export("coxa", M.coxa, O_YAW)
T["thigh"] = export("thigh", M.thigh, O_HIP)
T["shin"]  = export("shin", M.shin, O_KNEE)               # rev 3.8+: one-piece shin
T["pin_hip"]  = export("pin_hip", M.make_pivot_pin(M.HIPZ), O_HIP)    # pressed into the coxa ear: rides with the coxa
T["pin_knee"] = export("pin_knee", M.make_pivot_pin(M.KNZ), O_KNEE)   # pressed into the thigh ear: rides with the thigh
T["pad"]   = export("pad", M.pad, O_KNEE)
T["servo_hip"]  = export("servo_hip", sh["case"] + sh["boss"], O_HIP)
T["servo_knee"] = export("servo_knee", sk["case"] + sk["boss"], O_KNEE)
T["servo_yaw"]  = export("servo_yaw", sy["case"] + sy["boss"], O_YAW)
T["horn_hip"]   = export("horn_hip", sh["horn"], O_HIP)      # rides with the coxa
T["horn_knee"]  = export("horn_knee", sk["horn"], O_KNEE)    # rides with the thigh
T["horn_yaw"]   = export("horn_yaw", sy["horn"], O_YAW)      # rides with the coxa
# rev 4.1: what you SEE is the official SC09 STEP mesh and the stock horn; the parametric case above only carries the mass
_SS = os.path.join(CAD, "servo_step")
_REAL = trimesh.load(os.path.join(_SS, "sc09_official_viewer.stl"))
def _tplace(tm, rows, origin):
    x = tm.copy(); x.apply_transform(np.vstack([np.array(rows, float), [0, 0, 0, 1]])); x.apply_translation([-o for o in origin]); return x
for nm, rows, o in (("hip", M.M_HIP, O_HIP), ("knee", M.M_KNEE, O_KNEE), ("yaw", M.M_YAW, O_YAW)):
    _tplace(_REAL, rows, o).export(os.path.join(MESH, f"sc09_{nm}.stl"))
for k in ("pcb", "mcu", "battery", "switch", "capacitor", "buck"):
    T["el_" + k] = export("el_" + k, M.elec[k], O_BODY)
T["partition"] = export("partition", M.partition, O_BODY)          # rev 5.0

# ---------------------------------------------------------------- masses (g)
# Printed parts: effective density of a 4-wall, 25-40 % infill print (g/cm3). Thin parts are mostly wall.
# rev 4.0: the parts are 1.27x bigger, so a larger share of their volume is infill: slightly lower effective densities
DENS = {"partition": 1.0, "hub": 0.85, "lid": 0.95, "coxa": 1.05, "thigh": 0.85, "shin": 0.70, "pin_hip": 1.24, "pin_knee": 1.24, "pad": 1.15}
MASS = {k: T[k].volume / 1000 * d for k, d in DENS.items()}
MASS.update({"servo": 20.0, "horn": 0.3, "battery": 30.0, "mcu": 2.6, "pcb": 9.0, "tof": 0.0,
             "switch": 0.5, "capacitor": 0.6, "buck": 3.0, "wires": 10.0})   # SCS0009: 13-21 g quoted, 20 g used
total = MASS["partition"] + MASS["hub"] + MASS["lid"] + 3 * (MASS["coxa"] + MASS["thigh"] + MASS["shin"] + MASS["pad"] + MASS["pin_hip"] + MASS["pin_knee"]) \
        + 9 * MASS["servo"] + 9 * MASS["horn"] + sum(MASS[k] for k in ("battery", "mcu", "pcb", "switch", "capacitor", "buck", "wires"))

def dens(name, grams):     # MuJoCo geom density (kg/m3) that gives `grams` for this mesh
    return grams / 1000 / (T[name].volume * mm ** 3)

# ---------------------------------------------------------------- servo constants
TAU = 0.226          # N.m stall at 6 V (SCS0009, 2.3 kg.cm)
WMAX = 10.5          # rad/s no-load
KP = 3.9             # N.m/rad: saturates at ~3.3 deg error
DAMP = TAU / WMAX    # back-EMF damping -> linear torque-speed curve
ARM = 8e-5           # reflected rotor inertia (kg.m2), gives ~25 ms to full speed
# Joint stops: where parts would hit just outside the cleared window (parent/child contacts are not simulated, so these stand in)
LIM = {"yaw": (-35, 35), "lift": (-5, 125), "knee": (-5, 125)}
# Command window = the angle limits written to each servo's EEPROM (the servo itself refuses goals outside them).
# rev 4.1: yaw +-25 deg because wire_check.py only verifies the leg cable over yaw +-25 (fit_check clears +-30).
CTRL = {"yaw": (-25, 25), "lift": (0, 120), "knee": (0, 120)}
SERVO_TRAVEL = 300.0       # deg, 0-1023 counts: 0.293 deg per count
# Cable lengths (mm), cut to wire_check's rule: worst taut length over the joint range x 1.10 (filled in by the sweep below)
CABLE = json.load(open(os.path.join(HERE, "cable_lengths.json"))) if os.path.exists(os.path.join(HERE, "cable_lengths.json")) and "--sweep" not in sys.argv else None

FACEX = M.X_IN - 0.4                                              # wire_check.py: leads run glued up the leg's inner face
LY = M.SV_FACE - M.SV_H + (M.SV_LEAD_Z0 + M.SV_LEAD_Z1) / 2       # ...at the height of the servo's lead exit
LEGS = [("a", 30.0), ("b", 150.0), ("c", 270.0)]

def f(v): return " ".join(f"{x:.6g}" for x in v)
def quat_z(deg):
    a = math.radians(deg) / 2; return (math.cos(a), 0, 0, math.sin(a))

ROBOT = 'contype="0" conaffinity="0"'      # visual+mass meshes; contact uses the convex pieces below
COL = 'contype="2" conaffinity="3" group="3"'   # robot pieces touch the floor AND each other (parent/child pairs excluded)
VIS = 'contype="0" conaffinity="0" group="1"'

def leg_xml(tag, ang):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    yaw_pos = (M.YAWX * mm * c, M.YAWX * mm * s, 0)
    hip_off = ((M.AX - M.YAWX) * mm, 0, (M.HIPZ - M.ZH) * mm)
    knee_off = (0, 0, (M.KNZ - M.HIPZ) * mm)
    return f'''
    <body name="coxa_{tag}" pos="{f(yaw_pos)}" quat="{f(quat_z(ang))}">
      <joint name="yaw_{tag}" class="servo" axis="0 0 1" range="{LIM['yaw'][0]} {LIM['yaw'][1]}"/>
      <geom name="coxa_{tag}" mesh="coxa" class="printed" density="{dens('coxa', MASS['coxa']):.1f}" rgba="0.79 0.64 0.15 1"/>{colgeoms('coxa')}
      <geom mesh="horn_yaw" class="vis" density="{dens('horn_yaw', MASS['horn']):.1f}" rgba="0.95 0.95 0.93 1"/>
      <geom mesh="horn_hip" class="vis" pos="{f(hip_off)}" density="{dens('horn_hip', MASS['horn']):.1f}" rgba="0.95 0.95 0.93 1"/>
      <geom mesh="pin_hip" class="vis" pos="{f(hip_off)}" density="{dens('pin_hip', MASS['pin_hip']):.1f}" rgba="0.88 0.11 0.28 1"/>
      <body name="thigh_{tag}" pos="{f(hip_off)}">
        <joint name="lift_{tag}" class="servo" axis="0 -1 0" range="{LIM['lift'][0]} {LIM['lift'][1]}"/>
        <geom name="thigh_{tag}" mesh="thigh" class="printed" density="{dens('thigh', MASS['thigh']):.1f}" rgba="0.15 0.28 0.81 1"/>{colgeoms('thigh')}
        <geom mesh="servo_hip" class="mass" density="{dens('servo_hip', MASS['servo']):.1f}"/>
        <geom mesh="sc09_hip" class="vis" density="0" rgba="0.11 0.12 0.15 1"/>
        <site name="cab_thigh_{tag}" pos="{f(((FACEX - M.AX) * mm, LY * mm, -1 * mm))}" size="0.0015" rgba="1 0.5 0 1"/>
        <site name="kn_roof_{tag}" pos="{f(((19.5 * M.S - M.AX) * mm, LY * mm, (M.KNZ + 14.3 * M.S - M.HIPZ) * mm))}" size="0.0015" rgba="1 0.5 0 1"/>
        <site name="hipside_{tag}" pos="{f((-(M.KNUCKLE + 6) * mm, LY * mm, 0))}" size="0.001" group="5"/>
        <geom name="hipknuckle_{tag}" type="cylinder" size="{(M.KNUCKLE + 0.5) * mm:.5f} 0.003" quat="0.70711 -0.70711 0 0" class="wrap"/>
        <geom mesh="horn_knee" class="vis" pos="{f(knee_off)}" density="{dens('horn_knee', MASS['horn']):.1f}" rgba="0.95 0.95 0.93 1"/>
        <geom mesh="pin_knee" class="vis" pos="{f(knee_off)}" density="{dens('pin_knee', MASS['pin_knee']):.1f}" rgba="0.88 0.11 0.28 1"/>
        <body name="shin_{tag}" pos="{f(knee_off)}">
          <joint name="knee_{tag}" class="servo" axis="0 1 0" range="{LIM['knee'][0]} {LIM['knee'][1]}"/>
          <geom name="shin_{tag}" mesh="shin" class="printed" density="{dens('shin', MASS['shin']):.1f}" rgba="0.15 0.28 0.81 1"/>
          {colgeoms('shin')}
          <geom name="pad_{tag}" mesh="pad" class="pad" density="{dens('pad', MASS['pad']):.1f}" rgba="0.1 0.1 0.11 1"/>
          <geom mesh="servo_knee" class="mass" density="{dens('servo_knee', MASS['servo']):.1f}"/>
          <geom mesh="sc09_knee" class="vis" density="0" rgba="0.11 0.12 0.15 1"/>
          <site name="kn_shin_{tag}" pos="{f(((FACEX - M.AX) * mm, LY * mm, -1 * mm))}" size="0.0015" rgba="1 0.5 0 1"/>
          <site name="knside_{tag}" pos="{f((-(M.KNUCKLE + 6) * mm, LY * mm, 0))}" size="0.001" group="5"/>
          <geom name="kneeknuckle_{tag}" type="cylinder" size="{(M.KNUCKLE + 0.5) * mm:.5f} 0.003" quat="0.70711 -0.70711 0 0" class="wrap"/>
          <site name="foot_{tag}" pos="{f(((M.AX + 0) * mm - M.AX * mm, 0, -(M.KNZ - M.Z0) * mm))}" size="0.002"/>
        </body>
      </body>
    </body>'''

yaw_servo_geoms = "\n".join(
    f'      <geom mesh="servo_yaw" pos="{f((M.YAWX*mm*math.cos(math.radians(a)), M.YAWX*mm*math.sin(math.radians(a)), 0))}" '
    f'quat="{f(quat_z(a))}" density="{dens("servo_yaw", MASS["servo"]):.1f}" class="mass"/>\n'
    f'      <geom mesh="sc09_yaw" type="mesh" contype="0" conaffinity="0" group="1" pos="{f((M.YAWX*mm*math.cos(math.radians(a)), M.YAWX*mm*math.sin(math.radians(a)), 0))}" '
    f'quat="{f(quat_z(a))}" density="0" rgba="0.16 0.21 0.31 1"/>' for _, a in LEGS)
elec = "\n".join(
    f'      <geom mesh="el_{k}" class="vis" density="{dens("el_"+k, MASS[k] + (MASS["wires"] if k == "pcb" else 0)):.1f}" rgba="{rgba}"/>'
    for k, rgba in (("pcb", "0.12 0.48 0.32 1"), ("mcu", "0.72 0.74 0.78 1"), ("battery", "0.85 0.72 0.29 1"),
                    ("switch", "0.24 0.25 0.28 1"), ("capacitor", "0.13 0.19 0.43 1"), ("buck", "0.5 0.1 0.6 1")))
import glob as _g
COLS = {k: sorted(os.path.basename(p)[:-4] for p in _g.glob(os.path.join(MESH, "col", f"{k}_*.stl"))) for k in ("coxa", "thigh", "shin")}
def colgeoms(k, pos=None):
    p = f' pos="{f(pos)}"' if pos is not None else ""
    return "".join(f'\n        <geom mesh="{c}" class="col"{p}/>' for c in COLS[k])
meshes_col = "\n".join(f'    <mesh name="{c}" file="meshes/col/{c}.stl" scale="{mm} {mm} {mm}"/>' for k in COLS for c in COLS[k])
meshes = meshes_col + "\n" + "\n".join(f'    <mesh name="{k}" file="meshes/{k}.stl" scale="{mm} {mm} {mm}" maxhullvert="64" inertia="exact"/>' for k in T) + "\n" + \
         "\n".join(f'    <mesh name="sc09_{k}" file="meshes/sc09_{k}.stl" scale="{mm} {mm} {mm}"/>' for k in ("hip", "knee", "yaw"))
actuators = "\n".join(f'    <position name="{j}_{t}" joint="{j}_{t}" class="servo" ctrlrange="{math.radians(CTRL[j][0]):.4f} {math.radians(CTRL[j][1]):.4f}"/>'
                      for t, _ in LEGS for j in ("yaw", "lift", "knee"))
JN = [(j, t) for t, _ in LEGS for j in ("yaw", "lift", "knee")]
sensors = "\n".join(f'    <jointpos name="q_{j}_{t}" joint="{j}_{t}"/>' for j, t in JN) + "\n" + \
          "\n".join(f'    <jointvel name="v_{j}_{t}" joint="{j}_{t}"/>' for j, t in JN) + "\n" + \
          "\n".join(f'    <actuatorfrc name="tau_{j}_{t}" actuator="{j}_{t}"/>' for j, t in JN) + "\n" + \
          "\n".join(f'    <tendonpos name="len_{c}_{t}" tendon="{c}_{t}"/>' for t, _ in LEGS for c in ("cable", "kneelead")) + "\n" + \
          ("\n".join(f'    <tendonlimitfrc name="pull_{c}_{t}" tendon="{c}_{t}"/>' for t, _ in LEGS for c in ("cable", "kneelead")) if CABLE else "")
def _rng(c):
    return f' limited="true" range="0 {CABLE[c] * mm:.5f}"' if CABLE else ""
tendons = "\n".join(f'''    <spatial name="cable_{t}" width="0.0009" rgba="0.95 0.45 0.1 1"{_rng("cable")} solreflimit="0.005 1">
      <site site="cab_thigh_{t}"/><geom geom="hipknuckle_{t}" sidesite="hipside_{t}"/><site site="cab_hub"/>
    </spatial>
    <spatial name="kneelead_{t}" width="0.0009" rgba="0.95 0.45 0.1 1"{_rng("knee")} solreflimit="0.005 1">
      <site site="kn_shin_{t}"/><geom geom="kneeknuckle_{t}" sidesite="knside_{t}"/><site site="kn_roof_{t}"/>
    </spatial>''' for t, _ in LEGS)

xml = f'''<mujoco model="canbot">
  <!-- generated by build_mjcf.py from the CanBot CAD: do not edit by hand -->
  <compiler angle="degree" meshdir="." autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size memory="20M"/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient="0.35 0.35 0.38" diffuse="0.6 0.6 0.6"/></visual>
  <default>
    <default class="servo">
      <joint damping="{DAMP:.5f}" armature="{ARM}" frictionloss="0.0015"/>
      <position kp="{KP}" forcerange="-{TAU} {TAU}" inheritrange="0"/>
    </default>
    <default class="printed"><geom type="mesh" {ROBOT} group="0"/></default>
    <default class="pad"><geom type="mesh" contype="2" conaffinity="3" friction="1.0 0.01 0.0005" solref="0.004 1" group="0"/></default>
    <default class="col"><geom type="mesh" {COL} density="0" friction="0.45 0.005 0.0002" solref="0.004 1" rgba="0.9 0.3 0.2 0.35"/></default>
    <default class="vis"><geom type="mesh" {VIS}/></default>
    <default class="mass"><geom type="mesh" contype="0" conaffinity="0" group="4" rgba="0.3 0.3 0.3 0.4"/></default>
    <default class="wrap"><geom contype="0" conaffinity="0" group="5" density="0" rgba="1 0.6 0 0.2"/></default>
  </default>
  <asset>
{meshes}
    <texture name="grid" type="2d" builtin="checker" rgb1="0.92 0.93 0.95" rgb2="0.85 0.87 0.9" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="40 40" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="0.3 -0.4 1.2" dir="-0.3 0.4 -1" diffuse="0.9 0.9 0.9" castshadow="true"/>
    <geom name="floor" type="plane" size="3 3 0.05" material="grid" contype="1" conaffinity="2" friction="0.6 0.005 0.0002"/>
    <body name="hub" pos="0 0 {(M.ZH - M.Z0)*mm + 0.0005:.5f}">
      <freejoint name="root"/>
      <geom name="hub" mesh="hub" class="printed" density="{dens('hub', MASS['hub']):.1f}" rgba="0.14 0.25 0.77 1"/>
      <geom name="lid" mesh="lid" class="printed" density="{dens('lid', MASS['lid']):.1f}" rgba="0.8 0.82 0.86 1"/>
      <geom name="hub_col" mesh="hub" class="col"/>
      <geom name="lid_col" mesh="lid" class="col"/>
      <geom name="partition" mesh="partition" class="vis" density="{dens('partition', MASS['partition']):.1f}" rgba="0.3 0.3 0.33 1"/>
{yaw_servo_geoms}
{elec}
      <site name="cab_hub" pos="0 0 0" size="0.002" rgba="1 0.5 0 1"/>
      <site name="imu" pos="0 0 {(M.BOARD_Z + 1.6 - M.ZH)*mm:.4f}" size="0.003"/>
{"".join(leg_xml(t, a) for t, a in LEGS)}
    </body>
  </worldbody>
  <actuator>
{actuators}
  </actuator>
  <contact>
    <!-- rev 4.1: the convex pieces of a leg's own coxa and shin overlap by 0.15 mm in can mode (CoACD hulls run a little fat),
         which jams the knee. The CAD's swept check (check_clearance.py) already clears this pair over the legal range. -->
{"".join(f'    <exclude body1="coxa_{t}" body2="shin_{t}"/>' + chr(10) for t, _ in LEGS)}  </contact>
  <tendon>
{tendons}
  </tendon>
  <sensor>
    <accelerometer name="accel" site="imu" noise="0.05"/>
    <gyro name="gyro" site="imu" noise="0.005"/>
    <framequat name="orient" objtype="site" objname="imu"/>
{sensors}
  </sensor>
</mujoco>
'''
open(os.path.join(HERE, "canbot.xml"), "w").write(xml)
json.dump({"mass_g": {k: round(v, 2) for k, v in MASS.items()}, "total_g": round(total, 1),
           "servo": {"tau_Nm": TAU, "wmax_rad_s": WMAX, "kp": KP, "damping": DAMP, "armature": ARM},
           "geom_mm": dict(ZH=M.ZH - M.Z0, HIPZ=M.HIPZ - M.Z0, KNZ=M.KNZ - M.Z0, AX=M.AX, YAWX=M.YAWX, RO=M.RO, H=M.CAN_H, SHIN_L=M.SHIN_L, ELEC_ADD=M.ELEC_ADD),
           "limits_deg": LIM, "command_deg": CTRL, "cable_mm": CABLE}, open(os.path.join(HERE, "model_params.json"), "w"), indent=1)
shutil.rmtree(os.path.join(HERE, "_cad_out"), ignore_errors=True)
print(f"wrote canbot.xml; total mass {total:.1f} g")
print({k: round(v, 1) for k, v in MASS.items()})
