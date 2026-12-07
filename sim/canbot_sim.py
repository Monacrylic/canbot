"""CanBot simulation helpers: servo pipeline, IMU, poses, ripple-gait walking, rolling, getup playback.

Angles are in degrees at the API and radians inside MuJoCo. Joint order everywhere:
  [yaw_a, lift_a, knee_a, yaw_b, lift_b, knee_b, yaw_c, lift_c, knee_c]
"""
import os, math
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "canbot.xml")
D2R = math.pi / 180
LEG_DEG = np.array([30.0, 150.0, 270.0])

# geometry (mm) from the CAD (rev 4.1 = rev 4.0 layout; see out/dims.json)
SC = 84.1 / 66.2                                                      # rev 4.0: 1 L king can, rev 3 layout scaled by 1.27
RO, ZH, HIPZ, KNZ, AX, YAWX = 42.05, 107.2 * SC, 93.7 * SC, 51.7 * SC, 24.5 * SC, 22.0 * SC
# rev 5.0: the geometry (shin length, can height) comes from the CAD the model was built from, floor at 0
import json as _j
_G = _j.load(open(os.path.join(HERE, "model_params.json"))).get("geom_mm") if os.path.exists(os.path.join(HERE, "model_params.json")) else None
if _G: RO, ZH, HIPZ, KNZ, AX, YAWX = _G["RO"], _G["ZH"], _G["HIPZ"], _G["KNZ"], _G["AX"], _G["YAWX"]
L1, L2 = HIPZ - KNZ, KNZ
HIP_DX, HIP_DZ = AX - YAWX, HIPZ - ZH

CAN = np.zeros(9)
# rev 3.6: the ES9051 travels only 120 deg (1100-1900 us). With a 20-tooth spline (18 deg per tooth) the horn can
# only be indexed to within +-9 deg, so the window every lift/knee joint is guaranteed to reach is 0..102 deg.
# Stand and gait were lowered to fit it (old stand: lift 95, knee 105; gait peaks 112/117).
# rev 4.0: the SCS0009 turns 300 deg and its zero is set in software, so the CAD's swept clearance (0-120 deg) is the limit.
SERVO_TRAVEL, SPLINE_STEP = 300.0, 0.0
JOINT_MAX = 120.0                               # lift and knee command range is 0..JOINT_MAX
YAW_MAX = 25.0                                  # rev 4.1: yaw command range +-YAW_MAX (leg cables verified to +-25)
STAND_LK = (80.0, 90.0)                         # stand pose (lift, knee). rev 5.0: 80/90 (rev 4.7: 85/85): narrower stance walks faster on the short shin
GAIT_STRIDE = 24.0 * SC
STAND = np.tile([0.0, *STAND_LK], 3)


# ---------------------------------------------------------------- real-world servo / bus / power model (rev 4.1)
# Feetech SCS0009 at 6 V (datasheet): 0.226 N.m stall, 0.10 s/60 deg no load, 1.0 A stall, 300 deg = 1024 counts.
TAU_STALL, I_STALL, I_IDLE = 0.226, 1.0, 0.04          # N.m, A per servo at stall, A per servo idling
COUNT_DEG = 300.0 / 1024                                # position resolution (goal and readback)
V_NOM = 6.0                                             # buck output
I_BUCK = 3.0                                            # A the 6 V buck can deliver before its output folds back (Pololu D36V28F6 class)
V_BROWNOUT = 4.0                                        # below this the SCS0009 drops out (4-6 V rated)
LOAD_LIMIT = 0.80                                       # warn when a servo works above 80 % of its stall torque


class Servos:
    """SCS0009 serial bus: the ESP32 sends one SYNC WRITE of all 9 goals per control frame (50 Hz), which lands
    after `latency_s` (bus transfer + servo parsing). Goals are whole counts (0.293 deg) and clipped to each servo's
    EEPROM angle limits (the actuator ctrlrange)."""
    def __init__(self, model, latency_s=0.004, frame_s=0.02, res_deg=COUNT_DEG):
        self.m = model
        self.lo = model.actuator_ctrlrange[:, 0].copy(); self.hi = model.actuator_ctrlrange[:, 1].copy()
        self.frame_s, self.res = frame_s, res_deg * D2R
        self.queue = []          # (time_applied, ctrl)
        self.latency = latency_s
        self.last_frame = -1e9
        self.target = np.zeros(model.nu)
        self.clipped = np.zeros(model.nu, bool)    # goals the angle limits cut off in the last frame

    def command(self, t, deg):
        """Called every sim step with the desired angles (deg); only sampled on 50 Hz frames."""
        if t - self.last_frame >= self.frame_s - 1e-9:
            self.last_frame = t
            want = np.asarray(deg, float) * D2R
            q = np.clip(want, self.lo, self.hi)
            self.clipped = np.abs(q - want) > 0.2 * D2R      # more than 0.2 deg cut off
            q = np.round(q / self.res) * self.res
            self.queue.append((t + self.latency, q))
        while self.queue and self.queue[0][0] <= t + 1e-9:
            self.target = self.queue.pop(0)[1]
        return self.target


class Supply:
    """2S LiPo -> 6 V buck -> servo rail. Servo current ~ idle + stall current x |torque| / stall torque. Above I_BUCK the
    buck output sags (constant-power fold-back), and every servo's torque and speed scale with the rail voltage."""
    def __init__(self, i_max=I_BUCK):
        """i_max: buck current limit (A); pass a large value for an ideal supply."""
        self.i_max, self.v, self.i = i_max, V_NOM, 0.0
        self.v_min, self.i_peak, self.brownout_s, self.over_s = V_NOM, 0.0, 0.0, 0.0
    def update(self, tau, dt):
        # motor current is proportional to torque (fixed torque constant): 1.0 A at the 0.226 N.m stall torque
        self.i = 9 * I_IDLE + I_STALL * float(np.sum(np.abs(tau))) / TAU_STALL
        v_target = V_NOM if self.i <= self.i_max else V_NOM * self.i_max / self.i
        self.v += (v_target - self.v) * min(1.0, dt / 0.005)      # 470 uF + buck loop: ~5 ms to follow
        self.v_min = min(self.v_min, self.v); self.i_peak = max(self.i_peak, self.i)
        if self.v < V_BROWNOUT: self.brownout_s += dt
        if self.i > self.i_max: self.over_s += dt
        return self.v


class Robot:
    def __init__(self, xml=XML, latency_s=0.004, supply=True, sensor_noise=True, seed=0):
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        self.servos = Servos(self.m, latency_s)
        self.supply = Supply() if supply else None
        self.noise = sensor_noise; self.rng = np.random.default_rng(seed)
        self.imu_site = self.m.site("imu").id
        self.tau = []                    # actuator torque log
        self.hub = self.m.body("hub").id
        self._fr0 = None                 # nominal servo strength, captured on the first step (after any perturbation)
        self.cable_ids = [self.m.tendon(f"{c}_{t}").id for t in "abc" for c in ("cable", "kneelead")] if self.m.ntendon else []
        self.stats = dict(cable_taut_s=0.0, cable_pull_peak_N=0.0, overload_s=np.zeros(9), limit_clip_frames=0)
    # ---- state
    def reset_standing_can(self):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = ZH / 1000 + 0.0005
        self._settle(CAN)

    def reset_lying(self, roll_deg=0.0, axis_dir=1):
        """Lying on its side in can mode. roll_deg sets which way round it lies (0 = leg A straight up)."""
        mujoco.mj_resetData(self.m, self.d)
        # body z (can axis) -> world +y*axis_dir ; then roll about that axis
        q1 = np.zeros(4); mujoco.mju_axisAngle2Quat(q1, np.array([1.0, 0, 0]), -axis_dir * math.pi / 2)
        q2 = np.zeros(4); mujoco.mju_axisAngle2Quat(q2, np.array([0, 0, 1.0]), (90 - 30 + roll_deg) * D2R)
        q = np.zeros(4); mujoco.mju_mulQuat(q, q1, q2)
        self.d.qpos[3:7] = q
        mujoco.mj_kinematics(self.m, self.d)
        # put the can axis at the radius above the floor, centred on the origin
        com_axis = 0.07 * SC
        self.d.qpos[0:3] = [0, -axis_dir * com_axis, RO / 1000 + 0.002]
        self._settle(CAN, 0.6)

    def _settle(self, pose_deg, secs=0.4):
        t0 = self.d.time
        while self.d.time - t0 < secs:
            self.step(pose_deg)

    # ---- stepping
    def step(self, pose_deg):
        self.d.ctrl[:] = self.servos.command(self.d.time, pose_deg)
        dt = self.m.opt.timestep
        if self._fr0 is None:
            self._fr0 = self.m.actuator_forcerange.copy(); self._kp0 = self.m.actuator_gainprm[:, 0].copy()
            self._bp0 = self.m.actuator_biasprm[:, 1].copy()
        if self.supply is not None:          # rail voltage scales the servos' torque (and with it the speed)
            v = self.supply.update(self.d.actuator_force, dt); k = v / V_NOM
            if v < V_BROWNOUT: k = 0.0       # brown-out: the servos go limp
            self.m.actuator_forcerange[:] = self._fr0 * k
            self.m.actuator_gainprm[:, 0] = self._kp0 * k; self.m.actuator_biasprm[:, 1] = self._bp0 * k
        mujoco.mj_step(self.m, self.d)
        st = self.stats
        st["overload_s"] += dt * (np.abs(self.d.actuator_force) > LOAD_LIMIT * TAU_STALL)
        if self.servos.clipped.any(): st["limit_clip_frames"] += 1
        if self.cable_ids:
            f = self.cable_pull()
            if f.max() > 0.05: st["cable_taut_s"] += dt
            st["cable_pull_peak_N"] = max(st["cable_pull_peak_N"], float(f.max()))

    def cable_pull(self):
        """Tension (N) in each leg cable / knee lead when it is pulled taut (0 while it has slack)."""
        out = np.zeros(len(self.cable_ids))
        for i in range(self.d.nefc):
            if self.d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON:
                tid = self.d.efc_id[i]
                if tid in self.cable_ids: out[self.cable_ids.index(tid)] += abs(self.d.efc_force[i])
        return out

    # ---- what the firmware can read back over the bus (SCS0009 registers) and from the IMU
    def read_servos(self):
        """Present position (deg, whole counts), speed (deg/s), load (% of stall, sign = direction) and voltage, per servo."""
        q = np.degrees(self.d.qpos[7:16]); q = np.round(q / COUNT_DEG) * COUNT_DEG
        v = np.degrees(self.d.qvel[6:15]); v = np.round(v / (COUNT_DEG * 50)) * COUNT_DEG * 50
        load = np.round(100 * self.d.actuator_force / TAU_STALL)
        volt = round(self.supply.v, 1) if self.supply else V_NOM
        return dict(pos_deg=q, speed_dps=v, load_pct=load, voltage=volt)

    def read_imu(self):
        """Accelerometer (m/s^2) and gyro (rad/s) in the board frame, with noise like an MPU-6050 class part."""
        acc = self.d.sensor("accel").data.copy(); gyr = self.d.sensor("gyro").data.copy()
        if self.noise:
            acc += self.rng.normal(0, 0.05, 3); gyr += self.rng.normal(0, 0.005, 3)
        return acc, gyr

    # ---- sensing (what the real IMU + firmware would know)
    def gravity_body(self):
        """Unit gravity direction in the hub frame (from the accelerometer when still; here exact)."""
        R = self.d.xmat[self.hub].reshape(3, 3)
        return R.T @ np.array([0, 0, -1.0])

    def upright(self):
        return -self.gravity_body()[2]          # 1 = standing up, 0 = on its side, -1 = upside down

    def down_angle(self):
        """Angle (deg) round the can axis of the lowest point of the can, in the hub frame."""
        g = self.gravity_body(); return math.degrees(math.atan2(g[1], g[0]))

    def hub_height(self):
        return self.d.xpos[self.hub][2] * 1000      # mm, hub bottom

    def joint_deg(self):
        return np.degrees(self.d.qpos[7:16])

    def actuator_torque(self):
        return self.d.actuator_force.copy()


# ---------------------------------------------------------------- ripple gait (same as the web viewer)
def _ik(r, v):
    d = min(max(math.hypot(r, v), abs(L1 - L2) + 0.5), L1 + L2 - 0.5)
    a = math.atan2(r, -v)
    g = math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))
    b = math.acos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2))
    return a + g, math.pi - b

def stand_geometry(lift=STAND_LK[0], knee=STAND_LK[1]):
    p, k = lift * D2R, knee * D2R
    s_r = L1 * math.sin(p) - L2 * math.sin(k - p)
    s_v = -L1 * math.cos(p) - L2 * math.cos(k - p)
    return AX + s_r, -HIP_DZ - s_v                      # stance radius, hub height (mm)

def gait_pose(phase, stride=GAIT_STRIDE, lift_h=10.0 * SC, sway=6.0 * SC, heading_deg=0.0, stand=STAND_LK):
    """Joint angles (deg) for a ripple gait at `phase` in [0,1). Body moves along heading_deg."""
    RF, HB = stand_geometry(*stand)
    smooth = lambda x: x * x * (3 - 2 * x)
    hx, hy = math.cos(heading_deg * D2R), math.sin(heading_deg * D2R)
    feet = []
    for i in range(3):
        q = (phase + i / 3) % 1
        if q < 2 / 3:
            off, lift = stride / 2 - stride * q * 1.5, 0.0
        else:
            s = (q - 2 / 3) * 3; off = -stride / 2 + stride * smooth(s); lift = lift_h * math.sin(math.pi * s)
        feet.append((off, lift))
    sx = sy = 0.0
    for (off, lift), th in zip(feet, LEG_DEG * D2R):
        k = sway * lift / lift_h; sx -= k * math.cos(th); sy -= k * math.sin(th)
    bz = HB - 1.2 * sum(f[1] for f in feet) / lift_h
    out = []
    for (off, lift), th in zip(feet, LEG_DEG * D2R):
        rx = RF * math.cos(th) + off * hx - sx; ry = RF * math.sin(th) + off * hy - sy; rz = lift - bz
        lx = rx * math.cos(th) + ry * math.sin(th); ly = -rx * math.sin(th) + ry * math.cos(th)
        dx = lx - YAWX; yaw = math.atan2(ly, dx)
        p, k = _ik(math.hypot(dx, ly) - HIP_DX, rz - HIP_DZ)
        out += [math.degrees(yaw), math.degrees(p), math.degrees(k)]
    return np.array(out)

def unfold_pose(t):
    """Can -> stand transition, t in [0,1] (same schedule as the viewer)."""
    sm = lambda x: x * x * (3 - 2 * x)
    e = sm(min(max(t, 0), 1))
    sl, sk = STAND_LK
    p = e * sl
    k = e * min(sl, sk) + sm(min(max((t - 0.55) / 0.45, 0), 1)) * max(sk - sl, 0.0)
    return np.tile([0.0, p, k], 3)


# ---------------------------------------------------------------- tip over onto the side (rev 4.1)
# B and C fold to can mode (that side of the hub rises to can height) while leg A tucks up off the floor, so the only
# support left is the B-C edge, 21 mm from the centre: it falls over towards A. Then everything folds. (The rev 4.0 move,
# A held at the stand, rocks back upright in the rev 4.1 model.)
TIP_TUCK = np.array([0, 120.0, 120.0, 0, 0, 0, 0, 0, 0])
def tip_pose(t, start=None):
    start = STAND if start is None else start
    return keyframe_pose(t, [start, TIP_TUCK], [0, 0.4]) if t < 1.0 else CAN


# ---------------------------------------------------------------- rolling (three-spoke wheel)
def roll_pose(down_deg, params):
    """While lying on its side: kick the leg that is just past the bottom, keep the others folded.
    params: dict(w0, w1 = window of leg angle past the bottom (deg), lift, knee, yaw)."""
    out = np.zeros(9)
    for i, th in enumerate(LEG_DEG):
        rel = (th - down_deg + 180) % 360 - 180          # 0 = this leg is the lowest one
        if params["w0"] <= rel <= params["w1"]:
            out[3 * i: 3 * i + 3] = [params.get("yaw", 0.0), params["lift"], params.get("knee", 0.0)]
    return out


# ---------------------------------------------------------------- keyframe playback (getup)
def keyframe_pose(t, frames, times):
    """Piecewise-smooth interpolation through keyframes (deg) at times (s)."""
    if t <= times[0]: return frames[0]
    for i in range(1, len(times)):
        if t <= times[i]:
            u = (t - times[i - 1]) / (times[i] - times[i - 1]); u = u * u * (3 - 2 * u)
            return frames[i - 1] + u * (frames[i] - frames[i - 1])
    return frames[-1]

def roles_to_legs(down_deg, role_pose):
    """role_pose = [down, left, right] x (yaw, lift, knee): map to legs by which one is lowest.
    'left' is the next leg counter-clockwise from the lowest one (seen from the lid)."""
    rel = [((th - down_deg + 180) % 360 - 180) for th in LEG_DEG]
    down = int(np.argmin(np.abs(rel)))
    order = [down, (down + 1) % 3, (down + 2) % 3]
    out = np.zeros(9)
    for role, leg in enumerate(order):
        out[3 * leg: 3 * leg + 3] = role_pose[3 * role: 3 * role + 3]
    return out


# ---------------------------------------------------------------- rolling by paddling (lying on its side)
# Collision-checked on the CAD: a folded leg cannot yaw (its skin hits the neighbour's at ~10 deg), but
# pushed straight out with lift = knee >= 30 deg it can sweep yaw +-30 deg. Extension and retraction
# happen at yaw 0. These limits are enforced here.
PADDLE_MIN_EXT, PADDLE_MAX_YAW = 30.0, 25.0          # rev 4.1: yaw capped at the cable-checked +-25

def paddle_pose(t, down_deg, p, state):
    """Oar stroke with the leg nearest the bottom.
    p: ext (deg, lift = knee), yaw (deg, sign sets the roll direction), T (s) stroke period."""
    ext = max(p["ext"], PADDLE_MIN_EXT); Y = float(np.clip(p["yaw"], -PADDLE_MAX_YAW, PADDLE_MAX_YAW))
    if "leg" not in state or t - state["t0"] >= p["T"]:            # pick a leg at the start of each stroke
        rel = [abs((th - down_deg + 180) % 360 - 180) for th in LEG_DEG]
        state["leg"], state["t0"] = int(np.argmin(rel)), t
    ph = (t - state["t0"]) / p["T"]
    sm = lambda x: min(max(x, 0.0), 1.0) ** 2 * (3 - 2 * min(max(x, 0.0), 1.0))
    if ph < 0.2:   e, y = sm(ph / 0.2), 0.0                        # push out
    elif ph < 0.6: e, y = 1.0, Y * sm((ph - 0.2) / 0.4)            # power sweep
    elif ph < 0.85: e, y = 1.0, Y * (1 - sm((ph - 0.6) / 0.25))     # sweep back
    else:          e, y = 1 - sm((ph - 0.85) / 0.15), 0.0          # fold in
    out = np.zeros(9)
    out[3 * state["leg"]: 3 * state["leg"] + 3] = [y, ext * e, ext * e]
    return out


# ---------------------------------------------------------------- collision-safe joint band (from the CAD checker)
import json as _json
_BAND = {int(k): v for k, v in _json.load(open(os.path.join(HERE, "knee_band.json"))).items()}
_BL = np.array(sorted(_BAND)); _LO = np.array([_BAND[k][0] for k in _BL]); _HI = np.array([_BAND[k][1] for k in _BL])
def safe_pose(pose):
    """Clamp each leg's knee into the collision-free band for its lift (yaw left as is)."""
    out = np.array(pose, float)
    for i in range(3):
        lift = out[3 * i + 1]
        if lift < 105:
            lo, hi = np.interp(lift, _BL, _LO), np.interp(lift, _BL, _HI)
            out[3 * i + 2] = np.clip(out[3 * i + 2], lo, hi)
    return out


def self_contact_force(robot):
    """Sum of normal forces (N) in robot-robot contacts (legs touching each other / the hub)."""
    m, d = robot.m, robot.d; tot = 0.0; f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if m.geom_bodyid[c.geom1] != 0 and m.geom_bodyid[c.geom2] != 0:
            mujoco.mj_contactForce(m, d, i, f6); tot += abs(f6[0])
    return tot
