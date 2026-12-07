"""MuJoCo Playground environments for CanBot (MJX / MuJoCo Warp, GPU-batched).

  CanBotGetup  - from any fall (random orientation, random leg pose) to the standing pose.
  CanBotRoll   - lying on its side in can mode, roll in the commanded direction with the leg paddle.

Observations are only what the real robot has: IMU (gyro + gravity direction) and its own last servo
commands (ES9051 servos give no position feedback), plus the last action. The critic gets privileged
state. Actions are deltas on the commanded joint angles; commands reach the servos one control step
(20 ms) late, and joint torque is clamped at the servo's stall torque by the model itself.
"""
import os
from typing import Any, Dict, Optional, Union
import numpy as np
import jax, jax.numpy as jp
import mujoco
from mujoco import mjx
from ml_collections import config_dict
from mujoco_playground._src import mjx_env

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "canbot_mjx.xml")
D2R = np.pi / 180
STAND = jp.array(np.tile([0.0, 85.0, 85.0], 3) * D2R)   # rev 3.6 stand (fits the 120 deg servo)
_band = {int(k): v for k, v in __import__("json").load(open(os.path.join(HERE, "knee_band.json"))).items()}
BAND_L = jp.array(sorted(_band)) * D2R
BAND_LO = jp.array([_band[k][0] for k in sorted(_band)]) * D2R
BAND_HI = jp.array([_band[k][1] for k in sorted(_band)]) * D2R


def _common_config(**kw):
    cfg = config_dict.create(
        ctrl_dt=0.02, sim_dt=0.002, episode_length=300, action_scale=0.12, impl="jax",
        naconmax=64 * 1024, njmax=200,
        noise=config_dict.create(gyro=0.15, gravity=0.04),
        settle_time=0.3,
    )
    cfg.update(kw)
    return cfg


class CanBotBase(mjx_env.MjxEnv):
    def __init__(self, config, config_overrides=None):
        super().__init__(config, config_overrides)
        self._mj_model = mujoco.MjModel.from_xml_path(XML)
        self._mj_model.opt.timestep = self._config.sim_dt
        self._mjx_model = mjx.put_model(self._mj_model, impl=self._config.impl)
        self._imu = self._mj_model.site("imu").id
        self._hub = self._mj_model.body("hub").id
        self._lo = jp.array(self._mj_model.actuator_ctrlrange[:, 0])
        self._hi = jp.array(self._mj_model.actuator_ctrlrange[:, 1])
        self._settle = int(self._config.settle_time / self._config.sim_dt)

    # ---- sensing
    def gravity(self, data):
        return data.site_xmat[self._imu].T @ jp.array([0.0, 0.0, -1.0])
    def gyro(self, data):
        return mjx_env.get_sensor_data(self.mj_model, data, "gyro")

    def band_violation(self, cmd):
        """How far each knee is outside the CAD collision-safe band for its lift (rad)."""
        lift, knee = cmd[1::3], cmd[2::3]
        lo, hi = jp.interp(lift, BAND_L, BAND_LO), jp.interp(lift, BAND_L, BAND_HI)
        near = lift < 105 * D2R
        return jp.sum(near * (jp.maximum(lo - knee, 0) + jp.maximum(knee - hi, 0)))

    def obs(self, data, info):
        info["rng"], k1, k2 = jax.random.split(info["rng"], 3)
        g = self.gravity(data) + self._config.noise.gravity * jax.random.uniform(k1, (3,), minval=-1, maxval=1)
        w = self.gyro(data) + self._config.noise.gyro * jax.random.uniform(k2, (3,), minval=-1, maxval=1)
        state = jp.concatenate([w, g, info["cmd"] - STAND, info["last_act"]] + self.extra_obs(info))
        priv = jp.concatenate([state, data.qpos[7:], data.qvel[6:], data.qvel[:6], data.xpos[self._hub][2:3],
                               data.actuator_force])
        return {"state": state, "privileged_state": priv}

    def extra_obs(self, info):
        return []

    # ---- stepping with one control step of latency
    def apply(self, state, action):
        info = state.info
        cmd = jp.clip(info["cmd"] + action * self._config.action_scale, self._lo, self._hi)
        data = mjx_env.step(self.mjx_model, state.data, info["pending"], self.n_substeps)
        info["pending"] = cmd
        info["last_last_act"] = info["last_act"]; info["last_act"] = action; info["cmd"] = cmd
        return data, info

    @property
    def xml_path(self): return XML
    @property
    def action_size(self): return self._mjx_model.nu
    @property
    def mj_model(self): return self._mj_model
    @property
    def mjx_model(self): return self._mjx_model

    def _make(self, qpos, qvel, ctrl):
        data = mjx_env.make_data(self.mj_model, qpos=qpos, qvel=qvel, ctrl=ctrl, impl=self.mjx_model.impl.value,
                                 naconmax=self._config.naconmax, njmax=self._config.njmax)
        data = mjx.forward(self.mjx_model, data)
        data = mjx_env.step(self.mjx_model, data, ctrl, self._settle)
        return data.replace(time=0.0)


# ============================================================================ getup
def getup_config():
    return _common_config(
        drop_height=0.12,
        reward=config_dict.create(orientation=1.0, height=1.0, posture=1.0, stand_still=0.5,
                                  action_rate=-0.01, torques=-0.5, band=-1.0),
        z_des=0.061,
    )

class CanBotGetup(CanBotBase):
    def __init__(self, config=None, config_overrides=None):
        super().__init__(config or getup_config(), config_overrides)

    def _random_cmd(self, rng):
        k1, k2, k3 = jax.random.split(rng, 3)
        lift = jax.random.uniform(k1, (3,), minval=0.0, maxval=110 * D2R)
        lo, hi = jp.interp(lift, BAND_L, BAND_LO), jp.interp(lift, BAND_L, BAND_HI)
        knee = lo + (hi - lo) * jax.random.uniform(k2, (3,))
        yaw = jax.random.uniform(k3, (3,), minval=-0.3, maxval=0.3) * (lift > 30 * D2R)
        return jp.stack([yaw, lift, knee], 1).reshape(-1)

    def reset(self, rng):
        rng, k1, k2, k3, k4 = jax.random.split(rng, 5)
        cmd = jp.where(jax.random.bernoulli(k1, 0.5), self._random_cmd(k2), jp.zeros(9))   # half start folded as a can
        quat = jax.random.normal(k3, (4,)); quat = quat / (jp.linalg.norm(quat) + 1e-6)
        qpos = jp.zeros(self.mjx_model.nq).at[2].set(self._config.drop_height).at[3:7].set(quat).at[7:].set(cmd)
        qvel = jp.zeros(self.mjx_model.nv).at[:6].set(jax.random.uniform(k4, (6,), minval=-0.3, maxval=0.3))
        data = self._make(qpos, qvel, cmd)
        info = {"rng": rng, "cmd": cmd, "pending": cmd, "last_act": jp.zeros(9), "last_last_act": jp.zeros(9)}
        metrics = {f"reward/{k}": jp.zeros(()) for k in self._config.reward.keys()}
        return mjx_env.State(data, self.obs(data, info), jp.zeros(()), jp.zeros(()), metrics, info)

    def step(self, state, action):
        data, info = self.apply(state, action)
        g = self.gravity(data); z = data.xpos[self._hub][2]
        up_err = jp.sum(jp.square(g - jp.array([0, 0, -1.0])))
        upright = up_err < 0.02; at_h = z > self._config.z_des - 0.006; gate = upright * at_h
        r = {
            "orientation": jp.exp(-2.0 * up_err),
            "height": jp.exp(jp.minimum(z, self._config.z_des) * 10) - 1.0,
            "posture": gate * jp.exp(-1.0 * jp.sum(jp.square(info["cmd"] - STAND))),
            "stand_still": gate * jp.exp(-0.5 * jp.sum(jp.square(action))),
            "action_rate": jp.sum(jp.square(action - info["last_act"])),
            "torques": jp.sum(jp.square(data.actuator_force / 0.069)) / 9,
            "band": self.band_violation(info["cmd"]),
        }
        r = {k: v * self._config.reward[k] for k, v in r.items()}
        reward = jp.clip(sum(r.values()) * self.dt, 0.0, 1e4)
        for k, v in r.items(): state.metrics[f"reward/{k}"] = v
        done = jp.isnan(data.qpos).any().astype(jp.float32)
        return state.replace(data=data, obs=self.obs(data, info), reward=reward, done=done, info=info)


# ============================================================================ rolling
def roll_config():
    return _common_config(
        reward=config_dict.create(roll=1.0, lying=0.5, action_rate=-0.01, torques=-0.3, band=-1.0),
        target_rate=3.5,            # rad/s (200 deg/s)
    )

class CanBotRoll(CanBotBase):
    """Lying on its side; command +1 / -1 = roll direction about the can axis."""
    def __init__(self, config=None, config_overrides=None):
        super().__init__(config or roll_config(), config_overrides)

    def reset(self, rng):
        rng, k1, k2, k3 = jax.random.split(rng, 4)
        roll = jax.random.uniform(k1, (), minval=-np.pi, maxval=np.pi)
        side = jp.where(jax.random.bernoulli(k2), 1.0, -1.0)
        # body z (can axis) horizontal along world +-y, rolled about it
        q1 = jp.array([jp.cos(-side * np.pi / 4), jp.sin(-side * np.pi / 4), 0.0, 0.0])
        q2 = jp.array([jp.cos(roll / 2), 0.0, 0.0, jp.sin(roll / 2)])
        quat = jp.array([q1[0] * q2[0] - q1[1] * q2[1], q1[0] * q2[1] + q1[1] * q2[0], -q1[1] * q2[3], q1[0] * q2[3]])
        qpos = jp.zeros(self.mjx_model.nq).at[2].set(0.035).at[3:7].set(quat)
        data = self._make(qpos, jp.zeros(self.mjx_model.nv), jp.zeros(9))
        command = jp.where(jax.random.bernoulli(k3), 1.0, -1.0)
        info = {"rng": rng, "cmd": jp.zeros(9), "pending": jp.zeros(9), "last_act": jp.zeros(9),
                "last_last_act": jp.zeros(9), "command": command}
        metrics = {f"reward/{k}": jp.zeros(()) for k in self._config.reward.keys()}
        return mjx_env.State(data, self.obs(data, info), jp.zeros(()), jp.zeros(()), metrics, info)

    def extra_obs(self, info):
        return [info["command"][None]]

    def step(self, state, action):
        data, info = self.apply(state, action)
        w = self.gyro(data); g = self.gravity(data)
        rate = info["command"] * w[2]                      # roll rate about the can axis, in the commanded sense
        r = {
            "roll": jp.minimum(rate, self._config.target_rate) / self._config.target_rate,
            "lying": jp.exp(-10 * jp.square(g[2])),        # stay on the side (can axis horizontal)
            "action_rate": jp.sum(jp.square(action - info["last_act"])),
            "torques": jp.sum(jp.square(data.actuator_force / 0.069)) / 9,
            "band": self.band_violation(info["cmd"]),
        }
        r = {k: v * self._config.reward[k] for k, v in r.items()}
        reward = jp.clip(sum(r.values()) * self.dt, 0.0, 1e4)
        for k, v in r.items(): state.metrics[f"reward/{k}"] = v
        done = jp.isnan(data.qpos).any().astype(jp.float32)
        return state.replace(data=data, obs=self.obs(data, info), reward=reward, done=done, info=info)


# ============================================================================ domain randomisation
def domain_randomize(model: mjx.Model, rng: jax.Array):
    """Per-env physics randomisation: floor friction, servo strength / stiffness / back-EMF damping,
    link masses and the hub's centre of mass."""
    @jax.vmap
    def rand(rng):
        k = jax.random.split(rng, 6)
        friction = model.geom_friction.at[0, 0].set(jax.random.uniform(k[0], minval=0.3, maxval=1.0))
        s = jax.random.uniform(k[1], (model.nu,), minval=0.75, maxval=1.1)          # stall torque scale
        forcerange = model.actuator_forcerange * s[:, None]
        kp = jax.random.uniform(k[2], (model.nu,), minval=0.8, maxval=1.25) * model.actuator_gainprm[:, 0]
        gainprm = model.actuator_gainprm.at[:, 0].set(kp)
        biasprm = model.actuator_biasprm.at[:, 1].set(-kp)
        damping = model.dof_damping.at[6:].multiply(jax.random.uniform(k[3], (model.nu,), minval=0.8, maxval=1.25))
        body_mass = model.body_mass * jax.random.uniform(k[4], (model.nbody,), minval=0.9, maxval=1.15)
        body_ipos = model.body_ipos.at[1].add(jax.random.uniform(k[5], (3,), minval=-0.004, maxval=0.004))
        return friction, forcerange, gainprm, biasprm, damping, body_mass, body_ipos
    f, fr, gp, bp, dmp, bm, bi = rand(rng)
    in_axes = jax.tree_util.tree_map(lambda x: None, model)
    in_axes = in_axes.tree_replace({"geom_friction": 0, "actuator_forcerange": 0, "actuator_gainprm": 0,
                                    "actuator_biasprm": 0, "dof_damping": 0, "body_mass": 0, "body_ipos": 0})
    model = model.tree_replace({"geom_friction": f, "actuator_forcerange": fr, "actuator_gainprm": gp,
                                "actuator_biasprm": bp, "dof_damping": dmp, "body_mass": bm, "body_ipos": bi})
    return model, in_axes
