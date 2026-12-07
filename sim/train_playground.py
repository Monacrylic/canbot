"""Train a CanBot policy with PPO in MuJoCo Playground (needs an NVIDIA GPU; works on Colab).

  python train_playground.py getup            # fall recovery  (~50 M steps)
  python train_playground.py roll             # roll on command (~30 M steps)
  python train_playground.py getup --smoke    # tiny run to check the pipeline end to end
  python train_playground.py getup --impl warp

Outputs in runs/<task>_<time>/: params.pkl, policy.h (weights for the ESP32 as C arrays),
progress.csv, and sim2sim.mp4 (the trained policy replayed in the full-mesh CPU model, which has
exact self-collision; check this before trusting a policy on hardware).
"""
import os, sys, time, json, pickle, argparse, functools, csv
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
import numpy as np
import jax, jax.numpy as jp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from canbot_playground import CanBotGetup, CanBotRoll, domain_randomize, getup_config, roll_config

TASKS = {"getup": (CanBotGetup, getup_config, 50_000_000), "roll": (CanBotRoll, roll_config, 30_000_000)}
POLICY_LAYERS = (64, 64)          # small enough to run at 50 Hz on the ESP32-S3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task", choices=TASKS)
    ap.add_argument("--steps", type=int, default=None)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--impl", default="jax", choices=["jax", "warp"])
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    print("JAX devices:", jax.devices())
    if jax.default_backend() != "gpu" and not a.smoke:
        sys.exit("No GPU found. Use a CUDA machine or Colab (Runtime > Change runtime type > GPU), or --smoke.")

    from brax.training.agents.ppo import train as ppo
    from brax.training.agents.ppo import networks as ppo_networks
    from mujoco_playground import wrapper

    Env, cfg_fn, default_steps = TASKS[a.task]
    envs = 16 if a.smoke else a.envs
    over = {"impl": a.impl, "naconmax": 48 * envs, "njmax": 150}
    env, eval_env = Env(config_overrides=over), Env(config_overrides=over)
    steps = 20_000 if a.smoke else (a.steps or default_steps)
    run = os.path.join(HERE, "runs", f"{a.task}_{time.strftime('%Y%m%d_%H%M%S')}"); os.makedirs(run, exist_ok=True)

    log = open(os.path.join(run, "progress.csv"), "w", newline=""); w = csv.writer(log); w.writerow(["steps", "reward", "seconds"])
    t0 = time.time()
    def progress(n, m):
        r = float(m.get("eval/episode_reward", np.nan)); w.writerow([n, r, round(time.time() - t0)]); log.flush()
        print(f"{n:>12,d} steps   eval reward {r:8.2f}   {time.time() - t0:6.0f} s", flush=True)

    net = functools.partial(ppo_networks.make_ppo_networks, policy_hidden_layer_sizes=POLICY_LAYERS,
                            value_hidden_layer_sizes=(256, 256, 256), policy_obs_key="state", value_obs_key="privileged_state")
    make_inference, params, _ = ppo.train(
        environment=env, eval_env=eval_env, wrap_env_fn=wrapper.wrap_for_brax_training, randomization_fn=domain_randomize,
        num_timesteps=steps, num_evals=2 if a.smoke else 10, episode_length=env._config.episode_length,
        normalize_observations=True, action_repeat=1, unroll_length=20, num_minibatches=4 if a.smoke else 32,
        num_updates_per_batch=4, discounting=0.97, learning_rate=3e-4, entropy_cost=1e-2, num_envs=envs,
        batch_size=8 if a.smoke else 256, max_grad_norm=1.0, network_factory=net, progress_fn=progress, seed=a.seed)

    pickle.dump(jax.device_get(params), open(os.path.join(run, "params.pkl"), "wb"))
    export_c_header(params, os.path.join(run, "policy.h"), a.task)
    print("saved", run)
    try:
        sim2sim(params, a.task, os.path.join(run, "sim2sim.mp4"))
    except Exception as e:                                         # rendering is optional
        print("sim2sim replay skipped:", e)


# ---------------------------------------------------------------------------- export for the ESP32
def _policy_arrays(params):
    norm, pol = params[0], params[1]
    mean = np.asarray(norm.mean["state"] if isinstance(norm.mean, dict) else norm.mean)
    std = np.asarray(norm.std["state"] if isinstance(norm.std, dict) else norm.std)
    layers = pol["params"]
    names = sorted(layers.keys(), key=lambda k: int(k.split("_")[-1]))
    Ws = [np.asarray(layers[k]["kernel"]) for k in names]; bs = [np.asarray(layers[k]["bias"]) for k in names]
    return mean, std, Ws, bs

def policy_numpy(params):
    """Deterministic policy in numpy: obs -> action in [-1, 1] (same maths the ESP32 runs)."""
    mean, std, Ws, bs = _policy_arrays(params)
    def act(obs):
        x = (np.asarray(obs) - mean) / std
        for i, (W, b) in enumerate(zip(Ws, bs)):
            x = x @ W + b
            if i < len(Ws) - 1: x = x / (1 + np.exp(-x))          # swish (brax default)
        return np.tanh(x[: len(x) // 2])                          # first half = mean of the Gaussian
    return act

def export_c_header(params, path, task):
    mean, std, Ws, bs = _policy_arrays(params)
    def arr(name, a):
        return f"static const float {name}[{a.size}] = {{" + ", ".join(f"{v:.7g}f" for v in a.reshape(-1)) + "};\n"
    out = [f"// CanBot {task} policy, generated by train_playground.py\n// obs -> normalise -> MLP (swish) -> tanh(first {Ws[-1].shape[1]//2} outputs)\n",
           f"#define CANBOT_OBS {mean.size}\n#define CANBOT_ACT {Ws[-1].shape[1] // 2}\n#define CANBOT_LAYERS {len(Ws)}\n",
           arr("obs_mean", mean), arr("obs_std", std)]
    for i, (W, b) in enumerate(zip(Ws, bs)):
        out += [f"#define L{i}_IN {W.shape[0]}\n#define L{i}_OUT {W.shape[1]}\n", arr(f"W{i}", W), arr(f"b{i}", b)]
    out.append("// action scale: cmd += action * 0.12 rad per 20 ms step, clamp to joint limits\n")
    open(path, "w").write("".join(out))


# ---------------------------------------------------------------------------- sim-to-sim check
def sim2sim(params, task, out_mp4, secs=6.0):
    """Run the trained policy in the full-mesh model (exact self-collision, servo pipeline)."""
    os.environ["MUJOCO_GL"] = os.environ.get("MUJOCO_GL", "egl")
    import mujoco, imageio
    from canbot_sim import Robot, STAND as STAND_DEG
    act = policy_numpy(params)
    r = Robot()
    if task == "roll": r.reset_lying(40)
    else: r.reset_lying(40)                     # start from a fall onto the side
    stand = np.radians(STAND_DEG); cmd = np.zeros(9); last = np.zeros(9)
    lo, hi = r.m.actuator_ctrlrange[:, 0], r.m.actuator_ctrlrange[:, 1]
    ren = mujoco.Renderer(r.m, 480, 640); cam = mujoco.MjvCamera(); cam.distance = 0.5; cam.elevation = -20
    frames = []; t0 = r.d.time; next_ctrl = t0
    while r.d.time - t0 < secs:
        if r.d.time >= next_ctrl:
            next_ctrl += 0.02
            g = r.gravity_body(); wv = r.d.sensordata[3:6]
            obs = np.concatenate([wv, g, cmd - stand, last] + ([np.array([1.0])] if task == "roll" else []))
            a_ = act(obs); cmd = np.clip(cmd + a_ * 0.12, lo, hi); last = a_
            cam.lookat[:] = r.d.xpos[r.hub]; cam.azimuth = 130 + 10 * (r.d.time - t0)
            ren.update_scene(r.d, cam); frames.append(ren.render())
        r.step(np.degrees(cmd))
    imageio.mimsave(out_mp4, frames, fps=50)
    print(f"sim2sim: final upright {r.upright():+.2f}, hub height {r.hub_height():.0f} mm")


if __name__ == "__main__":
    main()
