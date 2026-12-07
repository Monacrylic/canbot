> **Rev 5.0 (30 Nov 2026):** this sim is rebuilt from the rev 5.0 CAD (40 mm shin, 187.1 mm can, partition, stand 80/90).
> `canbot_sim.py` reads the leg geometry from `model_params.json`. The feedback getup moves (`getup_fb_best.*`) are re-tuned
> for this shape: 24/24 lying angles with the 3 A buck, 0.08-0.12 retries. Rebuild for another shin with
> `CANBOT_SHIN=<mm> python build_collision.py && python build_mjcf.py && python make_knee_band.py && python build_mjcf.py`.
> The tables below are the rev 4.1 results; see `../../REV5_0_NOTES.md` for rev 5.0.

# CanBot simulation (MuJoCo), rev 4.1

A physics model of CanBot **rev 4.1**: the 1 L king-can size, nine Feetech SCS0009 (SC09) bus servos, built straight from the rev 4.1 CAD (`../canbot_model.py`) with the official SC09 STEP servo and the trimmed stock horn.

## Try it (5 minutes)

1. Install Python 3.10 or newer, then in a terminal:

   ```
   pip install mujoco numpy imageio imageio-ffmpeg pillow cma
   ```

2. Go into this folder (`CanBot_sim/sim`) and start the interactive sim:

   | Computer | Command |
   |---|---|
   | Windows / Linux | `python try_canbot.py` |
   | Mac | `mjpython try_canbot.py` (`mjpython` comes with the mujoco package; the 3D window needs it on macOS) |

3. A 3D window opens with CanBot standing as a can. Click back into the **terminal**, type a command and press Enter:

   | Command | What happens |
   |---|---|
   | `stand` | unfolds from the can and stands up |
   | `walk 0` | walks (ripple gait); the number is the heading in degrees: 0 = towards leg A, 120 = leg B, 240 = leg C |
   | `stop` | stops and stands |
   | `fold` | folds back into a can |
   | `tip` | throws itself onto its side |
   | `roll 1` / `roll -1` | paddles itself along while lying on its side |
   | `getup` | gets up from lying on its side, using the IMU and the servos' position and load feedback (retries up to 4 times) |
   | `push 2` | shoves the hub sideways with 2 N |
   | `weak` / `strong` | servos at 70 % torque (tired battery) / back to 100 % |
   | `buck 10` | sets the 6 V buck's current limit in A (default 3) |
   | `status` | what the firmware would read: every servo's position and load, rail voltage and current, IMU |
   | `reset` | back to a standing can |

   In the window: left-drag orbits, right-drag pans, scroll zooms, Space pauses. Double-click a part, then Ctrl + right-drag to pull on it. The panel in the top-left shows the live limits (rail voltage and current, the hardest-working servo, cable tension, clipped commands).

Just looking: `python -m mujoco.viewer --mjcf canbot.xml` opens the model with no controller (it slumps, because nothing drives the servos).

Video without a window: `python demo.py my_video.mp4 --no-getup` (unfold, walk, tip, roll; about 2 minutes). `canbot_rev41_demo.mp4` is that run.

## The real-world limits in the model

| Limit | How it is modelled | Where |
|---|---|---|
| **Servo angle window** | Each servo only accepts goals inside its EEPROM angle limits: **lift and knee 0–120°** (the CAD's swept clearance), **yaw ±25°** (the leg cables are verified over ±25°; the parts clear ±30°). Goals outside are clipped, and the panel says which. | `CTRL` in `build_mjcf.py`, actuator `ctrlrange` |
| Hard stops | Joint stops at −5…125° (lift, knee) and ±35° (yaw), standing in for the parts hitting each other just outside the cleared window | `LIM` in `build_mjcf.py` |
| **Servo torque and speed** | SCS0009 at 6 V: 0.226 N·m stall (2.3 kg·cm), 10.5 rad/s no load (0.10 s/60°), torque falls linearly with speed (back-EMF damping), rotor inertia, gear friction | `build_mjcf.py` servo class |
| Servo resolution and bus | Goals and readback in whole counts (300°/1024 = 0.29°). One SYNC WRITE of all nine goals per 20 ms frame (50 Hz), landing 4 ms later | `Servos` in `canbot_sim.py` |
| **Power supply** | 2S LiPo → 6 V buck, **3 A** limit. Servo current = 0.04 A idle + 1.0 A × load / stall. Above 3 A the rail sags, and every servo's torque sags with it; below 4.0 V the servos drop out (go limp) until it recovers | `Supply` in `canbot_sim.py` (`I_BUCK`) |
| **Wiring** | Each leg cable (thigh splice → hub floor hole) and each knee lead (shin → thigh) is a MuJoCo tendon wrapped round its hinge knuckle, cut to the lengths in `wire_check.py` (62.2 and 21.7 mm). If a pose would stretch one, it goes taut and pulls back; the panel shows the tension | `<tendon>` in `canbot.xml`, `cable_lengths.json`, `sweep_cables.py` |
| **Mass** | 510.9 g from the rev 4.1 part volumes (printed parts at their effective print density), 20 g per servo, battery 30 g, board, buck, wires | `model_params.json` |
| **Sensors** | Per servo: position, speed and load (what the SCS0009 reports). IMU on the ring board: accelerometer and gyro with noise. Rail voltage | `<sensor>` in `canbot.xml`; `read_servos()`, `read_imu()` in `canbot_sim.py` |
| Self-collision | Legs, coxas and hub collide through convex pieces built from the rev 4.1 CAD (126 shin, 24 coxa, 24 thigh) | `build_collision.py` |
| Safe poses | No yaw while folded; knee kept in the band near can mode; lift ≤ knee + 40° | `safe_pose()`, `paddle_pose()` |

## Results (rev 4.1 model, `compare_eval.py` and `demo.py`)

| | Rev 4.1 | Rev 4.0 |
|---|---|---|
| Mass | 510.9 g | 503.5 g |
| Unfold peak / stand hold (% of stall) | 97 / 20 | 97 / 20 |
| Hub height standing | 88 mm | 88 mm |
| Walk (nominal) | 28 mm/s | 28 mm/s |
| Roll (fixed test stroke in `robustness.py`) | 236 °/s | 53 °/s |
| Getup (feedback, `getup_feedback.py`) | **23/24 lying angles** with a 3 A or a 10 A buck (avg 2.0 / 1.3 retries); the old timed keyframes: 4/24 | unsolved |
| Leg cables taut | never (worst 3D path 51.5 of 62.2 mm, knee lead 19.8 of 21.7) | not modelled |
| 6 V rail, demo run | peak demand 8.4 A; over the 3 A buck limit for 2.7 s of 12.6 (mostly rolling); dips to 3.85 V for 6 ms when it lands on its side | not modelled |

What the limits show:
- **The 3 A buck is the tightest limit.** Standing takes about 1 A and walking 2–2.6 A, but tipping and rolling ask for up to 8 A. A 5 A buck (or a bigger rail capacitor plus a slower roll stroke) would keep the rail at 6 V.
- **Getup works with feedback** (23/24, see below); a bigger buck mainly saves retries.
- The servo angle window never cuts off a goal in the demo, and the cables never go taut.
- The rev 4.0 tip-over move (leg A held at the stand while B and C fold) rocks back upright in this model, so the tip now **tucks leg A up** while B and C fold (`tip_pose()`).
- The convex pieces of a leg's own coxa and shin overlap by 0.15 mm in can mode, which jammed the knee; that pair is excluded from contact (the CAD's swept check clears it over the legal range).
- While rolling, the folded shins press on the hub with up to 32 N for a moment when they land under the robot's weight.

## Getup with feedback (`getup_feedback.py`)

The ES9051 had no feedback, so the old getup played keyframes on a timer and only worked from 4 of 24 lying angles (6/24 with a big buck; more servo torque didn't help, so the move was the problem, not the strength). The SCS0009 reports position and load, so the getup is now a small state machine:

1. **Align (IMU):** paddle-roll until the lowest point is 22° past the nearest leg, the angle the move works best from.
2. **Move (position):** three keyframes; the next one starts only when every servo reports it has arrived (within 8°), or after 0.8 s.
3. **Abort (load + position):** if a servo sits at 95 %+ load and hasn't arrived, fold back to can mode.
4. **Check (IMU):** upright, so stand. If not, align again and retry (up to 4 times).

Results from 24 lying angles: 23/24 get up with either buck. The 3 A buck needs more retries (2.0 on average vs 1.3) and still dips to 3.9 V. A first-try success takes about 6 s, a typical one with a retry 10 s. The legs bump each other while getting up: median peak 6 N, with a 126 N slam in 2 of 24 runs. That is above the old 5 N "clean" bar, so check `cad_replay_check.py` before trusting it on the printed parts. `python render_getup.py out.mp4 30 10` renders one run (`canbot_rev41_getup.mp4`). `python getup_feedback.py search 45 [start.npy]` re-runs the search (about 30 minutes on 4 cores).

## Rebuilding from the CAD

```
pip install manifold3d trimesh numpy scipy rtree coacd
python build_collision.py     # convex collision pieces (about 4 minutes)
python build_mjcf.py          # canbot.xml, meshes/, model_params.json
python sweep_cables.py        # checks the cable tendons over the joint window
```

Run them from this folder, with `canbot_model.py` and `servo_step/` one level up.

## Other tools (from earlier revisions, all run on this model)

| Command | What it does |
|---|---|
| `python compare_eval.py` | One-page summary: mass, unfold and stand torque, walk, roll, getup, self-contact |
| `python robustness.py` | Walk, roll and getup under weaker servos, extra latency, other floors and extra mass |
| `python paddle_search.py` | Re-tunes the rolling stroke |
| `python run_overnight.py --hours 8` | Overnight search for the old timed getup (superseded by `getup_feedback.py`) |
| `python cad_replay_check.py` | Replays sim joint angles through the exact CAD collision checker |

Not updated for rev 4.1: `canbot_mjx.xml` / `canbot_playground.py` / `train_playground.py` (the GPU RL setup is still rev 3.3 geometry and has no supply or cable model).
