<div align="center">

# CanBot

### A three-legged walking robot that folds into a can.

Nine bus servos · ESP32-S3 · Xbox controller · no accelerometer · fully 3D printed

[![Hardware: CC BY-NC-SA 4.0](https://img.shields.io/badge/hardware-CC%20BY--NC--SA%204.0-lightgrey)](LICENSE-hardware.md)
[![Code: MIT](https://img.shields.io/badge/code-MIT-blue)](LICENSE)
[![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-red)](firmware/canbot_s3_pad)
[![MuJoCo](https://img.shields.io/badge/sim-MuJoCo-orange)](sim)

<img src="media/canbot_open_close.gif" width="720" alt="CanBot unfolding from a can and standing up">

</div>

---

CanBot started with a simple idea: a robot that hides in plain sight as an everyday object. Closed, it's just a can sitting on your desk. Open it up and it stands on three legs and walks away.

Folded, CanBot is a Ø84 × 187 mm cylinder. The legs' curved outer skins *are* the can wall, the hub is the top and the lid snaps on. Unfolded, it stands on three legs, walks, tips itself over, gets back up and sits back down into its can, all from an Xbox controller paired straight to an ESP32-S3.

This repository has everything needed to build one: print files, a step-by-step assembly guide, the bill of materials, the servo setup script, firmware, the parametric CAD source with its fit checks, and the MuJoCo simulation used to design it.

> **CanBot is a starter platform.** The goal of this project was simply to have fun with the form factor. The mechanics, power, servo bus and walking are done. The next steps are a camera and a microphone, a more powerful board, and training it with reinforcement learning. The hub has room for whatever you want to add.

<table>
  <tr>
    <td align="center"><img src="media/canbot_xbox_walk.gif" height="360" alt="Walking with an Xbox controller"><br><sub><b>Walking from an Xbox controller</b></sub></td>
    <td align="center"><img src="media/canbot_tip_and_getup.gif" height="360" alt="Tipping over and getting back up"><br><sub><b>Tipping over and getting back up</b></sub></td>
  </tr>
</table>

<p align="center">
  <img src="media/canbot_render.jpg" width="49%" alt="CanBot render, standing">
  <img src="media/canbot_crate_render.jpg" width="49%" alt="CanBot render, climbing out of a crate">
  <img src="media/canbot_unfold_sequence_render.jpg" width="98%" alt="Unfold sequence render">
</p>

## At a glance

| | |
|---|---|
| **Size** | Ø84.1 × 187.1 mm folded |
| **Legs** | 3 × (yaw, hip, knee) = 9 joints |
| **Servos** | 9 × Feetech SCS0009 serial bus servos, with position, speed, load, voltage and temperature feedback |
| **Brain** | ESP32-S3 Super Mini |
| **Servo bus** | Waveshare Bus Servo Adapter (A), 1 Mbps half-duplex TTL |
| **Control** | Xbox Series X\|S controller over Bluetooth LE, no PC or app needed |
| **Power** | 2S 450 mAh LiPo → one 5 V buck (TPS565201) for the servos and the ESP32 |
| **Mass** | ~465 g (estimated in the sim) |
| **Gaits** | ripple (~31 mm/s in sim) and level-lid (the top stays within ~1° in sim) |
| **Extras** | wireless firmware updates and a WiFi console (`telnet canbot.local`) |

## Build one

<p align="center">
  <img src="media/canbot_printbed.jpg" width="38%" alt="Legs on the print bed">
  <img src="media/canbot_with_parts.jpg" width="58%" alt="CanBot with its printed parts">
</p>

| Step | Guide |
|---|---|
| 1. Get the parts | [Bill of materials](docs/CanBot_Bill_of_Materials.md): 9 servos, bus adapter, ESP32-S3, buck, LiPo, Xbox controller. Every screw comes in the servo bags. |
| 2. Print | [Print settings](docs/PRINT_SETTINGS.md): fit-test coupons first, then six ready-arranged plates in [`print/`](print). PLA+, 0.2 mm, 20 % infill. |
| 3. Assemble | [Assembly guide](docs/CanBot_Assembly_Guide.md): servo IDs, hub, legs, wiring, partition, electronics |
| 4. Flash and calibrate | [Firmware README](firmware/canbot_s3_pad/README.md): PlatformIO or Arduino IDE, then fold it into the printed CAL rings and type `zero` |

The short version: give each servo its ID with [`tools/servo_setup/canbot_bus.py`](tools/servo_setup); fit each horn while its servo holds centre and the joint is in the can pose; flash the S3; calibrate. Then press **A** and it stands.

## Controls

| Xbox controller | |
|---|---|
| **A** | stand. After a fall: get up |
| **B** | sit, folding back into the can |
| **Left stick / D-pad** | walk forward and back. Push further to go faster |
| **X** | tip over onto its side on purpose |
| **View** | switch gait: ripple ↔ level-lid |
| **D-pad right** | sit/stand speed |
| **Menu** | servos hold / go limp after a move |
| **LB + RB** | **emergency stop** |

The USB console (115200 baud) has the same moves plus `scan`, `pos`, `loads`, `zero`, `show`, `walk f|b <n>`, `gait`, `tip`, `getup` and more (`help`). After `wifi set`, firmware updates go over WiFi (`pio run -e ota -t upload`), and `telnet canbot.local` gives you the console without a cable.

## Sensing without an accelerometer

CanBot has **no IMU**. Everything it knows about its own body comes from the servos.

Each SCS0009 on the bus reports its **position, speed, load, voltage and temperature**. Read back from all nine joints, that's a surprisingly rich picture:

- **Did the move finish?** Moves don't have to run on a timer. The controller can wait until every servo reports that it has arrived, so a slow or blocked joint holds the next step back instead of being overrun.
- **Is something in the way?** A joint sitting at high load without arriving is pushing against the floor, another leg or a hand. The robot can stop, back off or try again instead of stalling or breaking a part.
- **Which way up is it lying?** After a fall, the robot spreads its legs into a star. The legs on the ground push back and carry load; the leg in the air doesn't. Comparing the servo loads tells it which leg is on top, and so which get-up move to play. In the simulation this load check names the top leg correctly from all 24 lying angles tested.
- **Calibration by hand:** with the servos limp, the positions they report as you move the legs give each joint's zero and direction, so a horn can go on at any spline tooth.

The servos already carry the sensors, so the electronics come down to three small boards and some wire. Adding an IMU later is easy (the S3 has free pins), but the base design shows how far servo feedback alone goes.

<p align="center">
  <img src="media/sim_blind_getup.gif" width="640" alt="MuJoCo sim: the blind get-up reads servo loads to find the top leg, then stands"><br>
  <sub><b>The blind get-up in the MuJoCo sim:</b> spread into a star, read the hip loads, pick the move for the leg on top, stand.<br>
  Render it yourself with <code>firmware/canbot_s3_pad/tools/getup/render_blind.py</code> (<a href="media/sim_blind_getup.mp4">MP4</a>).</sub>
</p>

**Status:** sitting, standing, walking, the controller, the tip-over and the blind get-up all work on the robot (see the GIFs above). The get-up search and validation scripts are in [`firmware/canbot_s3_pad/tools/`](firmware/canbot_s3_pad/tools) and run against the sim in this repo.

## Simulation

[`sim/`](sim) is a MuJoCo model of CanBot built straight from the CAD:

- the real servo geometry and collision hulls for every part
- the servos' torque-speed curve, 0.29° position resolution and the 50 Hz bus
- a current-limited buck that sags and browns out under load
- the leg cables as tendons, and the servos' position and load readback

```
pip install -r sim/requirements.txt
cd sim
python try_canbot.py          # Windows / Linux
mjpython try_canbot.py        # macOS
```

Then type `stand`, `walk 0`, `tip`, `roll 1`, `getup`, `status` or `buck 10` in the terminal. The shin length, stand pose and get-up moves in this design were all chosen from runs of this sim. Details are in [sim/README_SIM.md](sim/README_SIM.md).

Also in there:

- CMA-ES searches for the get-up and roll moves
- robustness checks (weak servos, extra mass, slippery floors)
- a replay of sim motions against the CAD for self-collisions
- an MJX / MuJoCo Playground setup for reinforcement learning on a GPU (`train_playground.py`, `train_colab.ipynb`; still on an older geometry)

The older `sim/getup_feedback.py` is the IMU-based get-up from before the IMU was dropped. It's kept for comparison.

## CAD

Every printed part comes from one parametric Python model, [`cad/canbot_model.py`](cad/canbot_model.py) (manifold3d + trimesh), built around the servo maker's own CAD.

```
pip install manifold3d trimesh numpy scipy rtree
cd cad
python canbot_model.py out      # rebuilds every part into cad/out/
python fit_check.py             # pockets, insertion paths, screwdriver paths, horns, pins
python check_clearance.py       # swept self-collision over the joint ranges
```

Knobs are environment variables, for example `CANBOT_SHIN=48` for a longer shin. The fit checks need the servo CAD: see [cad/servo_step/README.md](cad/servo_step/README.md) for the download. To browse the assembly in 3D, run `python -m http.server` in [`viewer/`](viewer) and open `localhost:8000`.

## Repository layout

```
docs/        assembly guide, bill of materials, print settings, figures
print/       stl/ (one file per part, quantity in the name) and 3mf_plates/ (six arranged plates)
firmware/    canbot_s3_pad/: ESP32-S3 firmware (PlatformIO and Arduino IDE), plus its sim tools
tools/       servo_setup/: set servo IDs and fit horns from a laptop
             laptop_pad/: drive the robot from a laptop + Xbox pad over USB (optional)
cad/         parametric model and the fit / clearance / wiring checks
sim/         MuJoCo simulation
viewer/      browser 3D viewer
media/       photos, renders, GIFs, sim videos
```

## Next steps and ideas

What's next for CanBot:

- A camera and a microphone
- A more powerful board in the hub for vision and voice
- Training it with reinforcement learning, starting from the MuJoCo model in this repo

Other ideas if you build one:

- Eyes: a pair of round displays in the lid
- An IMU for closed-loop balance
- A bigger battery, or a power switch and charging port

If you build one or remix it, I'd love to see it.

## License

- **Printed parts, CAD and documentation:** [CC BY-NC-SA 4.0](LICENSE-hardware.md). Remix and share with credit, non-commercially, under the same license.
- **Firmware, scripts and simulation code:** [MIT](LICENSE).

The servo maker's CAD isn't included; see [cad/servo_step/README.md](cad/servo_step/README.md).

---

<div align="center">

Designed and built by **Sid** ([Monacrylic](https://github.com/Monacrylic))

</div>
