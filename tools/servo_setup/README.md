# Servo setup script (`canbot_bus.py`)

A laptop console for the Feetech SCS0009 bus servos through a Waveshare Bus Servo Adapter (A) on USB. Use it to give every servo its ID and to hold each servo at centre while its horn goes on. The assembly guide (steps 3-12) walks through it.

## Install and run

```
pip install pyserial
python canbot_bus.py              # picks the adapter's port if there is only one
python canbot_bus.py COM7         # Windows
python canbot_bus.py /dev/tty.usbserial-XXXX   # macOS / Linux
```

Adapter: jumper on **B (USB)**, **5-6 V** on its DC input (never 12 V: it goes straight to the servos).

## Commands you need for assembly

| Command | What it does |
|---|---|
| `scan` | lists the servos on the bus (ID, position, voltage, temperature). Prints a diagnosis if none answer. |
| `setid <n>` | gives the **one** servo on the bus the ID n (1-20) |
| `sweep <id>` | horn off: wiggles ±30° and back, to check a servo works |
| `fit <id>` | ramps slowly to centre (511) and holds. Then `+` / `-` (1°), `++` / `--` (3°) to nudge |
| `free <id\|all>` | torque off (limp) |
| `pos` | live positions of every servo |

IDs used by the firmware: leg A = 1 (yaw), 2 (lift), 3 (knee); B = 4, 5, 6; C = 7, 8, 9.

## Optional: drive the legs from the laptop

Once all three legs are built, the script can also capture zeros (`zero all`, saved to `leg_cal.json` next to the script) and move the robot: `stand`, `sit`, `walk f 2`, `mode smooth` (needs a ≥ 3 A supply). The robot's ESP32 keeps its own calibration, so on the ESP32 run `zero` there as well (assembly guide step 18).

`help` lists every command. Ctrl+C stops a move; the servos hold where they are.
