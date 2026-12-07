# CanBot S3 + Xbox controller firmware (rev 5.0)

The ESP32-S3 Super Mini replaces the laptop. It talks to the Waveshare bus servo adapter over UART, and the Xbox
controller pairs straight to the S3 over Bluetooth LE. Sit, stand, walk (ripple and level-lid gaits) and the
controller buttons are the same as `canbot_bus.py` + `canbot_pad.py`.

**Status (7 Dec 2026):** runs on the robot: sit, stand, both gaits, the controller, emergency stop and wireless
updates. The deliberate tip-over (X) is tuned in the sim, and the get-up after a fall (A after a tip) is work in
progress. PC tests: `test/` checks the
gait maths against the laptop's `canbot_bus.py` and the console against 9 simulated servos.

## 1. Wiring

```
 ESP32-S3 Super Mini              Waveshare Bus Servo Adapter (A)
 -------------------              -------------------------------
 GPIO 5  (bus TX)  ------------>  TX   (header pin)
 GPIO 6  (bus RX)  <------------  RX   (header pin)
 GND               -------------  GND  (must be shared)
 USB-C  <- laptop or power bank   DC jack <- 5-6 V servo supply (same as now)
                                  Jumper: UART position (Waveshare calls it "A"; USB is "B")
```

- **TX to TX, RX to RX.** Waveshare's own wiring guide for MCUs says "RX-RX, TX-TX": the header pins are labelled
  for the host side. If `scan` finds nothing, swap the two data wires. That can't damage anything.
- **Jumper.** Move it to the other position from where it sits for USB. With the jumper on USB, the adapter's USB
  chip drives the bus and the S3 can't.
- **Shared ground.** S3 GND to adapter GND, always. Without it nothing works.
- **Don't use GPIO 43/44** (the pins marked TX/RX on some Super Minis). The chip prints boot messages on GPIO 43, which
  would go onto the servo bus at every reset. GPIO 5 and 6 are free, not boot pins, and can be changed at the top of
  `src/main.cpp` (`BUS_TX`, `BUS_RX`).

**Logic levels.** The S3 runs at 3.3 V and its pins are **not 5 V tolerant**. Its 3.3 V TX into the adapter is fine.
The adapter is designed for 3.3 V hosts (Waveshare's own example wires a Raspberry Pi straight to it, which is also
3.3 V), but check once before connecting the RX wire: power the adapter, and measure its **RX header pin to GND**.

- About 3.3 V: wire it straight to GPIO 6.
- About 5 V: put a divider in that one wire: adapter RX -> 1 kΩ -> GPIO 6, and GPIO 6 -> 2 kΩ -> GND.

**Power.**
- The servos stay powered from the adapter's DC jack (5-6 V, as now). Never connect the servo supply to the S3's
  3V3 pin.
- On the bench, power the S3 from USB-C (laptop or power bank). The laptop also gives you the console.
- On the robot, feed the S3's **5V pin from a 5 V source** (a small 5 V buck from the battery, or a power bank).
  Don't put the 6 V servo rail on the 5V pin, and don't feed the 5V pin while USB is plugged in.

## 2. Flashing

**PlatformIO (VS Code):** open this folder, then `pio run -t upload` and `pio device monitor` (115200).

**Arduino IDE:** open `arduino/canbot_s3_pad/canbot_s3_pad.ino`.
- Board: *ESP32S3 Dev Module*. USB CDC On Boot: *Enabled*. Flash Size: *4MB*.
  Partition Scheme: *Minimal SPIFFS (1.9MB APP with OTA)*.
- Library Manager: install **XboxSeriesXControllerESP32_asukiaaa** (1.1.x). Say yes to its dependencies
  (NimBLE-Arduino 2.x, XboxControllerNotificationParser, XboxSeriesXHIDReportBuilder).
- Use esp32 board package 3.3.x. The 4.0 release candidates changed the Bluetooth libraries.

A blank Super Mini may need boot mode for the first upload: hold BOOT, tap RESET, release BOOT, then upload.

### Wireless upload (OTA)

After one USB upload of this firmware, new firmware can go in over WiFi:

1. Copy `src/ota_secret.example.h` to `src/ota_secret.h` and set your own password. Without that file OTA is off.
   Keep it private: anyone on your WiFi with it can flash the robot.
2. USB console: `wifi set`, then type the WiFi name and password (2.4 GHz only). They're stored in the S3's flash,
   not in any file. `wifi` shows the IP, `wifi off` forgets them.
3. From then on: `pio run -e ota -t upload`. If `canbot.local` isn't found, add `--upload-port <IP>`.

Uploads are accepted only while the robot is idle (not mid-walk or mid sit/stand). The servos keep holding their pose
during the upload; the LED turns purple. If an upload fails, the old firmware stays. The first time, Windows may ask
to let Python through the firewall: allow it on private networks, since the S3 connects back to the PC to fetch the
firmware.

## 3. Pairing the controller

Works with Xbox controllers that speak **Bluetooth LE**:
- **Xbox Series X|S controller** (model 1914): yes.
- **Xbox One controller with Bluetooth** (model 1708, the Xbox button sits in the front face rather than the top plastic): yes, after a firmware
  update in the Windows *Xbox Accessories* app (firmware 5.x).
- Elite Series 2 / Adaptive controller, updated: should work.
- Older Xbox One controllers (models 1537, 1697) have no Bluetooth at all and **won't work**.

The model number is inside the battery compartment. Update the controller's firmware in Xbox Accessories first.

To pair: power the S3 (LED blinks blue), then hold the small pair button on top of the controller until the Xbox
logo flashes fast. The LED turns green when it's connected. Afterwards it reconnects by itself when you switch the
controller on. Pairing with the S3 replaces the controller's Bluetooth pairing with your PC (a USB cable or Xbox
Wireless Adapter on the PC still works). To pair a different controller, type `pad forget` in the console.

## 4. Controls

| Controller | Action |
|---|---|
| A | stand. After a tip (X or Y): get up from lying on its side without an accelerometer (spreads its legs, reads the servo loads to tell which leg is on top, plays the get-up, no upright check yet: press A again if needed) |
| B | sit (fold into the can) |
| Left stick or D-pad up / down | walk forward / backward while held (push further = faster) |
| Release | eases out of the step and settles in stand |
| X | full tip-over onto its side (sim-tuned: B and C swing and drop while A pushes up, it falls towards A, then folds into the can). From stand. Set it upright by hand, then A |
| D-pad right | sit/stand speed 90 -> 30 -> 60 -> 90 deg/s |
| Y | the first tip-over move (A tucks, B and C fold). Rocks back upright on rev 5.0; kept for comparison |
| Menu (small right button) | servos hold / go limp after sit and stand |
| View (small left button) | gait ripple <-> level (standing still only) |
| **LB + RB together** | **emergency stop: all servos limp (the robot drops)** |

If the controller disconnects while walking, the robot eases out of the step and stands.
After an emergency stop, A stands it up again. If the legs flopped far off the lift = knee path, it moves one servo at
a time, like the laptop's step mode.

Status LED: blinking blue = looking for the controller, green = connected, red = emergency stop or a servo not
answering.

## 5. First power-up checklist

1. USB console (115200): `scan` should list IDs 1-9. If not, check the jumper, TX/RX (swap), GND, and servo power.
2. **Calibrate:** the built-in calibration is the designer's robot. Yours will differ: type `zero` (all limp), fold the
   robot into the can shape with the two CAL rings on, and press Enter. IDs and joint directions stay as built in
   (A = 1/2/3, B = 4/5/6, C = 7/8/9 for yaw/lift/knee). `show` prints the result.
3. `legs` should say **rev 5.0** (40 mm shin, stand 80/90), the default. `legs 4.7` is only for the older, longer legs.
4. Robot held up off the table: `stand`, then `sit`. Then on the floor: `walk f 2`.
5. Then the controller: A, stick forward, release, B.

Console commands: `help`, `scan`, `pos`, `free all|<id>`, `stand`, `sit`, `tip`, `tipfull`, `getup`, `loads`, `walk f|b <n>`, `gait [ripple|level]`,
`period <s>`, `speed <deg/s>`, `hold on|off`, `legs [5.0|4.7]`, `zero`, `show`, `defaults`, `pad`, `pad forget`,
`wifi`, `wifi set`, `wifi off`.
`pad` shows the live stick value: up should be positive. If it's negative, set `PAD_INVERT_Y = false` in `main.cpp`.
Any key during a console move stops it.

## Files

- `src/main.cpp`: firmware (bus, calibration, sit/stand/walk, controller task, console).
- `src/canbot_gait.h`: ripple + level gait and leg IK, ported from `canbot_bus.py`.
- `src/canbot_ota.h`: WiFi + wireless upload. `ota_auth.py` passes the OTA password to the `ota` upload env.
- `arduino/canbot_s3_pad/`: the same code laid out for the Arduino IDE.
- `test/`: PC tests (`gait_check.cpp` against the Python, `sim_s3.cpp` against simulated servos). See `test/README.txt`.

**Wireless console.** On the same WiFi, `telnet canbot.local` (or PuTTY, Telnet, port 23) gives the same console as
USB, so you can read the get-up's load numbers without a cable. Turn on the Windows Telnet client once with
`dism /online /Enable-Feature /FeatureName:TelnetClient` (admin), or use PuTTY.
