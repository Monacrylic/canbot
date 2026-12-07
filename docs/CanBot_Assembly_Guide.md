# CanBot rev 5.0: assembly guide

CanBot is a 3-legged, 9-servo walking robot that folds into a can (Ø84 × 187 mm). This guide takes you from printed parts to a robot that stands, sits and walks from an Xbox controller.

Allow an evening for printing the fit tests and setting up the servos, and an evening for the build.

**Read these three rules before you start:**

1. **Servo power is 5-6 V only.** The SCS0009 is a 4-6 V servo, and the bus adapter passes its DC input straight to the servos. 12 V will kill them.
2. **A horn only goes on while its servo is powered and holding centre** (step 4). Unpowered servos turn freely, so there is no point pre-centring them.
3. **Push servos straight into their pockets.** The pocket walls are thin and break if levered sideways across the print layers.

---

## 0. Names you'll see

![Leg names](images/fig1_leg_names.png)

- **Hub:** the top cylinder; it holds the three **yaw** servos. **Lid:** snaps on top. **Partition:** the electronics plate inside the hub.
- Each leg, from the hub down: **coxa** (turns on the yaw servo), **thigh** (carries the hip servo, hinged to the coxa), **shin** (carries the knee servo, hinged to the thigh), **foot pad** (TPU).
- **Joints:** yaw (leg swings sideways), lift (hip), knee.
- **Legs A, B, C:** pick any leg as A; B and C follow anticlockwise seen from above.
- **Can shape = zero pose:** every leg straight down, outer skins forming the can wall. Every horn is fitted in this pose.

## 1. Print the fit tests first

Print plate 1 (`print/3mf_plates/plate1_fit_tests.3mf`, ~1 h) and try each coupon with a real servo before printing the robot. Details in `PRINT_SETTINGS.md`.

| Coupon | Good result |
|---|---|
| knee pocket, hip pocket | servo pushes in by hand, no rattle, no sanding |
| yaw cradle | servo pushes straight down, walls don't crack |
| lid snap pair | clicks on, pulls off by hand |
| pin sweep | pick the pin that presses in firmly and doesn't fall out |

Then print plates 2-6. The foot pads (plate 5) are optional.

## 2. Prepare the horns

Each servo bag has a straight double-arm horn. CanBot uses a **single-arm horn**: cut one arm off flush with the hub with flush cutters, and file the stub smooth. Make 9.

## 3. Give every servo its ID (bench)

The firmware expects these IDs. Write each number on the servo case with a marker.

| Leg | yaw | lift (hip) | knee |
|---|---|---|---|
| A | 1 | 2 | 3 |
| B | 4 | 5 | 6 |
| C | 7 | 8 | 9 |

Set-up:

1. Waveshare Bus Servo Adapter (A): jumper on **B (USB)**, 5-6 V on the DC input, USB to your computer.
2. `pip install pyserial`, then `python tools/servo_setup/canbot_bus.py` (or `python canbot_bus.py COM7` on Windows, `/dev/tty.usbserial-…` on macOS).
3. For each servo, **one at a time on the bus**:
   - `scan`: a new servo shows as ID 1.
   - `setid <n>`: gives it its number.
   - `sweep <n>`: horn off, the shaft wiggles ±30° and returns. That proves the servo works.
4. Keep the adapter and laptop on the bench: you'll use `fit` while assembling.

## 4. How a horn goes on (used in steps 6, 9 and 12)

1. Plug that servo into the bench bus.
2. `fit <id>`: the servo moves slowly to centre (511) and holds.
3. Put the joint in its zero pose and push the horn onto the spline. If it doesn't drop on, swing the part until a tooth engages, or type `+` / `-` (1°) or `++` / `--` (3°) to turn the servo instead.
4. Screw the horn screw in, then `free <id>`.

A spline tooth is 18°, so a horn always lands within ±9° of zero. The calibration in step 17 removes that error; you never need to keep servos centred between steps.

## 5. Hub: yaw servos

1. Take servos 1, 4 and 7. Each drops **upside down** into one of the three cradles in the hub floor, shaft down through the D-shaped hole. It only fits one way.
2. Push each straight down until the ears sit on their ledges. Don't rock it.
3. Two ear screws per servo.
4. Leave the leads hanging up inside the hub.

## 6. Coxas on the yaw servos

For each leg (A on servo 1, B on 4, C on 7):

1. Seat a single-arm horn in the slot in the coxa's top plate.
2. Turn the hub over. `fit <id>` for that yaw servo.
3. Line the coxa up in its zero pose: centred on its yaw servo, its outer face following the hub rim (figure below).
4. Press it onto the spline and drive the horn screw in from below. `free <id>`.

![Yaw zero, seen from below](images/fig5_yaw_zero_from_below.png)

The horn screw is only reachable now, before the thigh is fitted.

## 7. Thighs: hip servos

For each thigh (servo 2 for leg A, 5 for B, 8 for C):

1. Slide the hip servo into the thigh's pocket with its lead going into the groove in the far wall.
2. Screw the far ear, then the near ear into the boss under it.

## 8. Thigh onto the coxa

1. Put the thigh between the coxa's two ears, the servo spline on the horn side.
2. Press a pivot pin through the coxa's plain ear into the thigh. Push it in straight with flat pliers or a small vise on the head bar. Don't lever it in at an angle; the pin and ear can split.
3. The thigh should swing freely on the pin.

## 9. Hip horn

Do this **before the shin goes on** (the shin blocks the screw).

1. Let the thigh hang straight down (can shape).
2. `fit <id>` for the hip servo, swing the thigh until a tooth engages, push the horn into the coxa's horn slot onto the spline, screw, `free <id>`.

## 10. Shins: knee servos

For each shin (servo 3 for A, 6 for B, 9 for C):

1. Drop the knee servo into the shin's pocket from above, lead first into the end bay and out through the wire exit.
2. Screw the far ear through the screwdriver slot in the shin's wing.
3. Slide a **knee post** down its dovetail in the shin floor until it stops under the near ear.
4. Screw the near ear into the post, working through the horn window.

## 11. Shin onto the thigh

1. Push the shin up into the thigh's knee ears.
2. Press a pivot pin through the thigh's plain ear into the shin, as in step 8.

## 12. Knee horn

1. Straighten the knee (shin in line with the thigh). Only in this position does the horn window line up with the spline, so you can't swing the shin to find a tooth.
2. `fit <id>` for the knee servo, then `+` / `-` until the horn slides onto the spline through the window (at most ±9°). Screw, `free <id>`.

**Removing a horn later:** take the screw out, put a 2-3 mm blade in the pry notch next to the horn's hub, and lever it up. Yaw horns come off with the coxa: lever in the gap between the coxa's chamfer and the hub.

## 13. Leg wiring

The SCS0009 servos share one 3-wire bus, so the wiring is a daisy chain. Each servo bag has a small 3-way connector board; those are all you need.

1. On each thigh's inner face, just below the hip axis, plug the hip and knee leads into a 3-way connector board. Its third socket takes the **leg cable** (a servo cable from the bags) that goes up to the hub.
2. Route the leg cable across the hip, close to the hinge axis, and up through the round hole in the hub floor.
3. Swing each leg through its full range by hand and check nothing pulls tight.

The leads are long enough without extensions (knee lead ~37 mm spare).

## 14. Foot pads (optional)

The TPU pads press into the pocket under each shin for more grip. The designer's robot walks fine without them.

## 15. Partition

1. Thread the three leg cables up through the partition's centre keyhole.
2. Lay the three yaw leads in the three rim notches.
3. Drop the partition onto the ledge inside the hub, USB notch at the back (above the hub's USB opening).

![Partition zip-tie grid](images/partition_zipties.png)

## 16. Electronics

Zip-tie the boards to the partition through the 4.2 mm hole grid (8 mm pitch, 2.5 or 3.6 mm ties): the ESP32-S3 Super Mini, the bus adapter and the buck.

```
 2S LiPo ── TPS565201 buck (5 V) ──┬── Waveshare adapter DC input ── servo bus (9 servos)
                                   └── ESP32-S3 Super Mini 5V pin

 ESP32-S3 GPIO 5 ───> adapter TX header pin
 ESP32-S3 GPIO 6 <─── adapter RX header pin
 ESP32-S3 GND    ──── adapter GND   (must be shared)
 Adapter jumper: A (UART)
```

- **One 5 V buck runs everything:** the servos (through the adapter) and the S3 (its 5V pin). Don't feed the S3's 5V pin while its USB is plugged into a computer; unplug the battery when you flash over USB, or flash over WiFi.
- **TX to TX, RX to RX** (Waveshare labels its header for the host side). If `scan` finds nothing, swap these two wires: that can't damage anything. No level shifting is needed.
- Don't use GPIO 43/44: the S3 prints boot messages on 43, which would go onto the servo bus.
- **Bus:** join the three leg cables and the three yaw leads with the 3-way connector boards from the servo bags, and run one cable to the adapter's servo port.
- **Battery:** the 2S 450 mAh LiPo sits on top of the lid (tape or a strap) with its lead going in beside the lid. There's no power switch: plug the battery in to turn the robot on, unplug it to turn it off.

## 17. Firmware

Firmware is in `firmware/canbot_s3_pad/` (its README has the full detail).

- **PlatformIO:** open the folder, `pio run -t upload`, then `pio device monitor` (115200).
- **Arduino IDE:** open `arduino/canbot_s3_pad/canbot_s3_pad.ino`. Board *ESP32S3 Dev Module*, USB CDC On Boot *Enabled*, Flash 4 MB, Partition *Minimal SPIFFS (1.9MB APP with OTA)*. Library Manager: **XboxSeriesXControllerESP32_asukiaaa** 1.1.x with its dependencies. esp32 board package 3.3.x.
- A blank Super Mini may need boot mode for the first upload: hold BOOT, tap RESET, release BOOT. After uploading over USB, unplug and replug it.
- **Wireless updates (optional):** copy `src/ota_secret.example.h` to `src/ota_secret.h` and set your own password, type `wifi set` in the console once (2.4 GHz network), then `pio run -e ota -t upload`. `telnet canbot.local` gives the console over WiFi.

## 18. Calibrate (zero) the legs

The firmware ships with the designer's servo zeros. Yours will differ, so capture them once:

1. Print the two **CAL rings**.
2. USB console: `scan` must list IDs 1-9.
3. Type `zero`. All servos go limp.
4. Fold the robot into the can shape. Slide one ring up from the feet to just below the hips, and the second onto the feet. Stand it up, press each leg lightly outwards against the rings, and press Enter.
5. `show` prints the saved zeros. `pos` shows live joint angles: in the can shape they should all read near 0.

![CAL rings](images/fig4_cal_rings.png)

Redo `zero` whenever you refit a horn. The zeros are stored in the ESP32's flash and survive power cycles and reflashing.

## 19. First moves

1. Hold the robot in the air: `stand`, then `sit`.
2. On the floor: `walk f 2`.
3. Pair the controller: with the S3 powered (LED blinking blue), hold the controller's pair button until the Xbox logo flashes fast. The LED turns green. Update the controller's firmware first (Xbox Accessories app on Windows).

| Controller | Action |
|---|---|
| A | stand. After a fall: try to get up (work in progress, see below) |
| B | sit (fold into the can) |
| Left stick / D-pad up-down | walk forward / back (push further = faster) |
| View | gait: ripple ↔ level-lid (standing still only) |
| D-pad right | sit/stand speed |
| X | tip over onto its side on purpose (from standing) |
| Menu | servos hold / go limp after sit and stand |
| **LB + RB** | **emergency stop: all servos limp** |

**Getting up** is still being tuned. CanBot has no accelerometer: after a fall it spreads its legs and reads the servo loads to tell which leg is on top, then plays a get-up move. If it doesn't make it, press A again or stand it up by hand.

## 20. Lid

Push the lid straight down until the three fingers click (USB notch at the back). To open, pull straight up using the nail notch above the USB port.

![Snap lid](images/lid_snap.png)

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `scan` finds nothing | Jumper position (B for USB on the bench, A for the ESP32), servo power on the DC input, swap TX/RX, shared GND, right COM port. `canbot_bus.py` prints a diagnosis. |
| A servo says `DOES NOT FIT` / runs out of range | That horn is a tooth or more off. Remove it, `fit <id>`, refit in the zero pose, `zero` again. |
| Robot stalls or browns out when standing | Supply too weak: the servos need ≥ 3 A together. Lower the speed (D-pad right). |
| Feet scuff in the level gait | Use the ripple gait (View button); the level gait wants a smooth floor. |
| Lid loose | Reprint the lid in PETG, or check the hub's top groove printed cleanly. |
| Hub walls crack when fitting yaw servos | More walls, hotter nozzle, less cooling, or PETG. Push servos straight down. |
