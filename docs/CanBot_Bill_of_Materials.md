# CanBot rev 5.0: bill of materials

Everything you need besides the printed parts. This is what the designer's own robot uses.

## Electronics

| # | Part | Qty | Spec / notes |
|---|---|---|---|
| 1 | **Feetech SCS0009 serial bus servo** (also sold as Waveshare SC09) | 9 | 4-6 V (runs at 5 V here), 300° travel, TTL serial bus at 1 Mbps, 23.2 × 12.1 × 25.25 mm. Each bag has the horns and 3 screws used below. Other servos will not fit: every pocket is modelled on this servo's official CAD. |
| 2 | **Waveshare Bus Servo Adapter (A)** | 1 | Drives the servo bus. USB mode (jumper B) to set servo IDs from a computer; UART mode (jumper A) when the ESP32 drives it. 42 × 33 mm. |
| 3 | **ESP32-S3 Super Mini** | 1 | The robot's brain. Talks to the adapter on GPIO 5 / 6 and to the controller over Bluetooth LE. |
| 4 | **Xbox Series X\|S wireless controller** (model 1914) | 1 | Must speak Bluetooth LE. An Xbox One controller model 1708 works after a firmware update. Older models 1537 / 1697 have no Bluetooth and won't work. |
| 5 | **Buck converter, TPS565201 module, 5 V out** | 1 | One buck feeds both the servo bus (adapter DC input) and the ESP32-S3's 5V pin. TPS565201: 4.5-17 V in, up to 5 A. Set or buy it for 5 V. |
| 6 | **2S (7.4 V) LiPo, 450 mAh, 100C** | 1 | Sits on top of the lid (tape or a strap). ~10-20 min of walking. A high C rating matters: the servos pull several amps in bursts. |
| 7 | Power switch | optional | The designer's robot has none yet (unplug the battery). A switch in the battery lead rated for 5 A+ is a sensible addition. |
| 8 | 2S LiPo balance charger | 1 | Any. |

## Wiring

| # | Part | Qty | Notes |
|---|---|---|---|
| 9 | 3-way bus connector boards (one comes in each servo bag) | from the bags | The servos are daisy-chained with these: each leg's hip and knee leads meet at one on the thigh, and the leg cables and yaw leads join up in the hub to the adapter. |
| 10 | Servo leads / 3-pin cables | from the bags | The servo bags' own cables were enough on the designer's robot. |
| 11 | 22 AWG silicone wire, red/black | ~0.5 m | Battery → buck → adapter and ESP32 5V. |
| 12 | Battery connector matching your LiPo (JST / XT30) | 1 pair | |
| 13 | 3 jumper wires (or solder) | 3 | S3 GPIO 5 → adapter TX, GPIO 6 → adapter RX, GND → GND. Wired straight, no level shifting needed. |

## Fasteners and small parts

| # | Part | Qty | Notes |
|---|---|---|---|
| 14 | Servo ear screws (from the servo bags) | 18 | Two per servo, both ears screwed. **Every screw comes in the servo bags: nothing else to buy.** |
| 15 | Horn screws (from the servo bags) | 9 | One per horn. |
| 16 | Single-arm horns, cut from the servo's straight double-arm horn | 9 | Cut one arm off flush at the hub (see the guide). |
| 17 | Zip ties, 2.5 mm wide (3.6 mm also fit) | ~10 | Board mounting through the partition's 4.2 mm hole grid. |
| 18 | Pivot pins | 6 | **Printed** (`CanBot_pivot_pin_qty6.stl`). No metal dowels needed. |

## Tools

- Small Phillips screwdriver with a shank ≤ 7.5 mm (it has to reach down the screwdriver slots)
- Flush cutters (horns, supports) and a file
- 2-3 mm flat blade (for prying horns off; the parts have pry notches)
- Flat pliers or a small vise (pressing the pivot pins in straight)
- Soldering iron, heat-shrink, multimeter
- A computer with Python 3 (servo setup) and PlatformIO or Arduino IDE (firmware)
- A 5-6 V, ≥ 3 A bench supply (or the robot's battery + buck) for the servos during setup. **Never 12 V.**
- Optional: a 2.4 GHz WiFi network for wireless firmware updates

## Filament

| Material | Parts | Approx. |
|---|---|---|
| PLA / PLA+ (designer used Sunlu PLA+; PETG also works for the hub and lid) | everything except the foot pads | ~250-300 g for the robot, ~30 g for the fit tests, ~15 g for the CAL rings (estimate from part volumes; check your slicer) |
| TPU (95A), optional | 3 foot pads (the designer's robot walks without them) | < 5 g |
