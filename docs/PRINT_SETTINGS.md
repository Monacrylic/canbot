# CanBot rev 5.0: what to print and how

All STLs are already in print orientation; don't rotate them. Each plate is also a `.3mf` in `print/3mf_plates/` (arranged for a 256 × 256 bed) with a preview picture.

**General:** 0.4 mm nozzle, 0.2 mm layers, PLA unless noted. Parts are small and load across their layers, so favour layer bonding over speed. The edges that sit on the bed already have a 0.5 mm elephant-foot chamfer: no extra compensation needed.

| Plate | File | Qty | Material | Supports | Notes |
|---|---|---|---|---|---|
| **1 Fit tests (print first)** | `CanBot_FIT_TEST_knee_pocket` | 1 | PLA | on (as the shin) | A servo should push in by hand without sanding and not rattle. |
| | `CanBot_FIT_TEST_hip_pocket` | 1 | PLA | off | Hip servo pocket of the thigh. |
| | `CanBot_FIT_TEST_yaw_cradle` | 1 | PLA | off | One hub cradle. Push a real servo straight down: walls must not crack. |
| | `CanBot_FIT_TEST_lid_snap_hub` + `_lid` | 1 + 1 | PLA | off | The lid ring should click on and pull off by hand. |
| | `CanBot_FIT_TEST_partition_rim` | 1 | PLA | off | Try it in the printed hub before printing the full partition: it must drop onto the ledge and sit flat without force. |
| | `CanBot_PIN_SWEEP_ear_2.85_2.95_3.05` | 1 | PLA | off | 6 pins, ear section 2.85 / 2.95 / 3.05 (1 / 2 / 3 notches). Pick the one that presses in firmly. The robot plate uses 3.05. |
| **2 Body** | `CanBot_hub_body` | 1 | PLA or PETG | off | **4+ walls, 30 %+ infill, nozzle 5-10 °C hotter, less part cooling.** The yaw-servo walls bend across layers when servos go in. PETG is more forgiving. |
| | `CanBot_lid` | 1 | PLA or PETG | off | Same as the hub: the snap fingers flex across layers. |
| | `CanBot_partition` | 1 | PLA | off | Electronics plate with zip-tie grid. Prints flat, no bridges. |
| **3 Leg joints** | `CanBot_coxa_qty3` | 3 | PLA | off | Prints upside down (as given). |
| | `CanBot_thigh_qty3` | 3 | PLA | off | |
| | `CanBot_knee_post_qty3` | 3 | PLA | off | Small: slow down or print with the shins. |
| | `CanBot_pivot_pin_qty6` | 6 | PLA | off | Tiny. Prints lying on its flat so layers run along the pin. Use a brim or print several at once; 2 perimeters. |
| **4 Shins** | `CanBot_shin_qty3` | 3 | PLA | **on (tree, from build plate)** | Lies on its flat inner face. The knee pocket ceiling and the wing undersides need support; the pocket is open on two sides so it comes out easily. |
| **5 Foot pads (optional)** | `CanBot_foot_pad_qty3` | 3 | **TPU** | off | Extra grip. The designer's robot walks without them. |
| **6 Tool** | `CanBot_CAL_ring_qty2` | 2 | any | off | Clamps the folded robot to its can shape while servo zeros are read. |

**The designer's build:** Sunlu PLA+ for every part, 0.2 mm layers, 20 % infill. For the hub and lid, add walls (4+) and run a little hotter if their snap fingers or servo walls crack.

## If something doesn't fit
- Servo too tight in a pocket: lightly sand the crush ribs (the 4 small ridges), not the walls.
- Pins loose: use a 3.05 pin from the sweep or a drop of CA on the head. Pins tight: 2.95.
- CAL rings won't slide over the legs: scale them up 0.5 % in the slicer.
