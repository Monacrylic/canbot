# Servo and horn CAD (download separately)

The manufacturer's SC09 / SCS0009 servo and horn models are not included in this repository. Download them from the
**Model & Drawing** section of Waveshare's SC09 page: https://www.waveshare.com/wiki/SC09_Servo
(the SC09 is the same servo as the Feetech SCS0009).

You only need them for `fit_check.py`, `build_viewer.py` and rebuilding the sim meshes. Building the printable parts
(`python canbot_model.py out`) and running the sim do not need them.

Expected layout here:

```
servo_step/step/SC09_SERVO.step        servo
servo_step/step/SC09_ARM.step          stock horns (the double arm is used)
servo_step/sc09_official_parts/*.ply   one mesh per servo solid, servo-local frame (used by fit_check.py)
servo_step/sc09_official_viewer.stl    whole servo, servo-local frame (viewer and sim visuals)
servo_step/sc09_horn_1arm_local.stl    single-arm horn, horn-local frame
```

Conversion tools are in `../tools/` (`pip install cadquery-ocp trimesh`):
- `step2stl.py <file.step> <outdir>`: one STL per solid
- `fan_patch.py in.stl out.stl`: closes the small hole OCP leaves in the servo's top case
- `make_single_arm.py`: cuts the single-arm horn from the stock double arm

Servo-local frame: origin on the shaft axis at the case top, shaft +Z, near end +X (see `../canbot_model.py`). From
the official SC09 STEP, mm: (x, y, z) -> (-z - 5.7, x, -y - 20.0). Horn-local = (x, z, 3.5 - y).
