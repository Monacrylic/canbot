Blind get-up search (rev 5.0 MuJoCo sim, 6 Dec 2026). Needs: pip install mujoco numpy cma
  python blind.py <gens> <seed> [out.json]   CMA-ES search of the 3 role keyframes (top leg, bottom legs mirrored)
  python validate.py                          24 lying angles x 2 sides x 8 variations (best.json: 192/192)
  python export.py                            the keyframes as the firmware's GETUP table
  python render_blind.py out.mp4 [angle] [side]   MP4 of one blind get-up (Linux without a display: MUJOCO_GL=egl)
