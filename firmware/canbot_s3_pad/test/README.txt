Host tests (no hardware needed), run from this folder:
  1. Gait maths vs the laptop's canbot_bus.py (see make_ref.py for making ref47.txt / ref50.txt):
       g++ -O2 -std=c++17 -I../src gait_check.cpp -o gait_check && ./gait_check ref50.txt 50 && ./gait_check ref47.txt 47
     4 Dec 2026: 480 frames each, worst difference 5e-10 deg (ripple + level, rev 5.0 and rev 4.7 legs).
  2. The whole firmware against 9 simulated servos and a scripted Xbox controller / console:
       g++ -std=c++17 -O1 -Istub -I../src sim_s3.cpp -o sim_s3 && ./sim_s3       (NOECHO=1 ./sim_s3 : bus without echo)
     4 Dec 2026: all 16 checks pass, with and without bus echo.
