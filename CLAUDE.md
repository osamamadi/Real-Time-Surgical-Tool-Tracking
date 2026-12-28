# Background - trust this, do not rediscover the project

- Repo: C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking, branch feat/view-poses. Never
  switch to main (it lacks this work). Python: .venv\Scripts\python. Tests: python -m unittest.
- UR3e (192.168.1.2) + Robotiq 2F-85 + RealSense D415 on the wrist. 6 tools: stick, scissors, round box,
  scissors_large, scissors_small, tweezers. Model v3, thresholds 0.35.
- Poses: HOME (table) and TRAY (VIEW#3#). Started from the desktop icon (robot/tracker_app.py ->
  or_dashboard --live). The robot runs script v11 (robot/versions/v11).
- Flow: arm_move.py plan() -> grasp point (grasp.py, grasp_point.py, tweezers.py), angle
  (grasp_orientation.py), tray rules (tray.py), sequence (cycle.py) -> robot_guard.py -> robot script.
- mm in the robot base. grasp.json: jaw_axis x. Gripper: 0 = open 85 mm, 255 = closed. Tray: rim 57 mm,
  floor 8 mm above the table (data/calib/tray_position.json).
- Commands: PICK#x#y#dz#a#, PLACEAT#x#y#a# (table); PICK#x#y#dz#a#g#, PLACEAT#x#y#a#g# (TRAY only, g =
  gripper opening); HOME; VIEW#3#. Put-down is always straight.
- URScript rule from the lab: side threads only set flags. Only the main program moves the arm, kills
  the motion thread or calls stopl. A passing fake robot is not proof.
- Never deploy or move the arm without my word. Script changes go in a NEW versions/v12. Never remove
  STOP, force guard, limits or reach checks. Speed slider stays at 100 %.
- Before a deploy or camera use, close our own programs yourself (match by command line).
