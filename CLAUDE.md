# Background - trust this, do not rediscover the project

- Repo: C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking, branch feat/view-poses. Never
  switch to main (it lacks this work). Python: .venv\Scripts\python. Tests: python -m unittest.
- UR3e (192.168.1.2) + Robotiq 2F-85 + RealSense D415 on the wrist. 6 tools: stick, scissors, round box,
  scissors_large, scissors_small, tweezers. Model v3, thresholds 0.35.
- Poses: HOME (table) and TRAY (VIEW#3#). Started from the desktop icon (robot/tracker_app.py ->
  or_dashboard --live). The robot runs script v12 (robot/versions/v12, hashes frozen), deployed 29 Dec 2026, not yet proven on the arm.
  The page needs v12.
- DEFAULT FLOW "Tray -> Table" (switch on the page, remembered in data/app/arm_direction.json): at TRAY click a tool -> pick,
  look, HOME by itself holding it -> click a free spot on the table -> put down straight (handles at the bottom, Flip 180 before
  the click), HOME, look, back to TRAY by itself. A tool on the table can
  be picked at HOME too: click a new spot (it stays at HOME) or press Tray and put it in the tray. A miss stays at TRAY (HOME for a table pick); not seen at HOME, any error or STOP: it stops, nothing
  goes on by itself. Nothing moves when the app opens. "Table -> Tray" is the other direction (pick on the table, straight to TRAY).
  Steps: arm_move.py _cycle(), out(), _next_step() (status line); cycle.py.
- Flow: arm_move.py plan() -> grasp point (grasp.py, grasp_point.py, tweezers.py), angle
  (grasp_orientation.py), tray rules (tray.py), sequence (cycle.py) -> robot_guard.py -> robot script.
- mm in the robot base. grasp.json: jaw_axis x. Gripper: 3 = open 85 mm, 230 = shut (estimated), 255 = commanded closed. Tray: rim 57 mm,
  floor 8 mm above the table (data/calib/tray_position.json).
- Commands (v12, docs/V12_CONTRACT.md): TRAY, from TRAY and back: PICK#x#y#dz#a#g#m#, PLACEAT#x#y#a#g#, TDIP#x#y#a#; TABLE:
  PICKG#x#y#dz#a#g#m#, PLACEATG#x#y#a#g# (g = opening, m = lowest position accepted after closing); HOME; VIEW#3#. W3_BACK = ON
  (HOME wrist 3 = -74.58 deg). Put-down is always straight.
- URScript rule from the lab: side threads only set flags. Only the main program moves the arm, kills
  the motion thread or calls stopl. A passing fake robot is not proof.
- Never deploy or move the arm without my word. v12 is frozen: script changes go in a NEW versions/v13. Never remove
  STOP, force guard, limits or reach checks. Speed slider stays at 100 %.
- Before a deploy or camera use, close our own programs yourself (match by command line).
