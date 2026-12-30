# Background - trust this, do not rediscover the project

- Repo: C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking, branch feat/view-poses. Never
  switch to main (it lacks this work). Python: .venv\Scripts\python. Tests: see run_all below.
- UR3e (192.168.1.2) + Robotiq 2F-85 + RealSense D415 on the wrist. 6 tools: stick, scissors, round box,
  scissors_large, scissors_small, tweezers. Model v3, thresholds 0.35.
- Poses: HOME (table; base joint -97.58 deg since v13, -72.58 before) and TRAY (VIEW#3#). Started from the desktop icon (robot/tracker_app.py ->
  or_dashboard --live). This PC works with robot script v15 (robot/current.py is the ONE place) since 30 Dec 2026, not yet copied to the robot and not yet
  proven on the arm; v14 (v13, but faster) works on the real arm. The icon copies this PC's script by itself when the robot has another one of robot/versions; it asks only for an unknown one. v13 = v12 + the new HOME (REF, TCP_ERR, CAP_Q turned by -25 deg), the table zone, the tray's numbers
  (robot/tools/make_home.py wrote the script and data/calib together; old files: data/calib/backup_old_home). Script and files must match
  (arm_move.mixed()): else every arm command is refused. BRING_BACK_30DEC.bat brings back the version before (tag v7-before-auto).
- Pages: / = menu, /manual = the main page, /auto (auto_mode.py, docs/AUTO_CONTRACT.md), /collect, /calib. One owner of the arm: control.mode_block().
- Table: a target must lie in the ZONE_* of the script (table_zone.py); the detector sees only that at HOME. Straight on the table = along the tray's
  short side. Tweezers and round box may lie either end up (tray.ENDS). Automatic grasp height 2 mm, scissors and
  scissors_large 1 mm (grasp_height.py). TRAY and TABLE are picked by the same rules and code (docs/AUTO_CONTRACT.md, section 10): after a miss or slip
  1 mm lower (never under 1) and another point, higher after caught more / contact, never the same real command twice, two failures = another tool first.
  The stick is held 60 mm from its thick end (stick_grip.py, docs/STICK_GRIP.md), both larger scissors on the blades (blade_grip.py).
  Auto: put down (gripper open) = done, a picture never stops it; a put-down that touches something = one more try at another free spot. It ends for
  STOP, robot / link errors, a contact while carrying, a second put-down contact, a gripper that is not empty when it should be.
- Heights in the tray (cloth measured 4.9 mm above the table, 3-6): v14 picks from TRAY_FLOOR = 8 mm: thin tools are missed in the tray, 8 of 8. v15
  (robot/tools/make_v15.py, docs/v14_to_v15.diff; the current one) = v14 + TRAY_PICK_FLOOR = 4 mm for picks; put-downs keep 8. With v15 the PC adds
  0 ... 3 mm for the cloth around the tool from the depth picture, 1 without good depth (tray_depth.py). Camera plane in the tray: 5 mm (tray.LIES_MM).
- v14 (robot/tools/make_v14.py, docs/v13_to_v14.diff): joint moves 1.0 rad/s (holding 0.7), travel 0.30 m/s, grip force 120 for thin tools. After STOP up to about 13 cm.
- Tests: python -m or_dashboard.tests.run_all (older suites run with TRACKER_SCRIPT=v12 and the old files).
- DEFAULT FLOW "Tray -> Table" (switch on the page, remembered in data/app/arm_direction.json): at TRAY click a tool -> pick,
  look, HOME by itself holding it -> click a free spot on the table -> put down straight (handles at the bottom, Flip 180 before
  the click), HOME, look, back to TRAY by itself. A tool on the table can
  be picked at HOME too: click a new spot (it stays at HOME) or press Tray and put it in the tray. A miss stays at TRAY (HOME for a table pick); not seen at HOME, any error or STOP: it stops, nothing
  goes on by itself. Nothing moves when the app opens. "Table -> Tray" is the other direction (pick on the table, straight to TRAY).
  Steps: arm_move.py _cycle(), out(), _next_step() (status line); cycle.py.
- Flow: arm_move.py plan() -> grasp point (grasp.py, grasp_point.py, tweezers.py), angle
  (grasp_orientation.py), tray rules (tray.py), sequence (cycle.py) -> robot_guard.py -> robot script.
- mm in the robot base. grasp.json: jaw_axis x. Gripper: 3 = open 85 mm, 230 = shut (estimated), 255 = commanded closed. Tray: rim 57 mm,
  floor about 5 mm above the table (data/calib/tray_position.json).
- Commands (v12, docs/V12_CONTRACT.md): TRAY, from TRAY and back: PICK#x#y#dz#a#g#m#, PLACEAT#x#y#a#g#, TDIP#x#y#a#; TABLE:
  PICKG#x#y#dz#a#g#m#, PLACEATG#x#y#a#g# (g = opening, m = lowest position accepted after closing); HOME; VIEW#3#. W3_BACK = ON
  (HOME wrist 3 = -74.58 deg). Put-down is always straight.
- URScript rule from the lab: side threads only set flags. Only the main program moves the arm, kills
  the motion thread or calls stopl. A passing fake robot is not proof.
- Never deploy or move the arm without my word. v12 is frozen; v13 only takes new TCP_ERR values (tools/tcp_offset_lab.py --write-tcp-err). Never remove
  STOP, force guard, limits or reach checks. Speed slider stays at 100 %.
- Before a deploy or camera use, close our own programs yourself (match by command line).
