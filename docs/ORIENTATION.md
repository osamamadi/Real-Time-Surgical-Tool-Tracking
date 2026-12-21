# Orientation-aware grasping (4-DoF): turn the gripper to the tool

Branch `feat/orientation`. **Nothing turns the gripper yet**: `ROTATE_OK = False` in `robot/versions/v9/setup.script`, and the PC only
*shows* the turn until `data/calib/orientation.json` says `{"rotate": true}`. Dry-run and unit tests only so far (no robot).

## What it does

1. **Tool axis** (`or_dashboard/grasp_orientation.py`, `tool_axis`): PCA of the mask's pixels laid on the table plane through the
   calibration, so the angle is in the **base frame** (the picture's own orientation never enters). Long axis, length, width, elongation.
2. **Jaws across it**: closing direction = long axis + 90 deg. The jaw line at the REF orientation is the tool axis `jaw_axis`
   (`grasp.json`, default `y`, **still unchecked on the real fingers**). Turn `theta` = (long axis + 90 - jaw line at REF), in (-90, 90].
3. **Gripper turn**: about the **table normal (base z) through the TCP**, so the grasp position stays put and the tool's tilt from the
   vertical stays the REF's. Orientation sent = `Rz(theta) * R_REF` as matrices (robot: `pose_trans(p[0,0,0,0,0,d2r(a)], REF_P)`), never `rz + a`.
   `theta > 0` = counter-clockwise seen from above. 0 = the REF orientation that already grasps (inside 5 deg of across: no turn).
4. **180 deg symmetry**: `theta` and `theta -+ 180` close on the same line. `theta` in (-90, 90] is used unless wrist 3 would pass 350 deg
   (the joints stop at +-360) or the pose is unreachable; then the half-turn-away grasp is used. With the wrist at 285 deg at the capture pose
   (315 deg above a typical spot) that happens for roughly half of the tool angles. The PC follows the whole path with the UR3e's nominal IK
   (up/down, across, turn on the spot, down, lift); the robot checks it again with its own kinematics (`mv_follow`: no joint beyond 350 deg,
   no jump > 0.6 rad between samples = no change of configuration).
5. **Order of moves** (`PICK#x#y#dz#a#`): open, up/down at the capture x y, across at +100 mm (REF), **turn on the spot** (two legs of
   at most 90 deg), straight down (force guard), close, lift. Everything after the turn is in the turned orientation.
6. **Rejected** (no turn, jaws stay at REF, with the reason on the page): mask < 150 px, tool < 25 mm long, length/width < 2.0, mask touching the
   picture edge. When rotation is on and the arm cannot make the turn: the plan is refused with the reason.

## Where orientation was missing / ignored / hardcoded (before this change, commit de43423)

| Where | What |
|---|---|
| `robot/versions/v9/setup.script` 225-227, 274 | `REF_RX/RY/RZ`: "the ONLY orientation any move uses" |
| `setup.script` 743, 750, 886, 1115, 1117, 1150 | every pose of MOVEABOVE / LOWER / PICK / PLACE is built with `REF_*` |
| `setup.script` 842, 882, 1105, 1146 | `ref_dev(..) > ORIENT_TOL`: any other orientation is refused ("orientation_not_ref") |
| `or_dashboard/grasp.py` 3, 152 | "the gripper never turns": the jaw line is fixed; `long_axis` only returns the angle **to that line** (no sign, no base frame) |
| `or_dashboard/arm_move.py` 352-378 | the grasp point is searched across the **fixed** jaw line; a tool along it is "no grasp point" (refused) or a warning; `axis_deg` is information only |
| `PICK#x#y#dz#` (`robot/robot_guard.py`) | no angle in the command |
| `or_dashboard/static/control.js` 167 | only the fixed jaw line is drawn |
| `robot/tools/reach_map.py`, `reach_map.json` | the reach map is for the REF orientation only (the PC now checks the rotated pose itself) |
| `data/calib/grasp.json` | does not exist: `jaw_axis` is the unchecked default `y` |

## Turn it on (when the checklist below is done)

* PC: `data/calib/orientation.json` = `{"rotate": true}` (optional `"j_limit_deg": 350`). Default: off, the page shows the axis (yellow dashes),
  the closing direction (magenta), both finger pads at the target orientation, "tool N deg, turn +-M deg", and the command stays `PICK#x#y#dz#`.
* Robot: `ROTATE_OK = True` (and `TCP_ERR_X/Y`, below) in `setup.script`, deploy. Until then the robot answers
  `ERR PICK rotation_disabled` **before the gripper opens or anything moves**; `a = 0` and the old 3-number PICK are unchanged.
* After a turned PICK / PLACE the arm stands in the turned orientation: MOVEABOVE / LOWER refuse (`orientation_not_ref`); press **Home**.
  PLACE goes back down in the orientation of the pick and never turns.
* In rotate mode the grasp point is searched across the **target** jaw line (`target_jaw` passed to `G.grasp_point`), so a tool along the REF jaws is
  graspable and rotating a tool about its centre moves only the angle, not the point.

## Lab checklist (plain language)

**A. Which way do the fingers close? (2 minutes, at the capture pose)** Open the main page in dry-run, click a tool: the cyan jaw line is where the
fingers are *assumed* to close. Look at the real gripper from above: do the pads move along that line? If they move across it, create
`data/calib/grasp.json` = `{"jaw_axis": "x"}`. Everything above (drawn fingers, turn angle) depends on this.

**B. Measure the TCP error `b` (tablet, 15 minutes).** `b` = (real jaw centre) - (TCP point), horizontal, seen in the base frame, at the REF orientation.
A turn about the TCP moves the real jaw centre by `(I - Rz) * b` (2 * |b| at 180 deg). Active TCP must be `grip_cam_pen` 25/0/200. Slider at 10-20 %, hand on the e-stop.

1. Put a sticker with a cross on the table in the work area (e.g. x -300, y 100). Close the gripper so the pads meet (or hold a pin) and use that
   meeting point as "the jaw centre".
2. Move tab, **Feature: Base**, jog until the jaw centre is exactly on the cross, ~2 mm above the table. Write down **X1, Y1, Z1** (mm) and RX/RY/RZ (must be 2.1774 2.2573 -0.0857).
3. Go up 40 mm: type Z = Z1 + 40 (same X, Y, RX, RY, RZ), Auto.
4. Type only the three rotation numbers for **+180 deg**: **RX -2.2218, RY 2.1431, RZ 0.0063** (same X, Y, Z), Auto. The gripper turns in place.
   (Values are `Rz(180) * R_REF` as a rotation vector, computed from hand_eye.json. For the checks later: +90 deg = -0.0558 3.0991 -0.0554, -90 deg = -3.1047 -0.0559 0.0645.)
5. Type Z back to Z1 and jog **only in X / Y** until the jaw centre is on the cross again. Write down **X2, Y2**.
6. Send me `X2 - X1` and `Y2 - Y1`. Then `TCP_ERR_X = (X2 - X1) / 2`, `TCP_ERR_Y = (Y2 - Y1) / 2` (metres in the script). If both are under 1 mm the TCP is fine.
7. Check (after I put them into the script and ROTATE_OK is still False): repeat 1-5 with +90 and -90: the jaw centre must stay on the cross within 1 mm.

**C. Also needed:** the **wrist 3 joint limits of the installation** (Installation > Safety > Joint limits: is it still +-360 deg?) and whether
anything (cable, camera mount) stops wrist 3 earlier. The script keeps 10 deg inside +-360 (`J_LIM`).

**D. First live turned pick** (only after A-C): tool on the table, orientation.json `rotate: true`, `ROTATE_OK = True`, slider low, e-stop in hand, dry-run first.
Expected: the arm goes above, turns on the spot (slowly), goes down, closes, lifts. Press Home afterwards.

## Files

New: `or_dashboard/grasp_orientation.py`, `or_dashboard/tests/test_grasp_orientation.py`, `robot/tests/test_rotate_v9.py`, this file.
Small hooks in other files: `robot/versions/v9/setup.script` (PICK angle, `ROTATE_OK`, `TCP_ERR_*`, `at_turn`, `mv_follow`; `plan_above/find_above` got a turn argument;
PLACE keeps the pick's orientation), `or_dashboard/arm_move.py` (`plan()` calls the module, sends `PICK#x#y#dz#a#`), `robot/robot_guard.py` (optional 4th number
of PICK), `or_dashboard/static/control.js` + `control.css` (overlay layer), `robot/tests/urscript_fake.py` (d2r/cos/sin, real orientation interpolation, `ik_fn` hook),
and two old assertions in `robot/tests/test_motion_v9.py` / `test_pick_v9.py` (function list; "a 4-number PICK is refused" is now "only a whole-degree 4th number").
Calibration files are not touched.

## Eye-in-hand

`plan()` freezes (x, y, dz, angle) in the plan at click time; `go()` sends exactly that. The camera never sees the tool while the arm moves. The inputs for the
other agent's live-pose work are `lim["T"]` (T_base_cam of the picture the mask comes from) and the arm's start joints (`self.capture["joints_rad"]`) in
`ArmMove.plan` / `_orientation`: replace those two when detection works from any still pose.
