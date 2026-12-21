# Click-to-move (robot script v9) - review note and deploy checklist

**Status: v9 was deployed 2026-12-21 14:46; its first Play failed at compile time (`kill_thread`, see the audit below), nothing moved. The corrected v9 was redeployed
(see the git log for the time). The lab test (checklist below) is still to do. The v7 scripts that were on the robot are saved in `robot/backups/20261221-144609/` (identical to `robot/versions/v7`).
Branch `v9-click-to-move`, not merged until the lab test passes.**

**Rollback to v7 = ONE command** (program stopped on the tablet first), from the `robot` folder: `..\.venv\Scripts\python deploy.py --from versions/v7`.
Deploy v9 again: `..\.venv\Scripts\python deploy.py --from versions/v9`. (`robot/*.script` in this folder are still v7; `--from` reads a version folder directly.)
The tablet's **e-stop is the real safety stop.** The software STOP is a second layer: it depends on this PC, the cable and the dashboard.

## One-click PICK (written and tested on fakes, **NOT deployed**: the robot keeps the v9 you tested until you say "deploy")
Click a **detected tool** -> PICK. Click **empty table** -> MOVEABOVE as before. One click, 3 s countdown with Cancel, then the whole sequence (no Lower needed).
**Place back** (PLACE), **Open**, **Close**, **Home**, a **grasp height** field (dz, default 10 mm, 3-60), the last gripper position (0-255), STOP always.

| Command | Robot does |
|---|---|
| `PICK#x#y#dz#` | **every check first** (stop channel, TCP, gripper, box, REF, reach of every leg + grasp + lift, nothing already held) -> open (wait) -> above x, y (same legs and limits as MOVEABOVE) -> **guarded descent** to TABLE_Z + dz (clamped 3...60 mm) -> close until the fingers stop -> read position -> lift 50 mm -> `OK PICK pos=N z=<grasp TCP z mm> dz=N held=1`. Position >= 225 (closed on nothing): lift 50 mm, open, `MISS pos=N ... held=0`. |
| `PLACE` | only right above the pick spot, holding: guarded descent to the same z -> open -> lift 50 mm -> `OK PLACE z= held=0` |
| `GRIP` / `RELEASE` | the v7 commands (page: Close / Open); STOP now ends a finger movement (`SET GTO 0`) |
| `HOME` | as before; never touches the gripper (a held object stays held) |

**Force guard** (every guarded descent: PICK, PLACE, LOWER): at the above-point `zero_ftsensor()`, then a thread reads `get_tcp_force()`; |Fz| > 15 N twice in a row ->
`stopl`, kill the motion thread, 20 mm straight up, `ERR PICK contact` (no grip). If the sensor does not read near zero (< 5 N) after zeroing, nothing descends (`force_sensor`).
**Speeds:** travel `movel` v 0.10 m/s, a 0.3 (hard cap 0.15 in the motion thread); the **last 30 mm of every descent** at 0.02 m/s (a 0.1); HOME's joint move 0.3 rad/s (capped at 0.3).
**Grasp point** (`or_dashboard/grasp.py`): a pixel inside the tool's mask, at least 3 mm thick along the jaw line and spanning no more than 70 mm over the finger-pad width
(+-10 mm), the closest such pixel to the mask centroid, centred between the edges; none -> refused ("no grasp point"). XY uses the median depth of the whole mask
(thin and shiny tools have holes in a 5x5 window). No Rz: the orientation is always REF.
**Jaw line - CHECK THIS BEFORE THE FIRST PICK.** The picture's jaw line assumes the fingers close along the **tool y axis** (with your calibration: a line running
up-down in the picture). The calibration cannot know it. At the capture pose the gripper is in REF, so look at the real fingers: if they close left-right in the picture,
create `data/calib/grasp.json` with `{"jaw_axis": "x"}` (read at every click, no restart). The line turns orange when the tool's long axis is within 30 deg of it.

**Added on my own (say if you want any removed)**
1. PICK refuses while something is held (the flag, or the driver's own PRE = 255 with OBJ = 2, which also holds after a program restart): a second PICK would open and drop it.
2. The force sensor is zeroed at the above-point, so the 15 N is measured from there (payload errors cancel).
3. LOWER uses the same force guard (it now moves faster than the old 0.01 m/s).
4. After a STOP low down, only upward moves are accepted (the floor follows the arm), so HOME can always get out.
5. PLACE only from right above the pick spot: after HOME it answers `not_above_the_pick_spot`.
6. The PC refuses PICK / PLACE unless the robot's script is the new one (`-pick` in its version).

**Not testable without the robot:** `get_tcp_force` / `zero_ftsensor` readings with this payload, the contact stop and retreat, `stopl` from the force thread
(same assumption as A below), the jaw axis, the 225 closed-position threshold (v7 test: closed empty = 228).

**Pick lab test (hand on the e-stop, speed slider 10-25 %, each step with your go)**
1. Capture pose: compare the drawn jaw line with the real fingers (set `jaw_axis` if needed). TCP `grip_cam_pen`, gripper activated.
2. Dry-run: click each tool: check the grasp point, the jaw line, the warnings; click empty table: still a MOVEABOVE.
3. Live: Open, Close, Open; the position shows (about 3 open, about 228 closed empty).
4. **Force guard first:** pick a soft block (foam) 40 mm tall with dz = 10: the arm must stop on contact, go up 20 mm, `ERR PICK contact`.
5. Pick nothing: hide a tool's spot after the click (remove the tool during the countdown): `MISS pos=228`, lifts, opens.
6. STOP during a descent (and Space); then HOME.
7. Real pick of the round box, then **Place back**; then scissors, tweezers (dz 3-10).

## HOME and the pose gate ("J4 is 0.69 deg off" after OK HOME), 21 Dec 2026
**What happened (controller log):** HOME answered OK at 15:44:47, the program was stopped at 15:44:58, the robot was **powered off at 16:11 and on again at
16:15 (brake release)**; the joints settle by a fraction of a degree then. All six joints were off (J4 0.70 deg). The Home presses afterwards were in **dry-run**,
so nothing was sent. **After every power-on, press Home (dry-run off) before clicking.** `CAP_Q` matched `capture_pose.json` to 0.0001 deg.
**Changed anyway:** HOME used to accept 0.57 deg (the gate needs 0.1). Now it waits until the arm is at rest, allows **0.02 deg**, moves to the same joints again if
it is further off (twice at most), and answers `OK HOME q=j1,...,j6 err_deg=... hb_max=N` (degrees), or `ERR HOME not_at_capture_pose err_deg=... q=...`.
`CAP_Q` now comes from `capture_pose.json` itself (the file the gate reads); `motion_constants` refuses if hand_eye.json was made at another pose.
The PC compares the final joints with the file and shows the difference. The gate compares angles ignoring whole turns (HOME takes wrist 3's nearest turn).
The PC no longer gives up 90 s after sending a move (at a low speed slider a PICK takes longer and STOP would have cut it): it now gives up only after 30 s of
silence, sending PING while a move runs.

## 21 Dec 2026: first Play failed - "Compile error: name 'kill_thread' is not defined" - and the audit that followed
**Cause:** I used `start_thread()` / `kill_thread()`. They do not exist in URScript (threads are `thrd = run myThread()`, `kill thrd`, `join thrd`), and my fake robot
handed the script those two names, so the tests passed. Nothing moved. **Fixed:** `mv_hd = run motion_thread()`, `sp_hd = run stop_thread()`, `kill mv_hd`; thread handles are
plain globals; the check + kill in `arm_halt` sit in `enter_critical ... exit_critical`; both threads end each loop turn with `sync()` (the manual's thread-scheduling rule).
**So it cannot happen again:** `robot/urscript_builtins.py` = all 261 functions of the PolyScope 5.22 manual (extracted from the PDF). `urscript_check.py` (also run by deploy.py) now
rejects any called name that is not in that list or defined by our scripts, and checks the `run` / `kill` / `join` syntax. The fake robot refuses to start a script that reads such a name,
hands the script no function outside the list, and gives it no Python builtins (`abs`, `min`, `print` ... fail like they would on the robot). Tests prove each of these.

**Audit of everything v9 uses, against the 5.22 Script Directory** (<https://www.universal-robots.com/manuals/EN/PDF/SW5_22/scriptmanualG5/script_directory_Poly5.pdf>)

| Used | In the manual | Signature as used | Sure? |
|---|---|---|---|
| `thread f():` ... `end`, `h = run f()`, `kill h`, `enter_critical` / `exit_critical` | chapter 10 Threads | exact syntax | name + syntax yes; `run` inside a function and from the Before-Start script: the manual only shows program level (see B below) |
| `stopl(a, aRot='a')` | 15.47 | `stopl(5.0)` | yes |
| `movel(pose, a, v, t, r)`, `movej(q, a, v, t, r)` | motion chapter | `movel(p, a=, v=)`, `movej(q, a=, v=)` | yes |
| `get_inverse_kin(x, qnear, maxPositionError, maxOrientationError, tcp)` | 16.13 | `(pose, qnear)`; "solution closest to qnear" | yes (raises if no solution: guarded by the next one) |
| `get_inverse_kin_has_solution(pose, qnear, ...)` | 16.14 | `(pose, qnear)` | yes (existence only, see D) |
| `get_forward_kin(q, tcp)` | 16.11 | `(q)` (tcp defaults to the active one) | yes |
| `get_tcp_offset()` | 16.27 | returns the offset pose (m, rad) | yes |
| `get_actual_tcp_pose()`, `get_actual_joint_positions()`, `interpolate_pose(a, b, alpha)`, `pose_trans`, `pose_inv`, `norm`, `sqrt` | yes | as used | yes (`norm` takes int, float, list, pose) |
| `socket_open(addr, port, name)`, `socket_close`, `socket_send_line(str, name)`, `socket_get_var(name, socket)`, `socket_read_byte_list` | yes | as used (`socket_get_var` returns 0 on timeout) | yes (these also ran at Play in v7) |
| `socket_read_string(socket_name, prefix, suffix, interpret_escape, timeout)` | 18.61 | keyword form `prefix=, suffix=, timeout=` | yes ("" on timeout or invalid reply) |
| `str_cat`, `str_at`, `str_len`, `str_sub`, `str_find(src, target, start_from=0)` | 16.50-16.55 | as used | yes (`str_at` raises on a bad index: the parser stays inside the string; `str_cat` takes numbers and lists, max 1023 chars) |
| `textmsg(s1, s2='')` | 16.57 | I now always pass ONE `str_cat(...)` or two strings | yes |
| `sleep(t)`, `sync()` | yes | as used | yes |
| `halt`, `global`, `local`, `def`, `return`, `if/elif/else/while`, `and/or/not`, `True/False`, `p[...]` | language chapters | as used | yes (the old v7 used all of them) |
| **NOT URScript** | - | `start_thread`, `kill_thread`, `join_thread` | removed |

Names the manual proves exist were also proven by v7's Play for everything v9 shares with v7. The Play error is a compile-time name check of the WHOLE script, so a clean Play start
now means every name resolves. **Still not 100 % sure** (cannot be settled from the manual - the lab test covers them): A. that `stopl()` from the stop thread interrupts a `movel`
running in the motion thread, and that `kill` of a thread another thread started also ends its motion (hence stopl -> kill -> stopl). B. `run` inside a function and from the
Before-Start script. C. `socket_read_string` on a socket the PC closed (returns "" at once or after the timeout; both are handled). D. `get_inverse_kin_has_solution` is existence, not "near the current joints".
E. a protective stop or exception inside a thread stops the whole program (safe, but the arm stops).

## 21 Dec 2026 lab test: "ERR MOVEABOVE unreachable" at pixel (485, 224) -> MOVEABOVE#-345#245#, and the fixes
**Why it was unreachable** (offline UR3e kinematics, TCP 25/0/200, REF orientation, `robot/tools/ur3e_ik.py`; no robot involved): the target (-345, 245) at TABLE_Z + 100 mm HAS 36 inverse-kinematics
solutions, and the straight move from the capture position down to +100 mm and across to it has a continuous solution everywhere. What had NO solution was the order my script used:
sideways at the capture height (z 266 mm) - from about halfway along it (samples 5-10 of 10) - and the first part of the descent over the target (samples 0-3). With the arm raised the wrist cannot
stretch that far. So the IK check was **not too strict** (the default 1e-10 tolerances, the qnear and the joint limits are not the cause); the leg order was wrong.
Fixed: first straight up/down at the current x y, then across at the above height. The nearest-to-capture solution at the target is about J = (-54, -69, 69, -89, -87, 304) deg (inside every joint limit).
**If a spot is still out of reach at +100 mm** the robot retries 5 mm lower down to +80 mm (never lower) and reports the height. If nothing works the refusal now says where:
`ERR MOVEABOVE unreachable (tried z=65.86 ... 85.86 mm) leg=2 sample=4 x=.. y=.. z=.. loose_ik=0` (leg 1 = the vertical leg, 2 = the leg across; `loose_ik=1` would mean a 1 mm / 0.01 rad tolerance finds a solution).
**The picture is shaded** (`python -m robot.tools.reach_map` builds `data/calib/reach_map.json` from hand_eye.json; re-run it after every new calibration): red = out of reach, orange = only at a lower height,
dark = outside the allowed area. A click in a shaded cell is only WARNED about (nominal kinematics are 1-2 mm off at the edges; the robot decides). The strip at the far left of the allowed box and its top-left corner are out of reach at +80/+100 mm, although
the fingertip was there by hand at table height (the arm is much more stretched higher up).
**Also changed after that test:** the page shows "moving" only after the robot says `STEP`, shows every `ERR` in red with the robot's text, goes back to idle after an ERR, and after 5 s without any reply (then it also sends STOP);
a click no longer needs a picture younger than 0.5 s (camera alive = newest picture younger than 2 s, and the arm STILL at the capture pose when sending); the console banner says the page can move the arm and that dry-run is on;
the log of every move shows what the robot side saw (stop channel open, heartbeat silence at start `hb_age`, worst silence during the move `hb_max`) and what the PC sent (heartbeats, longest gap) in `data/app/arm_commands.jsonl` and on the console.
HOME's rise to +100 mm now also steps down if +100 is out of reach, never below where the arm already is.

## What it does
Click on the main page's picture (on a detected tool: PICK, see above) ->
pixel -> camera XYZ (the /calib depth rule: 5x5 median over 10 fresh pictures, no left 95 px, >= 80 % valid) -> base X, Y with
`data/calib/hand_eye.json` -> target shown + marker -> 3 s countdown with Cancel -> `MOVEABOVE#x#y#` (whole mm, XY only).
Then **Lower** (only after `OK MOVEABOVE`), **Home**, and a big red **STOP** (also the Space key). **Dry-run is ON at every start**:
everything is computed and shown, nothing is sent.

| Command (framed `<...>`) | Robot does |
|---|---|
| `MOVEABOVE#x#y#` | to x, y at z = TABLE_Z + 100 mm, orientation REF. **First straight up or down at the arm's current x y to that height, then across at that height** (from the capture pose: down first). If a leg is out of reach it tries 5 mm lower, down to TABLE_Z + 80 mm and never lower, and answers `OK MOVEABOVE x= y= z=<height used, mm> hb_max=N`. `movel` a 0.3, v 0.10, the last 30 mm down 0.02 |
| `LOWER` | only from the above-point reached by MOVEABOVE (whatever height it used): straight down to TABLE_Z + 20 mm (v 0.10, the last 30 mm 0.02), force guard on. Only PICK / PLACE may go lower (never below TABLE_Z + 3 mm). |
| `HOME` | straight up to TABLE_Z + 100 mm if lower, then `movej` to the capture joints (each joint the turn nearest to where it is); ends within 0.02 deg and answers with the joints |
| `STOP` | **own socket (PC port 50008) and own thread**: `stopl`, kill the motion thread, `stopl`, reply `STOPPED` |

Limits on the ROBOT (`setup.script`, block `HAND_EYE CONSTANTS`, made from hand_eye.json by `python -m robot.motion_constants --write`):
TABLE_Z -0.01414 m, REF 2.1774 2.2573 -0.0857, XY box x -0.5221 ... -0.1739, y -0.0811 ... 0.2706 (bbox of the 9 points + 30 mm),
capture joints, TCP offset 25/0/200 mm. Hard speed cap 0.15 m/s inside the motion thread. The PC checks the same box first.
Refusals: `ERR <cmd> outside_box | below_z_limit | above_z_limit | unreachable | orientation_not_ref | busy | gripper_not_activated | gripper_fault |
no_gripper_driver (not for HOME) | no_stop_channel | stop_channel_silent | active_tcp_is_not_the_calibrated_one | bad_arguments | not_at_an_above_point`.
Every command is logged on the robot (`textmsg "cmd: ..."`, shows in the tablet log) and on the PC (`data/app/arm_commands.jsonl`).

## Review note (what I would look at first)
**Things I added that you did not ask for - say if you want any removed**
1. **Heartbeat dead-man.** The PC sends `<HB>` on the stop channel every 0.25 s. If it goes silent, no move starts, and a move in progress is
   stopped (after about 1-5 s). Reason: if the stop channel is dead, STOP cannot work, so the arm must not keep moving.
2. **Active-TCP check.** TABLE_Z is the height of THIS fingertip. With the 174 mm TCP the real tip would be 26 mm lower than the limits think
   (about 6 mm into the table at LOWER). The robot refuses unless `get_tcp_offset()` equals 25/0/200 mm within 0.5 mm.
3. **Orientation check before MOVEABOVE/LOWER:** the tool must already be within 0.05 rad (about 3 deg) of REF. The script never turns the tool by itself.
   Checked offline for the capture pose: the robot's own stored TCP pose there is **0.0005 deg** from REF (REF is point 1, taken at that pose's orientation);
   nominal UR3e forward kinematics of the capture joints with TCP 25/0/200 gives 0.37 deg (model error, not real). So every MOVEABOVE from the capture
   pose passes and no reorientation leg is needed. The 9 calibration points are 0 ... 1.18 deg from REF.
4. **HOME's joint path is sampled** (forward kinematics, 10 points): refused if it dips within 50 mm of the table. HOME's `movej` runs at 0.3 rad/s,
   a 0.3 (v7's HOME used 0.25). Joint-space paths are not straight lines, hence the check.
5. **While a move runs** the robot answers PING and says `ERR <cmd> busy` to everything else (robot-side "busy").

**Where I read your spec literally - check these**
- **HOME does not need the gripper** (your decision after the review): it is exempt from `gripper_ready` only. It still needs the stop channel, a live
  heartbeat, the calibrated TCP and the joint-path check. MOVEABOVE and LOWER still refuse a gripper that is not activated or has a fault.
- **HOME replaces v7's HOME** (back to the Eyes camera pose; it could only answer `no_camera_pose` because Eyes is not connected).
- **Wire format is `MOVEABOVE#x#y#`**, not `MOVEABOVE x y`: same style as HOVER/NUDGE, exact-match, whole millimetres (1 mm is far below the 2.5 mm calibration error).
- `table_z_mm` = mean Z of ALL 9 robot points (they are all flat, -12.9 ... -15.35 mm, so no raised-block bias in this calibration).
- The main page never had the "Nothing on this page moves the arm" text (it is only on /calib, where it stays true). The main page now says it can move the arm.

**Assumptions I could not test (fake robot only) - the checklist tests each at low speed**
- A. `stopl()` called from the stop thread interrupts a `movel` running in another thread, and `kill_thread()` then ends that thread. (Standard pattern; the order is
  flag -> stopl -> kill -> stopl so a movel started in between is stopped too.)
- B. `thread` definitions and `start_thread` work from the Before-Start script, and two threads can use two named sockets.
- C. `get_tcp_offset()`, `get_inverse_kin()`, `get_forward_kin(q)` return what the manual says on PolyScope 5.22.
- D. `get_inverse_kin_has_solution` says "some solution exists", not "the one near the current joints": a very long `movel` could still fault on the robot.
- E. Reach: the calibration touched points up to 546 mm from the base axis (x -492, y 236). Whether the first MOVEABOVE legs are reachable is decided by the IK check;
  an unreachable target answers `ERR MOVEABOVE unreachable` and nothing moves.
- F. The PC process is a single point of failure for the software STOP. A frozen browser tab does not matter (STOP is a server call), a dead dashboard does (the robot then stops the move by itself after the heartbeat gap).

## Deploy checklist (nothing below has been done)
0. You at the tablet, **hand on the e-stop**, speed slider low (10-25 %), table and camera mount clear, gripper activated on the tablet.
1. `python -m robot.motion_constants --check` says OK (the numbers in the script match hand_eye.json). `python robot/urscript_check.py robot/versions/v9/*.script` says OK.
2. Windows Firewall, inbound TCP **50008**: **checked 2026-12-21**: an enabled inbound Allow rule for `...\Python312\python.exe` (TCP, any port, Public profile = the
   profile of the robot's Ethernet adapter) already exists, and that is the program that listens, so no port rule is needed. A port rule could not be added from the
   tool shell (not elevated). Optional, from an ADMIN PowerShell: `New-NetFirewallRule -DisplayName "Surgical stop channel 50008" -Direction Inbound -Protocol TCP -LocalPort 50008 -Action Allow -Profile Any`.
   The real proof is the dashboard line `stop channel: the robot connected` (step 4).
3. **DONE 2026-12-21:** `deploy.py --from versions/v9 --check` (all OK), then `deploy.py --from versions/v9` (backup, upload, 4 checksums verified, program points at robot storage).
4. Start the dashboard **first**, without `--no-robot`: `.venv\Scripts\python -m or_dashboard`. Then press Play. Expect on the PC: `robot connected ... script v4-monitor-robotiq-move`
   and `stop channel: the robot connected`; on the tablet log: `setup: stop channel open`. A syntax error at Play = stop here, roll back, send me the message.
5. Tablet: active TCP is `grip_cam_pen` (25/0/200). Arm at the capture pose (pose chip green).
6. **Dry-run tests first** (default): click several spots; check the shown x, y against a ruler on the table; click in the left strip and outside the area (refused); Cancel works;
   nothing is sent (`data/app/arm_commands.jsonl` shows `dry_run`, no `send`).
7. Live, in this order, each with your go: (a) leave dry-run (confirm dialog); (b) a target close to the capture pose; during the descent press **STOP** -> the arm must stop within a
   few cm, reply `STOPPED`, the page shows it; repeat with **Space**; (c) a normal MOVEABOVE to the end -> `OK MOVEABOVE`; (d) stop the dashboard process during a move (low speed) -> the arm must
   stop by itself within about 5 s (assumption A/F); restart the dashboard + Stop/Play the program; (e) LOWER over a **foam/paper spacer**: the fingertip must stop 20 mm above the table
   (measure it) before you trust TABLE_Z; (f) HOME from the above-point and from lowered; (g) the gripper not activated -> MOVEABOVE and LOWER refused, HOME still works.
8. Any surprise: tablet e-stop first, then tell me. Do not continue past a step that did not behave exactly as written.
