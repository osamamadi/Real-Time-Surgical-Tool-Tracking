# Click-to-move and pick (robot script v9) - how it works, reach and limits, deploy and lab test

## KNOWN PROBLEM in v9 (found in the lab, 28 Dec 2026): STOP crashes the robot program

`arm_halt` calls `stopl` while the motion thread is still moving the arm. The controller allows one thread only and answers
`Runtime error (3811:5): Another thread is already controlling the robot`: the program stops and both connections drop. The arm does come to
a stop, but by the crash, not by a controlled STOP. It affects every path into `arm_halt`: the STOP button and Space, a lost heartbeat, and
the force guard's contact stop. It was seen with a STOP during a joint move (v10 test, same routine).

**Until a fixed script has passed the lab STOP test:** do not run the dashboard with `--live` on v9. The tablet's e-stop is the stop.
Also in v9: HOVER, PLACE, NUDGE and LOCATE / WATCH move the arm in the main thread, where STOP cannot reach them.
The fix is in `robot/versions/v10` (`arm_halt`: end the motion thread first, then `stopl`); tests: `robot/tests/test_stop_v10.py`.

> **v10 (`feat/v10-integration`) changes this:** the page starts as a DRY RUN (`--live` to move) and works from the fixed HOME pose; any-pose is `--any-pose`. See `V10_INTEGRATION.md`.

**Status, 21 Dec 2026 evening.** Branch `v9-click-to-move`, not merged until the lab test passes. **The robot still needs a redeploy**: the script on it (deployed 16:15)
has neither the 0.02 deg HOME nor `PLACEAT` (put the held tool down anywhere). Until then PICK and "move above" work; putting down answers "The robot needs the new script".

**Rollback to v7 = ONE command** (program stopped on the tablet first), from the `robot` folder: `..\.venv\Scripts\python deploy.py --from versions/v7`.
Deploy v9: `..\.venv\Scripts\python deploy.py --from versions/v9`. (`robot/*.script` in this folder are still v7; `--from` reads a version folder directly.)
The tablet's **e-stop is the real safety stop.** The software STOP is a second layer: it depends on this PC, the cable and the dashboard.

**Restart order:** 1. tablet: **Stop**. 2. deploy (above). 3. dashboard: `Ctrl+C`, then `.venv\Scripts\python -m or_dashboard`. 4. tablet: **Play**.

## The main page
**The page is LIVE when the dashboard starts**: a click moves the arm after a 2 s countdown. Test mode: start with `--dry-run` (everything shown, nothing sent).

| You do | What happens |
|---|---|
| click a detected tool | PICK it, as one action from wherever the arm is: above -> down -> grip -> lift 50 mm. The arm **stays there** (no automatic Home) |
| click an empty spot while holding | put the tool down there: above -> down to the pick height -> open -> lift 50 mm |
| click another tool while holding | refused: "Hand is full" |
| click an empty spot, empty-handed | move above that spot (to look closer) |
| **STOP** / Space | cancels the countdown, stops the arm or the fingers |
| **Open / Close** | one button, with the gripper's state next to it. Open while holding drops the tool |
| **Home** | back to the capture pose (keeps a held tool) |
| **Grasp height** | mm above the table for a pick (default 3, 1-60; 0 is refused) |

One status line in plain words; the robot's own text is only in the console and `data/app/arm_commands.jsonl`. On the picture: detection masks, the reach shading, and at
the target the countdown with the jaw line (orange = the tool lies along the jaws: it may miss).

## The camera works from any arm pose (eye-in-hand)
- `T_flange_cam` (camera -> flange) is computed once from hand_eye.json and the capture pose, `inv(T_base_flange) * T_base_cam`, and stored in hand_eye.json
  (old file backed up; `/calib` writes it at every new fit). For every picture `T_base_cam = T_base_flange(then) * T_flange_cam`.
- The robot's joints, joint speeds, TCP pose and TCP offset come over **RTDE** (port 30004, outputs only: the guard refuses every packet that could write).
- **A picture counts only if the arm was still**: every joint speed under 0.01 rad/s and the pose unchanged for the 300 ms before it. While the arm moves the page shows
  the live camera with a "moving" badge; boxes and clicks pause; detections from before the movement are never reused.
- **Training crop** `[39, 31, 604, 387]`: only in the capture view (within 10 mm and 2 deg of it). Anywhere else the detector gets the **full picture**, because the
  tray can be anywhere in the frame and the crop would hide tools.
- **One short warning** on the picture: "too close - no depth" (camera under 300 mm from the table) or "view differs from training - detection may be weaker"
  (height more than 100 mm or tilt more than 15 deg from the capture view).
- **X, Y of a click:** an empty spot = where the camera ray meets the table (no depth needed). A tool = along the ray at the median depth of its mask, if that depth is
  believable (between 15 mm under and 60 mm over the table); otherwise where the ray meets a plane 8 mm above the table.
- **What you will see:** after any move the camera is only 215-265 mm above the table, so the page says "too close - no depth" and targets come from the table plane.
  The view there is small (about 23 x 17 cm, beside the gripper). For a wide view and the best detection press **Home** (444 mm).

## Reach and limits
| Limit | Value | Checked by | On the picture |
|---|---|---|---|
| Work area (XY box of the 9 calibration points + 30 mm) | x -522 ... -174, y -81 ... 271 mm | PC, then robot | red outside it |
| Reach at the needed heights (reach map: TCP 25/0/200, REF orientation; +100 or +80 mm to travel, +5 mm to grasp) | 1172 of 1260 cells of 10 mm; **not reachable: the far strip at x below about -512 mm (y -81 ... 99), growing to below -462 mm at y 250** | PC ("Out of reach", nothing sent), then robot (IK of every leg) | red |
| Travel height | TABLE_Z + 100 mm, lower if needed, never below +80 | robot | - |
| Lowest height | TABLE_Z + 1 mm (pick; PLACEAT puts down at the pick height), only straight down with the force guard | robot | - |
| Highest start | TABLE_Z + 340 mm | robot | - |
| Gripper orientation | must be within 3 deg of the reference (pointing down); a move never turns it. After freedriving it tilted: "press Home" | PC, then robot | - |
| Joint limits | UR3e: +-360 deg per joint (wrist 3 turns further; the tablet's safety settings may be tighter). Inside the reach map's IK | robot (IK has a solution) | (in the reach shading) |
| Active TCP | `grip_cam_pen` 25/0/200 mm within 0.5 mm | PC, then robot | - |
| No camera depth | the left 95 px of the picture, and everything closer than about 300 mm | - (targets then use the table plane) | grey strip; the warning line |

`TABLE_Z` = -14.14 mm (mean of the 9 robot points). The reach map comes from nominal UR3e kinematics (about 1-2 mm): at its edges the robot's own check decides.
Re-build it after every new calibration: `python -m robot.tools.reach_map`.

## Robot commands
| Command (framed `<...>`) | Robot does |
|---|---|
| `MOVEABOVE#x#y#` | to x, y at TABLE_Z + 100 mm, orientation REF: **first straight up (or down) at the current x y to that height, then across**. Lower if out of reach, never below +80 mm |
| `PICK#x#y#dz#` | **every check first** (stop channel, TCP, gripper, box, REF, reach of every leg + grasp + lift, nothing held) -> open -> above -> **guarded descent** to TABLE_Z + dz -> close -> lift 50 mm -> `OK PICK pos=N ... held=1`; closed on nothing (pos >= 225): lift, open, `MISS` |
| `PLACEAT#x#y#` | holding only; every check first -> above -> **guarded descent to the height it was picked at** -> open -> lift 50 mm -> `OK PLACEAT ... held=0` (replaces the back-to-the-pick-spot `PLACE`) |
| `HOME` | straight up to TABLE_Z + 100 mm if lower, then `movej` to the capture joints; ends within 0.02 deg and answers with the joints |
| `GRIP` / `RELEASE` | close / open (the v7 commands); STOP ends a finger movement |
| `LOWER` | still on the robot, not on the page any more |
| `STOP` | **own socket (PC port 50008) and own thread**: `stopl`, kill the motion thread, `stopl`, `STOPPED` |

**Force guard** (every descent): `zero_ftsensor()` at the above-point, then |Fz| > 15 N twice -> stop, 20 mm straight up, `ERR ... contact`; if the sensor does not read
under 5 N after zeroing nothing descends. **Speeds:** travel 0.10 m/s (cap 0.15), the last 30 mm down 0.02 m/s, HOME 0.3 rad/s.
**Also kept:** heartbeat dead-man (the PC sends `<HB>` every 0.25 s; silent = no move starts and a running one stops), busy replies, HOME's sampled joint path.
Limits on the robot are in `setup.script`, block `HAND_EYE CONSTANTS` (`python -m robot.motion_constants --check` / `--write`).

**Grasp point** (`or_dashboard/grasp.py`): a pixel inside the mask, at least 3 mm thick along the jaw line and at most 70 mm wide over the finger pads, closest to the
centroid. No Rz. **Jaw line - still to be checked on the robot:** the picture assumes the fingers close along the **tool y axis**. At the capture pose compare the drawn
line with the real fingers; if wrong, create `data/calib/grasp.json` with `{"jaw_axis": "x"}` (read at every click).

## Lab test (hand on the e-stop, speed slider 10-25 %, one step at a time)
**Not testable without the robot:** the new `PLACEAT` motion, target accuracy from other poses, the force guard with this payload, the jaw axis.
1. Deploy and restart (order above), but start the dashboard with `--dry-run`. Expect `robot connected ... script v4-monitor-robotiq-move-pick-put` and `stop channel: the robot connected`.
2. **Accuracy from another pose (dry run):** at Home click a small mark on the table, note `x_mm, y_mm` in the console line `arm: plan`. Move the arm by hand (keep the
   gripper pointing down, 50-100 mm lower and to the side), click the same mark: the numbers should agree within a few mm. If they do not, stop here.
3. While freedriving, the page shows "moving" and ignores clicks. Tilt the gripper: a click says "press Home".
4. Restart without `--dry-run`. Home. Click an empty spot near the middle (move above); press **STOP** during it; repeat with Space.
5. **Force guard first:** pick a soft foam block 40 mm tall with grasp height 10: stop on contact, up 20 mm, "Touched something".
6. Real pick of the round box -> click an empty spot (put down) -> Home. Then scissors, tweezers.
7. While holding: click another tool ("Hand is full"), press Home, then click a spot (put down from Home).

---

# History (21 Dec 2026)
What happened in the lab that day and what was changed. Where this differs from the sections above, the sections above are current.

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
**The picture is shaded** (see Reach and limits above). The strip at the far left of the allowed box and its top-left corner are out of reach at +80/+100 mm, although
the fingertip was there by hand at table height (the arm is much more stretched higher up).
**Also changed after that test:** the page shows "moving" only after the robot says `STEP`, shows every `ERR` in red with the robot's text, goes back to idle after an ERR, and after 5 s without any reply (then it also sends STOP);
a click no longer needs a picture younger than 0.5 s (camera alive = newest picture younger than 2 s, and the arm STILL at the capture pose when sending); the console banner says the page can move the arm and that dry-run is on;
the log of every move shows what the robot side saw (stop channel open, heartbeat silence at start `hb_age`, worst silence during the move `hb_max`) and what the PC sent (heartbeats, longest gap) in `data/app/arm_commands.jsonl` and on the console.
HOME's rise to +100 mm now also steps down if +100 is out of reach, never below where the arm already is.
