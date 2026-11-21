# Project handoff: Robotic Surgical Instrument Counting (UR3e + OnRobot Eyes)

Written 17 Nov 2026 to continue in a new chat. Owner: Osama (final-year engineering project, Phase B).
Repo on the PC: `C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking`

> **Updated 21 Nov 2026 for the hand-off to Qassem. Read `START_HERE.md` first; where it differs from this file, it wins.**
> What changed since 17 Nov: robot scripts are now **v4** (tag `v4-deployed`); the dashboard's default is **monitor
> mode** (Start / STOP, live count, brain plan, **Grab**, **AUTO**, All-out screen); the old Look/Removed guided mode
> is `--mode guided` (tag `v1-guided`); the `/arm` page is gone (tag `v2-arm-page`). Tests: **tray_brain 42, or_dashboard 121**,
> all pass. Sections 3-6 below are updated; the "Dashboard redesign: prompt written, not run" note is obsolete.

## 1. Goal
Prevent Retained Surgical Items: a robot arm with a camera looks at an instrument tray, identifies and counts the
instruments, and (later) moves them to another tray in the fewest steps. A dashboard shows the count to OR staff.
Context from Phase A: field study at Ziv Medical Center; YOLO-based vision was proposed for later. The system
assists the manual count, it does not replace it.

Current scope: 3 tools only: **scissors, a stick, a small round box**. More tools later.

## 2. Hardware and network
| Item | Details |
|---|---|
| Robot | Universal Robots UR3e, PolyScope 5 (e-Series), IP **192.168.1.2**. Dashboard server port **29999**. Tablet in **Local** mode (dashboard `load`/`play` are refused in Local mode). |
| SSH to robot | Works, user **root** (`admin` is rejected). Password is in `robot_connection/.env` (git-ignored). Old `ssh`/`scp` "hangs" were a hidden password prompt. |
| Camera | OnRobot **Eyes**, on the robot wrist, IP **192.168.1.1**, used only through URCap nodes in the robot program. Current task: **"osama"**, method **Location By Outline** (the old task "qassem" #10 used Inner Features and flickered). **Close the Eyes web page in the browser before running the robot** (it froze the program before). |
| Camera picture | **`http://192.168.1.1:4444/?multipart=0&h=480`**: one JPEG per GET (853x480, ~46 KB, ~20 ms), no login. Same address the tablet's own Eyes camera card reads (found in the OnRobot URCap, `EyeCameraFeedService`). Shows the latest processed frame **with the camera's own outlines and model numbers drawn on it**. Confirmed 17 Nov: reading it every 0.25 s while the program runs did not slow LOCATE (~1 s, same as before). Careful: on the Eyes box many `GET /api/dc/...` URLs *act* (e.g. gripper grip); never call any URL whose purpose is not known. |
| Gripper | OnRobot **2FG7**, no IP of its own (controlled via URCap). **Not used yet**: no grip/release lines in any script. |
| PC | Windows, Ethernet set to static **192.168.1.142**. Firewall rule allows inbound TCP **50007**. The old Administrator PC that used .142 is disconnected for good. |

## 3. How the PC talks to the robot
- The robot program **test.urp** is the TCP **client**: when Play is pressed it connects to PC `192.168.1.142:50007`.
  **Always start the PC program first, then press Play.**
- Line protocol: PC sends one command per line; robot answers with `STEP ...` lines, `ITEM type=<n> reach=<ok|reason> pose=p[x,y,z,rx,ry,rz]`
  lines, then one final `OK ...` or `ERR ...` line.
- Units: x, y, z in **metres**; rx, ry, rz = **rotation vector** (axis-angle, radians), not roll/pitch/yaw.
  Tool-down orientation has |r| about pi. Yaw around vertical is computed from the rotation vector (`tray_brain/brain/geometry.py: rotvec_to_yaw_deg`).
- Commands in the deployed scripts (**v4**, exact match, each framed as `<WORD>`): `PING`, `LOCATE` (camera looks,
  returns all items), `WATCH` (a LOCATE that is refused unless the arm is already at the camera pose),
  `HOVER#k#L<n>#` (stop **above** tool k of look n, IK-checked, straight line), `HOME` (back to the camera pose),
  `PLACE#s#` (refused: no slots defined, `N_SLOTS = 0`), `QUIT`. The old `MOVE` is gone (v3+).
  `POINT#k#` exists only in `tray_brain/robot_v2/`, **not deployed**. v3 = `robot_v3/`, v4 = `robot_v4/` = `robot_connection/`.
  The arm never descends to touch a tool and never grips.

### test.urp program tree (on the tablet)
```
BeforeStart:   Script(File) setup.script
Robot Program  (Program Loops Forever = ON)
  Script(File) wait_cmd.script
  Eyes Locate (task "osama")              <- has its own saved capture pose
    Loop while `more`  (Check expression continuously = OFF)
      Script(Line) more = False           <- must be INSIDE the loop
      Eyes Get Workpiece  -> EyesWorkpCount, EyesWorkpPose, EyesWorkpiece
        Commands: Script(File) collect.script
  Script(File) report.script
```
The Script nodes point at **/programs/surgical_tracking/** on the robot (no more USB stick).
The robot re-reads these files at every Play: deploy, then Play, nothing else needed.

## 4. Code: where everything is (do not paste, read the files)
### `robot_connection/` (robot link, the source of truth for robot scripts)
| File | Runs on | What it does |
|---|---|---|
| `setup.script` | robot | Globals (PC IP/port, speeds, LIFT 8 cm, CLEAR 2 cm, SHIFT 10 cm, workspace box, REACH 0.44 m from shoulder), `say()`, `check_pose()`, opens the socket. |
| `wait_cmd.script` | robot | Command loop: PING, LOCATE (exits so the Eyes nodes run), MOVE (tries 4 directions: toward base, left, right, away; rejects out of reach, too close to base, near another tool; returns to Camera View pose), QUIT. |
| `collect.script` | robot | Inside Get Workpiece Commands: reports every item with `reach=`, stores x,y, picks the first reachable item as target, sets `more`. |
| `report.script` | robot | After the Eyes block: saves the Camera View pose (`scan_q`), sends `OK LOCATE items=.. target=.. type=..` or ERR. |
| `pc_controller.py` | PC | Simple operator menu: 1 LOCATE (table of all tools), 2 MOVE ITEM, q. Reads IPs from `.env`. |
| `deploy.py`, `config.py` | PC | One-command deploy over SSH: checks PC IP matches, program stopped, backs up robot copies to `backups/`, uploads, verifies checksums. `--reload` optional (needs Remote Control mode). |
| `.env` / `.env.example` | PC | IPs and SSH credentials (`.env` is git-ignored). |
**Deployed 18 Nov: v4** (`global VERSION = "v4-monitor"`); `python robot_connection/deploy.py --check` compares them with the robot.

### `tray_brain/` (the planning and counting "brain", Python standard library only, 42 tests)
| Path | What it does |
|---|---|
| `brain/geometry.py` | Tool shapes as capsules + ring holes; overlap, coverage, "threaded through a ring". |
| `brain/tools.py` | Tool library from `tools.json`; kinds `straight`, `ring_handle`, `round`. Untaught tools = safe circles. |
| `brain/world.py` | Fuses camera shots, tracks tools between looks (stable ids), reports removed / moved / new / unseen / lost, decides who lies on whom and interlocks. Cautious "not sure yet" verdicts, re-identifies knocked tools. |
| `brain/memory.py` | What it learns, saved in `brain_memory.json`: pick success rates, which clues (height, camera order, ...) are reliable, resting height per tool, camera height noise. |
| `brain/planner.py` | Exact dynamic programming over subsets: order of removal with the fewest expected steps (pick / slide-out / push / ask a human). |
| `brain/core.py` | `Brain` API: `observe(shots)`, `commit(action)`, `want_more(shots)`, `tell_on_top(a,b)`, count (`removed`, `unaccounted`, `glimpsed`, `summary()`). |
| `advisor.py` | Live text tool on the real robot (LOCATE only): Enter = look, `t` = teach a tool shape, `o A B` = "A lies on B", `m` = memory, `p` = point (needs robot_v2). Logs to `brain_log_YYYYMMDD.txt`, `--replay` a log offline. |
| `sim/` | Tray simulator, `demo.py`, `benchmark.py`, `RESULTS.txt`. |
| `robot_v2/`, `robot_v3/`, `robot_v4/` | Robot scripts by version: v2 has `POINT#k#` (never deployed), v3 = HOVER/HOME/PLACE stage 1, v4 = + WATCH, IK checks, exact matching (deployed = `robot_connection/`). |
| `robot_guard.py` | The only code that writes to the robot: exact-match allow list (PING, LOCATE, QUIT; WATCH in monitor mode; HOME / HOVER / PLACE only with the arm flag). |
| `tests/` | 42 tests (`python -m unittest discover -s tray_brain/tests -t .` from the repo folder). |
Simulation result (8 crowded tools): brain cost 11.2 vs 16.0 for "take first listed"; count wrong in 13% of trays with camera only, 3.5% with a gripper "holding" signal. With 3 tools on a roomy tray all methods are about equal.

### `or_dashboard/` (OR screen, Python standard library + SQLite, 121 tests)
| Path | What it does |
|---|---|
| `__main__.py` | Start: `python -m or_dashboard --source sim` (or `replay <log>`, `robot`). Opens on http://localhost:8080, `/engineer`, `/kit`. Default `--mode monitor`; `--mode guided` = the old Look/Removed screen. |
| `monitor.py`, `static/monitor.*` | **Main screen (monitor mode)**: Start / STOP, a look every 3 s (WATCH), per-tool state on tray / not sure / MISSING / back, phantom guard (kit type, height band per tool, camera workspace), brain plan 1 -> 2 -> 3, **Grab** (countdown -> HOVER -> 2 s -> HOME), **AUTO** (steady plan -> countdown + beep -> Grab -> "Take the tool" -> next only after the tool is seen gone), "All out" screen. |
| `engine.py`, `sources.py` | The loop: gets shots from sim / replay / robot, runs the brain, robot readiness from port 29999. |
| `count.py`, `checks.py`, `words.py` | Start / during / end count against the kit list, "Please check" cases, screen wording. |
| `store.py` | SQLite in `or_dashboard/data/` (kit lists, runs, events, final count, who confirmed). |
| `server.py`, `static/` | Web server and the page (plain HTML/CSS/JS, no CDN). `/camera.jpg` = newest camera frame. |
| `camera.py` | Robot mode: one thread reads the Eyes picture (port 4444, every 0.25 s); the screens get it from the dashboard, never from the camera. `--camera-url none` turns it off. |
| `LAB_CHECKLIST.md` | Ordered steps for the first session with the real robot and camera. |
**Real camera type numbers (confirmed 17 Nov): scissors = 2, stick = 1, round box = 3** (same as the #labels on the camera
picture). Saved in the kit list (`/kit`, SQLite). `count.DEFAULT_KIT` keeps 1/2/3 because the simulator numbers its
tools that way (sim 1 = scissors); the SQLite file is shared by all modes, so after a sim run check `/kit` again.

### Other folders
`PHASE A/`, `PHASE B/` (documents), `images/`, `UR3e_test_urp_backup_20261116-210423/` (backup of test.urp).
A design mockup of the dashboard exists as a claude.ai artifact: "OR Tool Count Dashboard".

## 5. Achievements so far
1. PC <-> robot link working; camera poses (x,y,z,rx,ry,rz) received on the PC and checked as plausible
   (scissors at about 40 cm from base, z about 1 cm, tool pointing down).
2. Multiple tools detected in one look and listed with reach status.
3. Robot moves to a detected tool (2 cm above it), shifts it automatically, returns to the camera pose.
4. Deploy over SSH: no more USB stick; one command + Play.
5. Brain: tracking, on-top/interlock reasoning, optimal order, learning, cautious counting; tested in simulation.
6. Dashboard built and tested in simulation; runs locally without the robot.
7. 17 Nov: dashboard on the real robot and camera: live count of the 3 real tools, full run ended 3 / 3 and was
   confirmed; the Eyes camera picture shown live on the OR screen (proxied by the dashboard).

## 6. Current state and next steps
- **Update 21 Nov 2026:** the redesign was done (18 Nov) and then replaced by the **monitor main screen** (Start / STOP,
  Grab, AUTO, All-out). Robot scripts **v4** are deployed (`v4-deployed`). Last feature commit `05ef447` (AUTO).
  Tests: tray_brain 42, or_dashboard 121, all OK. See `START_HERE.md` for run steps, safety rules, known limits, next steps.
  Not proven by any lab log in the repo: Grab / AUTO on the real arm (ask Osama).
- (Old note, 17 Nov, obsolete) Dashboard redesign: prompt written, not run yet. Wanted: no welcome page, almost no text, no
  tray/room/case label, no Pause/Resume, always auto-look, stale data clearly shown, black camera panel, animated count,
  coloured states, end screen -> Confirm -> wait for next tray. Done with the user's **ui-designer** agent.
- **Lab session 17 Nov 2026 (done on the real robot)**: scripts on the robot = `robot_connection/` (checksums equal).
  Dashboard in robot mode: LOCATE items arrive, brain counts, screen shows them. Type numbers found (above).
  One full run: 3 tools, removed by hand one by one, 3/0/3 green at start -> 2/1 -> 1/2 -> end **3 / 3**, every
  tool "counted by the robot", no "Please check", confirmed and saved (run #6). Camera picture live on the OR screen.
  Robot words seen: STOPPED -> "Stopped", PLAYING -> "Live". Look log: `or_dashboard/data/looks_robot_20261117_201709.txt`.
- **Still to do from LAB_CHECKLIST**: teach shapes (`advisor.py`, `t`), clue check (`o A B`), state words for
  Pause / E-stop / protective stop / cable out (step 3), tray outline (step 4), unsure cases (step 7), second screen (step 9).
- **Slow end of run**: on an empty tray each LOCATE takes ~5 s (camera searches before `ERR no_object`; ~1 s when
  tools are seen). With 3 shots per look and two empty looks needed, the end screen came ~46 s after the last tool
  left. Options (not done): fewer shots when the previous shot was empty, or a shorter search time in the Eyes Locate
  node (an Eyes setting: only with the owner's OK).
- **mm -> pixel calibration** for drawing tool boxes on the picture: not done (separate step, LAB_CHECKLIST 6).
  The picture already carries the camera's own outlines.
- **Camera reliability**: detection flickered. Helps: Location By Outline, teach models with the camera light ON
  (light is on during the program), dark matte background, tools apart and inside the search area.
- **Gripper**: needs the exact 2FG7 Grip/Release script lines (from a .script generated by the PolyScope nodes).
  With a "holding" signal the count gets much more reliable.

## 7. Lessons learned (save time)
- URScript: no `abs()` (use `norm()`), `else:` needs the colon, blocks end with `end`. Compile errors only show at Play.
- `eyes_*` getters only work with the **Eyes Locate + Eyes Get Workpiece** nodes; calling them from a script alone returns type=-1.
- Out of reach: about 46 cm from base failed; keep tools within about 40 cm. Approach point (8 cm above) must also be reachable.
- First tests at speed 30% with someone at the E-stop. With always-on auto-look the only stop is the tablet / E-stop.
- SQLite "disk I/O error" happens only on network/mounted folders; normal on the local Windows disk.
- Windows let two programs listen on the same port without error (a forgotten sim dashboard kept answering on
  8080). Fixed 17 Nov: ports 8080 and 50007 are now exclusive; a second copy stops with "port already in use".
- The user prefers short answers, Palestinian Arabic, few words on screens, and real-time behaviour (no fake demo UI).
