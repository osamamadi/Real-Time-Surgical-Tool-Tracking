# START HERE (handoff for Qassem, 21 Nov 2026)

Read this first. Then `HANDOFF.md` (longer background) and the README inside each folder.

## 1. Goal
Stop **retained surgical items**: a robot arm with a camera looks at an instrument tray, counts the tools, warns if
one is missing, and (later) moves tools to another tray in the fewest steps. A dashboard shows the count to the OR
team. It **helps** the manual count, it does **not replace** it. Current kit: 3 tools - **scissors, stick, round box**.

## 2. Hardware and network
| Thing | Details |
|---|---|
| Robot | UR3e, PolyScope 5, IP **192.168.1.2**. Tablet must be in **Local** mode. Status port **29999**. |
| Camera | OnRobot **Eyes** on the wrist, IP **192.168.1.1**. Task **"osama"**, method *Location By Outline*. Picture: `http://192.168.1.1:4444/?multipart=0&h=480` (one JPEG per request). |
| Gripper | OnRobot **2FG7**, no IP (URCap). **Not used yet.** |
| This PC | Windows, static IP **192.168.1.142**, Windows Firewall allows inbound TCP **50007** (and 8080 for other screens). |
| Camera type numbers | **stick = 1, scissors = 2, round box = 3** (also in `tray_brain/tools.json`). |
| Robot SSH | user `root`. The password is **not in this zip**: ask Osama, put it in `robot_connection/.env` (copy `.env.example`). |

## 3. Folder map
| Folder / file | What it is |
|---|---|
| `or_dashboard/` | The web program: main screen, kit page, engineer page. Talks to the robot, runs the brain, saves runs in SQLite. Has `tests/`. |
| `tray_brain/` | The "brain": tracks tools between looks, plans the removal order, learns. `tools.json` = tool names and sizes. `brain_memory.json` = what it learned. `robot_v2/ v3/ v4/` = robot scripts by version. `sim/` = tray simulator. `tests/`. |
| `robot_connection/` | The robot scripts that are **deployed** (= v4), `deploy.py` (one-command upload over SSH), `config.py`, `.env.example`, `backups/` (latest robot backup only). `pc_controller.py` is old - do not use. |
| `or_dashboard/data/camera_calib.json` | Camera calibration (robot mm -> picture pixels). |
| `UR3e_test_urp_backup_20261116-210423/` | Backup of the robot program `test.urp`. |
| `images/` | 69 photos of the tray with tools (useful data for your own detection model, next step 1). |
| `HANDOFF.md`, `or_dashboard/LAB_CHECKLIST.md`, `or_dashboard/FIRST_ARM_RUN.md` | Background and lab steps. (Some lines in older docs, e.g. test counts and the removed `/arm` page, are out of date: this file wins.) |
| `.git/` | Full history and tags (section 10). |

Not in the zip on purpose: `.env`, `PHASE A/`, `PHASE B/` (big papers), `.claude/`.

## 4. How to run (all commands from the repo folder)
Needs Python 3.7+. Nothing to install (standard library only).

**Without the robot** (to see it work):
```
python -m or_dashboard --source sim
```
Open http://localhost:8080.

**With the robot:**
1. Close the Eyes web page in every browser (it froze the robot program once).
2. Check the robot scripts are current: `python robot_connection\deploy.py --check` (robot must be **Stopped**).
3. Start the PC program **first**: `python -m or_dashboard --source robot`
4. On the tablet press **Play** (program `test.urp`). The screen shows the robot as ready.
5. On the screen press **Start**: 3 s "Hands out of the tray" countdown, the arm goes to its camera pose, then the camera
   looks every 3 s and counts: on tray / **Out** (taken after a Grab) / **MISSING** (gone without a Grab).
6. **Grab** (button on plan step 1): countdown -> arm goes **above** the tool (HOVER) -> waits 2 s -> HOME. A person takes the tool by hand.
7. **AUTO** (switch on the screen, works only while watching): waits until plan step 1 is steady, countdown + beep,
   does the Grab, says "Take the <tool>", and goes on to the next tool only after the last one is seen gone.
   Any doubt (tool still there after 60 s, tool moved, MISSING, a refusal) turns AUTO **off**.
8. When every tool is Out the "All out" screen appears; **New tray** starts again.
- **STOP** on the screen stops watching. It does **not** stop the arm. The real stop is the red **E-stop** on the tablet.
- Other pages: `/kit` (names and counts), `/engineer` (raw robot lines, rankings, calibration).
- Other screens in the room: http://192.168.1.142:8080.
- Replay a recorded session: `python -m or_dashboard --source replay tray_brain\brain_log_20261117.txt --mode monitor`.
- Old guided mode (Look / Removed / Next): add `--mode guided` (git tag `v1-guided`).

**Run the tests:**
```
python -m unittest discover -s tray_brain/tests -t .
python -m unittest discover -s or_dashboard/tests -t .
```
On 21 Nov 2026: **tray_brain 42 OK, or_dashboard 121 OK**. (A few `SAFETY GUARD: refused` lines in the output are normal: those tests check the guard.)

## 5. Safety rules (never break these)
1. **E-stop in reach, one person at the tablet.** First tests at **speed 30 %**.
2. **Hands out of the tray** while the countdown runs and while the arm moves.
3. **The arm only HOVERS.** It never goes down to touch a tool and never grips. Nothing in the scripts closes the gripper.
4. Every robot command from the PC goes through `tray_brain/robot_guard.py` (exact match, nothing else is sent).
   The robot scripts also match **exactly** and answer `ERR unknown_command` to anything else. Do not loosen either side.
5. Only **one** program may own port 50007: the dashboard **or** `live_priority.py` / `advisor.py`, never two.
6. Start the PC program first, then press Play. Deploy only while the robot program is **Stopped**.
7. `robot_v2/` (the old `POINT` command) is **not deployed** and must not be.
8. Never call an unknown URL on the Eyes box: many `/api/dc/...` URLs *act* (for example they grip).
9. Reach: keep tools within about 20-40 cm of the robot base (scripts refuse outside that).
10. Never commit `.env`. The robot SSH password lives only there.

## 6. Robot command list (PC -> robot, each framed as `<WORD>` + newline)
| Command | What the robot does |
|---|---|
| `PING` | Answers `OK PING <version>`. |
| `LOCATE` | Goes to its camera pose, runs Eyes Locate, sends `ITEM type=<n> reach=<..> pose=p[x,y,z,rx,ry,rz]` per tool, then `OK LOCATE ...` or `ERR ...`. |
| `WATCH` | Same as LOCATE but **refused** (`ERR WATCH not_at_camera_pose`) unless the arm is already at the camera pose. Used for the automatic looks. |
| `HOVER#k#L<n>#` | Move straight to a point **above** tool k (1-10) of look n. Refused if the look is not the latest (`stale`), the target is unreachable (checked with inverse kinematics first), or too close/far from the base. |
| `HOME` | Straight back up and to the camera pose. |
| `PLACE#s#` | Move above place slot s. **Refused for now** (`N_SLOTS = 0`, no slots defined). |
| `QUIT` | Closes the connection and halts. |
Units: metres; rotation as a rotation vector (axis-angle), not roll/pitch/yaw. Old `MOVE` no longer exists (v3+).
Robot script versions: v1 = LOCATE + MOVE (git history); v2 = + `POINT` (not deployed); v3 = HOVER/HOME/PLACE stage 1;
**v4 = + WATCH, IK checks, straight hover, exact matching (deployed, tag `v4-deployed`)**.

## 7. Current state (21 Nov 2026)
- Robot scripts **v4** are on the robot and equal `robot_connection/` and `tray_brain/robot_v4/`.
- Main screen (monitor mode, default): Start/STOP, live count, brain plan 1 -> 2 -> 3, Grab, AUTO, All-out screen, camera picture, kit page, engineer page.
- Counting rules: on tray after 2 looks in a row; MISSING after 3 absent looks; a detection that fails the checks
  (wrong height for that tool, outside the camera area, not a kit type) is **"not sure", never MISSING**.
- Tests: tray_brain 42, or_dashboard 121, all pass. Git tree was clean at hand-off.
- Verified on the real robot (17-18 Nov): LOCATE/WATCH, live count, full counting runs, camera picture (look logs from the lab exist).
  **Ask Osama which parts of HOVER/HOME, Grab and AUTO were run on the real arm**: the code and tests cover them, but this repo has no lab log that proves it.
- Newest recorded sessions are in `or_dashboard/data/` on Osama's PC (not in the zip except `camera_calib.json`); `tray_brain/brain_log_20261117.txt` is included for replay.

## 8. Known limits
- **Eyes gives no live video.** The picture is the last processed frame and exists only after a LOCATE/WATCH; it must never be read while Eyes Locate runs.
- **Height (z) is noisy** (stick 6-9 mm, scissors 8-9 mm, round box 18-29 mm). We use wide height bands per tool, not exact heights.
- **It fails on overlapping tools** (a tool on top of or inside another is often missed or merged).
- Detection flickers sometimes; dark matte background, tools apart and inside the search area help.
- A look on an empty tray takes about 5 s (camera searches before `ERR no_object`).
- Only 3 tools; unknown types become safe circles.
- Camera mm -> pixel calibration is rough (4 points, 18 Nov).

## 9. Next steps
1. **Own detection model combined with Eyes** (for example YOLO, as proposed in Phase A) to handle overlaps and give real height/type, with Eyes giving the robot-frame position.
2. **Gripper 2FG7 grip/release**: get the exact Grip/Release script lines from a `.script` generated by the PolyScope nodes, add them in `HOLD` of the Grab (2 s above the tool is where they go).
3. **Stage B**: descend, grip, lift, with limits and IK checks (stage A = HOVER only is what exists).
4. **PLACE slots**: fill `N_SLOTS`, `SLOT_X`, `SLOT_Y` in `setup.script`, review, deploy.
5. **Evaluation**: measure counting accuracy and MISSING detection against a manual count, using the look logs, with more kits and tool types.

## 10. Git tags
`v1-guided` (guided mode, robot scripts v3 stage 1), `v2-arm-page` (the removed `/arm` page), `v4-deployed` (robot scripts v4 fixed and deployed).
Last commit before this hand-off: `05ef447` (AUTO on the main screen).
`git log --oneline` and `git tag -n1` show the rest.

## 11. Lessons learned
- URScript: no `abs()` (use `norm()`), `else:` needs the colon, blocks end with `end`. Compile errors show only at Play, so `deploy.py` runs a static check first.
- `eyes_*` getters work only inside the **Eyes Locate + Eyes Get Workpiece** nodes (alone they return type = -1).
- The robot re-reads the script files at every Play: deploy, press Play, nothing else.
- An open Eyes web page froze the robot program: keep it closed. The camera picture is read by one thread only.
- Old scripts matched commands by substring ("REMOVE" contains "MOVE"): v4 matches exactly.
- Check every target with inverse kinematics **before** moving; a refusal is better than a stop in the middle.
- Windows lets two programs listen on one port without an error: the dashboard now takes the port exclusively.
- SQLite "disk I/O error" only happens on network folders.
- A guarded-out detection must be "not sure", not MISSING, or a noisy height raises false alarms.
- The count must come from the camera and the brain, never from "I told it to grab": only a tool seen gone is Out.
- The user prefers short answers, few words on screens, and real-time behaviour (no fake demo UI).
