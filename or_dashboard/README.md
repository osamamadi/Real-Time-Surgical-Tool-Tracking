# OR dashboard

A web page for the operating-room team that shows the tray count while instruments are taken off the tray.
It **helps with** the manual instrument count; it does **not replace** it. The count is final only when a
person presses **Confirm**.

One Python program does everything: it talks to the robot (port 50007), runs the tray brain, serves the page,
and saves every run in a SQLite file. Python 3.7+ and the standard library only; nothing to install.

## Start it

From the repository folder (`Real-Time-Surgical-Tool-Tracking`):

    python -m or_dashboard --source sim                      a simulated tray (use this without the robot)
    python -m or_dashboard --source replay <log file>        a recorded look log, played back
    python -m or_dashboard --source robot                    the real robot, then press Play on test.urp

It prints the addresses to open. On this PC: **http://localhost:8080**. Stop it with Ctrl+C.

- **sim**: a pretend nurse takes the tools out one by one, so a whole run plays out by itself in about a
  minute. The simulated camera has trouble seeing the shiny round box, and once it reports a stick that is
  not there. That is on purpose: it makes the "Please check" box appear, so you can try the buttons.
- **replay**: every run writes a look log to `or_dashboard/data/looks_*.txt`, in the same format as
  `tray_brain/advisor.py` (`brain_log_*.txt`). Either kind can be replayed.
- **robot**: the robot's IP is read from `ROBOT_IP` in `robot/.env` (nothing else in that file is
  read), or given with `--robot-ip`. **It never looks by itself** (a hand may be in the tray). The arm moves to its
  camera pose only after **Look** or **Removed** on the screen and a 3-second **"Hands out of the tray"** countdown
  that **Cancel** stops (`--countdown`). One press = one look (3 LOCATEs, up to 6; the start count takes its 2 looks
  back to back; one extra look only when the brain asks to look again). The screen shows "Arm moves to camera
  pose" during every look. Nothing is sent while the robot is stopped, in a safety stop or not connected.
- **Safety**: every robot write goes through `tray_brain/robot_guard.py`: only `PING`, `LOCATE`, `QUIT`, exact
  match. No MOVE, no POINT, no gripper. Port 50007 has one owner: this dashboard **or** `live_priority.py` /
  `advisor.py`. A busy port says `Port 50007 busy - another program (PID ...) holds it. Close it.`

- **camera picture** (robot mode): the dashboard reads the Eyes camera's picture
  (`http://192.168.1.1:4444/?multipart=0&h=480`, about once a second) and shows it in a corner of the tray panel.
  It is **never read while Eyes Locate runs** (an open Eyes page once froze the robot program). It is marked
  **Live** only while the arm is at the camera pose (the last LOCATE finished and the program kept playing on the
  same connection since), otherwise **Not at camera pose**. `--camera-url none` turns it off.

Other options: `--port 8080` (web page), `--look-every 2` (seconds between looks: sim 2, replay 1.5; robot: none),
`--shots 3` (camera shots per look), `--seed 2` (another simulated tray). `python -m or_dashboard -h` lists all.

## Two modes

    python -m or_dashboard --source robot                    monitor (default): START / STOP, it watches and counts
    python -m or_dashboard --source robot --mode guided      guided (v1-guided): Look / Removed / Next / Arm guide

- **monitor**: no recommendations. Start = a 3 s "Hands out" countdown, one LOCATE (the arm may go to its camera
  pose), then one WATCH every 3 s (`--every`). WATCH is refused by the robot if the arm is not already at the camera
  pose ("Arm moved - press Start"). Per kit tool: on tray (seen 2 looks in a row) / not sure / MISSING (absent 3 looks
  in a row, "since" the first absent look) / back. Phantom guard: kit type only, height must fit the tool, inside the
  camera workspace. Only PING / LOCATE / WATCH / QUIT are sent. Events go to SQLite and /engineer.
  Replay: `python -m or_dashboard --source replay <log> --mode monitor`.
- **guided**: everything below (the state at git tag `v1-guided`), with the v4 robot fixes.

## SAM 3 next to Eyes (monitor + robot)

SAM 3 runs in its own process (`tray_brain/vision/service.py`, its own venv, `http://127.0.0.1:8090`). The dashboard
stays standard library: `sam_client.py` sends each camera picture there in a background thread and never waits
(the service only works on the newest picture). Without the service the screen says **SAM off** and Eyes counts
as before. `--sam-url none` turns it off.

Switch at the top of the main screen: **Eyes | SAM | Both**
- **Eyes**: as before.
- **SAM**: count and plan from the SAM masks (pose through the camera calibration). **Watching only**: Grab and
  AUTO are off (a SAM pose is not validated for the arm).
- **Both** (`fusion.py`): Eyes and SAM on the SAME picture. Same tool at the same place -> counted, pose from Eyes;
  SAM only / Eyes only -> counted and labelled; same place, different tool -> **not sure** (never MISSING).
  Grab / AUTO only on a tool where Eyes and SAM agree. SAM off or slow -> Eyes counts, Grab only from the Eyes view.
- With SAM driving (SAM / Both) the count moves at SAM's pace (one result every few seconds on the CPU).
- Picture: Eyes = small solid amber dot + "E"; SAM = magenta outline + "SAM 0.87". In SAM / Both the picture is
  the one SAM used (`/sam.jpg?f=<id>`). Panel "Who sees what": Eyes ✓/✗ | SAM ✓/✗ (score) | final, and
  "SAM: last run 8.2 s, picture 6 s old".
- Dataset: every picture + Eyes items, and the SAM result + fusion when it comes:
  `or_dashboard/data/frames/run<id>_<time>/look_NNNN.jpg` + `.json`.

## Collect data with the USB camera (no robot): `--source usb`

The camera is the Intel RealSense D415 on this PC; the robot is not needed. Start (from the repo folder, with the vision venv,
which has pyrealsense2):

    tray_brain\vision\.venv\Scripts\python -m or_dashboard --source usb --host 127.0.0.1

- `http://localhost:8080/usb` - **camera check**: colour + coloured depth side by side, fps, camera / USB / profile, how many
  pixels have a distance, the table height and the **tilt from straight down** (is it mounted well), the saved tray area.
- `http://localhost:8080/collect` - the same cards, step 0, sampler, truth, Undo, index.csv as before. First start: **drag a
  rectangle on the live picture** (the tray area); it is saved in `dataset/raw_usb/crop.json` and reused ("Draw the tray area
  again" on the page changes it). The clean check is off (no Eyes drawing); the same-scene check stays.
- No "Hands out" countdown with this camera: READY (or Space) waits 0.3 s (the hand leaves the view), then the 3 shots follow 0.3 s apart. Every shot (from the live stream) is saved as `scene_<n>_<category>/shot_<k>/color.png`,
  `depth_mm.png` (16-bit, millimetres, **aligned to colour**, 0 = no reading), `intrinsics.json` (fx, fy, ppx, ppy, depth scale,
  camera, filters, crop, time, frame number) and `shot.json` (truth). Depth filters: threshold (0.15-1.5 m), spatial, temporal; **no
  hole filling**.
- New dataset folder `tray_brain/vision/dataset/raw_usb/<day>/`; the old Eyes folders in `dataset/raw/` got a `CAMERA.json`
  (another camera: 2D only, other view). Coverage and the step-0 profiles (`dataset/tool_profiles_usb.json`) start from zero.
- **Camera moved?** The first empty-tray picture of step 0 is kept in `raw_usb/camera_reference/`. At every start the live picture
  is compared with it (the surroundings of the tray area: shift in px; the table height; the tilt) and the page warns.
- On this PC the D415 is on **USB 2.1** (needs the firmware-log keepalive, started automatically); 640x480 at 30 fps colour + depth
  works here (lower rates did not). Options: `--usb-mode color`, `--rs-fps`, `--depth-min`, `--depth-max`, `--usb-root`.
- Camera -> robot calibration (pen TCP touching points) comes later: the intrinsics are saved with every shot for it.

## Collect data (/collect, robot only)

`http://localhost:8080/collect` - many varied training pictures, no file handling. Start = 3 s "Hands out", one
LOCATE (the arm may go to its camera pose); after that WATCH only. A card says what to arrange (balanced over the
categories, with a random angle / place; targets 15 each, empty tray 5, editable). READY (or Space) = 3 s "Hands
out", 3 WATCH looks, beep, saved in `tray_brain/vision/dataset/raw/<date>/scene_<nnn>_<category>/` (a new folder
every day: pictures, Eyes items if any, the card = the truth, `"picture": "clean"` + the guard's numbers).
Skip card, Pause, Undo last scene. The main screen and /collect never look at the same time.
At STOP: a summary and the SAM 3 labelling command for the day's folder.

**6 rigid tools (Dec 2026).** Tools 1-3 unchanged; YOLO ids 3-5 = `scissors_large` (a sponge forceps with rings),
`scissors_small`, `tweezers` (Eyes number = YOLO id + 1; `tray_brain/tools.json`). A gauze ball, a wrapped dressing and a blue
sterile wrap were planned as tools 7-9 and dropped (soft / rolling). Code: `collect_plan.py` (registry, coverage, sampler, layouts,
fit study), `collect_profile.py` (step 0 measuring), `collect.py`.
- **Step 0 comes first** (once; `tool_profiles*.json`, "Redo step 0" on the page measures again): an empty tray, then every
  tool alone in the middle. The tool is cut out of the empty-tray picture; you see the outline and press **Looks right / Retake**.
  Measured: the outline (the sketch draws each tool from it), the footprint inside the crop (cards must FIT in the crop: the sampler
  only builds cards that fit; the page warns when a category cannot) and the contrast. Only if a tool shows LOW contrast, it is
  measured again on a **dark matte sheet** and a share of its cards say "DARK MATTE SHEET" (saved in the truth as `background`).
- **Cards.** A category (apart, touching, on top, stacked in 3 levels, through a ring - only the ring tools 1, 4, 5 -, cluttered
  5-6 tools, one alone, empty) and a random SUBSET of 2-6 tools. The sampler always fills the biggest gap: per tool seen /
  on top / under / alone and per pair overlap; counted over EVERY day's folder of the dataset (resume any day). Targets (editable
  on the page, kept in the profiles file): every tool seen 60, on top 12, under 12, alone 6, empty 5. The page shows the coverage,
  a pair map and "still to do: N scenes, ~M min, ~K sessions" (plan: about 150 scenes, 2 sessions). Two items of the same kind on a
  card are refused.
- **Truth per scene** (`scene.json` / `shot.json`): `on_tray` (type, yolo, tool), `layers`, `relations` (on / through / touching),
  `tops` / `unders`, `background`, `moved_tiles`. Old fields (`top_tool`, `under_tool`, `relation`) stay.
- **Labelling chain:** `common.TOOLS` has the 6 classes (prompts of tools 4-6 are first guesses: tune on the step-0 pictures);
  the ring tools share the "scissors" prompt and `family.py` gives each its class from the card + the step-0 size.

**Clean collection (Eyes task changed so it draws nothing; robot scripts unchanged, v4).**
- **Frame + crop.** The picture still shows the yellow search frame (4 corner dots) and the corner numbers 1-4: accepted.
  The frame is detected once, from the first picture, and saved in `dataset/raw/<day>/frame.json` and
  `SESSION_NOTES.md` (corners + crop). Every shot is saved twice: `shot_k.jpg` = the original, `shot_k_crop.jpg` = the
  rectangle just inside the frame (12 px inside the corner dots) = the **training picture**. A live YOLO must cut the
  same rectangle (`clean_guard.crop(jpeg, rect)`, rect from `frame.json`). A later picture whose frame is not where it was
  (arm or Eyes view changed) stops collecting ("frame moved"); a different frame than today's `frame.json` is refused.
- **Clean guard** (`clean_guard.py`, needs numpy + OpenCV = the normal `python`): checked ONLY inside the crop (the
  corner numbers that reach into its corners are ignored), on the first picture and every shot, by the robot's answer
  for that look: **0 items** (`ERR LOCATE/WATCH no_object`) = Eyes drew nothing, so only the red / green axis colours
  are judged (bright light + shiny metal make white glare that is not a drawing); **items > 0** = the full strict check
  (white outlines, `#n`, red / green axes, yellow). A judged sign: that scene is **not saved** (not even a folder), a
  red **Picture not clean** shows with the rejected picture, collecting stops. Every shot's `.json` keeps all four
  numbers, the check mode, what was judged, and the robot's answer (`robot_answer`, `robot_items`). Without numpy /
  OpenCV Start is refused. Try it: `python -m or_dashboard.clean_guard check <picture.jpg>`.
- **No camera picture.** After every look it fetches the picture up to 3 times (1 s apart), then does ONE more WATCH
  (the arm does not move) and fetches again. Every miss is written to the look log with the reason (`timed out`,
  `connection refused` = the Eyes box's image server on port 4444 is down, placeholder ...). Still nothing: the scene is
  **not saved** (never a scene with only some pictures) and the message names the reason. No picture after the first
  look stops at once. Test the server by hand: `http://192.168.1.1:4444/?multipart=0&h=480` in a browser should show a
  picture right after a look.
- Eyes may find nothing now (`ERR WATCH no_object` is a valid look; the robot does not need tools to be listed).
  The "same as the last scene" warning then compares the crops (24 px tiles, shimmer-proof; `clean_guard.py`
  docstring has the measured rates); the Eyes list is used only when both scenes have one. It is a warning only
  (Save anyway / Discard). `python -m or_dashboard.clean_guard diff <sceneA_dir> <sceneB_dir>` shows the number.
- With a Eyes task that finds nothing the main screen cannot count: use /collect for this task, switch the Eyes
  task back for counting.
- robot/versions/v5 (SNAP) still works: the SNAP picture becomes the shot (the drawn WATCH picture is not saved).

## The pages

| Address | Who it is for |
|---|---|
| `/` | The live OR screen, for the wall. Left: the tray from above, drawn from the tools' real coordinates (robot base marked): the planned removal number on every tool, a big arrow on the next one, colours for next / waiting / removed / not sure / lost; the camera picture in the corner. Right: the count (On tray / Out / Kit), **Next** with its one-line reason, **Removed** (the recommended tool) / **Other tool** / **Look** (robot only), **Why** (ranking with costs, on-top %, TIE, LOW CONFIDENCE, data age, CHECK OK / DISAGREE in red), the kit list. "Please check" when needed. When the tray is empty: the result and **Confirm**. |
| `/kit` | Edit the kit list: tool name, the camera's number for it, how many. Only between runs. |
| `/engineer` | Everything `live_priority.py` prints: raw robot lines, parsed items, fused tools, world state, the full ranking, the plan, what you said vs the camera, history; plus tray outline, camera calibration (4+ clicks), Look now / Count again / Abandon run. Not linked from the OR screen. |

## Live vision (`/vision`)

`http://localhost:8080/vision` shows what the **vision agent** (`vision_agent/`, its own program, the repo's venv)
sends: the annotated video from the surgical-tool model, the count per tool, the detections (with distance when a depth
camera is used) and the log. The dashboard side is `vision_hub.py` + `static/vision.*`; it only receives
(`POST /api/vision/ingest`, accepted from this PC only) and never touches the robot, the brain or SQLite. Not linked
from the wall screen. How to start both programs: [`../vision_agent/README.md`](../vision_agent/README.md).

## Open it from another screen in the room

1. Both computers must be on the same network (the OR's offline LAN is fine; no internet is needed or used).
2. Start the dashboard on this PC. The line "from another screen: http://...:8080" shows the address
   (on the robot network this PC is `192.168.1.142`, so: **http://192.168.1.142:8080**).
3. The first time, Windows asks whether Python may accept connections: allow it on **Private** networks.
   If no question appeared and the other screen cannot connect, run this once in an administrator
   PowerShell:

       netsh advfirewall firewall add rule name="OR dashboard 8080" dir=in action=allow protocol=TCP localport=8080

4. Open that address in the other screen's browser. Several screens can watch at once; they all show the
   same thing and any of them can answer or confirm.

## A run, step by step

Nobody starts or stops anything on the screen. The dashboard is always live.

1. **Waiting.** Put the full tray under the camera, hands out, press **Look** (robot) - in sim it looks by itself.
2. **Start count.** As soon as the camera is sure it sees tools, a new run starts. Its first looks (until the
   tray stays the same) compare it with the kit list; the count turns green (all there) or red (something missing).
3. **During the run** take out the tool with the arrow, then press **Removed** (or **Other tool** if you took a
   different one). After the countdown the camera looks and the Why panel says **CHECK OK** or, in red,
   **DISAGREE**. Only what you confirm is told to the brain; it never assumes its own suggestion was taken.
   The three big numbers are On tray / Out / Kit (Out = the brain's own count of what left the tray).
4. **End count.** When the tray is empty the screen shows e.g. "3 / 3" and a line per tool (counted by the
   robot, or confirmed by staff). Compare it with the manual count, type your initials, press **Confirm**.
   If something does not add up, Confirm asks a second time and the problems are saved with the count.
   If a tool is put back on the tray before Confirm, counting simply goes on.
5. After Confirm the run is saved and the screen goes back to waiting for the next tray.

Sim / replay: if no new camera data has arrived for 10 seconds, the screen dims and shows the time of the last
update. Robot: old data is normal between presses, so the Why panel shows "look 25 s ago" (orange after 10 s)
and the screen dims only when the robot is not ready (stopped, safety stop, not connected).

**There is no stop button on the dashboard** (Cancel only stops a countdown). To stop the arm, use **Stop** or
the red **E-stop** on the robot's teach pendant (the tablet).

## Names, count, logs

- **Names**: one file, `tray_brain/tools.json` (camera type -> name, plus estimated sizes: nothing to measure), for the dashboard and
  `live_priority.py`. `/kit` writes the names there. Lab mapping (confirmed 17 Nov): scissors = 2, stick = 1,
  round box = 3.
- **Count**: Out is the brain's own count of removals (`brain.removed`); the ledger only records how each was
  counted (camera / staff). A test checks after every look that the two agree.
- **Logs**: `data/looks_*.txt` use the `brain_log` format of `live_priority.py`: one session per brain
  (`==== or_dashboard brain started ...`), RAW lines, and `EV` lines (tools snapshot, "Removed" answers).
  Both `python -m or_dashboard --source replay <file>` and `python tray_brain/live_priority.py --replay <file>`
  read either program's logs (also `tray_brain/brain_log_20261117.txt`).
- **Calibration** (later, optional): `/engineer`, arm at the camera pose, pick a tool, click its centre on the
  picture, 4+ points, Save -> `data/camera_calib.json` (with the pose it belongs to). The numbers are then drawn
  on the picture itself, only while the arm is at that pose.

## What "Please check" means

The orange box (tool name, a short question, the answers) appears only when the brain is not sure about
something. The long version of each question is on `/engineer`. The cases:

- **A tool was not seen** for a look or more, and nothing lies on top of it. It may have been taken, or the
  camera may just be missing it.
- **A tool lost** without the camera seeing it leave.
- **A tool vanished at the same moment** as the tool that was taken: two may have left together.
- **Something was seen once and never again**: a false detection, or a tool that left before the camera was sure.

Look at the tray and answer:

- **Still there**: the tool is on the tray. It stays in the count as "on tray". If the camera then still
  cannot see it, the box asks again rather than counting it as gone.
- **Taken out**: it is counted as out, "Staff confirmed".
- **Nothing there** (only for "seen once"): it was a false detection; nothing is counted.

An unanswered "Please check" at the end is listed as a problem in the end count.

## Files

| File | What it is |
|---|---|
| `__main__.py` | Command line; builds everything and starts the web server |
| `engine.py` | The run: waiting, start count, looks, end count, confirm. One background thread takes the looks |
| `count.py` | The count rules (start / during / end), kit list checks. No brain, easy to test |
| `calib.py` | Robot mm -> picture pixels (4+ points), stored with the camera pose it is valid for |
| `checks.py` | When to show "Please check", and how an answer is put back into the brain |
| `words.py` | Plain sentences for the engineer page (next tool and why, where on the tray) |
| `camera.py` | Robot mode: reads the Eyes camera picture in one thread; served at `/camera.jpg` |
| `sources.py` | Where the shots come from: simulator, replay, robot (line protocol + status on port 29999) |
| `store.py` | SQLite: kit lists, runs, events, final counts with who confirmed, settings |
| `server.py` | The small web server (`http.server`) and the JSON API |
| `static/` | The pages (plain HTML/CSS/JS, system fonts, nothing from the internet). Live screen: `or.html`, `live.css`, `live.js` |
| `dev/` | `live_contract.md` (what `/api/state` sends the live screen) and `mock_server.py` (fake API for working on the screen's look) |
| `data/` | The SQLite file and the look logs. Git-ignored |
| `static/map.js` | The live tray map and the picture overlay (real coordinates only) |
| `tests/` | 85 checks: `python -m unittest discover -s or_dashboard/tests -t .` (run from the repository folder) |

The brain itself (`tray_brain/`) is used as it is, the same Brain (human mode) and planner as
`live_priority.py`; "next tool and why" comes from `tray_brain/priority.py`, shared by both. It reads the tool
estimated sizes and resting heights (`tools.json`, `brain_memory.json`); only `/kit` writes names to `tools.json`
(and a hidden `t` on `/engineer` can change a size; never needed).

## Verified on the real robot (17 Nov 2026)

LOCATE items arrive and are counted; real camera numbers scissors = 2, stick = 1, round box = 3 (set in `/kit`); a
full run ended 3 / 3 and was confirmed; the camera picture shows live. Details in [LAB_CHECKLIST.md](LAB_CHECKLIST.md).

## Not verified yet

Everything above was built and tested **without the robot and the camera**: with the simulator, recorded
logs, and a fake robot that speaks the real protocol over a real network socket. What still has to be checked
in the lab is in [LAB_CHECKLIST.md](LAB_CHECKLIST.md). In short: which camera number is which tool, the robot
state words, where the tray is in robot coordinates, whether the camera can give an image, the real camera's
habits (how often it misses the round box), and a full run with the real tools.
