# OR dashboard - control page + /collect

One program, two pages, both on the Intel RealSense D415 of this PC:

| Page | What it is |
|---|---|
| `/` | **Control**: status chips (Robot, Gripper, Camera, Model, Calibration), the big live colour picture with the detected tools drawn on it. |
| `/collect` | **Collect data**: training pictures with the USB camera (below). Unchanged. |

(`/usb`, the colour + depth camera check, is not linked from the control page; `/collect` links to it.)

## Start it (Windows, from the repository folder)

    tray_brain\vision\.venv\Scripts\python -m or_dashboard                   camera + robot link + model
    tray_brain\vision\.venv\Scripts\python -m or_dashboard --no-robot        no listening on port 50007 (camera and model only)
    tray_brain\vision\.venv\Scripts\python -m or_dashboard --camera replay   saved /collect pictures instead of the camera (REPLAY banner)

Use the vision venv: it has pyrealsense2, OpenCV and ultralytics. Open **http://localhost:8080**. The page is for this PC only by default
(`--host 0.0.0.0` lets other screens look). Stop with Ctrl+C. `python -m or_dashboard -h` lists every option.

## Stage 1 (now): the main page only LOOKS

Nothing on the page can move the arm or the fingers. The only things that leave this PC are `PING` / `QUIT` to the robot script
(through `tray_brain/robot_guard.py`) and `GET <word>` to the Robotiq driver (also through the guard). The page's only two actions
change what THIS PC detects and shows, and only from this PC: `POST /api/control/model` and `POST /api/control/thresholds`.

**Top bar: 3 small items** (dot: green = ok, orange = ok with a warning, red = no, grey = off / unknown):
- **Robot**: robot + gripper in one item (same IP). Green when the link on port 50007 is up; orange if the program is not playing,
  the script version is unknown or safety is not normal. Click for details: link, program, script version, and the Robotiq gripper
  (activated, fault, position, read at `robot_ip:63352`; **unknown** when it cannot be read, never a guess). Port 50007 has one
  owner: this program **or** `robot/gripper_test.py`.
- **Camera**: dot + fps. Click for details (USB link, depth, picture size). A grey **dev** tag means the developer replay is running.
- **Model**: the weights file name. Click for a menu of every `*.pt` in the weights folder (`--weights-dir`, default
  `model_test/FirstWeightsTest`; a new `v3.pt` just appears). Picking one loads it in the background (video and the old model keep
  running). The class names are checked **by name**, not by number: every name must be one of the 6 tools (case and `_` / `-` /
  space do not matter) and the model's ids are mapped to ours. A model that knows fewer tools loads with an orange warning ("knows 3
  of 6 tools: stick, scissors, round box") and the tools it cannot see show "-" in the count (the old v1). A model with a name that
  is not one of the 6 tools is **refused** and the message shows its names. At start it is ALWAYS `surgical_v2_best.pt`.
  "Model details" shows the classes, the crop, the CPU time (imgsz 640, average of 20 frames at load) and the live loop time.

**On the table** (right): the total number of tools in big digits, then the 6 tools with their count (0 greyed). The masks belong
to the frame they were detected on: if the picture is more than 0.6 s newer they are drawn faded (dashed), and in replay they
disappear when the picture changes until its own detection arrives. The counts stay those of the last detection, with a small
"updating" mark meanwhile. Fixed colours,
the same on the mask, its label and the count row: stick blue, scissors green, round box teal, scissors_large pink,
scissors_small orange, tweezers yellow.

**Thresholds** (collapsed under the count): one slider per tool, 0.25-0.95, step 0.05, default 0.35. A tool is drawn AND counted only
if its score is at least its slider. The model itself runs at conf 0.25 (`--conf`) so sliders below 0.35 work. Saved in
`or_dashboard/data/thresholds.json` and read at start; "Reset to 0.35" puts all back.

**Crop:** v2 was trained on 565x356 crops of the 640x480 colour picture: x0,y0,x1,y1 = **39,31,604,387** (the tray area drawn on
/collect, `tray_brain/vision/dataset/raw_usb/crop.json`, used by `make_usb_pack.py`). The detector cuts the same crop before the model
and puts boxes, masks and outlines back in full-picture pixels, so they line up with the aligned depth. The crop is fixed in
`detector.py` (`TRAIN_CROP`): if /collect's crop is redrawn later, the page warns instead of following it. The page draws it as a
dashed box. The camera -> robot calibration (`or_dashboard/data/camera_to_robot_usb.json`, stage 3) is no longer on the main screen.

Developer only (hidden from `--help`): `--camera replay` plays `tray_brain/vision/dataset/raw_usb` (colour + aligned depth, read only),
5 s per picture (`--replay-hold`), step-0 / empty scenes skipped (`--no-replay-skip-empty`); `--weights <file.pt>` starts with other
weights. Every saved frame at once: `python -m or_dashboard.batch_detect` -> `or_dashboard/data/batch_<weights>_<time>/` (pictures
with masks + `counts.csv` with the card's truth), then `python -m or_dashboard.analyze_batch <that folder>` (analysis.md + contact
sheets of wrong frames, split TEST / VAL / TRAIN). `batch_detect --split test,val --imgsz 480` runs only the held-out scenes at
another model size (the page always uses 640).

Code: `control.py` (page state, model menu, routes), `thresholds.py`, `detector.py`, `robot_link.py` (RobotLink, GripperProbe), `replay_camera.py`, static `control.*`.

## Stage 3 rule: the TCP is checked by numbers (read only)

The calibration reads the robot's TCP pose, so the active TCP must be the measured gripper TCP, not the pen. The wizard will ask for the
**measured flange-to-fingertip offset (x y z, mm)** and **refuse to start if the active offset differs by more than 2 mm**.
`tcp_offset.py` does the reading (read only) and the comparison:
- **Main source: RTDE (port 30004), output field `tcp_offset`** = the robot's own active TCP offset, exact. Only OUTPUTS are set up, no
  inputs, nothing goes to the robot program; the only packets sent are protocol-version, setup-outputs, start and pause, through
  `robot_guard.guarded_rtde_send` (it refuses all other types, SETUP_INPUTS included). The official RTDE guide lists `tcp_offset` without a
  software-version tag, so whether PolyScope 5.22 has it is only known on the robot: if not, the controller answers `NOT_FOUND`.
- **Fallback, always labelled ESTIMATE:** port 30013 (joints + TCP pose) and the nominal UR3e kinematics, good to about 1-2 mm.
  The command prints which source it used and why RTDE was not used.

    tray_brain\vision\.venv\Scripts\python -m or_dashboard.tcp_offset --measured 0 0 174

## Support code that stays for /collect

The old main screen, guided mode, the Eyes | SAM | Both switch, `/kit`, `/engineer`, `/vision` and the sim / replay / pictures
launchers are removed from the app (git tag **`v3-before-control`** has them). `monitor.py`, `engine.py`, `sources.py`, `fusion.py`,
`calib.py`, `store.py`, `sam_client.py` and `tests/test_main_screen.py` are still here only because the robot-mode `/collect` and its
tests use them. The old robot-mode launcher is `python -m or_dashboard.legacy_robot_collect` (only `/collect` is served).

## Collect data with the USB camera (`/collect`, no robot needed)

The camera is the Intel RealSense D415 on this PC; the robot is not needed. Start (from the repo folder, with the vision venv,
which has pyrealsense2):

    tray_brain\vision\.venv\Scripts\python -m or_dashboard --no-robot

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

## Collect data with the robot's Eyes camera (LEGACY: `python -m or_dashboard.legacy_robot_collect`)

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
