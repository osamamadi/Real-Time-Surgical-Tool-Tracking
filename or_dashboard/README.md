# or_dashboard - the app

One program, on the Intel RealSense D415 of this PC:

| page | what it is |
|---|---|
| `/` | **Start menu**: 4 big buttons (Manual, Auto, Collect, Calibration). It says why a mode cannot move the arm now. |
| `/manual` | **Main page**: status items (Robot, Camera, Model), the live picture with the detected tools, the tool count, and the arm: click to pick / put down (**it moves the arm**). |
| `/auto` | **Auto**: after Start the computer picks the tools and puts them in their places by itself (**it moves the arm**). |
| `/collect` | **Collect data**: training pictures with the USB camera (step 0, cards, truth, Undo). |
| `/usb` | camera check: colour + coloured depth side by side, fps, table height and tilt. Linked from `/collect`. |

## Start (Windows, from the repository folder)

    .venv\Scripts\python -m or_dashboard               camera + robot link + model
    .venv\Scripts\python -m or_dashboard --no-robot    camera + model only (nothing listens on port 50007)
    .venv\Scripts\python -m or_dashboard --dry-run     test mode: every move is computed and shown, nothing is sent to the arm

Open **http://localhost:8080**. The page is for this PC only by default (`--host 0.0.0.0` lets other screens look). Stop with Ctrl+C.
`-h` lists the options.

**Developer only** (hidden from `-h`):
- `--camera replay` plays the saved frames of `data/raw_usb` like a live feed (read only). The Camera item shows a grey "dev" tag.
  `--replay-hold` sets the seconds per picture.
- `--weights <file.pt>` starts with other weights.

## What can reach the robot

**The main page moves the arm** (see "Click-to-move" below). Everything that leaves this PC goes through `robot/robot_guard.py`: `PING` / `QUIT`,
the move commands of script v9, `<STOP>` / `<HB>` on the stop channel, read-only RTDE output packets, and `GET <word>` to the Robotiq driver.
The model menu and the thresholds only change what this PC detects and shows.

**Top bar** (dot: green = ok, orange = ok with a warning, red = no, grey = off / unknown):
- **Robot:** robot + gripper (same IP).
  - Green when the link on port 50007 is up; orange if the program is not playing or safety is not normal.
  - The details show the gripper too (activated, fault, position at `robot_ip:63352`). It says "unknown" when it cannot be read,
    never a guess.
- **Camera:** dot + fps; click for USB link, depth and picture size.
- **Model:** the weights name. Click for a menu of every `models/<version>/*.pt`. Picking one loads it in the background while the
  video keeps running. Class names are checked by name:
  - fewer tools than 6 = orange warning, and "-" in the count rows it cannot see
  - a name that is not one of the 6 tools = refused, with the names shown
  - at start it is always `v2/surgical_v2_best.pt`

**On the table:** the total in big digits, then the 6 tools with their count (0 greyed).
- **Colours:** fixed per tool and the same on mask and count row: stick blue, scissors green, round box teal,
  scissors_large pink, scissors_small orange, tweezers yellow.
- **Stale masks:** masks more than 0.6 s older than the picture are drawn faded. In replay they disappear when the picture changes,
  until its own detection arrives.

**Thresholds** (collapsed): one slider per tool, 0.25-0.95, default 0.35.
- A tool is drawn and counted only if its score is at least its slider.
- The model itself runs at conf 0.25.
- Saved in `data/app/thresholds.json`.

**Crop:** v2 was trained on 565×356 crops of the 640×480 colour picture, `39,31,604,387` (`TRAIN_CROP` in `detector.py`).
- The detector cuts the same crop and puts boxes and masks back in full-picture pixels, so they line up with depth.
- Only in the capture view (within 10 mm / 2 deg of it); from any other pose the detector gets the full picture.
- If /collect's crop is redrawn later, the page warns instead of following it.

## /collect with the USB camera

    .venv\Scripts\python -m or_dashboard --no-robot          then http://localhost:8080/collect

- **First start:** drag a rectangle on the live picture (the tray area). It is saved in `data/raw_usb/crop.json`.
- **Step 0:** an empty tray, then every tool alone. Each tool is measured into `data/tool_profiles_usb.json`.
- **Cards:** after step 0 the cards come from the balanced sampler.
- **READY (or Space):** waits 0.3 s, then takes 3 shots. Each shot is saved in `data/raw_usb/<day>/scene_<n>_<category>/shot_<k>/`:
  - `color.png`
  - `depth_mm.png` (uint16 mm, aligned to colour, 0 = no reading)
  - `intrinsics.json`
  - `shot.json` (the card's truth)
- **Camera moved?** The first empty-tray picture is kept in `data/raw_usb/camera_reference/` and compared at every start.
- **USB 2.1:** on this PC the D415 needs the firmware-log keepalive. It starts by itself as a helper process
  (`camera/rs_keepalive.py`). 640×480 at 30 fps colour + depth works.
- **Lab steps:** `STEP0_LAB_CHECKLIST.md`.

## Code map

| file | what |
|---|---|
| `__main__.py` | the command line; builds the camera, detector, robot link and collector, then serves |
| `paths.py` | **every data / model path** (models/, data/raw_usb, data/app, data/reports) |
| `server.py` | the web server (standard library), routes `/`, `/manual`, `/auto`, `/collect`, `/calib`, `/usb`, `/api/...` |
| `static/menu.*` | the start menu |
| `control.py`, `thresholds.py`, `static/control.*` | the main page |
| `arm_move.py`, `grasp.py`, `plain.py`, `reach.py` | click-to-move / pick: targets and checks, grasp point in the mask, the status line's sentences, the reach map |
| `viewpose.py` | the wrist camera from any pose: camera -> flange, warnings, crop rule, reach shading |
| `detector.py` | the YOLO model (crop, by-name class check, mapping back to full frame, `DetectionLoop`) |
| `pose3d.py` | 3D measurements per tool from mask + depth (step 2 study; step 3 will show them) |
| `robot_link.py`, `looklog.py` | the robot link on port 50007 (PING only), the gripper probe, the look log |
| `calib.py`, `static/calib.*` | the `/calib` page: camera -> robot calibration for the wrist camera (clicks, robot points read by hand, Kabsch fit, test mode); moves nothing |
| `camera/` | `realsense.py` (D415 + keepalive), `rs_keepalive.py` (helper process), `usb_camera.py`, `replay_camera.py`, `still_gate.py` (main page: only pictures taken while the arm stood still), `rtde_pose.py` (robot pose, read only), `pose_gate.py` (/calib: frames only at the capture pose) |
| `collect/` | `usb.py` (the USB collector) on top of `collector.py` (cards, step 0, Undo), `plan.py`, `profile.py`, `clean_guard.py` |
| `brain/` | the pick-order brain + simulator (kept for the pick step; **not used by the app yet**), `tools.json` |
| `tools/` | run by hand: `batch_detect`, `analyze_batch`, `pose_study` (below) |
| `tests/` | `python -m unittest discover -s or_dashboard -t .` (no camera, no robot, no weights needed) |

## Tools (run by hand)

    .venv\Scripts\python -m or_dashboard.tools.batch_detect [--split test,val] [--imgsz 480]   the model on every saved frame -> data/reports/batch_*/
    .venv\Scripts\python -m or_dashboard.tools.analyze_batch data\reports\batch_<...>           exact counts by TEST / VAL / TRAIN + contact sheets
    .venv\Scripts\python -m or_dashboard.tools.pose_study                                      the 3D study -> data/reports/pose_study/
    .venv\Scripts\python -m or_dashboard.tools.capture_pose show|save                        the wrist camera's capture pose (joints, read only) -> data/calib/capture_pose.json

The saved frames are the training pictures, so these numbers are optimistic except for the TEST scenes.

## The wrist camera (eye-in-hand) and the capture pose

The D415 is on the robot's wrist. The **main page works from any arm pose**: the robot's joints, speeds, TCP pose and TCP offset are read over RTDE
(port 30004, outputs only), a picture counts only if the arm stood still for 300 ms before it, and `T_base_cam = T_base_flange(then) * T_flange_cam`
(`T_flange_cam` is in `data/calib/hand_eye.json`, computed once from the calibration and the capture pose). Without a robot position the picture and
the detection keep working, but nothing can be targeted.

The **capture pose** (`capture_pose save` reads the joints from port 30013; it never moves the arm) is where the calibration was made, where Home goes,
where the training crop applies, and the only pose at which `/calib` accepts clicks (every joint within 0.1 deg; `--no-pose-gate` turns that off).
`data/` is in git: commit and push new files.

### Click-to-move on the main page (robot script v9)

**Live at start** (`--dry-run` to test). Needs `data/calib/hand_eye.json`, script v9 on the robot, the dashboard without `--no-robot` (ports 50007 and
50008) and the program Played afterwards. Click a tool -> pick; click an empty spot -> put the held tool down there, or move above it when empty-handed;
2 s countdown, STOP / Space cancels and stops. How it behaves, the reach and limits, the lab test: `docs/ARM_MOVE_V9.md`.
The tablet e-stop is the real safety stop.

### The /calib page

Needs a saved capture pose and the arm at that pose for the camera clicks. Start the app as usual and open
http://localhost:8080/calib . Steps: click the stickers (6-11, some on a raised block; each click = median of a 5x5 window over 10
pictures, refused in the left ~95 px and with under 80 % valid depth) -> Lock -> close the fingers -> freedrive the fingertip onto
each sticker (tool vertical) and Record. Record 1 first: every later point must keep point 1's tool rotation within 1.0 deg (the page
shows the live value; over it Record turns red and is blocked, "Record anyway" overrides). Each point stores the full TCP pose, the
flange pose, the active TCP offset and a timestamp. "Unlock / clear all robot points" forgets the robot points only; the camera
points stay locked (their own Unlock also clears the robot points). Fit shows xy / z error per point, mean / max and leave-one-out, and
saves `data/calib/hand_eye.json` (old file backed up as `hand_eye_backup_<date-time>.json`) only if every point is within 5 mm with
>= 6 points. Test mode: arm at the capture pose, click a pixel -> predicted base x, y, z; freedrive the fingertip onto the spot and press
Compare -> error against the TCP. The PC only READS the robot (port 30013, RTDE `tcp_offset`); the two finger buttons need a
confirm and the robot link (not `--no-robot`). The main page reads `data/calib/hand_eye.json` (one source of truth); if it is
missing or unreadable it falls back to the old `camera_to_robot_usb.json` and shows an orange warning banner. Depth is missing in the left ~95 px of the picture: keep stickers to the right of it.
