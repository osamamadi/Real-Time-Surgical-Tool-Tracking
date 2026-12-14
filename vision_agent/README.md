# Vision agent

Pictures -> surgical-tool model -> live result + log in the OR dashboard.

```
 frame source ──> model (infer_robot.py) ──> distance (if depth) ──> annotated picture
 images / webcam /                                                       │
 video / RealSense                                  ┌────────────────────┴───────────────┐
                                                    ▼                                    ▼
                                      dashboard  http://localhost:8080/vision      log: console + 2 CSV files
```

Two programs, started separately, talking over HTTP on this PC:

| Program | Python | Why |
|---|---|---|
| **Dashboard** `or_dashboard` | system `python` (standard library only, as before) | serves the page `/vision` |
| **Vision agent** `vision_agent` | the repo's venv `.venv\Scripts\python` (has ultralytics, OpenCV) | runs the model |

If the dashboard is not running the agent still runs and logs, tells you once, and connects by itself when the dashboard appears.
The model code is **`model_test/FirstWeightsTest/infer_robot.py`, used as it is** (`load_model`, `predict_clean`); nothing in that folder is changed.

## Run it (two terminals, both in the repo folder `Real-Time-Surgical-Tool-Tracking`)

**Terminal 1 - the dashboard**

    python -m or_dashboard --source sim

**Terminal 2 - the agent** (pick ONE source)

    .venv\Scripts\python -m vision_agent --source images                       the 16 pictures in FirstWeightsTest\test_images, looped
    .venv\Scripts\python -m vision_agent --source images --images D:\my_pics   another folder
    .venv\Scripts\python -m vision_agent --source webcam                       the laptop webcam (--camera 1 for the second camera)
    .venv\Scripts\python -m vision_agent --source video --video C:\clips\tray.mp4
    .venv\Scripts\python -m vision_agent --source realsense                    Intel RealSense D415 (see below)

**Browser:** open **http://localhost:8080/vision** (the dashboard prints this line when it starts).
You see the annotated video, the count per tool, the detection table (class, confidence, distance), the agent's
status (speed, model time) and the live log. Ctrl+C in a terminal stops that program.

Useful options (`.venv\Scripts\python -m vision_agent -h` lists all):

| Option | Meaning |
|---|---|
| `--fps 5` | at most 5 pictures a second (images default 2; video default = the file's own speed; webcam = as fast as the model) |
| `--no-loop` | images / video: stop at the end instead of starting again |
| `--weights surgical_v3_stick.pt` | other weights from FirstWeightsTest (or a full path). Default `surgical_v1_best.pt` |
| `--conf 0.5` | minimum confidence (default 0.35, same as `predict_clean`) |
| `--dashboard http://127.0.0.1:8099` | dashboard address, if you started it with `--port 8099` |
| `--no-dashboard` | only log, send nothing |
| `--log-dir D:\logs` | where the CSV files go (default `vision_agent\logs\`) |
| `--max-frames 100` | stop after 100 pictures |

Install what the agent needs (only if the venv is ever rebuilt): `.venv\Scripts\python -m pip install -r vision_agent\requirements.txt`

## The log

Every frame prints one line (and the same line appears in the page's Log box):

    13:24:41  frame 4  scene_016_alone__shot_1.jpg  1 round box  | 122 ms  4.5 fps

and is written to two CSV files in `vision_agent\logs\` (a new pair per start, flushed after every row, so they are
complete even if you close the window):

* `frames_<date>_<time>.csv`: `time, frame, source, image, latency_ms, fps, n_detections, counts, camera_fps, dropped` (counts = JSON; the last two only for RealSense)
* `detections_<date>_<time>.csv`: `time, frame, image, class_id, class_name, conf, x1, y1, x2, y2, area_px, distance_m, depth_mm`
  (`distance_m` in metres, `depth_mm` in millimetres; both empty without a depth camera, or when the tool has no depth reading)

## Intel RealSense D415

    .venv\Scripts\python -m vision_agent.realsense_check      is the camera there, USB 3, free? (name, serial, firmware, USB type, real fps)
    .venv\Scripts\python -m vision_agent --source realsense   run it

`pyrealsense2` is installed in `.venv` (its wheel carries its own librealsense). The Intel SDK / Viewer installers in the
project root are optional: use RealSense Viewer to look at the camera by hand (close it before running the agent: only one
program can hold the camera).

How `RealSenseSource` (`sources.py`) works:
* **Profiles are chosen from what the camera itself lists** (colour bgr8 / depth z16 modes), not guessed, and depend on the USB type it
  reports: USB 3.x -> 640x480@30 colour + depth; USB 2.x -> 640x480@15 (the D415 cannot carry 30 fps colour+depth over USB 2).
  Each candidate is really started and must deliver 3 frames, otherwise the next one is tried (at most 2 tries per fps).
  The chosen profiles are printed in the agent's first log lines (`source: profiles chosen: color 640x480@15 bgr8 + depth ...`).
  `--width` / `--height` change the wanted size. `rank_profiles()` holds the rules and is unit-tested.
* **Depth is aligned to the colour picture** and converted to metres.
* **Live, no backlog:** a background thread takes every camera frame and keeps **only the newest**; the model always gets that
  one, never the same twice (the camera makes 15-30 fps, the model about 8: the other frames are dropped and counted).
* The agent takes the **median depth under each tool's mask** as its distance: `depth_mm` in the page, the log line, the JSON and
  `detections_*.csv` (empty = no depth reading there; never 0). The page's Agent box shows camera fps / dropped, frames per second
  really reaching the page, and the delay from the camera to the page.

Status (2026-12-10): the camera is found (D415, USB 2.1, firmware 5.14.0), lists colour bgr8 / rgb8 / bgra8 / rgba8 / yuyv at
640x480@15 and depth z16 640x480@15, and the code picks and starts those - but **no frames arrive**: `start()` works, then
`wait_for_frames` times out for every single stream, even colour only or depth only at 6 fps. Through plain DirectShow the camera's
RGB stream gives only ~1 frame/s, so the USB link itself is throttled (cable / port / power / hub), not the choice of profile.
Everything else (profile choice, rgb8/yuyv conversion, newest-frame logic, no-hang timeouts) is tested with a **simulated** camera only
(`tests/test_realsense_sim.py`). Nothing has run live yet. Things to try: the camera's own short USB cable straight into a laptop port
(no hub / dock / extension), another port, and RealSense Viewer (after installing the SDK) to see whether it streams there.

**To add another source** (a different camera, a network stream): write a class with `open()`, `read()`, `close()` in
`sources.py` (copy `VideoSource`) and add its name to `SOURCES` and `make_source`.

## What is where

| File | What it is |
|---|---|
| `__main__.py` | command line |
| `agent.py` | the loop: frame -> model -> depth -> picture -> log + dashboard |
| `sources.py` | the frame sources (images, webcam, video, **RealSense**) |
| `model.py` | loads `infer_robot.py` by its path and calls `load_model` / `predict_clean` |
| `depth.py` | distance of a detection from a depth picture |
| `annotate.py` | draws masks / boxes / labels, makes the JPEG |
| `sinks.py` | the log (console + CSV) and the sender to the dashboard (never blocks the model) |
| `tests/` | `python -m unittest discover -s vision_agent/tests -t .` (no model needed: a fake one stands in) |
| `or_dashboard/vision_hub.py`, `static/vision.*` | the dashboard side (page + endpoints) |

## How it plugs into the dashboard

`or_dashboard` keeps its structure (standard-library server, one HTML page + one JS file per screen). Added:
`/vision` (page), `/vision/stream.mjpg` (the video, an ordinary `<img>`), `/vision/frame.jpg` (newest picture),
`/api/vision/state` (JSON the page polls twice a second), and `POST /api/vision/ingest` (agent -> dashboard).
**Ingest is accepted from this PC only** (127.0.0.1); the page itself is visible to other screens on the LAN like the
other pages. The vision page does not touch the robot, the brain or the SQLite file.
It is **not** linked from the OR wall screen (type the address), and it is independent of `--source` (works with sim, replay, robot).

## Limits you should know

* The count here is "tools in this picture", per frame. It is **not** the dashboard's run count (that comes from the Eyes
  camera + brain). Nothing from the vision agent is fed into the brain or the robot.
* The model is the first weights (`surgical_v1_best`). On the 16 test pictures it appears to miss the stick lying under the scissors
  (`scene_008_on_top`), and on a webcam picture of a room it finds tools that are not there (it was trained only on the tray).
* Speed on this PC (CPU only, no GPU): about 90-200 ms per picture for the model, so 4-8 pictures a second.
