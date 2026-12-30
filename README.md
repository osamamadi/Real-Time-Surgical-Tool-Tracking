# Real-Time Surgical Tool Tracking

A RealSense D415 camera above an instrument tray. A YOLO segmentation model (v2) finds the 6 surgical tools in real time: stick,
scissors, round box, scissors_large, scissors_small and tweezers. A web page shows the live picture, the masks and **how many of
each tool are on the table**. A UR3e arm with a Robotiq gripper is connected, but **nothing in this repo moves it yet**: the app only
looks. Later steps: 3D pose per tool (studied in `data/reports/pose_study/`), camera → robot calibration, then picking.

## Run it (Windows, from this folder)

One time:

    py -3.12 -m venv .venv
    .venv\Scripts\python -m pip install torch==2.15.0 torchvision==0.29.2 --index-url https://download.pytorch.org/whl/cpu
    .venv\Scripts\python -m pip install -r requirements.txt

Every time:

    .venv\Scripts\python -m or_dashboard --no-robot     camera + model (no robot link)
    .venv\Scripts\python -m or_dashboard                + the robot link on port 50007 (looks only)

Open **http://localhost:8080**:
- `/` the start menu: 4 buttons
- `/manual` the main page (you click, the arm moves)
- `/auto` the computer tidies the tools by itself
- `/collect` training-data collection
- `/calib` camera to robot calibration
- `/usb` camera check

Without the camera, a developer can replay the saved frames: add `--camera replay`.

Tests (no camera, robot or weights needed):

    .venv\Scripts\python -m unittest discover -s or_dashboard -t .
    .venv\Scripts\python -m unittest discover -s robot -t .

## Folders

| folder | what is in it |
|---|---|
| `or_dashboard/` | **the app**: start menu, /manual, /auto, /collect, /calib, /usb; camera, detector, pose3d, robot link, the pick-order brain (for later), tools, tests. See `or_dashboard/README.md` |
| `robot/` | URScript programs (`versions/`), `deploy.py`, `gripper_test.py`, the safety guard every robot message goes through (`robot_guard.py`), the TCP check. See `robot/README.md` |
| `models/` | one folder per training version: `v2/` (default, 6 tools, USB camera) and `v1/` (old, 3 tools, Eyes camera). Weights are in git. See `models/README.md` |
| `labelling/` | `make_usb_pack.py`: labelling packs (CVAT / Roboflow) from a collection day |
| `data/` | in git: `raw_usb/` (the USB dataset), `old_eyes/`, `app/` (thresholds, logs), `reports/`. See `data/README.md` |
| `docs/` | `CLEANUP_PLAN.md`: the 2026-12-19 cleanup (what went where) and the **step 3 decisions** (which 3D values to show) |

## Where models and data are

- **Model at start:** `models/v2/surgical_v2_best.pt`. The page's Model menu lists every `models/<version>/*.pt`.
  All paths are in `or_dashboard/paths.py`.
- **Training data:** `data/raw_usb/<day>/scene_*/shot_*/` = colour + aligned depth (mm) + intrinsics + the card's truth.
- **Back up yourself** (git does not hold them): `models/*/*.pt` and `data/`.
- **Older material:** the old Eyes / SAM 3 code, the second venv, `archive/` and the `PHASE A` / `PHASE B` reports went to the
  backup folder `RTSTT_backup_20261219` (outside the repo) on 2026-12-19. Git tag `v5-before-cleanup` has the code as it was.
