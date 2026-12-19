# Cleanup plan (phase 1: inventory only, nothing moved yet) - 2026-12-19

**State:** commit `baea39d` "pose study (step 2)", tag **`v5-before-cleanup`**. Everything below can be undone with
`git checkout v5-before-cleanup`, plus moving files back from the backup folder.

**Backup folder (outside the repo):** `C:\Users\Osama Madi\Desktop\RTSTT_backup_20261219\`. Nothing is deleted for real. Whatever
leaves the repo is moved there, keeping its old relative path, so it is easy to find again.

**How "who uses it" was found:**
- A static import graph of all 129 tracked `.py` files. It counts imports inside functions, files loaded by path
  (`infer_robot.py`) and helpers started as a process (`python -m vision_agent.rs_keepalive`).
- Reachability from `python -m or_dashboard` (= the main page + /collect + /usb).
- Hand checks of every surprise (sections 2 and 5).

## 1. What is there today

| top-level | size | files | tracked in git | what it is | used by the app? |
|---|---|---|---|---|---|
| `tray_brain/` | **5.0 GB** | 38,921 | 70 | the brain, the simulator, `vision/` (labelling + SAM 3 + **the venv you run** + **the dataset** + 3.6 GB of SAM weights) | partly (see 2) |
| `.venv/` | 1.0 GB | 34,092 | 0 | 2nd venv (Streamlit model-test app; ultralytics 8.4.231) | **no** (the app runs from `tray_brain\vision\.venv`) |
| `PHASE B/` | 378 MB | 6,020 | 0 (ignored) | reports / papers / data of phase B | no |
| `PHASE A/` | 103 MB | 64 | 0 (ignored, its own git repo) | phase A reports | no |
| `model_test/` | 70 MB | 56 | 51 | `FirstWeightsTest/` = all weights (v1, v2, v3_stick) + v1 test results + Streamlit app | weights + `infer_robot.py` **yes**; Streamlit app no |
| `vision_agent/` | 51 MB | 33 | 8 | RealSense source + keepalive helper + model loader; `logs/` 50 MB of old CSVs | **yes** (3 files) |
| `archive/` | 47 MB | 1,712 | 0 (ignored) | data kept after the 2026-11-23 reset | no |
| `or_dashboard/` | 41 MB | 927 | 70 | the app; `data/` 39 MB (logs, reports, thresholds) | yes |
| `robot/` | 269 KB | 56 | 40 | URScript versions, deploy, gripper test | by hand (deploy / gripper test) |
| root files | – | 3 | 3 | `README.md` (**out of date**: names `docs/` and `data/tray_photos/`, which no longer exist), `app.py` (Streamlit launcher), `.gitignore` | – |
| `.claude/` | 0 | 0 | ignored | local Claude settings | – |
| `tray_brain/.claude/` | 3 KB | 2 | ignored | old agent memory of the ui-designer | – |

Inside `tray_brain/vision/`:
- `models/`: sam3 3.4 GB, sam2_small 184 MB
- `.venv/`: 1 GB, **the one you run**
- `dataset/`: 171 MB
  - `raw_usb` 2,036 files, 149.9 MB
  - `raw` (old Eyes) 804 files, 14.8 MB
  - `labelling` 0.1 MB
  - `external_qa` 6.6 MB
  - `sam_colab.zip` 7.7 MB
  - `tool_profiles_usb.json`

## 2. Every tracked code file: USED by the app / TOOL run by hand / TESTS only / UNUSED

**USED by the main page or /collect** (reached from `python -m or_dashboard`):

| file | why it is needed |
|---|---|
| `or_dashboard/__init__.py`, `__main__.py`, `server.py`, `control.py`, `thresholds.py`, `detector.py`, `robot_link.py` | the app itself |
| `or_dashboard/usb_camera.py`, `replay_camera.py` | camera + dev replay |
| `or_dashboard/collect_usb.py` | the USB `/collect` |
| `or_dashboard/collect.py` | **`UsbCollector` is a subclass of this robot-mode `Collector`**: it must stay (only moved) |
| `or_dashboard/collect_plan.py`, `collect_profile.py` | cards, sampler, step 0 |
| `or_dashboard/clean_guard.py` | only `signature()` (the same-scene check) is used by USB; its Eyes checks are used only by the base class's robot path |
| `or_dashboard/sources.py` | **only small parts are used**: `LookLog` (`__main__`), `SNAP_VERSIONS`, `LookFailed`, `NotAtPose`, `NotReady` (`collect.py`), `query_dashboard`, `robot_word` (`robot_link.py`). `SimSource`, `ReplaySource` and `RobotSource` are dead |
| `vision_agent/sources.py` | `RealSenseSource`, `SourceError`, `to_bgr`, `FwLogKeepalive` (used by `usb_camera.py`) |
| `vision_agent/rs_keepalive.py` | **started as a separate process** by the keepalive; it is on by default on USB 2, and the D415 here is on USB 2.1 |
| `vision_agent/model.py` | the model loader |
| `model_test/FirstWeightsTest/infer_robot.py` | `predict_clean` (conf, de-dup), loaded by path |
| `tray_brain/ports.py` | port-busy messages (`__main__`, `robot_link`) |
| `tray_brain/robot_guard.py` | `robot_link` sends only through it |
| `tray_brain/advisor.py`, `brain/*` (7), `sim/simulator.py`, `sim/benchmark.py` | reached **only through `sources.SimSource`**, which is dead. After the cleanup **the app no longer reaches the brain**. You asked to keep it for the pick order: it moves to `or_dashboard/brain/` with its tests |

**TOOL run by hand** (entry points, no app import):
- `or_dashboard/batch_detect.py`, `analyze_batch.py`, `pose_study.py` (+ `pose3d.py`, which step 3 will use)
- `or_dashboard/tcp_offset.py` (stage 3 TCP check)
- `robot/deploy.py`, `gripper_test.py`, `urscript_check.py`, `config.py`
- `tray_brain/vision/make_usb_pack.py` (+ constants from `make_annotation_pack.py`)

**TESTS only** (dead code that only tests still import):
- **old robot / Eyes path:** `or_dashboard/` `engine.py`, `monitor.py`, `fusion.py`, `calib.py`, `store.py`, `sam_client.py`, `sam_offsets.py`, `legacy_robot_collect.py`, `camera.py` (the Eyes picture feed), `checks.py`, `count.py`, `words.py`, `pictures.py`
- **old brain extras:** `tray_brain/live_priority.py`, `priority.py` (brain-era live pick order; see 4)
- **Eyes / SAM 3 labelling chain:** `tray_brain/vision/` `auto_accept`, `capture`, `common`, `eyes_clean`, `family`, `hf_access`, `label_common`, `label_gallery`, `label_sam`, `label_tool`, `make_exemplars`, `make_sam_zip`, `roboflow_io`, `sam3_engine`, `sam_test`, `service`, `to_yolo`, `wait_and_download`

**UNUSED** (nothing imports or runs it):
- the Streamlit app: `app.py`, `model_test/app.py`
- `tray_brain/sim/demo.py`
- `vision_agent/realsense_check.py` (replaced by `/usb`)
- `tray_brain/vision/` `eyes_vs_sam.py`, `label_card_relations.py`, `make_colab_zip.py`, `url_probe_report.py`, `yolo_train.py`, `config.example.py`, `tools/inspect_external/*`
- the 3 `colab_sam3_*` notebooks
- `or_dashboard/dev/collect9_mockup.html` (a design mockup)

**SAM 3:** nothing the app or the USB labelling chain uses touches SAM 3 any more. Only the old Eyes labelling chain and the
dead `sam_client.py` did. Its weights (`models/sam3`, 3.4 GB) and `sam2_small` (184 MB) can leave.

**`to_yolo.py`** converts labels made with the old SAM review tool (`label_tool.py`). The USB data was labelled in CVAT / Roboflow
from `make_usb_pack.py`'s packs, so **`to_yolo` is not part of the USB chain**. With `colab_train_yolo.ipynb` and
`yolo_train.py` it is how **v1** was made, so I put those three in `models/v1/training/`.

## 3. The venv and requirements.txt

You run **`tray_brain\vision\.venv\Scripts\python`** (Python 3.12.2). What the kept code imports (outside the standard library):
`numpy`, `cv2` (opencv-python), `ultralytics` (and through it torch / torchvision) and `pyrealsense2`. Nothing else.
`robot/deploy.py` only uses the standard library plus the `ssh` / `scp` command-line tools.

```
# requirements.txt - the app (python -m or_dashboard), the robot tools and the tests (unittest, no extra package)
# torch CPU first:  pip install torch==2.15.0 torchvision==0.29.2 --index-url https://download.pytorch.org/whl/cpu
numpy==2.5.4
opencv-python==5.1.0.95
ultralytics==8.4.216
torch==2.15.0
torchvision==0.29.2
pyrealsense2==2.59.2.11152
```

The versions are the ones installed in the vision venv today. ultralytics brings matplotlib, polars, PyYAML, requests and psutil.

**One root `.venv`:** a venv cannot be moved (it stores absolute paths). So phase 2 **creates a fresh `.venv` at the root** with
`pip install -r requirements.txt` (needs internet, ~10 min, ~1 GB). The app and tests must run from it before the two old venvs move
to the backup. Suggestion: both old venvs (2 GB) are **not worth uploading to Drive**; they can be rebuilt from requirements.txt.

## 4. Target layout

```
README.md            one page: what it is, how to run, folder map, where models and data are
requirements.txt
.gitignore           + data/, models/**/*.pt, .venv/, .claude/ (already)
.venv/               (ignored) the ONE venv

or_dashboard/        THE APP: main page + /collect + /usb
  __main__.py  server.py  control.py  thresholds.py  paths.py (NEW: every data / model path in one place)
  detector.py          (+ vision_agent/model.py + infer_robot.predict_clean, merged: one file for the model)
  pose3d.py
  robot_link.py        (+ query_dashboard, robot_word from sources.py)
  looklog.py           (LookLog from sources.py)
  camera/              realsense.py (vision_agent/sources.py without Images/Webcam/Video sources), rs_keepalive.py,
                       usb_camera.py, replay_camera.py
  collect/             collector.py (= collect.py, unchanged + the 4 exceptions it needs), usb.py (= collect_usb.py),
                       plan.py, profile.py, clean_guard.py
  brain/               core, geometry, memory, planner, tools, world, advisor.py, priority.py, live_priority.py,
                       sim/ (simulator, benchmark). NOT used by the app yet; kept for the pick order, with its tests
  tools/               batch_detect.py, analyze_batch.py, pose_study.py
  static/              11 files, unchanged (control.*, collect.*, usb.*, live.css, monitor.css)
  tests/               app tests + helpers.py (free_port, wait_for, FakeDashboard, make_shots ...) + brain/ tests

robot/               URScript programs, versions/, program_backup/, deploy.py, config.py, gripper_test.py,
                     urscript_check.py, robot_guard.py (from tray_brain), ports.py (from tray_brain), tcp_offset.py (from
                     or_dashboard: it is a robot check), tests/ (gripper, urscript, guard, tcp_offset)

models/              README.md (which version is the default, how to add v3)
  v1/                surgical_v1_best.pt, surgical_v3_stick.pt (Eyes-era stick test), infer_robot.py (the original),
                     splits_list.txt, dataset.zip, test_images/, v1_test_eval/, v1_test_predictions/, training/
                     (to_yolo.py, yolo_train.py, colab_train_yolo.ipynb), README.md (date, data, key numbers)
  v2/                surgical_v2_best.pt, README.md (placeholder: "download for_osama/v2 from Drive here: notebook,
                     data.yaml, summary.md, results") + the numbers we measured (TEST 87 %, 124 ms, crop)

labelling/           make_usb_pack.py (+ the 3 constants from make_annotation_pack folded in), README.md

data/                (ignored) README.md: what is where
  raw_usb/           <- tray_brain/vision/dataset/raw_usb (2,036 files, 149.9 MB, verified before / after)
  tool_profiles_usb.json
  app/               <- or_dashboard/data runtime: thresholds.json, looks_control_*.txt, the camera calibration when it comes
  reports/           <- pose_study/, batch_* runs, ui_screens_step1/, speed_480_vs_640.md
```

The model menu (`--weights-dir`) will list `models/*/*.pt` as `v1/surgical_v1_best.pt`, `v2/surgical_v2_best.pt`.
The default stays v2.

## 5. Path -> new path / backup / delete-from-git

`backup` = `git rm` (if tracked) **and** the files moved to `RTSTT_backup_20261219\<old path>`. Nothing is deleted for real.

| path today | goes to | note |
|---|---|---|
| `or_dashboard/__main__.py, server.py, control.py, thresholds.py, detector.py, pose3d.py, robot_link.py` | same place | server.py loses the ~25 old POST routes + `/api/state`, `/api/engineer`, `/camera.jpg`, `/sam.jpg` (they answer 404 today) |
| `or_dashboard/sources.py` | split: `looklog.py`, `robot_link.py`, `collect/collector.py` | `SimSource`, `ReplaySource`, `RobotSource`, `item_line`: backup |
| `or_dashboard/usb_camera.py, replay_camera.py` | `or_dashboard/camera/` | |
| `vision_agent/sources.py` | `or_dashboard/camera/realsense.py` | Images / Webcam / Video sources and `make_source`: dropped (backup copy of the whole file) |
| `vision_agent/rs_keepalive.py` | `or_dashboard/camera/rs_keepalive.py` | the process command becomes `-m or_dashboard.camera.rs_keepalive` |
| `vision_agent/model.py` + `infer_robot.predict_clean` | merged into `or_dashboard/detector.py` | the original `infer_robot.py` stays in `models/v1/` |
| `vision_agent/realsense_check.py, __init__.py, logs/` (50 MB) | backup | |
| `vision_agent/tests/test_realsense_sim.py` | `or_dashboard/tests/test_realsense.py` | 7 failing tests **fixed** (6) |
| `or_dashboard/collect.py, collect_usb.py, collect_plan.py, collect_profile.py, clean_guard.py` | `or_dashboard/collect/` | code unchanged, only moved |
| `or_dashboard/batch_detect.py, analyze_batch.py, pose_study.py` | `or_dashboard/tools/` | |
| `or_dashboard/tcp_offset.py` | `robot/tcp_offset.py` | |
| `or_dashboard/engine.py, monitor.py, fusion.py, calib.py, store.py, sam_client.py, sam_offsets.py, legacy_robot_collect.py, camera.py, checks.py, count.py, words.py, pictures.py` | **backup** | ~3,960 lines, the old robot / Eyes / SAM path |
| `or_dashboard/dev/collect9_mockup.html` | backup | **your call**: keep it? |
| `or_dashboard/tests/test_armguide, test_auto, test_engine, test_lab, test_main_screen, test_merge, test_monitor, test_robot, test_sam, test_count` | **backup** | their helpers (`free_port`, `wait_for`, `FakeDashboard`, `BGR`, `PicCam`, `seed_profiles`) move to `tests/helpers.py` first |
| `or_dashboard/tests/test_collect.py` | kept, trimmed | ~14 of 37 tests are Eyes-only (frame, corners, clean check, `camera.explain`): backup; the 23 Collector tests stay |
| `or_dashboard/tests/test_collect6, test_collect_usb, test_control, test_main_page, test_detector_v2` | kept | imports updated |
| `or_dashboard/tests/test_gripper, test_urscript, urscript_fake, test_tcp_offset` + `GuardTest` | `robot/tests/` | |
| `or_dashboard/data/` (39 MB) | `data/app/` + `data/reports/` | the sqlite3 db + `looks_robot_*`, `looks_sim_*`, `looks_usb_*` logs and `camera_calib_OLD_*` (old engine / Eyes): backup |
| `tray_brain/brain/*`, `advisor.py`, `priority.py`, `live_priority.py`, `sim/simulator.py`, `sim/benchmark.py` | `or_dashboard/brain/` (+ `brain/sim/`) | `sim/demo.py`: backup |
| `tray_brain/tests/*` (5) | `or_dashboard/tests/brain/` | imports updated (`from brain import` -> `from or_dashboard.brain import`) |
| `tray_brain/ports.py, robot_guard.py` | `robot/` | |
| `tray_brain/tools.json, brain_memory.json` | `or_dashboard/brain/` | read by `advisor.py` (`tools.json` = tool sizes, `brain_memory.json` = what it learned) |
| `tray_brain/README.md, brain_log_20261117.txt, .claude/` | backup | the brain's old README is folded into the new one |
| `tray_brain/vision/make_usb_pack.py` (+ `make_annotation_pack` constants) | `labelling/` | |
| `tray_brain/vision/to_yolo.py, yolo_train.py, colab_train_yolo.ipynb` | `models/v1/training/` | |
| all other `tray_brain/vision/*.py`, `*.html`, `*.ipynb`, `tests/`, `exemplars/`, `tools/`, `requirements.txt`, `README.md`, `config*.py`, `freeze_all.txt` | backup | Eyes / SAM 3 chain |
| `tray_brain/vision/models/` (sam3 3.4 GB, sam2 184 MB) | backup | **3.6 GB**: your call whether it is worth uploading |
| `tray_brain/vision/dataset/raw_usb/` | **`data/raw_usb/`** | moved, file count + total size checked before and after |
| `tray_brain/vision/dataset/tool_profiles_usb.json` | `data/tool_profiles_usb.json` | used by /collect step 0 |
| `tray_brain/vision/dataset/raw/, labelling/, external_qa/, external_report.md, sam_colab.zip` | backup (`data/` subfolder of the backup) | old Eyes data, nothing reads it (`mark_eyes_dataset` skips a missing folder; I would also drop that call, since it writes into data) |
| `tray_brain/vision/.venv/`, root `.venv/` | backup, **after** the new root `.venv` runs everything | |
| `model_test/FirstWeightsTest/*` | `models/v1/` (+ `surgical_v2_best.pt` -> `models/v2/`) | `*.pt` stay git-ignored |
| `model_test/app.py, README.md, requirements.txt`, root `app.py` | backup | the Streamlit tester; the main page's model menu replaces it |
| `archive/`, `PHASE A/`, `PHASE B/` | backup | git-ignored already |
| `README.md` | rewritten (one page) | |
| `.gitignore` | updated | `data/`, `models/**/*.pt`, `.venv/`; `.claude/` is already ignored as a whole, so `.claude/settings.local.json` is too (checked with `git check-ignore`) |
| `CLEANUP_PLAN.md` | removed at the end (kept in the backup) | |

## 6. The 8 known failing tests

| test | what it tests | verdict |
|---|---|---|
| `test_collect.Collect.test_corner_number_reaching_into_the_crop_is_ignored_in_the_strict_check` | `clean_guard.check()`, the Eyes "picture clean" check (corner numbers drawn by Eyes). `UsbCollector` replaces `_guard`, `_write` and `_save`, so **USB never calls it** | **dead code: delete** (goes with the Eyes tests of test_collect) |
| `test_realsense_sim` ×7 (keepalive: forced on USB 3 / off on USB 2, on by default on USB 2, survives a failing call, stopped on close, no keepalive method, device time fallback, the camera that needs it) | `FwLogKeepalive`, **live code**: the D415 here is on USB 2.1, where the keepalive is on by default | **real feature: fix the tests.** They were written for the older in-thread keepalive. The code now starts `rs_keepalive` as a process (in the test it finds no camera and returns None), and a test passes a number where the new code expects the method name (`TypeError ... not float`). Fix = fake the helper process in the tests |

## 7. Line count (tracked .py / .js / .css / .html)

| | before | after (estimate) |
|---|---|---|
| app code (`or_dashboard` + the used `vision_agent` parts) | 11,800 | **~6,700** |
| static (page HTML / JS / CSS) | 1,980 | 1,980 |
| brain + simulator (kept for later) | 3,950 | 3,720 |
| robot | 720 | ~1,130 (+ robot_guard, ports, tcp_offset) |
| labelling / training | 5,320 | ~640 (make_usb_pack + v1 training) |
| tests | 8,750 | **~4,700** |
| other (dev mockup, Streamlit, model_test) | 320 | 0 |
| **total** | **32,860** | **~18,800** (−43 %) |

On disk the repo folder drops from about 6.8 GB to about 1.3 GB: the new `.venv` (~1 GB), `data/` (~190 MB) and `models/` (~72 MB).
About 5.5 GB goes to the backup, 3.6 GB of it SAM weights and 2 GB of it the two old venvs.

## 8. Risks and how they are covered

1. **/collect changes behaviour.** `collect.py` moves **without code changes**. Only its import of the 4 exceptions changes.
   After every step: the full test suite + a smoke test (`--camera replay --no-robot`, headless screenshots of `/` and
   `/collect`, detections present). The real D415 + /collect can only be checked in the lab: **please do one run there after
   phase 2** before the next collection day.
2. **The keepalive helper.** It is started by its module name. After the move the command changes to
   `-m or_dashboard.camera.rs_keepalive`, and a test checks that the module can be found. A wrong name would only fail on the
   real USB 2 camera, so this is in the lab check too.
3. **Data move.** `raw_usb` is moved with one `move` (same disk = a rename, no copying). File count + total size are checked
   before and after, plus a list of every file with its size. Nothing is written into it.
4. **New venv.** If the fresh `pip install` gives other versions than today's, the app might behave differently. The versions are
   pinned, and the old vision venv stays in the backup until you are happy.
5. **The brain is no longer wired into the app.** That is true today in practice: the app only reached it through the dead
   simulator source. It is kept with all its tests.
6. **Paths in old notes.** Reports in `data/reports/` mention old paths (`tray_brain/vision/dataset/raw_usb`). The README's
   folder map says where things went.
7. **Large backup.** 5.5 GB (SAM weights + venvs). Suggestion: upload only the code, data and reports parts; the venvs can be
   rebuilt and the SAM weights downloaded again from Hugging Face.

## 9. Phase 2 steps (each = one commit, after each: tests + smoke screenshot)

1. `.gitignore`; create the backup folder; save a manifest (every data file + size) of `raw_usb`, `tool_profiles_usb.json` and the weights.
2. Dead app code + its tests -> backup; split `sources.py`; trim `server.py`; `tests/helpers.py`.
3. `vision_agent` -> `or_dashboard/camera/` + `detector.py`; fix the 7 RealSense tests.
4. `or_dashboard` into `camera/`, `collect/`, `brain/`, `tools/`; `robot_guard`, `ports` and `tcp_offset` -> `robot/`; brain tests moved.
5. `models/v1`, `models/v2` (+ READMEs); `paths.py`; model menu over `models/*/`.
6. `labelling/`; the rest of `tray_brain/vision` -> backup (SAM weights included).
7. `data/` (raw_usb + profiles moved and verified; `or_dashboard/data` -> `data/app`, `data/reports`); old Eyes data -> backup.
8. New root `.venv` from requirements.txt; everything run from it; the two old venvs -> backup.
9. `archive/`, `PHASE A/`, `PHASE B/`, the Streamlit app -> backup; new README; final check of the data counts; tag **`v6-clean`**.

## Questions for you before phase 2

1. `or_dashboard/dev/collect9_mockup.html`: keep (where?) or backup?
2. Old Eyes data (`dataset/raw` 804 files, `labelling`, `external_qa`, `sam_colab.zip`): backup (my default) or `data/old_eyes/`?
3. OK to create the new root `.venv` from the internet (torch CPU wheel), and to move the 2 old venvs to the backup only after that works?
4. `tcp_offset.py` to `robot/` (my default) or stay in `or_dashboard/`, since the calibration wizard will use it?
5. Still open from step 2: the table frame's axes, and which 3D values you approve for step 3.

## Answers (2026-12-19) and Step 3 decisions

Phase 2 approved. Answers:
1. `collect9_mockup.html`: backup.
2. Old Eyes data -> **`data/old_eyes/`** (git-ignored), verified by count + size like raw_usb. `data/README.md`: "Eyes camera pictures,
   Dec 2, used for v1 and for the Phase B overlap results".
3. New root `.venv` from the internet (torch CPU). The 2 old venvs go to the backup only after the app, /collect and the tests run
   from the new one.
4. `tcp_offset.py` (+ its test) -> `robot/`.
5. Table axes: keep X down the picture, Y right, Z up.

**Step 3 decisions (NOT built yet - for the step after the cleanup):**
- **Show** (green when the mask passes the size check):
  - class and score
  - table X/Y (mm) and camera X/Y/Z
  - Rz with direction (stick: say "ends ambiguous" when it is)
  - length and width
  - jaw angle, needed opening, free space
  - depth valid %
- **Show orange, labelled "estimate":**
  - grasp point
  - on top / under, only when decided (otherwise hidden)
- **Hide:**
  - Rx / Ry
  - height as a number (only an "on top" flag when it is > 5 mm)
  - visibility %
- **Mask-quality check** against each tool's reference size: if it fails, hide the pose and show "mask unsure".
