# data/ - datasets and run-time files (in git since 29 Dec 2026)

Everything here is in git; new files must be committed and pushed. The app finds these folders through `or_dashboard/paths.py`.

| path | what | written by | read by |
|---|---|---|---|
| `raw_usb/` | **the USB RealSense D415 dataset**: `<day>/scene_<nnn>_<category>/shot_<k>/` with `color.png`, `depth_mm.png` (uint16 mm, aligned to colour), `intrinsics.json`, `shot.json` (card truth); `crop.json` = the tray area; `camera_reference/` = the empty-tray picture for the camera-moved check. 2026-12-14: 156 scenes × 3 shots, 2,036 files, 149.9 MB | `/collect` | the replay (`--camera replay`), `or_dashboard/tools/*`, `labelling/make_usb_pack.py` |
| `collect_overlap/` | **overlapping tools** (/collect "Overlap" mode): `<day>/scene_<nnn>_shot_<k>/` with `color.png`, `depth_mm.png`, `intrinsics.json`, `shot.json` (tools on the card + robot joints + crop; the card is NOT a label), `prelabels.json` (the model's guesses, "prelabel - not ground truth") | `/collect` → Overlap | `labelling/make_overlap_pack.py` |
| `tool_profiles_usb.json` | step 0 of /collect: each tool measured alone (outline, size, contrast) | `/collect` | `/collect` |
| `old_eyes/` | Eyes camera pictures, Dec 2, used for v1 and for the Phase B overlap results (`raw/20261202/`, 804 files, 14.8 MB; `labelling/20261202/` = their labels) | the old robot-mode /collect | nothing in the app |
| `app/` | run-time files of the app: `thresholds.json` (the page's sliders), `looks_*.txt` (logs), and later the camera → robot calibration | the app | the app |
| `reports/` | output of the tools: `batch_*` runs (pictures + counts.csv + analysis.md), `pose_study/` (step 2 report), `speed_480_vs_640.md`, `ui_screens_step1/` | `or_dashboard/tools/*` | you |

Never edit or delete files in `raw_usb/` or `old_eyes/` by hand: they are the training data. To make room, move them to the
Drive backup first.
