# v2 - the 6 tools on the USB RealSense D415 (default)

> **TO DO (Osama):** download `for_osama/v2` from Google Drive into this folder: the Colab notebook, `data.yaml`, `summary.md`
> and the results / test pictures. Then add the training date, the data split and the numbers from `summary.md` below.

- **Model:** YOLO26s-seg, `surgical_v2_best.pt` (git-ignored). Classes: `0 stick, 1 scissors, 2 round box, 3 scissors_large,
  4 scissors_small, 5 tweezers`.
- **Data:** the USB-camera dataset of 2026-12-14 (`data/raw_usb/`, 156 scenes × 3 shots). Only shot 2 of each scene was labelled
  (CVAT / Roboflow, from `labelling/make_usb_pack.py`).
  - Split by scene in Roboflow: TEST 15 scenes, VAL 30, the rest TRAIN (the list is in `or_dashboard/tools/analyze_batch.py`).
- **Input:** 565x356 crops of the 640x480 colour picture, x0,y0,x1,y1 = **39,31,604,387** (`data/raw_usb/crop.json`). The app
  cuts the same crop (`TRAIN_CROP` in `or_dashboard/detector.py`) and puts the masks back in full-frame pixels.

## Numbers measured in this repo (2026-12-19, conf 0.35)

From `python -m or_dashboard.tools.batch_detect --split test,val` + `analyze_batch`; reports in `data/reports/`.

| | imgsz 640 (used) | imgsz 480 |
|---|---|---|
| exact count, TEST scenes | **87 %** (39 / 45) | 80 % |
| exact count, VAL scenes | 74 % (67 / 90) | 68 % |
| tools found, TEST + VAL | 93 % | 91 % |
| CPU time per frame (this laptop) | ~120 ms | ~83 ms |

- **Weak spots:** clutter and stacked scenes; a stick lying under or through other tools; scissors sometimes called
  scissors_small.
- **3D measurements** from the masks + depth are studied in `data/reports/pose_study/pose_study.md`.
