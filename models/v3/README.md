# v3 - v2 fine-tuned with the Overlap pictures (default)

Trained by **Qasem** on **2026-12-23** (Colab), starting from v2.

- **Model:** YOLO26s-seg, `surgical_v3_overlap_winner.pt` (git-ignored). Classes, same order as v2: `0 stick, 1 scissors,
  2 round box, 3 scissors_large, 4 scissors_small, 5 tweezers`. `surgical_v3_overlap_last.pt` is the other file of the run.
- **Data:** `dataset_v3_merged.zip`: 229 train, 51 val, 36 test pictures, already cut to the v2 crop **39,31,604,387**.
- **Settings** (read from the weights file): 100 epochs, imgsz 640, batch 16, AdamW lr0 0.0005, `mask_ratio=4,
  overlap_mask=False, copy_paste=0.3, scale=0.5, degrees=180`.
- **Saved with ultralytics 8.4.254**; loads and runs on this repo's 8.4.216 without warnings.

## Numbers measured in this repo (2026-12-28)

"Flat" = threshold 0.35 for every tool. "Sliders" = the page's per-tool values saved on 2026-12-21 (stick 0.65, scissors 0.30,
round box 0.85, scissors_large 0.75, scissors_small 0.70, tweezers 0.45).

| | v2 flat | v3 flat | v2 sliders | v3 sliders |
|---|---|---|---|---|
| old held-out set: exact count of 45 frames | 39 | **42** | 36 | 36 |
| overlap clean, 15 pictures: tools found of 48 | 39 | **46** | 33 | **38** |
| overlap clean: pictures with exact count | 10 | **13** | 7 | **9** |
| overlap all, 21 pictures: tools found of 81 | 56 | **70** | 44 | **56** |
| overlap all: pictures with exact count | 10 | **14** | 7 | **9** |

CPU time per frame (this laptop, approximate, other work running): v2 135 ms, v3 131 ms.

The sliders hide many tools that v3 does find: use **Reset to 0.35** in the Thresholds panel.

## Known weaknesses

- **Crossed tweezers:** tweezers crossed by or lying against other tools are often missed (with the sliders: 4 of 14 test
  tweezers; v2 missed 5) or cut into thin pieces. A lower threshold does not bring them back. Alone or touching they are fine.
- **Small scissors under other tools:** 5 of 12 missed at 0.35 on the 21 overlap pictures.
- Not tried yet: `mask_ratio=2`, and more training pictures of crossed tweezers.

## How far to trust the numbers

- **Small bias:** the winner was chosen between `best.pt` and `last.pt` on the 15 clean overlap pictures, the same pictures it
  is scored on above.
- The 3 shots of a scene are almost the same: the clean set is really 5 scenes, the full overlap set 7. The old-set gain
  (39 -> 42) is one clutter scene.
- Three labels in the 21-picture set are incomplete (scenes 020 and 036, not in the clean set): one ring of scissors_large in
  `scene_020_shot_2`, part of a ring in `scene_036_shot_2`, one arm of the tweezers in `scene_036_shot_1`.
- Ultralytics `val` shows overlap box recall 0.96 (v2) against 0.86 (v3). It picks a separate threshold for each model (v2
  precision 0.74, v3 0.94). At equal thresholds from 0.05 to 0.50, v3 found more tools than v2.

Full tables and side-by-side pictures: `data/reports/v3_check/` (on the lab PC, not in git).

## Where the data came from

The overlap pictures (`data/collect_overlap/20261221`) were labelled by hand in CVAT (`docs/LABELLING_OVERLAP.md`) and
converted with `labelling/overlap_to_yolo.py`. `train_yolo26_v3_overlap.ipynb` in this folder is the notebook planned for the
training; the settings listed above are the ones stored in the weights and differ from its two runs. No test picture with
tools is in the train or val pictures (checked 2026-12-28).

## How to repeat the old-set check

    .venv\Scripts\python -m or_dashboard.tools.eval_overlap --models v2/surgical_v2_best.pt v3/surgical_v3_overlap_winner.pt
