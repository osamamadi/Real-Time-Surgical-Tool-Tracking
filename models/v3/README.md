# v3 - v2 fine-tuned on the Overlap pictures (plan, not trained yet)

**Idea:** v2 is weak on clutter / stacked scenes and on tools lying across each other. 168 Overlap shots (56 scenes x 3, 2 to 6 tools,
`data/collect_overlap/20261221`) are labelled by hand in CVAT (`docs/LABELLING_OVERLAP.md`); v3 = v2 fine-tuned on the old v2 data + them.

## Where v2 was trained
On **Colab (T4 GPU)** with `train_yolo26_v2_6tools.ipynb` (a copy is in `Downloads` on the PC; the data and results are on Google Drive):
the data is in the shared Drive folder `for_osama` (`secondDataset.zip` USB, `dataset.zip` old Eyes, `surgical_v1_best.pt`), the results were
saved to `MyDrive/surgical_yolo_v2/<date_time>/` (`surgical_v2_best.pt`, `summary.md`, ...). v2 was fine-tuned from v1, 150 epochs,
imgsz 640, `degrees=180, fliplr=flipud=0.5, scale=0.3, translate=0.1`. Labels: filled outlines (no ring holes); pieces of one tool joined
into one instance. v2's data is NOT on this PC (only on Drive).

## Steps
1. **Label** (both of us): `labelling/make_overlap_pack.py --people osama qasem` made `overlap_pack_osama.zip` / `overlap_pack_qasem.zip`.
   Follow `docs/LABELLING_OVERLAP.md`, export each task as COCO 1.0.
2. **Convert on the PC** (joins pieces into one instance, splits by scene, ~85 % train / 15 % test):

       .venv\Scripts\python labelling/overlap_to_yolo.py --coco osama_export.zip qasem_export.zip --shots data/collect_overlap/20261221 --out data/overlap_yolo --zip

   Read `data/overlap_yolo/report.json` (pictures, tools per class, skipped polygons). Put `data/overlap_yolo.zip` in Drive:
   `MyDrive/overlap_data/overlap_yolo.zip` (or upload it when the notebook asks).
3. **Train on Colab:** upload `models/v3/train_yolo26_v3_overlap.ipynb` to Colab (File -> Upload notebook), Runtime -> T4 GPU -> Run all.
   Sign in to Drive when asked. It finds `surgical_v2_best.pt` in `MyDrive/surgical_yolo_v2/*/` (or asks you to upload it), downloads the
   old data by the same file IDs as the v2 notebook, and trains **two runs**: `A_default` and `B_mask2_nooverlap`
   (`mask_ratio=2, overlap_mask=False`). Settings are in cell 2 (`EPOCHS` 100, `LR0` 0.001, `IMGSZ` 640, `RUNS`).
   Results: `MyDrive/surgical_yolo_v3/<date_time>/` (`surgical_v3_<run>.pt`, `summary.md`, `split.json`).
4. **Judge on the PC:** download the `.pt` files into `models/v3/` and run

       .venv\Scripts\python -m or_dashboard.tools.eval_overlap --models v2/surgical_v2_best.pt v3/surgical_v3_A_default.pt v3/surgical_v3_B_mask2_nooverlap.pt --overlap-yolo data/overlap_yolo

   It prints found %, exact count and the groups for (a) the overlap TEST scenes and (b) the old held-out set (15 TEST scenes x 3 shots = 45
   frames of `data/raw_usb`): clutter / on_top / stacked first. Take v3 only if (b) does not get worse and (a) gets clearly better.
5. If good: put the weights + this README's numbers in `models/v3/`, then see `models/README.md` ("Adding v3"). The crop stays
   `39,31,604,387`, so `TRAIN_CROP` does not change.

## Rules that keep the numbers honest
* **Split by scene.** The 3 shots of a scene look almost the same; they are always together. The overlap test scenes (`split.json`) are never
  trained on and never used for validation. Training validates on the old USB val set, as v2 did (so `best.pt` is not picked on the overlap test).
* The old held-out set is the 15 TEST scenes of the 2026-12-14 data (`or_dashboard/tools/analyze_batch.py`), scored by the card's counts.
* Unlabelled pictures are skipped, never used as "empty" examples.
