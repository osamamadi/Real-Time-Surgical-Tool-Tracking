# v1 - first weights (OnRobot Eyes camera, 3 classes)

- **Date:** weights from early December 2026 (in the repo since 2026-12-09).
- **Model:** YOLO segmentation; classes `stick`, `scissors`, `round box` (`dataset.zip/data.yaml`: nc 3).
- **Data:** pictures from the robot's **OnRobot Eyes** camera, collected on 2026-12-02 (now `data/old_eyes/`), labelled with the
  SAM 3 chain (pre-labels + human review) and exported with `training/to_yolo.py`.
  - Split by scene: train 56 / val 9 / test 16 pictures (`splits_list.txt`).
  - `dataset.zip` = the YOLO dataset that was uploaded to Colab.
- **Training:** `training/colab_train_yolo.ipynb` (Colab) or `training/yolo_train.py`.

## Key numbers (test set, 16 pictures; `v1_test_eval/per_class_metrics.csv`)

| class | mask P | mask R | mask mAP50 | mask mAP50-95 |
|---|---|---|---|---|
| stick | 0.98 | 0.92 | 0.98 | 0.61 |
| scissors | 0.98 | 1.00 | 1.00 | 0.72 |
| round box | 0.98 | 1.00 | 1.00 | 0.91 |
| **all** | **0.98** | **0.97** | **0.99** | **0.75** |

These are on the Eyes camera's view. On the USB RealSense view it misses a lot and calls the red RACK labels "round box", which
is why the app marks it **TEMPORARY**.

## Files

- `surgical_v1_best.pt`: the weights (git-ignored).
- `surgical_v3_stick.pt`: an Eyes-era test model that knows only `stick` (git-ignored).
- `infer_robot.py`: the original inference script (`predict_clean`: imgsz 640, conf 0.35, same-class mask-IoU de-dup 0.5).
  The app's `or_dashboard/detector.py` uses the same function, unchanged.
- `test_images/`, `v1_test_predictions/`, `v1_test_eval/`: the 16 test pictures, the model's predictions on them, and the
  curves / confusion matrix.
- `training/`: how v1 was made (to_yolo.py, yolo_train.py, colab_train_yolo.ipynb). Kept as a record: `to_yolo.py` imports
  `common.py` / `label_common.py` of the old labelling chain, which is in the backup folder (`tray_brain/vision/`).
