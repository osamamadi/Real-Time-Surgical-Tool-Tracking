# Labelling the USB-camera data

`make_usb_pack.py` turns a collection day in `data/raw_usb/<day>/` into what the annotators need. It only reads the data.

```
.venv\Scripts\python labelling/make_usb_pack.py backup                       -> ~/Desktop/collect_usb_<day>.zip  (the whole day + step-0 profiles)
.venv\Scripts\python labelling/make_usb_pack.py pack --names Osama Qassem   -> one CVAT pack per person (half and half, balanced by category)
.venv\Scripts\python labelling/make_usb_pack.py roboflow --names Osama Qassem -> the same halves as plain image folders for Roboflow
```

- **One picture per scene:** the middle shot, cut to the tray area (`data/raw_usb/crop.json`). The labels are made on exactly the
  picture the model is trained on.
- **`split_<day>.csv`:** who got which scene, and the crop offset that puts the labels back on the full 640×480 colour / depth
  pictures.
- **Next steps (outside this repo):** label in CVAT / Roboflow, export YOLO-seg, and train in Colab. The v2 notebook goes into `models/v2/`.

The old labelling chain for the Eyes-camera pictures (SAM 3 pre-labels, the review tool, the auto-accept gallery) is in the
backup folder `RTSTT_backup_20261219/tray_brain/vision/`. v1's training scripts are in `models/v1/training/`.
