"""Throwaway: load each model, class names/order, saved training settings, one warning-free prediction. Read only."""
import os
import sys
import warnings

REPO = sys.argv[1]
sys.path.insert(0, REPO)

import torch
import ultralytics

from or_dashboard.detector import EXPECTED_NAMES, YoloDetector

print("installed ultralytics", ultralytics.__version__, "torch", torch.__version__, "cuda", torch.cuda.is_available())
for w in ("v2/surgical_v2_best.pt", "v3/surgical_v3_overlap_winner.pt", "v3/surgical_v3_overlap_last.pt"):
    path = os.path.join(REPO, "models", w)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        ck = torch.load(path, map_location="cpu", weights_only=False)
        det = YoloDetector(path, bench_frames=0, say=print)
    a = ck.get("train_args") or {}
    print("\n==", w)
    print("  saved with ultralytics", ck.get("version"), "date", ck.get("date"), "epoch", ck.get("epoch"))
    print("  names", dict(det._d.names))
    print("  same names and order as v2:", {int(k): v for k, v in det._d.names.items()} == EXPECTED_NAMES)
    print("  train_args", {k: a.get(k) for k in ("model", "epochs", "patience", "imgsz", "batch", "lr0", "optimizer", "mask_ratio",
                                                  "overlap_mask", "degrees", "scale", "translate", "fliplr", "flipud", "mosaic",
                                                  "copy_paste", "close_mosaic", "freeze", "data", "name")})
    tm = ck.get("train_metrics") or {}
    print("  train_metrics", {k: round(float(v), 3) for k, v in tm.items() if "metrics" in k or "fitness" in k})
    print("  warnings on load:", sorted({str(c.message)[:200] for c in caught}) or "none")
