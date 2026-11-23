"""Train the fast live model (YOLO26n-seg) on the SAM 3 labels, and measure its speed on this CPU.

    python yolo_train.py train --data dataset\\yolo\\data.yaml --epochs 100          (CPU: slow; Colab: --device 0)
    python yolo_train.py bench --weights runs\\segment\\train\\weights\\best.pt --images dataset\\yolo\\images\\val
    python yolo_train.py bench                                  pretrained yolo26n-seg.pt (speed only)
"""
import argparse
import os
import sys
import time

import numpy as np

from common import HERE, list_images

BASE = "yolo26n-seg.pt"


def train(a):
    from ultralytics import YOLO
    model = YOLO(a.weights or BASE)
    r = model.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=a.device,
                    project=os.path.join(HERE, "runs", "segment"), name="train", exist_ok=False,
                    workers=0 if a.device == "cpu" else 4, patience=30, plots=True)
    print("best weights: %s" % os.path.join(str(r.save_dir), "weights", "best.pt"))
    return 0


def bench(a):
    from ultralytics import YOLO
    import torch
    torch.set_num_threads(os.cpu_count() or 4)
    model = YOLO(a.weights or BASE)
    files = list_images(a.images) if a.images else []
    frames = files or [np.random.randint(0, 255, (480, 853, 3), np.uint8)]
    for _ in range(3):                                          # warm-up
        model.predict(frames[0], imgsz=a.imgsz, device=a.device, verbose=False)
    ms = []
    for i in range(a.n):
        t = time.perf_counter()
        model.predict(frames[i % len(frames)], imgsz=a.imgsz, device=a.device, verbose=False)
        ms.append(1000 * (time.perf_counter() - t))
    print("%s on %s, imgsz %d: %.0f ms per picture (median of %d, min %.0f, max %.0f) -> %.1f fps"
          % (os.path.basename(a.weights or BASE), a.device, a.imgsz, np.median(ms), len(ms), min(ms), max(ms),
             1000 / np.median(ms)))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["train", "bench"])
    ap.add_argument("--data")
    ap.add_argument("--weights", default=None)
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--images", default=None)
    ap.add_argument("-n", type=int, default=30)
    a = ap.parse_args(argv)
    return train(a) if a.cmd == "train" else bench(a)


if __name__ == "__main__":
    sys.exit(main())
