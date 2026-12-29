"""Throwaway: sizes, name overlap and pixel-level leakage between the zip's splits and our two test sets. Read only."""
import collections
import glob
import os
import re
import sys

REPO = sys.argv[1]
sys.path.insert(0, REPO)

import cv2
import numpy as np

from or_dashboard import paths
from or_dashboard.detector import TRAIN_CROP
from or_dashboard.tools.analyze_batch import TEST
from or_dashboard.tools.batch_detect import frames

D = os.path.join(REPO, "data", "reports", "v3_check", "dataset")
CL = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")


def thumb(img):
    """Small zero-mean grey vector: two pictures of the same moment correlate ~1."""
    g = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (96, 60), interpolation=cv2.INTER_AREA).astype(np.float32)
    g -= g.mean()
    return (g / (np.linalg.norm(g) + 1e-9)).ravel()


def crop(img):
    x0, y0, x1, y1 = TRAIN_CROP
    return img[y0:y1, x0:x1] if img.shape[:2] == (480, 640) else img


split = {}
for s in ("train", "val", "test"):
    fs = sorted(glob.glob(os.path.join(D, "images", s, "*")))
    imgs = [cv2.imread(f) for f in fs]
    split[s] = (fs, imgs)
    sizes = collections.Counter("%dx%d" % (i.shape[1], i.shape[0]) for i in imgs)
    names = [os.path.basename(f) for f in fs]
    prefixes = collections.Counter(re.sub(r"\d+", "#", n) for n in names)
    n_cls = collections.Counter()
    missing = 0
    for f in fs:
        lab = os.path.join(D, "labels", s, os.path.splitext(os.path.basename(f))[0] + ".txt")
        if not os.path.isfile(lab):
            missing += 1
            continue
        for line in open(lab, encoding="utf-8"):
            if line.split():
                n_cls[CL[int(line.split()[0])]] += 1
    print(s, len(fs), dict(sizes), "no label file:", missing)
    print("   name patterns:", dict(prefixes))
    print("   instances:", dict(n_cls))

train_fs = split["train"][0] + split["val"][0]
T = np.stack([thumb(crop(i)) for i in split["train"][1] + split["val"][1]])


def nearest(vecs, names, label):
    sim = np.stack(vecs) @ T.T
    best = sim.max(1)
    j = sim.argmax(1)
    print("%s: max similarity to any train/val picture: highest %.4f, median %.4f, n>=0.99: %d, n>=0.97: %d"
          % (label, best.max(), np.median(best), (best >= 0.99).sum(), (best >= 0.97).sum()))
    for k in np.argsort(-best)[:4]:
        print("      %s  ~  %s  %.4f" % (names[k], os.path.relpath(train_fs[j[k]], D), best[k]))


nearest([thumb(crop(i)) for i in split["test"][1]], [os.path.basename(f) for f in split["test"][0]], "overlap test")

old, names = [], []
for d in frames(paths.RAW_USB, TEST):
    old.append(thumb(crop(cv2.imread(os.path.join(d, "color.png")))))
    names.append(os.path.relpath(d, paths.RAW_USB).replace(os.sep, "/"))
print("old held-out frames:", len(old))
nearest(old, names, "old held-out")

# scenes of the clean list vs the full list
for n in ("overlap_test.txt", "overlap_test_clean.txt"):
    ids = sorted({re.search(r"scene_(\d+)", l).group(1) for l in open(os.path.join(D, n)) if l.strip()})
    print(n, "scenes:", ids)
print("overlap collect days:", sorted(os.listdir(paths.COLLECT_OVERLAP)) if os.path.isdir(paths.COLLECT_OVERLAP) else None)
