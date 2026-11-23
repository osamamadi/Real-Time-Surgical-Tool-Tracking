"""SAM 3 masks -> YOLO-seg dataset (after your review), with a train/val split.

    python to_yolo.py out\\20261124                    pictures whose overlay you KEPT in out/.../overlays
    python to_yolo.py out\\20261124 --all              no review (e.g. a first try on Colab)
    options: --dest DIR (default vision/dataset/yolo)   --val 0.2   --seed 0   --images-root DIR

YOLO-seg line per object:  <class> x1 y1 x2 y2 ...   (polygon, normalised 0..1). Class = tools.json type - 1.
Writes <dest>/images/{train,val}, <dest>/labels/{train,val}, <dest>/data.yaml.
"""
import argparse
import os
import random
import shutil
import sys

from common import DATASET_DIR, TOOLS, YOLO_NAMES, load_json


def yolo_lines(label):
    W, H = label["width"], label["height"]
    lines = []
    for d in label["detections"]:
        if d["tool"] not in TOOLS:
            continue
        for poly in d["polygons"]:
            if len(poly) < 3:
                continue
            xy = " ".join("%.6f %.6f" % (min(max(x / W, 0), 1), min(max(y / H, 0), 1)) for x, y in poly)
            lines.append("%d %s" % (TOOLS[d["tool"]]["yolo"], xy))
    return lines


def find_image(label, images_root):
    if os.path.exists(label["image"]):
        return label["image"]
    if images_root:
        p = os.path.join(images_root, label["image_rel"])
        if os.path.exists(p):
            return p
    return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("sam_out")
    ap.add_argument("--dest", default=os.path.join(DATASET_DIR, "yolo"))
    ap.add_argument("--val", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--all", action="store_true", help="skip the review (use every picture)")
    ap.add_argument("--images-root", default=None, help="where the pictures are, if moved (Colab)")
    a = ap.parse_args(argv)

    lab_dir, ov_dir = os.path.join(a.sam_out, "labels"), os.path.join(a.sam_out, "overlays")
    names = sorted(n[:-5] for n in os.listdir(lab_dir) if n.endswith(".json"))
    kept = [n for n in names if a.all or os.path.exists(os.path.join(ov_dir, n + "_overlay.jpg"))]
    print("%d labelled, %d kept after review%s" % (len(names), len(kept), " (--all)" if a.all else ""))
    random.Random(a.seed).shuffle(kept)
    n_val = max(1, int(round(len(kept) * a.val))) if len(kept) > 1 else 0
    split = {n: ("val" if i < n_val else "train") for i, n in enumerate(kept)}

    for s in ("train", "val"):
        os.makedirs(os.path.join(a.dest, "images", s), exist_ok=True)
        os.makedirs(os.path.join(a.dest, "labels", s), exist_ok=True)
    counts, missing = {"train": 0, "val": 0}, 0
    for n, s in split.items():
        label = load_json(os.path.join(lab_dir, n + ".json"))
        img = find_image(label, a.images_root)
        if img is None:
            missing += 1
            continue
        ext = os.path.splitext(img)[1].lower()
        shutil.copyfile(img, os.path.join(a.dest, "images", s, n + ext))
        with open(os.path.join(a.dest, "labels", s, n + ".txt"), "w") as f:   # empty file = no tools: valid
            f.write("\n".join(yolo_lines(label)) + ("\n" if label["detections"] else ""))
        counts[s] += 1
    dest = os.path.abspath(a.dest).replace("\\", "/")
    with open(os.path.join(a.dest, "data.yaml"), "w") as f:
        f.write("path: %s\ntrain: images/train\nval: images/val\nnames:\n" % dest)
        for i, nm in enumerate(YOLO_NAMES):
            f.write("  %d: %s\n" % (i, nm))
    print("train %d, val %d%s -> %s" % (counts["train"], counts["val"],
                                        ", %d pictures not found" % missing if missing else "", a.dest))
    return 0


if __name__ == "__main__":
    sys.exit(main())
