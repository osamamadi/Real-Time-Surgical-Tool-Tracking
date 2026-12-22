"""Compare models (v2 vs the new one) on (a) the overlap TEST scenes and (b) the old held-out set of data/raw_usb.

    .venv\\Scripts\\python -m or_dashboard.tools.eval_overlap --models v2/surgical_v2_best.pt v3/surgical_v3_best.pt ^
        --overlap-yolo data/overlap_yolo --shots data/collect_overlap/20261221

Both sets are scored with the page's own detector (YoloDetector: training crop, conf 0.35, same-class de-dup), on the FULL frames.
  (a) overlap test scenes (split.json of labelling/overlap_to_yolo.py, labelled by hand): truth = the labelled polygons.
      found % = tools matched with the same class and mask IoU >= 0.5 / labelled tools; also the count-only found % and
      the exact-count rate. Groups: 2 / 3-4 / 5-6 tools.
  (b) the old held-out set = the 15 TEST scenes x 3 shots (45 frames) of data/raw_usb/20261214, never trained on. Truth = the card
      (counts only, as in analyze_batch). Groups = the scene category (clutter / on_top / stacked / ...).
"exact" = all 6 counts equal the truth. found % (count) = sum(min(found, truth)) / sum(truth).
Writes data/reports/eval_overlap_<time>/report.md + report.json. Read only on every dataset.
"""
import argparse
import collections
import datetime
import json
import os
import sys

import numpy as np

from .. import paths
from ..detector import CLASSES

HEADLINE = ("clutter", "on_top", "stacked")
IOU_MIN = 0.5


# ------------------------------------------------------------------------------------------------ pure scoring
def mask_iou(a, b):
    inter = np.logical_and(a, b).sum()
    union = np.logical_or(a, b).sum()
    return float(inter) / float(union) if union else 0.0


def match_masks(truth, found, iou_min=IOU_MIN):
    """truth, found = [(class, bool mask)]. Greedy one-to-one matching, best IoU first, same class only -> number matched per class."""
    pairs = []
    for i, (tc, tm) in enumerate(truth):
        for j, (fc, fm) in enumerate(found):
            if tc == fc:
                v = mask_iou(tm, fm)
                if v >= iou_min:
                    pairs.append((v, i, j))
    used_t, used_f, n = set(), set(), collections.Counter()
    for v, i, j in sorted(pairs, reverse=True):
        if i in used_t or j in used_f:
            continue
        used_t.add(i)
        used_f.add(j)
        n[truth[i][0]] += 1
    return n


def count_row(truth_n, found_n, matched_n=None):
    """One frame -> {"truth", "found", "matched", "exact"} (dicts per class)."""
    return {"truth": {c: truth_n.get(c, 0) for c in CLASSES}, "found": {c: found_n.get(c, 0) for c in CLASSES},
            "matched": None if matched_n is None else {c: matched_n.get(c, 0) for c in CLASSES},
            "exact": all(truth_n.get(c, 0) == found_n.get(c, 0) for c in CLASSES)}


def summarize(rows):
    """rows of count_row -> {"frames", "exact_pct", "found_count_pct", "found_iou_pct" (None without masks), "extra"}."""
    n = len(rows)
    if not n:
        return {"frames": 0, "exact_pct": None, "found_count_pct": None, "found_iou_pct": None, "extra": 0}
    truth = sum(sum(r["truth"].values()) for r in rows)
    found_c = sum(min(r["found"][c], r["truth"][c]) for r in rows for c in CLASSES)
    extra = sum(max(r["found"][c] - r["truth"][c], 0) for r in rows for c in CLASSES)
    iou = None
    if all(r["matched"] is not None for r in rows):
        iou = 100.0 * sum(sum(r["matched"].values()) for r in rows) / truth if truth else None
    return {"frames": n, "exact_pct": 100.0 * sum(r["exact"] for r in rows) / n,
            "found_count_pct": 100.0 * found_c / truth if truth else None, "found_iou_pct": iou, "extra": extra}


def by_group(rows, groups):
    """rows[i] belongs to group groups[i] -> {group: summary} (only groups with frames)."""
    out = collections.defaultdict(list)
    for r, g in zip(rows, groups):
        out[g].append(r)
    return {g: summarize(v) for g, v in out.items()}


def size_group(n):
    return "2 tools" if n <= 2 else "3-4 tools" if n <= 4 else "5-6 tools"


def pct(v):
    return "-" if v is None else "%.0f%%" % v


# ------------------------------------------------------------------------------------------------ the two sets
def label_masks(label_file, rect, full_shape):
    """A YOLO-seg label file of a CROPPED picture -> [(class name, bool mask in FULL-frame pixels)]."""
    import cv2
    x0, y0, x1, y1 = rect
    w, h = x1 - x0, y1 - y0
    out = []
    with open(label_file, "r", encoding="utf-8") as f:
        for line in f:
            v = line.split()
            if len(v) < 7:
                continue
            p = (np.array(v[1:], np.float64).reshape(-1, 2) * [w, h] + [x0, y0]).round().astype(np.int32)
            m = np.zeros(full_shape[:2], np.uint8)
            cv2.fillPoly(m, [p], 1)
            out.append((CLASSES[int(v[0])], m.astype(bool)))
    return out


def overlap_set(det, overlap_yolo, shots_dir, split="test"):
    """(a) -> (rows, groups, names) for every picture of overlap_yolo/images/<split>."""
    import cv2
    rows, groups, names = [], [], []
    img_dir = os.path.join(overlap_yolo, "images", split)
    for fn in sorted(os.listdir(img_dir)):
        key = os.path.splitext(fn)[0]
        with open(os.path.join(shots_dir, key, "shot.json"), "r", encoding="utf-8") as f:
            meta = json.load(f)
        rect = meta["crop"]["rect_x0_y0_x1_y1"]
        full = cv2.imread(os.path.join(shots_dir, key, "color.png"), cv2.IMREAD_COLOR)
        truth = label_masks(os.path.join(overlap_yolo, "labels", split, key + ".txt"), rect, full.shape)
        dets = det.detect(full)
        found = [(d.class_name, d.mask) for d in dets]
        rows.append(count_row(collections.Counter(c for c, _ in truth), collections.Counter(c for c, _ in found),
                              match_masks(truth, found)))
        groups.append(size_group(len(truth)))
        names.append(key)
    return rows, groups, names


def old_heldout(det, root=None):
    """(b) -> (rows, groups, names): the TEST scenes of raw_usb, truth = the card counts."""
    import cv2
    from .analyze_batch import SCENE, TEST
    from .batch_detect import frames, truth_counts
    root = root or paths.RAW_USB
    rows, groups, names = [], [], []
    for d in frames(root, TEST):
        tr = truth_counts(d)
        m = SCENE.search(os.path.relpath(d, root).replace(os.sep, "/"))
        if tr is None or not m:
            continue
        dets = det.detect(cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR))
        rows.append(count_row(tr, collections.Counter(x.class_name for x in dets)))
        groups.append(m.group(2))
        names.append(os.path.relpath(d, root).replace(os.sep, "/"))
    return rows, groups, names


# ------------------------------------------------------------------------------------------------ report
def table(res_by_model, group_order, with_iou):
    heads = ["frames", "exact count", "found % (count)"] + (["found % (IoU>=0.5)"] if with_iou else []) + ["extra"]
    md = ["| group | model | " + " | ".join(heads) + " |", "|---|---|" + "---|" * len(heads)]
    for g in group_order:
        for model, (total, groups) in res_by_model.items():
            s = total if g == "ALL" else groups.get(g)
            if not s or not s["frames"]:
                continue
            cells = [str(s["frames"]), pct(s["exact_pct"]), pct(s["found_count_pct"])] + ([pct(s["found_iou_pct"])] if with_iou else []) + [str(s["extra"])]
            md.append("| %s | %s | %s |" % (g, model, " | ".join(cells)))
    return md


def evaluate(models, overlap_yolo, shots_dir, raw_root=None, conf=0.35, say=print):
    from ..detector import YoloDetector
    out = {"overlap": {}, "old": {}}
    order_a, order_b = ["ALL", "2 tools", "3-4 tools", "5-6 tools"], ["ALL"]
    for w in models:
        path = w if os.path.isfile(w) else os.path.join(paths.MODELS_DIR, w)
        det = YoloDetector(path, conf=conf, bench_frames=0, say=say)
        label = w
        if overlap_yolo:
            rows, groups, _ = overlap_set(det, overlap_yolo, shots_dir)
            out["overlap"][label] = (summarize(rows), by_group(rows, groups))
        rows, groups, _ = old_heldout(det, raw_root)
        out["old"][label] = (summarize(rows), by_group(rows, groups))
        say("%s: done" % label)
    cats = sorted({g for _, gs in out["old"].values() for g in gs}, key=lambda g: (g not in HEADLINE, g))
    md = ["# Eval: %s" % ", ".join(models), "", "conf %.2f, page detector (crop + de-dup), full frames. exact = all 6 counts equal the truth." % conf, ""]
    if overlap_yolo:
        md += ["## (a) Overlap TEST scenes (never trained on; truth = hand labels)", ""] + table(out["overlap"], order_a, True) + [""]
    md += ["## (b) Old held-out set: the 15 TEST scenes x 3 shots of data/raw_usb (truth = the card)", "",
           "clutter / on_top / stacked first.", ""] + table(out["old"], order_b + cats, False) + [""]
    return out, "\n".join(md)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.tools.eval_overlap", description=__doc__.splitlines()[0])
    ap.add_argument("--models", nargs="+", required=True, help="weights (a path, or relative to models/), e.g. v2/surgical_v2_best.pt")
    ap.add_argument("--overlap-yolo", default=None, help="output folder of labelling/overlap_to_yolo.py (omit to run only (b))")
    ap.add_argument("--shots", default=os.path.join(paths.COLLECT_OVERLAP, "20261221"), help="data/collect_overlap/<day> (full frames)")
    ap.add_argument("--raw", default=paths.RAW_USB)
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    res, md = evaluate(a.models, a.overlap_yolo, a.shots, a.raw, a.conf)
    out = a.out or os.path.join(paths.REPORTS, "eval_overlap_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as f:
        f.write(md + "\n")
    with open(os.path.join(out, "report.json"), "w", encoding="utf-8") as f:
        json.dump({k: {m: {"all": v[0], "groups": v[1]} for m, v in d.items()} for k, d in res.items()}, f, indent=1)
    print(md)
    print("-> %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
