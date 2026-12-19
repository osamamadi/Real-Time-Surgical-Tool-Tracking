"""Run the detector on EVERY saved USB frame (tray_brain/vision/dataset/raw_usb) and save, per frame, a picture with the
masks + labels and one CSV row with the count of each tool. Read only on the dataset: nothing there is written or moved.

    tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard.batch_detect
    tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard.batch_detect --weights surgical_v1_best.pt --limit 30
    tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard.batch_detect --split test,val --imgsz 480

Uses the same YoloDetector as the control page (same crop, same conf 0.35, same de-dup), so what you see here is what
the page sees. Output (default): or_dashboard/data/batch_<weights>_<time>/  pictures/*.jpg + counts.csv

The CSV also has the card's truth (the tools the card asked for, from shot.json) and `match` = every count equals the
truth. WARNING: these frames are the ones the model was trained / validated on, so the match rate is optimistic; it
checks the wiring (crop, mapping, names), not how well the model works on new pictures.
"""
import argparse
import csv
import datetime
import glob
import json
import os
import sys
import time

from . import DATA, REPO                          # noqa: F401  (importing the package puts tray_brain on the path)
from .detector import CLASSES, ClassNamesError, YoloDetector

RAW_USB = os.path.join(REPO, "tray_brain", "vision", "dataset", "raw_usb")
COLORS = [(255, 170, 90), (139, 210, 63), (58, 162, 255), (217, 122, 255), (255, 160, 201), (77, 225, 255)]   # BGR


def frames(root, scenes=None):
    """Every saved shot folder with a color.png, sorted; scenes = a set of scene numbers to keep (None = all)."""
    import re
    out = sorted(os.path.dirname(p) for p in glob.glob(os.path.join(root, "**", "color.png"), recursive=True))
    if scenes is not None:
        num = re.compile(r"scene_(\d+)_")
        out = [d for d in out if num.search(d.replace(os.sep, "/")) and int(num.search(d.replace(os.sep, "/")).group(1)) in scenes]
    return out


def truth_counts(shot_dir):
    """{tool: count} from the card in shot.json, or None when the shot has no card truth."""
    try:
        with open(os.path.join(shot_dir, "shot.json"), "r", encoding="utf-8") as f:
            tr = json.load(f).get("truth")
    except (OSError, ValueError):
        return None
    if not isinstance(tr, dict):
        return None
    n = {c: 0 for c in CLASSES}
    for t in tr.get("on_tray") or []:
        n[t["tool"]] = n.get(t["tool"], 0) + 1
    return n


def draw(bgr, dets, crop):
    """A copy of the full picture with the crop box, each mask (tinted + outline) and its label."""
    import cv2
    import numpy as np
    out = bgr.copy()
    if crop:
        cv2.rectangle(out, tuple(crop[:2]), (crop[2] - 1, crop[3] - 1), (200, 200, 200), 1)
    tint = out.copy()
    for d in dets:
        tint[d.mask] = COLORS[d.class_id % len(COLORS)]
    out = cv2.addWeighted(tint, 0.35, out, 0.65, 0)
    for d in dets:
        col = COLORS[d.class_id % len(COLORS)]
        if len(d.polygon) > 2:
            cv2.polylines(out, [np.array(d.polygon, np.int32)], True, col, 2)
        x, y = int(d.box[0]), max(14, int(d.box[1]) - 5)
        label = "%s %.2f" % (d.class_name, d.score)
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return out


def run(detector, root, out_dir, limit=None, say=print, scenes=None):
    import cv2
    shots = frames(root, scenes)[:limit] if limit else frames(root, scenes)
    pics = os.path.join(out_dir, "pictures")
    os.makedirs(pics, exist_ok=True)
    rows, matched, judged = [], 0, 0
    with open(os.path.join(out_dir, "counts.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame", "picture"] + list(CLASSES) + ["total", "model_ms"] + ["truth_" + c for c in CLASSES] + ["match"])
        for i, d in enumerate(shots):
            bgr = cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR)
            rel = os.path.relpath(d, root).replace(os.sep, "/")
            if bgr is None:
                say("  cannot read %s - skipped" % rel)
                continue
            t0 = time.perf_counter()
            dets = detector.detect(bgr)
            ms = (time.perf_counter() - t0) * 1000.0
            n = {c: 0 for c in CLASSES}
            for x in dets:
                n[x.class_name] = n.get(x.class_name, 0) + 1
            name = rel.replace("/", "__") + ".jpg"
            cv2.imwrite(os.path.join(pics, name), draw(bgr, dets, detector.crop), [cv2.IMWRITE_JPEG_QUALITY, 88])
            tr = truth_counts(d)
            match = ""
            if tr is not None:
                judged += 1
                ok = all(n.get(c, 0) == tr.get(c, 0) for c in CLASSES)
                matched += ok
                match = "yes" if ok else "no"
            row = [rel, "pictures/" + name] + [n[c] for c in CLASSES] + [len(dets), round(ms)] + \
                  ([tr[c] for c in CLASSES] if tr else [""] * len(CLASSES)) + [match]
            w.writerow(row)
            rows.append(row)
            if (i + 1) % 25 == 0 or i + 1 == len(shots):
                say("  %d / %d frames" % (i + 1, len(shots)))
    return {"frames": len(rows), "judged": judged, "matched": matched, "out": out_dir}


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.batch_detect", description=__doc__.splitlines()[0])
    ap.add_argument("--weights", default=None, help="default: the dashboard default (surgical_v2_best.pt)")
    ap.add_argument("--root", default=RAW_USB, help="saved frames (read only; default tray_brain/vision/dataset/raw_usb)")
    ap.add_argument("--out", default=None, help="output folder (default or_dashboard/data/batch_<weights>_<time>)")
    ap.add_argument("--limit", type=int, default=None, help="only the first N frames")
    ap.add_argument("--imgsz", type=int, default=640, help="model input size (default 640, what the page uses)")
    ap.add_argument("--split", default=None, help="only these Roboflow groups, e.g. test,val (see analyze_batch.py)")
    ap.add_argument("--conf", type=float, default=0.35, help="model confidence (default 0.35 = the page's default threshold)")
    a = ap.parse_args(argv)
    scenes = None
    if a.split:
        from .analyze_batch import TEST, VAL
        groups = {"test": TEST, "val": VAL}
        try:
            scenes = set().union(*(groups[g.strip().lower()] for g in a.split.split(",")))
        except KeyError:
            sys.exit("--split takes test, val or test,val")
    from vision_agent.model import DEFAULT_WEIGHTS
    weights = a.weights or DEFAULT_WEIGHTS
    try:
        det = YoloDetector(weights, conf=a.conf, bench_frames=20, imgsz=a.imgsz)
    except ClassNamesError as e:
        sys.exit("REFUSED: %s" % e)
    out = a.out or os.path.join(DATA, "batch_%s%s%s_%s" % (os.path.splitext(det.name)[0], "_" + a.split.replace(",", "+") if a.split else "",
                                                          "_%d" % a.imgsz if a.imgsz != 640 else "",
                                                          datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
    if os.path.abspath(out).startswith(os.path.abspath(a.root)):
        sys.exit("The output folder must be outside the dataset folder.")
    print("weights %s, imgsz %d, conf %.2f, crop %s, frames from %s%s" % (det.name, a.imgsz, a.conf, list(det.crop) if det.crop else "none",
                                                                    a.root, " (%s scenes)" % a.split if a.split else ""))
    print("model time: %.0f ms (average of 20 frames, one saved picture)" % det.bench_ms)
    r = run(det, a.root, out, a.limit, scenes=scenes)
    print("done: %d frames -> %s" % (r["frames"], r["out"]))
    if r["judged"]:
        print("counts equal the card truth on %d of %d frames (%.0f%%) - training pictures, so optimistic" % (
            r["matched"], r["judged"], 100.0 * r["matched"] / r["judged"]))


if __name__ == "__main__":
    main()
