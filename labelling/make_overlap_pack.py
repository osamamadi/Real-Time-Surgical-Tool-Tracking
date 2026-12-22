"""Overlap pictures (/collect "Overlap" mode) -> the same CVAT pack format as make_usb_pack.py, with the model's guesses loaded as polygons.

    .venv\\Scripts\\python labelling/make_overlap_pack.py                -> ~/Desktop/overlap_pack_<day>.zip   (newest day in data/collect_overlap)
    .venv\\Scripts\\python labelling/make_overlap_pack.py --day 20261222
    .venv\\Scripts\\python labelling/make_overlap_pack.py --people osama qasem   -> overlap_pack_osama.zip + overlap_pack_qasem.zip

The pack (same as the USB packs): images/ = every shot cut to the training crop (the picture the model is trained on),
cvat_labels.json = the 6 classes, README_FOR_ANNOTATOR.md. New: prelabels_coco.zip = the PRE-LABELS (prelabels.json of each shot)
as COCO 1.0 polygons, ready for CVAT "Upload annotations" -> they arrive as ordinary, editable polygons.
The pre-labels are the model's guesses, never ground truth. The scene card (which tools were put on the table) is not used.
"""
import argparse
import io
import json
import os
import sys
import zipfile

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))                    # the repo folder: or_dashboard.paths says where the data is

from or_dashboard import paths                                # noqa: E402

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")      # COCO category id = index + 1
COLORS = {"stick": "#ff9f28", "scissors": "#f04646", "round box": "#3cc83c", "scissors_large": "#ff7a1e",
          "scissors_small": "#c83cc8", "tweezers": "#28dcdc"}              # same as make_usb_pack.py
ROOT = paths.COLLECT_OVERLAP
DESKTOP = os.path.join(os.path.expanduser("~"), "Desktop")

DOC = os.path.join(os.path.dirname(HERE), "docs", "LABELLING_OVERLAP.md")        # the annotator README = this file (one source)
README_FALLBACK = "Annotation task - overlapping tools. Rules: see docs/LABELLING_OVERLAP.md in the repo.\n"


def shots_of(day_dir):
    """[(name, shot.json, prelabels.json or None)] of every shot folder, in order."""
    out = []
    for d in sorted(x for x in os.listdir(day_dir) if x.startswith("scene_") and os.path.isfile(os.path.join(day_dir, x, "shot.json"))):
        with open(os.path.join(day_dir, d, "shot.json"), "r", encoding="utf-8") as f:
            meta = json.load(f)
        pre = None
        pf = os.path.join(day_dir, d, "prelabels.json")
        if os.path.isfile(pf):
            with open(pf, "r", encoding="utf-8") as f:
                pre = json.load(f)
        out.append((d, meta, pre))
    return out


def coco_annotations(pre, x0, y0, w, h, image_id, first_id):
    """The pre-labels of one shot as COCO polygon annotations in the CROPPED picture's pixels."""
    out = []
    for inst in (pre or {}).get("instances", []):
        pts = [(min(max(x - x0, 0), w), min(max(y - y0, 0), h)) for x, y in inst.get("polygon", [])]
        if len(pts) < 3 or inst.get("class") not in CLASSES:
            continue
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        area = 0.5 * abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts))))
        if area <= 0:
            continue
        out.append({"id": first_id + len(out), "image_id": image_id, "category_id": CLASSES.index(inst["class"]) + 1,
                    "segmentation": [[round(float(v), 1) for p in pts for v in p]], "area": round(area, 1), "iscrowd": 0,
                    "bbox": [min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)],
                    "attributes": {"score": inst.get("score"), "prelabel": "model guess - not ground truth"}})
    return out


def pack(day_dir, out=None, scenes=None):
    """Write the pack zip of one day folder -> (path of the zip, number of pictures). scenes: only these scene numbers."""
    shots = [s for s in shots_of(day_dir) if scenes is None or s[1]["scene"] in scenes]
    if not shots:
        raise ValueError("no shots in %s" % day_dir)
    day = os.path.basename(os.path.normpath(day_dir))
    out = out or os.path.join(DESKTOP, "overlap_pack_%s.zip" % day)
    images, annotations, size = [], [], None
    z = zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=1)
    with z:
        for name, meta, pre in shots:
            img = cv2.imread(os.path.join(day_dir, name, "color.png"))
            if img is None:
                raise OSError("cannot read %s/color.png" % name)
            rect = (meta.get("crop") or {}).get("rect_x0_y0_x1_y1") or [0, 0, img.shape[1], img.shape[0]]
            x0, y0, x1, y1 = [int(v) for v in rect]
            crop = img[y0:y1, x0:x1]
            h, w = crop.shape[:2]
            size = size or (w, h)
            z.writestr("overlap_pack/images/%s.png" % name, cv2.imencode(".png", crop)[1].tobytes())
            iid = len(images) + 1
            images.append({"id": iid, "file_name": "%s.png" % name, "width": w, "height": h})
            annotations += coco_annotations(pre, x0, y0, w, h, iid, len(annotations) + 1)
        coco = {"info": {"description": "PRE-LABELS of the v2 model - not ground truth. Crop offset: shot.json crop of each shot."},
                "licenses": [], "images": images, "annotations": annotations,
                "categories": [{"id": i + 1, "name": c, "supercategory": "tool"} for i, c in enumerate(CLASSES)]}
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zc:
            zc.writestr("annotations/instances_default.json", json.dumps(coco))
        z.writestr("overlap_pack/prelabels_coco.zip", buf.getvalue())
        z.writestr("overlap_pack/cvat_labels.json", json.dumps(
            [{"name": t, "color": col, "type": "polygon", "attributes": []} for t, col in COLORS.items()], indent=2))
        try:
            with open(DOC, "r", encoding="utf-8") as f:
                readme = f.read()
        except OSError:
            readme = README_FALLBACK
        z.writestr("overlap_pack/README_FOR_ANNOTATOR.md", readme)
    print("overlap pack: %d pictures, %d pre-label polygons -> %s" % (len(images), len(annotations), out))
    return out, len(images)


def split_scenes(day_dir, names, seed=20261221):
    """{name: sorted scene numbers}: scenes (never shots) shared evenly, every set size (2..6 tools) split evenly, fixed seed.
    All 3 shots of a scene stay with the same person."""
    import random
    size = {}
    for _name, meta, _pre in shots_of(day_dir):
        size[meta["scene"]] = len(meta["tools_on_card"])
    rng, out, turn = random.Random(seed), {n: [] for n in names}, 0
    for k in sorted(set(size.values())):
        ss = [n for n in sorted(size) if size[n] == k]
        rng.shuffle(ss)
        for n in ss:
            out[names[turn % len(names)]].append(n)
            turn += 1
    return {n: sorted(v) for n, v in out.items()}


def newest_day(root=ROOT):
    days = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)) and d.isdigit()) if os.path.isdir(root) else []
    if not days:
        raise SystemExit("no day folder in %s" % root)
    return days[-1]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--day", default=None)
    ap.add_argument("--people", nargs="+", default=None,
                    help="one pack per person, scenes split evenly (e.g. osama qasem) -> ~/Desktop/overlap_pack_<name>.zip")
    a = ap.parse_args(argv)
    day_dir = os.path.join(ROOT, a.day or newest_day())
    if a.people:
        for name, sc in split_scenes(day_dir, a.people).items():
            pack(day_dir, out=os.path.join(DESKTOP, "overlap_pack_%s.zip" % name), scenes=set(sc))
        return 0
    pack(day_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
