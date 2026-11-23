"""Cut one clean exemplar crop per tool from a picture where that tool lies ALONE on the tray.

    python make_exemplars.py --tool scissors --image dataset\\raw\\20261124\\101500_001.jpg
            -> a window opens: drag a tight box around the tool, Enter (c = cancel)
    python make_exemplars.py --tool stick --image ... --box 480,220,800,410     no window
    python make_exemplars.py --tool "round box" --image ... --sam                 SAM 3 finds it (after approval)
    python make_exemplars.py --list

Writes vision/exemplars/<tool>.png and exemplars.json (source picture + box, so a crop can be re-cut).
"""
import argparse
import os
import sys

from PIL import Image

from common import EXEMPLAR_DIR, TOOLS, load_json, save_json

PAD = 6


def cut(image_path, box, tool, folder=EXEMPLAR_DIR):
    img = Image.open(image_path).convert("RGB")
    x0, y0, x1, y1 = [int(v) for v in box]
    x0, y0 = max(0, x0 - PAD), max(0, y0 - PAD)
    x1, y1 = min(img.width, x1 + PAD), min(img.height, y1 + PAD)
    if x1 - x0 < 10 or y1 - y0 < 10:
        raise ValueError("box too small: %s" % (box,))
    os.makedirs(folder, exist_ok=True)
    fname = tool.replace(" ", "_") + ".png"
    img.crop((x0, y0, x1, y1)).save(os.path.join(folder, fname))
    index = load_json(os.path.join(folder, "exemplars.json"), {}) or {}
    index[tool] = {"file": fname, "source": os.path.abspath(image_path), "box": [x0, y0, x1, y1]}
    save_json(os.path.join(folder, "exemplars.json"), index)
    return os.path.join(folder, fname)


def pick_box(image_path):
    import cv2
    img = cv2.imread(image_path)
    r = cv2.selectROI("drag a box around the tool, Enter = OK, c = cancel", img, showCrosshair=False)
    cv2.destroyAllWindows()
    x, y, w, h = [int(v) for v in r]
    return None if w == 0 or h == 0 else [x, y, x + w, y + h]


def sam_box(image_path, tool):
    from sam3_engine import detect, load_segmenter
    seg = load_segmenter()
    dets, _ = detect(seg, Image.open(image_path), None, modes=("text",))
    dets = [d for d in dets if d["tool"] == tool]
    if not dets:
        return None
    best = max(dets, key=lambda d: d["score"])
    print("SAM 3: %s %.2f at %s" % (tool, best["score"], best["box"]))
    return best["box"]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--tool", choices=sorted(TOOLS))
    ap.add_argument("--image")
    ap.add_argument("--box", help="x0,y0,x1,y1 in pixels")
    ap.add_argument("--sam", action="store_true")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args(argv)
    if a.list:
        index = load_json(os.path.join(EXEMPLAR_DIR, "exemplars.json"), {}) or {}
        for tool in TOOLS:
            print("%-10s %s" % (tool, index.get(tool, {}).get("file", "MISSING")))
        return 0
    if not a.tool or not a.image:
        ap.error("--tool and --image are needed")
    box = ([int(v) for v in a.box.split(",")] if a.box else sam_box(a.image, a.tool) if a.sam else pick_box(a.image))
    if not box:
        print("no box - nothing saved")
        return 1
    print("saved %s" % cut(a.image, box, a.tool))
    return 0


if __name__ == "__main__":
    sys.exit(main())
