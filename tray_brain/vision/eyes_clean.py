"""PREVIEW ONLY - NOT FOR TRAINING. Paint over Eyes' own drawing (mask the overlay pixels, inpaint with OpenCV).

It cannot bring back what the drawing covered: a thin stick under its outline is erased (run 43: stick 0.32 -> 0.26).
Training uses only the original + a TRUE clean picture (robot SNAP, or a drawing-free camera URL) as *_clean.jpg.

    .venv\\Scripts\\python eyes_clean.py <folder or picture> [...]      every look_*.jpg / shot_*.jpg below it
    options: --force (redo existing *_clean.jpg)   --debug (also save *_mask.png)

What Eyes draws (853 x 480 picture): the yellow search area with yellow corner dots and white corner numbers 1-4; per
found tool a pure-white outline, a white "#n" label, a red and a green axis line from its centre.
Mask = white THIN strokes (an opening keeps solid bright metal / gauze out), light-grey thin strokes only within 140 px
of a tool Eyes reported (from the saved Eyes items + the camera calibration), red / green / yellow / blue by colour
difference (measured on real Eyes pictures), grown by 2 px (anti-aliased edges, dark rim of the labels).
Inpaint: Telea, radius 3.
Writes <name>_inpaint.jpg next to the original (the original is never touched) and adds to the picture's .json:
    "inpaint_file", "inpaint_note": "preview only - not for training", "inpaint_mask_px".
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np


NEAR_PX = 140         # light-grey outline pixels count only this close to a tool Eyes reported (its outline)


def overlay_mask(bgr, centres=()):
    """uint8 mask (255 = Eyes' drawing). centres: picture px of the tools Eyes reported (their outlines are drawn
    in light grey / white around them). Colours measured on real Eyes pictures (run 43, 18 Nov)."""
    b, g, r = [bgr[..., i].astype(np.int16) for i in range(3)]
    hi = np.maximum(np.maximum(r, g), b)
    lo = np.minimum(np.minimum(r, g), b)
    grey = hi - lo <= 30

    def thin(m):
        m8 = m.astype(np.uint8) * 255
        solid = cv2.morphologyEx(m8, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))   # big bright areas stay
        return cv2.subtract(m8, solid)

    m = thin((lo >= 225) & grey)                                    # pure white: labels, corner numbers, outlines
    if len(centres):
        near = np.zeros(lo.shape, np.uint8)
        for u, v in centres:
            cv2.circle(near, (int(round(u)), int(round(v))), NEAR_PX, 255, -1)
        m |= cv2.bitwise_and(thin((lo >= 175) & grey), near)        # light-grey outlines, only around Eyes' tools
    red = (r >= 120) & (r - np.maximum(g, b) >= 90)                 # red axis       ~ (170, 35, 50)
    green = (g >= 70) & (g - np.maximum(r, b) >= 50)                # green axis/fill ~ (28, 111, 39)
    yellow = (g >= 150) & (g - b >= 45) & (r - b >= 30)             # yellow frame   ~ (161, 182, 126), dots
    blue = (b >= 150) & (b - np.maximum(r, g) >= 80)                # blue centre mark
    m |= (red | green | yellow | blue).astype(np.uint8) * 255
    return cv2.dilate(m, np.ones((5, 5), np.uint8))


def eyes_centres(meta):
    """Picture px of the tools Eyes reported (from the saved items + or_dashboard/data/camera_calib.json)."""
    items = meta.get("eyes") or []
    if isinstance(items, dict):
        items = items.get("items") or []
    H = _calib()
    if H is None:
        return []
    out = []
    for e in items:
        x, y = e["x"], e["y"]
        w = H[2][0] * x + H[2][1] * y + H[2][2]
        out.append(((H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w))
    return out


_H = []


def _calib():
    if not _H:
        p = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                         "or_dashboard", "data", "camera_calib.json")
        try:
            with open(p, "r", encoding="utf-8") as f:
                _H.append(json.load(f).get("H"))
        except (OSError, ValueError):
            _H.append(None)
    return _H[0]


def clean_one(path, force=False, debug=False, extra_centres=()):
    stem, ext = os.path.splitext(path)
    out = stem + "_inpaint.jpg"
    if os.path.exists(out) and not force:
        return out, None
    bgr = cv2.imread(path)
    if bgr is None:
        return None, "cannot read"
    js = stem + ".json"
    meta = {}
    if os.path.exists(js):
        try:
            with open(js, "r", encoding="utf-8") as f:
                meta = json.load(f)
        except (OSError, ValueError):
            meta = {}
    m = overlay_mask(bgr, eyes_centres(meta) + list(extra_centres))
    clean = cv2.inpaint(bgr, m, 3, cv2.INPAINT_TELEA)
    cv2.imwrite(out, clean, [cv2.IMWRITE_JPEG_QUALITY, 95])
    if debug:
        cv2.imwrite(stem + "_mask.png", m)
    js = stem + ".json"
    if os.path.exists(js):
        try:
            with open(js, "r", encoding="utf-8") as f:
                meta = json.load(f)
            meta.update(inpaint_file=os.path.basename(out), inpaint_note="preview only - not for training",
                        inpaint_mask_px=int((m > 0).sum()))
            with open(js + ".tmp", "w", encoding="utf-8") as f:
                json.dump(meta, f, indent=1 if "truth" in meta else None)
            os.replace(js + ".tmp", js)
        except (OSError, ValueError):
            pass
    return out, int((m > 0).sum())


def pictures(target):
    if os.path.isfile(target):
        return [target]
    out = []
    for root, _, files in os.walk(target):
        for f in files:
            if f.endswith(".jpg") and (f.startswith("look_") or f.startswith("shot_")) \
                    and not f.endswith(("_clean.jpg", "_inpaint.jpg")):
                out.append(os.path.join(root, f))
    return sorted(out)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("targets", nargs="+")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args(argv)
    n = done = 0
    for t in a.targets:
        for p in pictures(t):
            out, px = clean_one(p, a.force, a.debug)
            n += 1
            if px is not None:
                done += 1
    print("%d pictures, %d inpaint previews made now (preview only - not for training)" % (n, done))
    return 0


if __name__ == "__main__":
    sys.exit(main())
