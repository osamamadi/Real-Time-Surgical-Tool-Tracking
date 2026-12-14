"""Pixel checks for /collect (needs numpy + OpenCV, imported only when used).

0. THE FRAME AND THE CROP. The Eyes picture still shows the yellow SEARCH FRAME (a quadrilateral with a yellow dot on
   each corner) and the white corner numbers 1-4, and nothing else. They are accepted. find_frame(jpeg) finds the 4 corner
   dots once (the first picture of a session); crop_rect(frame) = the rectangle just INSIDE the frame (CROP_MARGIN px
   inside the dots: 12 is the smallest margin with zero frame / corner-number pixels in the crop on 240 old pictures);
   crop(jpeg, rect) cuts it. The crop is the TRAINING picture and what a live YOLO must be fed (same rect, saved in
   dataset/raw/<day>/frame.json). Every later picture must show the frame at the same place (FRAME_TOL px), else the arm
   or the Eyes view changed and the crops would not match.

1. CLEAN GUARD  check(jpeg, rect, zones, items): is there ANY Eyes drawing on the picture? With rect, ONLY inside the
   crop (the frame and its numbers are outside it; the corner numbers 1-4 may reach a few px into the crop corners, so a
   round zone of ZONE_R px around each corner dot is ignored). Looked for from the pixels only:
       white outlines / "#n" labels   thin pure-white strokes (an opening removes solid bright areas such as metal)
       red axis line, green axis line saturated red / green strokes from a tool's centre
       yellow                         any yellow inside the crop (the search frame itself is outside it)
   TWO MODES, by the robot's answer for THAT look (items = number of ITEM lines):
       items == 0  (ERR LOCATE / WATCH no_object): Eyes found nothing, so it DREW nothing on any tool. Bright light and shiny
                   metal make thin white glare (real pictures of 2 Dec: 83-93 px, the same as a drawing's lower end), so
                   white / yellow are NOT judged. Only the red / green axis colours are (safety net).
       items > 0   the full strict check (white, red, green, yellow).
   All four numbers are always measured and saved; "mode" and "decided_by" say what was judged.
   Calibrated on the 240 old Eyes pictures (frame + numbers on all): inside the crop every one of the 97 without tool
   drawing is clean (0 px) and every one of the 143 with drawing is caught (white >= 257 px, green >= 56 px, red 0..236).
   Thresholds sit far below the drawn minimum and above 0: WHITE_MIN 60, AXIS_MIN 25, YELLOW_MIN 150.
   Fails closed: a picture that cannot be decoded is "not clean".

2. SAME SCENE  signature(jpegs) / same_picture(a, b): has anything on the tray moved since the last scene? Used when Eyes
   gives no item list. The camera sees the checkered tool texture shimmer (moire), so a raw pixel difference is 3-5 % even
   for an unmoved scene. The picture is averaged to 24 px tiles; a tile counts as changed when its mean moved by more than
   max(12, 6 x the shimmer of that tile among the scene's own shots) after removing a global brightness change.
   <= SAME_TILES changed tiles = the same scene. Measured on 90 same-scene and 850 rearranged pairs of old pictures
   (tools only partly visible to Eyes): 90 % of unmoved scenes are caught, 3.5 % of rearranged ones are wrongly called
   "same". It is only a warning (Save anyway / Discard), never a block.

    python -m or_dashboard.clean_guard check <picture.jpg> [...]       verdict + the numbers (frame found -> only inside the crop)
    python -m or_dashboard.clean_guard diff <sceneA_folder> <sceneB_folder>   same-scene number for two saved scenes
"""
import os
import sys

VERSION = 3
ZONE_R = 32             # px around each corner dot where the corner number may reach into the crop
CROP_MARGIN = 12        # px inside the frame's corner dots
FRAME_TOL = 6           # px: how far a corner may differ from the first picture's
WHITE_MIN = 60          # px of thin pure-white strokes (outline, #n)
AXIS_MIN = 25           # px of red / green axis colour
YELLOW_MIN = 150        # px of yellow search frame
TILE = 24
SAME_TILES = 5
SAME_FLOOR = 12.0
SAME_K = 6.0
ROLL_FLOOR = 6.0          # scenes with a rolling ball: a finer floor and fewer tiles (a 55 px low-contrast ball is small)
ROLL_TILES = 2
NAMES = {"white": "white outlines / #n labels", "red": "red axis lines", "green": "green axis lines",
         "yellow": "yellow search frame"}


def _libs():
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    return cv2, np


def available():
    """(True, "") when the checks can run; otherwise (False, what to do)."""
    if _libs() is None:
        return False, ("The clean check needs numpy and OpenCV: start with the vision environment "
                       "(tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard --source robot).")
    return True, ""


def _decode(jpeg, gray=False):
    cv2, np = _libs()
    if not jpeg:
        return None
    try:
        arr = np.frombuffer(jpeg, np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE if gray else cv2.IMREAD_COLOR)
    except (cv2.error, ValueError):
        return None


def signs(bgr, ignore=None):
    """{"white", "red", "green", "yellow"}: pixels of each Eyes-drawing sign in a BGR picture (not where ignore is True)."""
    cv2, np = _libs()
    b, g, r = [bgr[..., i].astype(np.int16) for i in range(3)]
    hi = np.maximum(np.maximum(r, g), b)
    lo = np.minimum(np.minimum(r, g), b)
    white8 = ((lo >= 225) & (hi - lo <= 30)).astype(np.uint8) * 255
    solid = cv2.morphologyEx(white8, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))     # big bright areas stay
    thin = cv2.subtract(white8, solid)
    if ignore is not None:
        thin[ignore] = 0
    n, _, st, _ = cv2.connectedComponentsWithStats(thin, connectivity=8)
    white = int(sum(st[i, cv2.CC_STAT_AREA] for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 8))
    red = (r >= 120) & (r - np.maximum(g, b) >= 90)
    green = (g >= 70) & (g - np.maximum(r, b) >= 50)
    yellow = (g >= 150) & (g - b >= 45) & (r - b >= 30)
    if ignore is not None:
        red, green, yellow = red & ~ignore, green & ~ignore, yellow & ~ignore
    return {"white": white, "red": int(red.sum()), "green": int(green.sum()), "yellow": int(yellow.sum())}


# ------------------------------------------------------------------------------------------------ frame + crop
def readable(jpeg):
    return _libs() is not None and _decode(jpeg) is not None


def find_frame(jpeg):
    """The yellow search frame from its 4 corner dots: {"corners": [[x, y] x4 = TL, TR, BR, BL], "image": [w, h]}, or
    None (fewer than 4 dots, or not a plausible quadrilateral). The thin yellow lines vanish in a 5 px opening, the dots stay."""
    if _libs() is None:
        return None
    cv2, np = _libs()
    bgr = _decode(jpeg)
    if bgr is None or bgr.ndim != 3:
        return None
    b, g, r = [bgr[..., i].astype(np.int16) for i in range(3)]
    m = ((g >= 150) & (g - b >= 45) & (r - b >= 30)).astype(np.uint8) * 255
    dots = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, _, st, cen = cv2.connectedComponentsWithStats(dots, connectivity=8)
    c = [(float(cen[i][0]), float(cen[i][1])) for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 12]
    if len(c) < 4:
        return None
    # the corners are the 4 extreme dots (a yellow object inside the frame, if any, is an extra dot and is ignored here;
    # check() then finds it inside the crop)
    tl, br = min(c, key=lambda q: q[0] + q[1]), max(c, key=lambda q: q[0] + q[1])
    tr, bl = max(c, key=lambda q: q[0] - q[1]), min(c, key=lambda q: q[0] - q[1])
    if len({tl, tr, br, bl}) != 4:
        return None
    h, w = bgr.shape[:2]
    if not (tl[0] < tr[0] and bl[0] < br[0] and tl[1] < bl[1] and tr[1] < br[1]):
        return None
    if (max(tr[0], br[0]) - min(tl[0], bl[0])) < 0.4 * w or (max(bl[1], br[1]) - min(tl[1], tr[1])) < 0.4 * h:
        return None
    return {"corners": [[round(x, 1), round(y, 1)] for x, y in (tl, tr, br, bl)], "image": [w, h]}


def crop_rect(frame, margin=CROP_MARGIN):
    """[x0, y0, x1, y1] just inside the frame (the largest axis-aligned rectangle inside the 4 corners, less margin)."""
    (tlx, tly), (trx, try_), (brx, bry), (blx, bly) = frame["corners"]
    return [int(max(tlx, blx)) + margin, int(max(tly, try_)) + margin,
            int(min(trx, brx)) - margin, int(min(bly, bry)) - margin]


def corner_zones(frame):
    """[(x, y, r)] round zones around the 4 corner dots (picture coordinates) where the corner numbers are ignored."""
    return [(c[0], c[1], ZONE_R) for c in frame["corners"]]


def frames_match(a, b, tol=FRAME_TOL):
    if not a or not b:
        return False
    return all(abs(p[0] - q[0]) <= tol and abs(p[1] - q[1]) <= tol for p, q in zip(a["corners"], b["corners"]))


def crop(jpeg, rect, quality=95):
    """The picture cut to rect (JPEG bytes), or None."""
    cv2, _ = _libs()
    bgr = _decode(jpeg)
    if bgr is None:
        return None
    x0, y0, x1, y1 = rect
    part = bgr[max(0, y0):y1, max(0, x0):x1]
    if part.size == 0:
        return None
    return cv2.imencode(".jpg", part, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def check(jpeg, rect=None, zones=None, items=None):
    """{"clean", "found": [sign names], "reason", "signs": {...px}, "mode", "decided_by"}. A judged sign over its limit =
    not clean. rect = [x0, y0, x1, y1]: look only inside it (the crop); None = the whole picture. zones = corner zones
    to ignore. items: the robot's item count for this look; 0 = relaxed (only red / green judged), else / None = strict."""
    ok, why = available()
    if not ok:
        return {"clean": False, "found": ["unchecked"], "reason": why, "signs": {}}
    bgr = _decode(jpeg)
    if bgr is None or bgr.ndim != 3:
        return {"clean": False, "found": ["unreadable"], "reason": "the picture cannot be read", "signs": {}}
    ignore = None
    if rect is not None:
        x0, y0, x1, y1 = rect
        x0, y0 = max(0, x0), max(0, y0)
        bgr = bgr[y0:y1, x0:x1]
        if bgr.shape[0] < 100 or bgr.shape[1] < 100:
            return {"clean": False, "found": ["no crop"], "reason": "the crop area is empty", "signs": {}}
        if zones:
            cv2, np = _libs()
            m = np.zeros(bgr.shape[:2], np.uint8)
            for zx, zy, zr in zones:
                cv2.circle(m, (int(round(zx)) - x0, int(round(zy)) - y0), int(zr), 255, -1)
            ignore = m > 0
    s = signs(bgr, ignore)
    limit = {"white": WHITE_MIN, "red": AXIS_MIN, "green": AXIS_MIN, "yellow": YELLOW_MIN}
    relaxed = items == 0
    judged = ("red", "green") if relaxed else ("white", "red", "green", "yellow")
    found = [k for k in judged if s[k] >= limit[k]]
    return {"clean": not found, "found": found, "reason": ", ".join(NAMES[k] for k in found), "signs": s,
            "mode": "relaxed: robot answered 0 items (only red / green judged)" if relaxed else "strict",
            "decided_by": list(judged)}


# ------------------------------------------------------------------------------------------------ same scene
def _tiles(jpeg):
    cv2, np = _libs()
    g = _decode(jpeg, gray=True)
    if g is None:
        return None
    h, w = g.shape
    g = g[:h // TILE * TILE, :w // TILE * TILE].astype(np.float32)
    return cv2.resize(g, (g.shape[1] // TILE, g.shape[0] // TILE), interpolation=cv2.INTER_AREA)


def signature(jpegs):
    """The tile means of each readable picture of a scene (a list of arrays), or None if none can be read."""
    if _libs() is None:
        return None
    t = [x for x in (_tiles(j) for j in jpegs if j) if x is not None]
    shape = t[0].shape if t else None
    t = [x for x in t if x.shape == shape]
    return t or None


def changed_tiles(a, b):
    """How many tiles differ between two scenes' signatures (each a list of tile arrays)."""
    _, np = _libs()
    mean_a, mean_b = sum(a) / len(a), sum(b) / len(b)
    noise = np.zeros_like(mean_a)
    for sig in (a, b):
        if len(sig) > 1:
            noise = np.maximum(noise, np.max(sig, axis=0) - np.min(sig, axis=0))
    d = mean_a - mean_b
    d = d - np.median(d)                                        # a global brightness change is not a moved tool
    return int((np.abs(d) > np.maximum(SAME_FLOOR, SAME_K * noise)).sum())


def changed_tiles_rolling(a, b):
    """Like changed_tiles, for scenes with a tool that ROLLS a little between the pictures (the gauze ball). The noise
    allowance of changed_tiles (max - min over the shots) would swallow a rolling low-contrast ball completely, so here a tile
    counts as changed only if EVERY picture of one scene differs from EVERY picture of the other there (rolling along the
    same path cannot do that; a ball put somewhere else does)."""
    _, np = _libs()
    ds = []
    for x in a:
        for y in b:
            d = x - y
            ds.append(np.abs(d - np.median(d)))
    return int((np.min(ds, axis=0) > ROLL_FLOOR).sum())


def same_picture(a, b, rolling=False):
    """(same, changed tiles). Unknown (a signature missing / other size) = (False, None): never a false warning."""
    if not a or not b or a[0].shape != b[0].shape:
        return False, None
    n = changed_tiles_rolling(a, b) if rolling else changed_tiles(a, b)
    return n <= (ROLL_TILES if rolling else SAME_TILES), n


# ------------------------------------------------------------------------------------------------ command line
def _main(argv):
    if len(argv) >= 2 and argv[0] == "check":
        bad = 0
        for p in argv[1:]:
            with open(p, "rb") as f:
                jpeg = f.read()
            fr = find_frame(jpeg)
            rect = crop_rect(fr) if fr else None
            v = check(jpeg, rect)
            bad += not v["clean"]
            print("%-60s %s  %s  %s  crop=%s" % (p, "CLEAN" if v["clean"] else "NOT CLEAN", v["signs"], v["reason"], rect))
        return 1 if bad else 0
    if len(argv) == 3 and argv[0] == "diff":
        sigs = []
        for d in argv[1:]:
            sigs.append(signature([open(os.path.join(d, "shot_%d.jpg" % k), "rb").read() for k in (1, 2, 3)
                                   if os.path.exists(os.path.join(d, "shot_%d.jpg" % k))]))
        same, n = same_picture(*sigs)
        print("changed tiles: %s  (<= %d means the same scene)  ->  %s" % (n, SAME_TILES, "SAME" if same else "different"))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
