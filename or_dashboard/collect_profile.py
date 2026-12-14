"""Step 0 of /collect: what does each tool look like ALONE in the camera picture?

Every tool is photographed alone (3 pictures, the crop = the training picture) next to a picture of the EMPTY tray taken the
same way. The difference between the two pictures gives, per tool:
  * the outline (silhouette) in the tool's own frame (+x = tip), used by the sketch and by the fit rules,
  * the footprint inside the crop (length x width in camera px) -> the sampler only builds cards that FIT,
  * the contrast against the tray (dE) and how shiny it is (glare) -> low contrast = the dark matte sheet is planned.
Tools that look low-contrast on the normal tray are measured again on the dark sheet (empty dark sheet picture first).
Saved in dataset/tool_profiles.json (one file for all days; delete it or press "Redo step 0" to measure again).
"""
import datetime
import json
import math
import os

from . import collect_plan as P

THR_FLOOR = 5.0           # dE: the difference picture below this is noise
THR_CAP = 22.0
MIN_AREA = 150            # px of the biggest blob: smaller = "not found"
LEVELS = (("good", 30.0), ("ok", 15.0), ("low", 8.0), ("very_low", -1.0))   # level of a dE (median inside the tool)
DARK_SHARE = {"low": 0.5, "very_low": 0.8}
FILE = "tool_profiles.json"


def _libs():
    try:
        import cv2
        import numpy as np
        return cv2, np
    except ImportError:
        return None


def available():
    return _libs() is not None


def level_of(dE):
    for name, lo in LEVELS:
        if dE >= lo:
            return name
    return "very_low"


def _decode(jpeg):
    cv2, np = _libs()
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def median_image(jpegs):
    """Pixel-wise median of several pictures of the same size (kills the sensor noise and the moire of the real camera)."""
    cv2, np = _libs()
    imgs = [x for x in (_decode(j) for j in jpegs if j) if x is not None]
    if not imgs:
        return None
    shape = imgs[0].shape
    imgs = [i for i in imgs if i.shape == shape]
    return np.median(np.stack(imgs), axis=0).astype(np.uint8)


def measure(ref_jpegs, shot_jpegs, tool=None):
    """(result, overlay_jpeg). result = {"ok": True, "length", "width", "area", "centroid", "polygon", "hull", "contrast"}
    or {"ok": False, "reason", "contrast"}; the overlay is the picture with the found outline, for the person to check."""
    cv2, np = _libs()
    ref, img = median_image(ref_jpegs), median_image(shot_jpegs)
    if ref is None or img is None:
        return {"ok": False, "reason": "no readable pictures"}, None
    if ref.shape != img.shape:
        return {"ok": False, "reason": "the empty-tray picture has another size (other camera view?)"}, None
    lab_r = cv2.cvtColor(ref.astype(np.float32) / 255.0, cv2.COLOR_BGR2Lab)
    lab_i = cv2.cvtColor(img.astype(np.float32) / 255.0, cv2.COLOR_BGR2Lab)
    diff = np.sqrt(((lab_i - lab_r) ** 2).sum(axis=2))
    diff = cv2.GaussianBlur(diff, (5, 5), 0)
    n0 = float(np.median(diff))
    d8 = np.clip(diff * 4.0, 0, 255).astype(np.uint8)
    t_otsu = cv2.threshold(d8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0] / 4.0
    thr = min(max(THR_FLOOR, 2.5 * n0 + 1.5, 0.5 * t_otsu), THR_CAP)
    mask = (diff > thr).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    n, lab, stats, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
    H, W = mask.shape
    peak = float(np.percentile(diff, 99.5))
    weak = {"dE": round(peak, 1), "level": level_of(peak), "thr": round(thr, 1), "glare": None, "dL": None}
    if n <= 1:
        return {"ok": False, "reason": "nothing found: the tool cannot be told from the empty tray (contrast far too low)",
                "contrast": weak}, _overlay(img, None, None, "NOT FOUND (contrast too low)")
    big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[big, cv2.CC_STAT_AREA] < MIN_AREA:
        return {"ok": False, "reason": "only a speck found (%d px): the tool cannot be told from the empty tray"
                % stats[big, cv2.CC_STAT_AREA], "contrast": weak}, _overlay(img, None, None, "NOT FOUND (too small)")
    keep = (lab == big).astype(np.uint8)
    near = cv2.dilate(keep, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))
    for i in range(1, n):                                       # pieces close to the biggest one (rings, wrapper edges)
        if i != big and stats[i, cv2.CC_STAT_AREA] >= 40 and (near[lab == i] > 0).any():
            keep[lab == i] = 1
    cnts, _ = cv2.findContours(keep, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cnt = max(cnts, key=cv2.contourArea)
    filled = np.zeros_like(keep)
    cv2.drawContours(filled, [cnt], -1, 1, -1)
    area = float(filled.sum())
    x, y, w, h = cv2.boundingRect(cnt)
    if area > 0.5 * W * H:
        return {"ok": False, "reason": "more than half of the picture changed (light? another camera view?)",
                "contrast": weak}, _overlay(img, cnt, None, "TOO BIG")
    edge = x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1
    # contrast: the median difference inside the tool, how shiny it is, and the light/dark step to the tray around it
    inside = cv2.erode(keep, np.ones((3, 3), np.uint8))
    if inside.sum() < 30:
        inside = keep
    dE = float(np.median(diff[inside > 0]))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ring = (cv2.dilate(filled, np.ones((31, 31), np.uint8)) - cv2.dilate(filled, np.ones((9, 9), np.uint8))) > 0
    dL = abs(float(np.median(gray[inside > 0])) - float(np.median(gray[ring]))) if ring.any() else 0.0
    glare = float((gray[inside > 0] >= 240).mean())
    contrast = {"dE": round(dE, 1), "dL": round(dL, 1), "glare": round(glare, 3), "level": level_of(dE),
                "thr": round(thr, 1)}
    (cx, cy), (rw, rh), _ = cv2.minAreaRect(cnt)
    L, Wd = max(rw, rh), min(rw, rh)
    m = cv2.moments(filled, binaryImage=True)
    c0 = (m["m10"] / m["m00"], m["m01"] / m["m00"])
    ys, xs = np.nonzero(filled)
    cov = np.cov(np.stack([xs - c0[0], ys - c0[1]]))
    ev, evec = np.linalg.eigh(cov)
    vx, vy = evec[:, int(np.argmax(ev))]
    th = math.atan2(vy, vx)
    c, s = math.cos(th), math.sin(th)
    pts = cnt.reshape(-1, 2).astype(float) - np.array(c0)
    tx = pts[:, 0] * c + pts[:, 1] * s                           # the principal axis -> +x, in the sketch's tool frame
    ty = -pts[:, 0] * s + pts[:, 1] * c
    wp = np.abs(ty[tx > 0]).max() if (tx > 0).any() else 0.0
    wn = np.abs(ty[tx < 0]).max() if (tx < 0).any() else 0.0
    if wp > 1.15 * wn:                                            # the wide end (rings, blob) is the BACK: tip = +x
        tx, ty = -tx, -ty
    poly = cv2.approxPolyDP(np.stack([tx, ty], axis=1).astype(np.float32).reshape(-1, 1, 2), 1.3, True).reshape(-1, 2)
    hull = cv2.convexHull(np.stack([tx, ty], axis=1).astype(np.float32))
    hull = cv2.approxPolyDP(hull, 1.5, True).reshape(-1, 2)
    res = {"ok": True, "length": round(float(L), 1), "width": round(float(Wd), 1), "area": round(area, 1),
           "centroid": [round(c0[0], 1), round(c0[1], 1)], "reaches_edge": bool(edge), "contrast": contrast,
           "polygon": [[round(float(a), 1), round(float(b), 1)] for a, b in poly[:90]],
           "hull": [[round(float(a), 1), round(float(b), 1)] for a, b in hull]}
    if edge:
        res.update(ok=False, reason="the tool touches the edge of the crop: move it to the middle")
    txt = "%s  %d x %d px  contrast %s (dE %.0f)%s" % (tool or "", L, Wd, contrast["level"], dE,
                                                      "  GLARE" if glare > 0.08 else "")
    return res, _overlay(img, cnt, cv2.boxPoints(((cx, cy), (rw, rh), _)), txt)


def _overlay(img, cnt, box, text):
    cv2, np = _libs()
    o = img.copy()
    if cnt is not None:
        cv2.drawContours(o, [cnt], -1, (60, 255, 60), 2)
    if box is not None:
        cv2.polylines(o, [np.int32(box)], True, (0, 220, 255), 1)
    cv2.rectangle(o, (0, 0), (o.shape[1], 26), (0, 0, 0), -1)
    cv2.putText(o, text[:110], (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return cv2.imencode(".jpg", o, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes()


# ------------------------------------------------------------------------------------------------ the saved profiles
def _key(tool, face=None):
    return tool if not face else "%s:%s" % (tool, face)


class Profiles:
    """dataset/tool_profiles.json: {"crop_rect", "image", "refs": {bg: {day, scene}}, "tools": {key: {bg: entry}}}."""

    def __init__(self, path):
        self.path = path
        self.data = {"version": 1, "tools": {}, "refs": {}}
        self.load()

    def load(self):
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                d = json.load(f)
            if isinstance(d, dict) and isinstance(d.get("tools"), dict):
                self.data = d
                self.data.setdefault("refs", {})
        except (OSError, ValueError):
            pass

    def save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=1)
        os.replace(tmp, self.path)

    # -- reading
    def entry(self, tool, face=None, bg="light"):
        return (self.data["tools"].get(_key(tool, face)) or {}).get(bg)

    def ref(self, bg):
        return self.data["refs"].get(bg)

    @property
    def work_area(self):
        a = self.data.get("work_area")
        return tuple(a) if a and len(a) == 4 else None

    @property
    def targets(self):
        return self.data.get("targets") or {}

    def level(self, tool):
        """The contrast level of a tool on the normal tray (the worst face); the guess until it is measured."""
        faces = P.TOOLS[tool]["faces"] or (None,)
        lv = [(self.entry(tool, f) or {}).get("contrast", {}).get("level") for f in faces]
        lv = [x for x in lv if x]
        if not lv:
            return "low" if P.TOOLS[tool]["low"] else None
        order = [n for n, _ in LEVELS][::-1]                      # very_low first
        return min(lv, key=order.index)

    def levels(self):
        """{tool: (level, wanted share of its pictures on the dark sheet)} for the sampler."""
        out = {}
        for t in P.ORDER:
            lv = self.level(t)
            share = DARK_SHARE.get(lv, 0.0)
            faces = P.TOOLS[t]["faces"] or (None,)
            darks = [self.entry(t, f, "dark") for f in faces]
            if share and any(d and d.get("dark_helps") is False for d in darks):
                share = 0.15                                      # the dark sheet did not help: only a few pictures
            out[t] = (lv, share)
        return out

    def stale(self, rect, tol=14):
        """True when the profiles were measured with another crop rectangle than today's."""
        old = self.data.get("crop_rect")
        return bool(old and rect and max(abs(a - b) for a, b in zip(old, rect)) > tol)

    # -- step 0 as a list of cards
    def next_step0(self):
        """The next thing to photograph: ("ref", None, bg) | (tool, face, bg), or None when step 0 is complete."""
        if not self.ref("light"):
            return ("ref", None, "light")
        for t in P.ORDER:
            for f in (P.TOOLS[t]["faces"] or (None,)):
                if not self.entry(t, f, "light"):
                    return (t, f, "light")
        lows = [t for t in P.ORDER if self.level(t) in P.LOW_LEVELS]
        if lows:
            if not self.ref("dark"):
                return ("ref", None, "dark")
            for t in lows:
                for f in (P.TOOLS[t]["faces"] or (None,)):
                    if not self.entry(t, f, "dark"):
                        return (t, f, "dark")
        return None

    def step0_total(self):
        n = 1 + sum(len(P.TOOLS[t]["faces"] or (None,)) for t in P.ORDER)
        lows = [t for t in P.ORDER if self.level(t) in P.LOW_LEVELS]
        if lows and (self.ref("dark") or any(self.entry(t, f, "light") for t in P.ORDER
                                              for f in (P.TOOLS[t]["faces"] or (None,)))):
            n += 1 + sum(len(P.TOOLS[t]["faces"] or (None,)) for t in lows)
        return n

    def step0_done_n(self):
        n = int(bool(self.ref("light"))) + int(bool(self.ref("dark")))
        for k, v in self.data["tools"].items():
            n += len(v)
        return n

    # -- writing
    def set_ref(self, bg, day, scene, rect, image):
        self.data["refs"][bg] = {"day": day, "scene": scene}
        self._frame(rect, image)
        self.save()

    def set_entry(self, tool, face, bg, res, day, scene, rect, image):
        e = {"day": day, "scene": scene, "measured": datetime.datetime.now().isoformat(timespec="seconds")}
        for k in ("length", "width", "area", "centroid", "polygon", "hull", "contrast", "reaches_edge"):
            if k in res:
                e[k] = res[k]
        if not res.get("ok"):
            e["failed"] = True
            e["reason"] = res.get("reason", "")
            if not e.get("contrast"):
                e["contrast"] = {"dE": 0.0, "level": "very_low"}
            for k in ("length", "width", "area", "polygon", "hull"):
                e.pop(k, None)                                    # unusable: the default footprint stays in force
        if bg == "dark":
            light = self.entry(tool, face, "light")
            ld = ((light or {}).get("contrast") or {}).get("dE")
            dd = (e.get("contrast") or {}).get("dE")
            if ld is not None and dd is not None:
                e["dark_helps"] = dd >= ld + 4.0
        self.data["tools"].setdefault(_key(tool, face), {})[bg] = e
        self._frame(rect, image)
        self.save()

    def forget_scene(self, day, scene):
        """Undo of a step-0 scene: drop what it measured."""
        for bg, r in list(self.data["refs"].items()):
            if r.get("day") == day and r.get("scene") == scene:
                del self.data["refs"][bg]
        for k, v in list(self.data["tools"].items()):
            for bg, e in list(v.items()):
                if e.get("day") == day and e.get("scene") == scene:
                    del v[bg]
            if not v:
                del self.data["tools"][k]
        self.save()

    def _frame(self, rect, image):
        if rect:
            self.data["crop_rect"] = list(rect)
        if image:
            self.data["image"] = list(image)

    def set_targets(self, targets, cat_min):
        self.data["targets"] = {"tools": dict(targets), "categories": dict(cat_min)}
        self.save()

    def reset(self):
        """Redo step 0: the old file is kept next to it."""
        if os.path.exists(self.path):
            os.replace(self.path, self.path[:-5] + "_OLD_%s.json" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        self.data = {"version": 1, "tools": {}, "refs": {}}
