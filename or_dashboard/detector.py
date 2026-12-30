"""The detector behind ONE interface, so the trained YOLO26 drops in later without touching the page.

    detector.info()            -> {"name", "weights", "classes": [...], "loaded": bool, "warning": str, "error": str}
    detector.detect(bgr)       -> [Detected, ...]   (one colour picture, BGR uint8)

Detected = class_id, class_name, score, box [x0, y0, x1, y1] (pixels), polygon [[x, y], ...] (mask outline, pixels)
and mask (bool H x W, kept on this PC only; never sent to the page).

Implementations:
    YoloDetector  any ultralytics segmentation weights. Default: surgical_v2_best.pt (YOLO26s-seg, the 6 tools, trained on
                  565x356 crops of the 640x480 RealSense colour picture). Such USB weights get the SAME crop (TRAIN_CROP)
                  before detection, and boxes / masks / outlines are put back in full-frame pixels so depth lines up.
                  Class names are checked BY NAME (check_names): each must be one of the 6 tools, else ClassNamesError.
                  The old Eyes-camera weights (TEMPORARY_WEIGHTS, e.g. surgical_v1_best.pt) run on the full picture
                  and `info()["warning"]` says they are temporary.
    NoDetector    nothing loaded; says why (wrong Python, weights missing ...). The page still shows the live picture.

Model: Detector + predict_clean below (imgsz 640, retina masks, same-class mask-IoU de-dup 0.5) - the same code as v1's
infer_robot.py, which is kept unchanged with the v1 weights. Weights: WEIGHTS_DIR, default DEFAULT_WEIGHTS; the page's model
menu lists every *.pt there, `--weights <file.pt>` starts with another one.

DetectionLoop runs a detector in a background thread on the newest camera frame (the video itself never waits for it).
"""
import glob
import json
import os
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from . import paths

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")   # the 6 rigid tools
TEMPORARY_WEIGHTS = {"surgical_v1_best.pt": "first weights, 3 classes, trained on the Eyes camera",
                     "surgical_v3_stick.pt": "stick only, trained on the Eyes camera"}
EXPECTED_NAMES = {0: "stick", 1: "scissors", 2: "round box", 3: "scissors_large", 4: "scissors_small", 5: "tweezers"}

# The tray area the USB training pictures were cut to: x0, y0, x1, y1 on the 640 x 480 colour picture (565 x 356).
# Source: data/raw_usb/crop.json (drawn on /collect 2026-12-14), used by labelling/make_usb_pack.py for the
# labelling packs; all 468 shots of 20261214 carry this same rect in shot.json. Fixed here ON PURPOSE: the weights are
# tied to it, even if someone presses "Redo crop" on /collect later (then crop_check() warns).
TRAIN_CROP = (39, 31, 604, 387)
TRAIN_IMAGE = (640, 480)
CROP_JSON = paths.CROP_JSON
BENCH_FRAMES = 20
IMGSZ = 640                                  # what infer_robot.predict_clean uses


class ClassNamesError(Exception):
    """The weights do not have the 6 expected class names: the program must not start."""


# ---------------------------------------------------------------------------------------------------------------- the model
WEIGHTS_DIR = paths.MODELS_DIR                   # models/<version>/*.pt
DEFAULT_WEIGHTS = paths.DEFAULT_WEIGHTS          # v2/surgical_v2_best.pt: YOLO26s-seg, 6 tools, USB camera crops


class ModelError(Exception):
    pass


def resolve_weights(name, folder=None):
    """A full path is used as it is; 'v2/surgical_v2_best.pt' -> the file in the weights folder; a bare file name
    ('surgical_v2_best.pt') is also found one folder down (models/<version>/)."""
    folder = folder or WEIGHTS_DIR
    if os.path.isfile(name):
        return os.path.abspath(name)
    cand = os.path.join(folder, name)
    if os.path.isfile(cand):
        return os.path.normpath(cand)
    hits = [w for w in list_weights(folder) if os.path.basename(w) == os.path.basename(name)]
    if len(hits) == 1:
        return os.path.normpath(os.path.join(folder, hits[0]))
    have = list_weights(folder)
    raise ModelError("Weights not found: %s (in %s: %s)" % (name, folder, ", ".join(have) or "no .pt files"))


def load_model(weights_path):
    try:
        from ultralytics import YOLO
    except ModuleNotFoundError as e:             # ultralytics missing = running with the wrong Python
        raise ModelError("%s. Run the app with the repo's venv: .venv\\Scripts\\python -m or_dashboard" % e)
    return YOLO(weights_path)


def predict_clean(model, image, conf=0.35, same_class_iou=0.5):
    """One prediction, cleaned: imgsz 640, retina masks, and of two same-class masks overlapping by more than same_class_iou
    only the higher score is kept. (Unchanged from v1's infer_robot.py.)"""
    res = model.predict(image, imgsz=640, conf=conf, retina_masks=True, verbose=False)[0]
    if res.masks is None or len(res.boxes) == 0:
        return []
    masks = res.masks.data.cpu().numpy() > 0.5
    classes = res.boxes.cls.cpu().numpy().astype(int)
    scores = res.boxes.conf.cpu().numpy()
    order = np.argsort(-scores)
    kept = []
    for i in order:
        dup = False
        for j in kept:
            if classes[i] == classes[j]:
                inter = np.logical_and(masks[i], masks[j]).sum()
                union = np.logical_or(masks[i], masks[j]).sum()
                if union > 0 and (inter / union) > same_class_iou:
                    dup = True
                    break
        if not dup:
            kept.append(i)
    return [
        {
            "class_id": int(classes[i]),
            "class_name": res.names[int(classes[i])],
            "conf": float(scores[i]),
            "box": res.boxes.xyxy[i].cpu().numpy().tolist(),
            "mask": masks[i],
        }
        for i in kept
    ]


class _Imgsz:
    """Wraps a YOLO model so predict() runs at another imgsz; predict_clean (conf, de-dup, retina masks) stays as it is."""

    def __init__(self, model, imgsz):
        self._m, self._imgsz = model, imgsz
        self.names = model.names

    def predict(self, *a, **k):
        k["imgsz"] = self._imgsz
        return self._m.predict(*a, **k)


class Detector:
    """detector(image_bgr) -> list of {class_id, class_name, conf, box [x1,y1,x2,y2], mask (bool H x W)}"""

    def __init__(self, weights=DEFAULT_WEIGHTS, conf=0.35, same_class_iou=0.5, imgsz=640):
        self.weights = resolve_weights(weights)
        self.name = os.path.basename(self.weights)
        self.conf, self.iou = conf, same_class_iou
        self._model = load_model(self.weights)
        self.names = dict(self._model.names)
        self.imgsz = imgsz
        if imgsz != 640:
            self._model = _Imgsz(self._model, imgsz)

    def warm_up(self, shape=(480, 640, 3)):
        """The first prediction is slow (lazy set-up); do it now so the first real frame is not."""
        self(np.zeros(shape, np.uint8))

    def __call__(self, image):
        return predict_clean(self._model, image, conf=self.conf, same_class_iou=self.iou)


def check_names(names, weights_name):
    """Check the model's classes BY NAME: every name must be one of the 6 tools (case, '_' / '-' / space do not matter).
    -> {model class id: our tool name}. Raises ClassNamesError only for names that are not one of the 6 tools (or none)."""
    got = {int(k): str(v) for k, v in dict(names).items()}
    ours = {norm_name(c): c for c in CLASSES}
    unknown = {k: v for k, v in got.items() if norm_name(v) not in ours}
    if unknown or not got:
        raise ClassNamesError("%s has class names that are not one of the 6 tools: %s. Its names: %s. Known tools: %s" % (
            weights_name, ", ".join("%d %s" % kv for kv in sorted(unknown.items())) or "none",
            ", ".join("%d %s" % kv for kv in sorted(got.items())) or "none", ", ".join(CLASSES)))
    return {k: ours[norm_name(v)] for k, v in got.items()}


def crop_check(path=CROP_JSON):
    """'' if /collect's saved crop is still the training crop, else a short warning (the camera view may have changed)."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            r = [int(v) for v in json.load(f)["rect"]]
    except (OSError, ValueError, KeyError, TypeError):
        return ""
    if tuple(r) != TRAIN_CROP:
        return "The /collect crop (%s) is not the training crop %s: the camera or tray may have moved." % (r, list(TRAIN_CROP))
    return ""


def bench_picture():
    """A real saved colour picture with tools for the speed test, else a black 640 x 480 picture."""
    import cv2
    root = paths.RAW_USB
    for p in sorted(glob.glob(os.path.join(root, "*", "scene_*", "shot_2", "color.png"))):
        if "_step0" in p or "_empty" in p:
            continue
        img = cv2.imread(p, cv2.IMREAD_COLOR)
        if img is not None and img.shape[:2] == (TRAIN_IMAGE[1], TRAIN_IMAGE[0]):
            return img
    return np.zeros((TRAIN_IMAGE[1], TRAIN_IMAGE[0], 3), np.uint8)


def norm_name(name):
    return str(name).strip().lower().replace("_", " ").replace("-", " ")


@dataclass
class Detected:
    class_id: int
    class_name: str
    score: float
    box: list
    polygon: list
    mask: "np.ndarray" = field(default=None, repr=False)

    def to_json(self):
        return {"class_id": self.class_id, "class": self.class_name, "score": round(self.score, 3),
                "box": [round(v, 1) for v in self.box], "polygon": self.polygon}


def mask_polygon(mask, max_points=60):
    """The outline of the biggest blob of a mask as a short list of [x, y] (pixels)."""
    import cv2
    cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cs:
        return []
    c = max(cs, key=cv2.contourArea)
    eps = 0.003 * cv2.arcLength(c, True)
    ap = cv2.approxPolyDP(c, eps, True)
    while len(ap) > max_points:
        eps *= 1.5
        ap = cv2.approxPolyDP(c, eps, True)
    return [[int(x), int(y)] for x, y in ap.reshape(-1, 2)]


def count_tools(dets, known=None):
    """[{"class": name, "n": count, "known": bool}] for the 6 tools, in CLASSES order (other names are added at the end).
    known = the tools the model can see (None = all); a tool it cannot see has known False (the page shows "-")."""
    n = {c: 0 for c in CLASSES}
    for d in dets:
        name = d.class_name if hasattr(d, "class_name") else d["class"]
        n[name] = n.get(name, 0) + 1
    return [{"class": c, "n": k, "known": known is None or c in known} for c, k in n.items()]


class NoDetector:
    """Nothing loaded. The reason is shown on the page."""

    def __init__(self, reason):
        self.reason = reason

    def info(self):
        return {"name": "none", "weights": None, "classes": [], "loaded": False, "warning": "", "error": self.reason}

    def detect(self, bgr):
        return []


class YoloDetector:
    """ultralytics segmentation weights, through Detector above (the same code as v1's
    infer_robot.py exactly as it is: imgsz 640, conf 0.35, same-class mask-IoU de-dup 0.5)."""

    crop = None                  # (x0, y0, x1, y1) or None = full picture
    bench_ms = None              # model time, average of BENCH_FRAMES frames at load
    crop_warning = ""

    def __init__(self, weights, conf=0.35, bench_frames=BENCH_FRAMES, say=print, imgsz=IMGSZ):
        self._d = Detector(weights, conf=conf, imgsz=imgsz)
        self.weights = self._d.weights
        self.name = self._d.name
        self.imgsz = imgsz
        self.name_map = check_names(self._d.names, self.name)         # by NAME; refuses only unknown names
        self.classes = [c for c in CLASSES if c in set(self.name_map.values())]
        self.conf = conf
        if self.name not in TEMPORARY_WEIGHTS:                         # USB weights: the training crop
            self.crop = TRAIN_CROP
            self.crop_warning = crop_check()
        self._d.warm_up(self._cut(np.zeros((TRAIN_IMAGE[1], TRAIN_IMAGE[0], 3), np.uint8)).shape)
        if bench_frames:
            self.bench_ms = self.benchmark(bench_picture(), bench_frames)
            say("detector: %s, model time %.0f ms (average of %d frames, imgsz %d%s)" % (
                self.name, self.bench_ms, bench_frames, imgsz, ", crop %s" % list(self.crop) if self.crop else ""))

    def benchmark(self, bgr, frames=BENCH_FRAMES):
        """Average model time (ms) over `frames` runs on one picture (the crop is cut first, as in detect)."""
        part = self._cut(bgr)
        t0 = time.perf_counter()
        for _ in range(frames):
            self._d(part)
        return (time.perf_counter() - t0) * 1000.0 / frames

    def _cut(self, bgr):
        if self.crop is None:
            return bgr
        w, h = TRAIN_IMAGE
        if bgr.shape[:2] != (h, w):
            raise ValueError("picture is %dx%d but the training crop is for %dx%d" % (bgr.shape[1], bgr.shape[0], w, h))
        x0, y0, x1, y1 = self.crop
        return bgr[y0:y1, x0:x1]

    def info(self):
        known = [c for c in CLASSES if norm_name(c) in {norm_name(x) for x in self.classes}]
        why = TEMPORARY_WEIGHTS.get(self.name)
        parts = [getattr(self, "crop_warning", "")]
        if len(known) < len(CLASSES):
            parts.append("knows %d of 6 tools: %s." % (len(known), ", ".join(known)))
        if why:
            parts.append("TEMPORARY model (%s): another camera view, expect misses and wrong names." % why)
        warning = " ".join(p for p in parts if p)
        return {"name": self.name, "weights": self.weights, "classes": self.classes, "known": known, "loaded": True,
                "warning": warning,
                "error": "", "conf": self.conf, "crop": list(self.crop) if self.crop else None,
                "bench_ms": None if self.bench_ms is None else round(self.bench_ms), "bench_frames": BENCH_FRAMES,
                "imgsz": getattr(self, "imgsz", IMGSZ)}

    def detect(self, bgr, full=False):
        """Detections in FULL-picture pixels: with a crop, the model sees only the crop and every box / mask / outline is
        shifted back by (x0, y0), the mask padded to the full H x W (so it lines up with the aligned depth).
        full=True: no crop (the camera is not in the capture view, the tray can be anywhere in the picture)."""
        crop = None if full else self.crop
        part = bgr if full else self._cut(bgr)
        x0, y0 = (crop[0], crop[1]) if crop else (0, 0)
        H, W = bgr.shape[:2]
        ph, pw = part.shape[:2]
        out = []
        for d in self._d(part):
            m = np.asarray(d["mask"], dtype=bool)
            if m.shape != (ph, pw):                                      # retina masks are input size; be safe
                import cv2
                m = cv2.resize(m.astype(np.uint8), (pw, ph), interpolation=cv2.INTER_NEAREST) > 0
            if crop:
                mask = np.zeros((H, W), bool)
                mask[y0:y0 + ph, x0:x0 + pw] = m
            else:
                mask = m
            bx = [float(v) for v in d["box"]]
            box = [bx[0] + x0, bx[1] + y0, bx[2] + x0, bx[3] + y0]
            name = self._tool(d)
            out.append(Detected(CLASSES.index(name) if name in CLASSES else int(d["class_id"]), name, float(d["conf"]), box,
                                mask_polygon(mask), mask))
        return out

    def _tool(self, d):
        """Our tool name for a model class (by the name map; the model's own ids may be in any order)."""
        m = getattr(self, "name_map", None)
        if m and int(d["class_id"]) in m:
            return m[int(d["class_id"])]
        ours = {norm_name(c): c for c in CLASSES}
        return ours.get(norm_name(d["class_name"]), str(d["class_name"]))


def list_weights(folder):
    """Every *.pt in `folder` and one folder down (models/<version>/x.pt), as paths relative to `folder` with "/", sorted.
    [] if the folder is missing."""
    out = []
    try:
        for e in os.listdir(folder):
            p = os.path.join(folder, e)
            if os.path.isfile(p) and e.lower().endswith(".pt"):
                out.append(e)
            elif os.path.isdir(p):
                out += ["%s/%s" % (e, f) for f in os.listdir(p) if f.lower().endswith(".pt") and os.path.isfile(os.path.join(p, f))]
    except OSError:
        return []
    return sorted(out)


def make_detector(weights=None, conf=0.35, say=print, bench_frames=BENCH_FRAMES):
    """The detector for this run, or a NoDetector that says why not. Raises ONLY ClassNamesError (wrong weights: the
    caller must refuse to start)."""
    try:
        return YoloDetector(weights or DEFAULT_WEIGHTS, conf=conf, bench_frames=bench_frames, say=say)
    except ClassNamesError:
        raise
    except Exception as e:                                               # noqa: BLE001 - ModelError, missing ultralytics ...
        reason = str(e).splitlines()[0][:200] if str(e) else e.__class__.__name__
        say("detector: not loaded - " + reason)
        return NoDetector(reason)


def hide(color, see):
    """The picture with everything outside `see` painted in the table's own colour. Not black: along a black edge the model saw tools that are not
    there (20 in 45 saved pictures, none with this)."""
    if see.all() or not see.any():
        return color
    return np.where(see[:, :, None], color, np.median(color[see], axis=0)).astype(color.dtype)


class DetectionLoop:
    """Runs `detector` on the newest frame of `camera` again and again, in its own thread."""

    def __init__(self, camera, detector, min_gap=0.05, full_frame=None, mask_of=None):
        """mask_of(frame) -> the pixels the detector may see (bool) or None = all; the rest is hidden from it (hide()). full_frame(frame) -> True: this picture is not the capture view, the detector gets the whole picture (no training crop)."""
        self.camera, self.detector, self.min_gap, self.full_frame = camera, detector, min_gap, full_frame
        self.mask_of = mask_of
        self._lock = threading.Lock()
        self._result = {"seq": 0, "t": 0.0, "detections": [], "ms": 0.0, "width": 0, "height": 0, "error": "",
                        "crop": None, "counts": count_tools([])}
        self._dets = []
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="detector", daemon=True)
        self._thread.start()
        return self

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3.0)

    def _run(self):
        seq = 0
        while not self._stop.is_set():
            f = self.camera.wait_new(seq, timeout=1.0)
            if f is None:
                continue
            seq = f.seq
            t0 = time.time()
            full = False
            try:
                full = bool(self.full_frame and getattr(self.detector, "crop", None) and self.full_frame(f))
                see, color = self.mask_of(f) if self.mask_of else None, f.color
                if see is not None:
                    color = hide(color, see)
                dets = self.detector.detect(color, full=True) if full else self.detector.detect(color)
                err = ""
            except Exception as e:                                       # noqa: BLE001 - keep the page alive
                dets, err = [], "detector failed: " + (str(e).splitlines()[0][:150] if str(e) else e.__class__.__name__)
            ms = (time.time() - t0) * 1000.0
            h, w = f.color.shape[:2]
            with self._lock:
                self._dets = dets
                self._result = {"seq": f.seq, "t": f.t, "detections": [d.to_json() for d in dets], "ms": round(ms, 0),
                                "width": w, "height": h, "error": err, "crop": None if full else getattr(self.detector, "crop", None),
                                "counts": count_tools(dets)}
            self._stop.wait(self.min_gap)

    def result(self):
        """The newest result as JSON-able dict (without masks)."""
        with self._lock:
            return dict(self._result)

    def detections(self):
        """The newest [Detected] with their masks (for the pose step)."""
        with self._lock:
            return list(self._dets), self._result["seq"]
