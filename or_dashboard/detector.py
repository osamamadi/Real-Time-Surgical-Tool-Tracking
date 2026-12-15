"""The detector behind ONE interface, so the trained YOLO26 drops in later without touching the page.

    detector.info()            -> {"name", "weights", "classes": [...], "loaded": bool, "warning": str, "error": str}
    detector.detect(bgr)       -> [Detected, ...]   (one colour picture, BGR uint8)

Detected = class_id, class_name, score, box [x0, y0, x1, y1] (pixels), polygon [[x, y], ...] (mask outline, pixels)
and mask (bool H x W, kept on this PC only; never sent to the page).

Implementations:
    YoloDetector  any ultralytics segmentation weights. Used today with the FIRST weights (model_test/FirstWeightsTest):
                  3 classes, trained on the Eyes camera (another view), so `info()["warning"]` says so.
    NoDetector    nothing loaded; says why (wrong Python, weights missing ...). The page still shows the live picture.

To plug in a new model: pass `--weights <file.pt>` (a full path, or a file name in model_test/FirstWeightsTest) - or write
another class with these two methods and return it from make_detector().

DetectionLoop runs a detector in a background thread on the newest camera frame (the video itself never waits for it).
"""
import threading
import time
from dataclasses import dataclass, field

import numpy as np

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")   # the 6 rigid tools
TEMPORARY_WEIGHTS = {"surgical_v1_best.pt": "first weights, 3 classes, trained on the Eyes camera",
                     "surgical_v3_stick.pt": "stick only, trained on the Eyes camera"}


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


class NoDetector:
    """Nothing loaded. The reason is shown on the page."""

    def __init__(self, reason):
        self.reason = reason

    def info(self):
        return {"name": "none", "weights": None, "classes": [], "loaded": False, "warning": "", "error": self.reason}

    def detect(self, bgr):
        return []


class YoloDetector:
    """ultralytics segmentation weights, through vision_agent.model.Detector (which uses model_test/FirstWeightsTest/
    infer_robot.py exactly as it is)."""

    def __init__(self, weights, conf=0.35):
        from vision_agent.model import Detector, ModelError            # noqa: F401  (ModelError is raised to the caller)
        self._d = Detector(weights, conf=conf)
        self.weights = self._d.weights
        self.name = self._d.name
        self.classes = [str(v) for _, v in sorted(self._d.names.items())]
        self.conf = conf
        self._d.warm_up()

    def info(self):
        known = {norm_name(c) for c in CLASSES}
        missing = [c for c in CLASSES if norm_name(c) not in {norm_name(x) for x in self.classes}]
        extra = [c for c in self.classes if norm_name(c) not in known]
        why = TEMPORARY_WEIGHTS.get(self.name)
        warning = ""
        if why or missing:
            warning = "TEMPORARY model (%s). Knows %d of the 6 tools%s. Another camera view: expect misses and wrong names." % (
                why or "not trained on USB-camera pictures", len(CLASSES) - len(missing),
                " - not: " + ", ".join(missing) if missing else "")
        if extra:
            warning += (" " if warning else "") + "Unknown class names in the weights: " + ", ".join(extra) + "."
        return {"name": self.name, "weights": self.weights, "classes": self.classes, "loaded": True, "warning": warning,
                "error": "", "conf": self.conf}

    def detect(self, bgr):
        out = []
        for d in self._d(bgr):
            mask = np.asarray(d["mask"], dtype=bool)
            if mask.shape != bgr.shape[:2]:                              # retina masks are full size; be safe
                import cv2
                mask = cv2.resize(mask.astype(np.uint8), (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
            out.append(Detected(int(d["class_id"]), str(d["class_name"]), float(d["conf"]), [float(v) for v in d["box"]],
                                mask_polygon(mask), mask))
        return out


def make_detector(weights=None, conf=0.35, say=print):
    """The detector for this run, or a NoDetector that says why not. Never raises."""
    from vision_agent.model import DEFAULT_WEIGHTS
    try:
        return YoloDetector(weights or DEFAULT_WEIGHTS, conf=conf)
    except Exception as e:                                               # noqa: BLE001 - ModelError, missing ultralytics ...
        reason = str(e).splitlines()[0][:200] if str(e) else e.__class__.__name__
        say("detector: not loaded - " + reason)
        return NoDetector(reason)


class DetectionLoop:
    """Runs `detector` on the newest frame of `camera` again and again, in its own thread."""

    def __init__(self, camera, detector, min_gap=0.05):
        self.camera, self.detector, self.min_gap = camera, detector, min_gap
        self._lock = threading.Lock()
        self._result = {"seq": 0, "t": 0.0, "detections": [], "ms": 0.0, "width": 0, "height": 0, "error": ""}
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
            try:
                dets = self.detector.detect(f.color)
                err = ""
            except Exception as e:                                       # noqa: BLE001 - keep the page alive
                dets, err = [], "detector failed: " + (str(e).splitlines()[0][:150] if str(e) else e.__class__.__name__)
            ms = (time.time() - t0) * 1000.0
            h, w = f.color.shape[:2]
            with self._lock:
                self._dets = dets
                self._result = {"seq": f.seq, "t": f.t, "detections": [d.to_json() for d in dets], "ms": round(ms, 0),
                                "width": w, "height": h, "error": err}
            self._stop.wait(self.min_gap)

    def result(self):
        """The newest result as JSON-able dict (without masks)."""
        with self._lock:
            return dict(self._result)

    def detections(self):
        """The newest [Detected] with their masks (for the pose step)."""
        with self._lock:
            return list(self._dets), self._result["seq"]
