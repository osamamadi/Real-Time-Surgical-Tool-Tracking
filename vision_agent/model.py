"""The surgical-tool model. It reuses load_model / predict_clean from model_test/FirstWeightsTest/infer_robot.py
exactly as they are (that folder is never modified); this file only loads that script by its path and calls it."""
import importlib.util
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEIGHTS_DIR = os.path.join(REPO, "model_test", "FirstWeightsTest")
INFER_SCRIPT = os.path.join(WEIGHTS_DIR, "infer_robot.py")
DEFAULT_WEIGHTS = "surgical_v2_best.pt"          # YOLO26s-seg, 6 tools, USB camera crops (v1 = old Eyes weights, --weights)


class ModelError(Exception):
    pass


class _Imgsz:
    """Wraps a YOLO model so predict() runs at another imgsz; predict_clean (conf, de-dup, retina masks) stays as it is."""

    def __init__(self, model, imgsz):
        self._m, self._imgsz = model, imgsz
        self.names = model.names

    def predict(self, *a, **k):
        k["imgsz"] = self._imgsz
        return self._m.predict(*a, **k)


def resolve_weights(name):
    """'surgical_v3_stick.pt' -> the file in FirstWeightsTest; a full path is used as it is."""
    if os.path.isfile(name):
        return os.path.abspath(name)
    cand = os.path.join(WEIGHTS_DIR, name)
    if os.path.isfile(cand):
        return cand
    have = sorted(f for f in os.listdir(WEIGHTS_DIR) if f.endswith(".pt")) if os.path.isdir(WEIGHTS_DIR) else []
    raise ModelError("Weights not found: %s (in %s: %s)" % (name, WEIGHTS_DIR, ", ".join(have) or "no .pt files"))


class Detector:
    """detector(image_bgr) -> list of {class_id, class_name, conf, box [x1,y1,x2,y2], mask (bool H x W)}"""

    def __init__(self, weights=DEFAULT_WEIGHTS, conf=0.35, same_class_iou=0.5, imgsz=640):
        if not os.path.isfile(INFER_SCRIPT):
            raise ModelError("Cannot find %s" % INFER_SCRIPT)
        spec = importlib.util.spec_from_file_location("infer_robot", INFER_SCRIPT)
        mod = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(mod)
        except ModuleNotFoundError as e:         # ultralytics missing = running with the wrong Python
            raise ModelError("%s. Run the agent with the repo's venv: .venv\\Scripts\\python -m vision_agent ..." % e)
        self.weights = resolve_weights(weights)
        self.name = os.path.basename(self.weights)
        self.conf, self.iou = conf, same_class_iou
        self._predict = mod.predict_clean
        self._model = mod.load_model(self.weights)
        self.names = dict(self._model.names)
        self.imgsz = imgsz
        if imgsz != 640:                         # predict_clean asks for 640: only the size is changed, nothing else
            self._model = _Imgsz(self._model, imgsz)

    def warm_up(self, shape=(480, 640, 3)):
        """The first prediction is slow (lazy set-up); do it now so the first real frame is not."""
        import numpy as np
        self(np.zeros(shape, np.uint8))

    def __call__(self, image):
        return self._predict(self._model, image, conf=self.conf, same_class_iou=self.iou)
