"""Per-class score thresholds for the main page: a detection is drawn AND counted only if score >= its class threshold.

The model runs at MODEL_CONF (0.25) so a slider below the old 0.35 still has detections to show. Values are kept in
or_dashboard/data/thresholds.json and read at start. Only the 6 tool names are kept; anything else in the file is ignored.
"""
import json
import os
import threading

from .detector import CLASSES

MODEL_CONF = 0.25
DEFAULT = 0.35
LOW, HIGH, STEP = 0.25, 0.95, 0.05


def snap(v):
    """Clamp to LOW..HIGH and round to the slider step. Raises ValueError for non-numbers."""
    v = float(v)
    if v != v:                                                   # NaN
        raise ValueError("not a number")
    v = min(HIGH, max(LOW, v))
    return round(round((v - LOW) / STEP) * STEP + LOW, 2)


class Thresholds:
    def __init__(self, path=None):
        self.path = path
        self._lock = threading.Lock()
        self.values = {c: DEFAULT for c in CLASSES}
        self.error = ""
        if path and os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    saved = json.load(f)
                for c in CLASSES:
                    if c in saved:
                        self.values[c] = snap(saved[c])
            except (OSError, ValueError, TypeError, AttributeError) as e:
                self.error = "thresholds.json not read (%s): defaults used" % e.__class__.__name__

    def get(self, name):
        return self.values.get(name, DEFAULT)

    def passes(self, name, score):
        return score >= self.get(name) - 1e-9

    def set(self, values):
        """{class: value} for some classes -> (ok, error). Unknown names are refused; values are snapped to the slider."""
        if not isinstance(values, dict) or not values:
            return False, "no values"
        bad = [k for k in values if k not in CLASSES]
        if bad:
            return False, "unknown class: " + ", ".join(map(str, bad))
        try:
            new = {k: snap(v) for k, v in values.items()}
        except (TypeError, ValueError):
            return False, "values must be numbers"
        with self._lock:
            self.values.update(new)
        return self.save()

    def reset(self):
        with self._lock:
            self.values = {c: DEFAULT for c in CLASSES}
        return self.save()

    def save(self):
        if not self.path:
            return True, ""
        tmp = self.path + ".tmp"
        try:
            os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(dict(self.values), f, indent=1)
            os.replace(tmp, self.path)
            return True, ""
        except OSError as e:
            return False, "cannot save thresholds: %s" % e

    def to_json(self):
        return {"values": dict(self.values), "default": DEFAULT, "min": LOW, "max": HIGH, "step": STEP, "model_conf": MODEL_CONF,
                "error": self.error}
