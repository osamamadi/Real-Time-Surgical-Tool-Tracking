"""refused_pictures.py - keeps the picture of every refused pick or put-down with its reason, so that real cases can be fixed later.

data/reports/refused/<date>_<time>_<ms>_<tool>.png (the untouched colour picture) and a .json of the same name: sentence, reason, clicked pixel, every
detection as a polygon, extra. The newest KEEP cases stay. Writing happens in its own thread; save() never raises and never waits."""
import json
import os
import queue
import re
import threading
import time

import numpy as np

from . import paths

FOLDER = os.path.join(paths.REPORTS, "refused")
KEEP = 500
WAITING_MAX = 8                   # more than this still to write: the new one is dropped (the plan must not wait, the memory must not fill)
NAME = re.compile(r"^\d{8}_\d{6}_\d{3}_[a-z_]+\.(png|json)$")      # only files made here are ever deleted

_jobs = queue.Queue(WAITING_MAX)
_lock = threading.Lock()
_thread = None


def polygons(mask):
    import cv2
    cs, _ = cv2.findContours((mask > 0).astype(np.uint8).copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c.reshape(-1, 2).tolist() for c in cs if len(c) >= 3]


def _plain(o):
    return o.tolist() if isinstance(o, (np.ndarray, np.generic)) else str(o)


def save(color, dets, clicked, pixel, reason, sentence, extra=None, folder=None):
    """Store one refusal. clicked: the detection that was clicked (one of dets) or None. -> the png's path (written a moment later), or None."""
    global _thread
    try:
        if not isinstance(color, np.ndarray) or color.ndim != 3 or not color.size:
            return None
        folder, now = folder or FOLDER, time.time()
        name = re.sub(r"[^a-z_]", "_", str(getattr(clicked, "class_name", None) or "spot").lower())
        base = os.path.join(folder, "%s_%03d_%s" % (time.strftime("%Y%m%d_%H%M%S", time.localtime(now)), int(now * 1000) % 1000, name))
        items = [(getattr(d, "class_name", None), getattr(d, "score", None), getattr(d, "mask", None), d is clicked) for d in dets or []]      # (masks are never changed in place)
        doc = {"time": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(now)), "sentence": sentence, "reason": reason,
               "pixel": None if pixel is None else [float(v) for v in pixel], "extra": dict(extra or {})}
        _jobs.put_nowait((base, color.copy(), items, doc))
        with _lock:
            if _thread is None or not _thread.is_alive():
                _thread = threading.Thread(target=_work, name="refused-pictures", daemon=True)
                _thread.start()
        return base + ".png"
    except Exception:                                             # noqa: BLE001 - queue full, odd input: a picture must never stop a plan
        return None


def wait(timeout=5.0):
    """Until everything is written (tests)."""
    end = time.time() + timeout
    while _jobs.unfinished_tasks and time.time() < end:
        time.sleep(0.01)
    return not _jobs.unfinished_tasks


def _work():
    while True:
        job = _jobs.get()
        try:
            _write(*job)
        except Exception:                                         # noqa: BLE001 - disk full, folder locked: this picture is lost, nothing else
            pass
        finally:
            _jobs.task_done()


def _write(base, color, items, doc):
    import cv2
    folder = os.path.dirname(base)
    os.makedirs(folder, exist_ok=True)
    doc["detections"] = [{"class": c, "score": None if s is None else round(float(s), 3), "clicked": hit,
                          "polygons": polygons(m) if isinstance(m, np.ndarray) and m.ndim == 2 else []} for c, s, m, hit in items]
    ok, png = cv2.imencode(".png", color)
    if not ok:
        return
    with open(base + ".png", "wb") as f:                          # (cv2.imwrite cannot write to every Windows path)
        f.write(png.tobytes())
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1, default=_plain)
    mine = sorted(n for n in os.listdir(folder) if NAME.match(n) and n.endswith(".png"))
    for n in mine[:-KEEP]:
        for path in (os.path.join(folder, n), os.path.join(folder, n[:-4] + ".json")):
            try:
                os.remove(path)
            except OSError:
                pass
