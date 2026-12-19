"""A stand-in for the RealSense that plays back saved /collect shots (colour.png + depth_mm.png + intrinsics.json).
For trying the control page without the camera (`--camera replay`) and for tests. Same reading interface as
usb_camera.UsbCamera: newest(), wait_new(), alive(), fps, error, describe(), close(). NOT a real camera: the page says
"REPLAY" whenever this is used. Read only: it never writes, moves or renames anything in the folder.
skip_empty=True leaves out the step-0 / empty-tray scenes (folder names ending in _step0 or _empty) and camera_reference.
"""
import glob
import json
import os
import threading
import time

import numpy as np

from .usb_camera import UsbFrame


class ReplayCamera:
    def __init__(self, folder, fps=10.0, hold_s=5.0, say=print, skip_empty=False):
        self.folder, self.fps_wanted, self.hold_s, self.say = folder, fps, hold_s, say
        shots = sorted(glob.glob(os.path.join(folder, "**", "color.png"), recursive=True))
        if skip_empty:
            def empty(p):
                parts = os.path.normpath(p).split(os.sep)
                return "camera_reference" in parts or any(x.endswith(("_step0", "_empty")) for x in parts)
            shots = [p for p in shots if not empty(p)]
        self.shots = [os.path.dirname(p) for p in shots if os.path.exists(os.path.join(os.path.dirname(p), "intrinsics.json"))]
        self._cv = threading.Condition()
        self._latest, self._seq, self._stop = None, 0, False
        self._err = ""
        self.facts = {"camera": "REPLAY of saved pictures", "usb": "-", "color": None, "depth": None, "has_depth": True,
                      "serial": "-", "firmware": "-"}
        self.filters_note = "replay"
        self.depth_min, self.depth_max = 0.15, 1.5
        self.last_error = ""
        self.replay = True
        self.picture_seq = 0                     # seq of the first frame of the picture now on (the page clears old masks)
        self._new_pic = False

    def open(self):
        if not self.shots:
            self._err = "no saved shots in %s" % self.folder
            raise RuntimeError(self._err)
        self._thread = threading.Thread(target=self._run, daemon=True, name="replay-camera")
        self._thread.start()
        return self

    def close(self):
        self._stop = True
        t = getattr(self, "_thread", None)
        if t is not None:
            t.join(2.0)

    def _load(self, d):
        import cv2
        color = cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR)
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        with open(os.path.join(d, "intrinsics.json"), "r", encoding="utf-8") as f:
            intr = json.load(f)
        if color is None:
            raise OSError("cannot read " + d)
        return color, (depth.astype(np.uint16) if depth is not None else None), intr

    def _run(self):
        i, loaded, t_switch = 0, None, 0.0
        while not self._stop:
            now = time.time()
            if loaded is None or now - t_switch > self.hold_s:
                try:
                    loaded = self._load(self.shots[i % len(self.shots)])
                except OSError:
                    loaded = None
                i += 1
                t_switch = now
                self._new_pic = True
                if loaded is None:
                    continue
                self.facts["color"] = (loaded[0].shape[1], loaded[0].shape[0], 30)
                self.facts["depth"] = self.facts["color"]
            color, depth, intr = loaded
            with self._cv:
                self._seq += 1
                if self._new_pic:
                    self.picture_seq, self._new_pic = self._seq, False
                self._latest = UsbFrame(color.copy(), None if depth is None else depth.copy(), now, self._seq, intr)
                self._cv.notify_all()
            time.sleep(1.0 / self.fps_wanted)

    def alive(self):
        return not self._stop and not self._err and getattr(self, "_thread", None) is not None and self._thread.is_alive()

    def newest(self):
        with self._cv:
            return self._latest

    def wait_new(self, after_seq, timeout=3.0):
        end = time.time() + timeout
        with self._cv:
            while self._latest is None or self._latest.seq <= after_seq:
                left = end - time.time()
                if left <= 0 or self._stop:
                    return None
                self._cv.wait(left)
            return self._latest

    def page_url(self):
        return "/usb/color.jpg?n=%d" % self._seq

    @property
    def fps(self):
        return round(self.fps_wanted, 1)

    @property
    def error(self):
        return self._err

    def describe(self):
        f = self.facts
        return {"camera": f["camera"], "usb": f["usb"], "color": f["color"], "depth": f["depth"], "has_depth": True,
                "filters": self.filters_note, "serial": f["serial"], "firmware": f["firmware"], "keepalive": False}
