"""Shared test helpers: free ports, waiting, a fake robot status server (port 29999), a fake USB RealSense that draws what a
collect card shows (colour + synthetic depth), the tool colours and seeded step-0 profiles. No robot, no camera, no weights."""
import socket
import threading
import time

import cv2
import numpy as np

from or_dashboard.collect import plan as P
from or_dashboard.camera import usb_camera as U

# ---------------------------------------------------------------------------------------------------------------- waiting, ports


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class FakeDashboard(threading.Thread):
    """The robot's status server on port 29999: one connection per question round."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.state = {"robotmode": "Robotmode: RUNNING", "safetystatus": "Safetystatus: NORMAL",
                      "programState": "PLAYING test.urp"}
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(5)
        self.stop = False

    def run(self):
        self.srv.settimeout(0.2)
        while not self.stop:
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with c:
                f = c.makefile("rw", encoding="utf-8", newline="\n")
                f.write("Connected: Universal Robots Dashboard Server\n")
                f.flush()
                for line in f:
                    f.write(self.state.get(line.strip(), "could not understand: '%s'" % line.strip()) + "\n")
                    f.flush()

    def close(self):
        self.stop = True
        self.srv.close()


# ---------------------------------------------------------------------------------------------------------------- /collect fakes
BGR = {"stick": (70, 70, 75), "scissors": (80, 80, 85), "round box": (90, 110, 20), "scissors_large": (60, 60, 70),
       "scissors_small": (95, 95, 100), "tweezers": (50, 50, 55)}

INTR = {"width": 640, "height": 480, "fx": 610.0, "fy": 610.0, "ppx": 320.0, "ppy": 240.0, "model": "inverse_brown_conrady",
        "coeffs": [0, 0, 0, 0, 0], "depth_scale_m_per_unit": 0.001, "camera": "Intel RealSense D415", "usb": "2.1",
        "filters": U.FILTERS}

CROP = [60, 40, 580, 440]


def seed_profiles(prof, level="good"):
    """Step 0 already done (every tool measured, default-size outlines): the scene tests start at the real cards."""
    prof.data["refs"] = {"light": {"day": "x", "scene": "y"}}
    for t in P.ORDER:
        for f in (P.TOOLS[t]["faces"] or (None,)):
            L, W = float(P.TOOLS[t]["L"]), float(P.TOOLS[t]["W"])
            hull = [list(p) for p in P.hull_poly(t)]
            prof.data["tools"][t if not f else "%s:%s" % (t, f)] = {"light": {
                "length": L, "width": W, "area": L * W, "hull": hull, "polygon": hull,
                "contrast": {"dE": 40.0, "level": level, "glare": 0.0}, "day": "x", "scene": "y"}}


class Log:
    def __init__(self):
        self.lines = []

    def add(self, t):
        self.lines.append(t)


class FakeUsbCam:
    """The camera API of usb_camera.UsbCamera, with frames drawn from the arrangement (`items`, like the card's sketch)."""

    def __init__(self):
        self.items, self.dark = [], False
        self.shift = (0, 0)                      # the whole picture moved by this many px (the camera was bumped)
        self.height = 440.0                      # mm to the table
        self.seq, self.fps, self.error = 0, 30.0, ""
        self.rng = np.random.RandomState(3)
        self.lock = threading.Lock()
        self.has_depth = True

    def arrange(self, card):
        self.items = [dict(i) for i in card["sketch"]]
        self.dark = card.get("background") == "dark"

    def alive(self):
        return True

    def describe(self):
        return {"camera": "Intel RealSense D415", "serial": "TEST123", "firmware": "5.14.0", "usb": "2.1",
                "color": (640, 480, 30), "depth": (640, 480, 30), "has_depth": self.has_depth, "filters": "fake",
                "keepalive": False}

    def page_url(self):
        return "/usb/color.jpg?n=%d" % self.seq

    def _make(self):
        img = np.full((480, 640, 3), (175, 172, 168), np.uint8)
        if self.dark:                                               # the dark matte sheet covers the tray area only
            img[CROP[1]:CROP[3], CROP[0]:CROP[2]] = (30, 30, 30)
        # fixed landmarks outside the tray area (a "pendant", a label), so the camera-moved check has something to see
        cv2.rectangle(img, (5, 5), (130, 32), (120, 90, 60), -1)
        cv2.putText(img, "PENDANT", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 2)
        cv2.rectangle(img, (480, 448), (630, 474), (60, 60, 140), -1)
        cv2.putText(img, "RACK 2", (490, 468), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 2)
        depth = np.full((480, 640), int(self.height), np.uint16)
        for it in sorted(self.items, key=lambda i: i["layer"]):
            t = it["tool"]
            poly = P.place(P.hull_poly(t, None), it["u"], it["v"], it["angle"])
            pts = np.array([[int(round(x)), int(round(y))] for x, y in poly], np.int32)
            cv2.fillPoly(img, [pts], BGR[t])
            cv2.fillPoly(depth, [pts], int(self.height - 12 - 10 * it["layer"]))
        if self.shift != (0, 0):
            M = np.float32([[1, 0, self.shift[0]], [0, 1, self.shift[1]]])
            img = cv2.warpAffine(img, M, (640, 480), borderValue=(60, 60, 60))
            depth = cv2.warpAffine(depth, M, (640, 480), borderValue=0)
        img = np.clip(img.astype(np.int16) + self.rng.normal(0, 1.5, img.shape).astype(np.int16), 0, 255).astype(np.uint8)
        return img, depth

    def newest(self):
        with self.lock:
            img, depth = self._make()
            return U.UsbFrame(img, depth if self.has_depth else None, time.time(), self.seq, dict(INTR))

    def wait_new(self, after_seq, timeout=3.0):
        with self.lock:
            self.seq = max(self.seq, after_seq) + 1
            img, depth = self._make()
            return U.UsbFrame(img, depth if self.has_depth else None, time.time(), self.seq, dict(INTR))
