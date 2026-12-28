"""The shorter heartbeat limit of robot script v10 in REAL time. No robot, no camera.

Load: the PC's real StopChannel beats every 0.25 s while this process runs the detector model back to back (as the dashboard does), encodes
pictures and does Python work. The robot is another computer, so its side runs in ANOTHER PROCESS: the stop thread's rule, with the timeout,
sleep and limits read from setup.script.  Run with the repo's venv (the model needs ultralytics).
"""
import json
import os
import re
import subprocess
import sys
import threading
import time
import unittest

import numpy as np

from or_dashboard import paths
from or_dashboard.arm_move import HB_EVERY_S, StopChannel
from or_dashboard.tests.helpers import free_port
from or_dashboard.tests.test_view_test import Lab, JointRobot
from or_dashboard.tests import test_view_test as TV
from robot.tests.urscript_fake import REPO, ThreadKilled

MODEL = os.path.join(paths.MODELS_DIR, "v2", "surgical_v2_best.pt")
SECONDS = 90.0

ROBOT_RULE = r'''
import json, socket, sys, time
port, read_timeout, nap, seconds = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
s = socket.create_connection(("127.0.0.1", port), timeout=10)
s.settimeout(read_timeout)
buf, age, worst, beats, gap, last = b"", 0, 0, 0, 0.0, None
start = None
while start is None or time.time() - start < seconds:
    if b">" not in buf:
        try:
            buf += s.recv(256)
        except socket.timeout:
            pass
    if b">" in buf:                       # one message per loop turn, as socket_read_string
        buf = buf.split(b">", 1)[1]
        now = time.time()
        if last is None:
            start = now
        else:
            gap = max(gap, now - last)
        last, age, beats = now, 0, beats + 1
    elif start is not None:
        age += 1
        worst = max(worst, age)
        time.sleep(nap)
    time.sleep(0.008)                     # sync()
print(json.dumps({"worst_age": worst, "beats": beats, "longest_gap_s": round(gap, 2)}))
'''


def script_timing():
    with open(os.path.join(REPO, "robot", "versions", "v10", "setup.script"), encoding="utf-8") as f:
        text = f.read()
    body = text[text.index("thread stop_thread():"):text.index("thread force_thread():")]
    return (float(re.search(r'socket_read_string\("stop".*?timeout=([0-9.]+)', body).group(1)),
            float(re.search(r"sleep\(([0-9.]+)\)", body).group(1)),
            int(re.search(r"^global HB_MAX\s*=\s*(\d+)", text, re.M).group(1)),
            int(re.search(r"^global HB_OK\s*=\s*(\d+)", text, re.M).group(1)))


class Load:
    def __init__(self):
        import cv2
        from or_dashboard.detector import Detector
        picture = np.random.default_rng(1).integers(0, 255, (356, 565, 3), np.uint8)
        model = Detector(MODEL)
        model(picture)
        self.stop, self.runs = threading.Event(), 0

        def detect():
            while not self.stop.is_set():
                model(picture)
                self.runs += 1

        def encode():
            while not self.stop.wait(1.0 / 30):
                cv2.imencode(".jpg", picture)

        def python_work():                  # about half of one core of pure Python, in bursts
            while not self.stop.wait(0.05):
                end = time.perf_counter() + 0.05
                while time.perf_counter() < end:
                    sum(i * i for i in range(200))
        self.threads = [threading.Thread(target=f, daemon=True) for f in (detect, encode, python_work)]
        for t in self.threads:
            t.start()

    def close(self):
        self.stop.set()
        for t in self.threads:
            t.join(30)


class BusyPC(unittest.TestCase):
    @unittest.skipUnless(os.path.exists(MODEL), "no model on this PC")
    def test_no_false_stop_while_the_model_runs(self):
        try:
            import ultralytics                                     # noqa: F401
        except ImportError:
            self.skipTest("run with .venv: the model needs ultralytics")
        load = Load()
        self.addCleanup(load.close)
        port = free_port()
        stop = StopChannel("127.0.0.1", port=port, bind="127.0.0.1", log=lambda s: None, hb_every=HB_EVERY_S).start()
        self.addCleanup(stop.close)
        read_timeout, nap, hb_max, hb_ok = script_timing()
        out = subprocess.run([sys.executable, "-c", ROBOT_RULE, str(port), str(read_timeout), str(nap), str(SECONDS)],
                             capture_output=True, text=True, timeout=SECONDS + 60)
        got = json.loads(out.stdout)
        print("\n  %.0f s under load: %d model runs, %d heartbeats, longest gap %.2f s, worst silence %d turns "
              "(a move stops above %d, does not start above %d)" % (SECONDS, load.runs, got["beats"], got["longest_gap_s"], got["worst_age"], hb_max, hb_ok))
        self.assertGreater(load.runs, SECONDS)                     # the model really ran: more than once a second
        self.assertLessEqual(got["worst_age"], hb_ok)


class RealTimeRobot(JointRobot):
    """The fake robot with the stop thread's own timeout and sleeps in real seconds."""

    def socket_read_string(self, name, prefix, suffix, timeout):
        if name != "stop":
            return super().socket_read_string(name, prefix, suffix, timeout)
        import queue
        if self.shutdown:
            raise ThreadKilled()
        self._check_killed()
        try:
            return self.stop_in.get(timeout=timeout)
        except queue.Empty:
            return ""

    def _pause(self, s=0.0005):
        if getattr(threading.current_thread(), "_target_name", "") == "stop_thread":
            self._check_killed()
            if self.shutdown:
                raise ThreadKilled()
            time.sleep(float(s))
            return
        super()._pause(s)


class SilentPC(Lab):
    def test_a_silent_pc_stops_the_arm_in_about_2_seconds(self):
        original, TV.JointRobot = TV.JointRobot, RealTimeRobot
        try:
            s = self.lab(step_s=0.5)                                # one move takes 10 s
        finally:
            TV.JointRobot = original
        self.stop_ch.hb_every = HB_EVERY_S
        time.sleep(1.0)
        out = {}
        t = threading.Thread(target=lambda: out.update(s.move("A")))
        t.start()
        time.sleep(2.0)
        silent_from = time.time()
        s.muted = True
        while not self.robot.stopls and time.time() < silent_from + 8:
            time.sleep(0.01)
        took = time.time() - silent_from
        s.muted = False
        t.join(30)
        print("\n  the arm was stopped %.1f s after the last heartbeat could leave" % took)
        self.assertTrue(1.2 < took < 3.0, took)
        self.assertIn("ERR VIEW stopped", out["reply"])


if __name__ == "__main__":
    unittest.main()
