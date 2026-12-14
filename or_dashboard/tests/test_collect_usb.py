"""/collect with the USB camera (no robot): the tray area drawn once and reused, step 0 and the cards on live frames, every
shot saved as color.png + depth_mm.png (uint16, aligned) + intrinsics.json, the camera-moved warning, the same-scene check, Undo.
The camera is a fake that renders what the CARD shows (colour + a synthetic depth), so the whole chain runs for real."""
import json
import os
import random
import shutil
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard import collect_plan as P                   # noqa: E402
from or_dashboard import usb_camera as U                     # noqa: E402
from or_dashboard.collect_usb import UsbCollector, mark_eyes_dataset   # noqa: E402
from or_dashboard.tests.test_collect6 import BGR             # noqa: E402
import cv2                                               # noqa: E402
import numpy as np                                       # noqa: E402

INTR = {"width": 640, "height": 480, "fx": 610.0, "fy": 610.0, "ppx": 320.0, "ppy": 240.0, "model": "inverse_brown_conrady",
        "coeffs": [0, 0, 0, 0, 0], "depth_scale_m_per_unit": 0.001, "camera": "Intel RealSense D415", "usb": "2.1",
        "filters": U.FILTERS}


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


CROP = [60, 40, 580, 440]


class UsbCollect(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.ppath = os.path.join(self.root, "..", "tool_profiles_usb_test_%d.json" % id(self))
        self.cam = FakeUsbCam()
        self.c = self.make()

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)
        try:
            os.remove(self.ppath)
        except OSError:
            pass

    def make(self, seed=1):
        return UsbCollector(self.cam, Log(), root=self.root, profiles_path=self.ppath, countdown=0.0, gap=0.0,
                            rng=random.Random(seed), plan_enabled=False)

    def shoot(self, c=None):
        c = c or self.c
        self.cam.arrange(c.card)
        self.assertEqual(c.ready(), (True, ""), c.message)
        c.step()

    def step0(self, c=None):
        c = c or self.c
        n = 0
        while c.card and c.card["category"] == "step0":
            n += 1
            self.assertLess(n, 40)
            self.shoot(c)
            if c.state == "confirm0":
                self.assertEqual(c.keep_same(True), (True, ""))
            self.assertEqual(c.state, "ready", c.message)
        return n

    # ------------------------------------------------------------------ the tray area
    def test_the_tray_area_is_drawn_once_saved_and_reused(self):
        c = self.c
        self.assertEqual(c.start(), (True, ""))
        c.step()
        self.assertEqual(c.state, "need_crop")
        self.assertEqual(c.snapshot()["usb"]["need_crop"], True)
        self.assertFalse(c.ready()[0])
        self.assertIn("Draw the tray area", c.ready()[1])
        self.assertFalse(c.set_crop(10, 10, 60, 50)[0])                     # too small
        self.assertEqual(c.set_crop(CROP[2], CROP[3], CROP[0], CROP[1]), (True, ""))   # corners in any order
        self.assertEqual(c.rect, CROP)
        self.assertEqual(c.state, "ready")
        self.assertEqual(c.card["category"], "step0")
        s = c.snapshot()
        self.assertEqual((s["frame"]["crop"], s["frame"]["image"]), (CROP, [640, 480]))
        self.assertTrue(s["picture"].startswith("/usb/color.jpg?n="))
        with open(os.path.join(self.root, "crop.json")) as f:
            self.assertEqual(json.load(f)["rect"], CROP)
        c.stop()
        c2 = self.make()                                                    # the next session: no drawing again
        self.assertEqual(c2.rect, CROP)
        c2.start()
        c2.step()
        self.assertEqual(c2.state, "ready")
        self.assertEqual(c2.redo_crop(), (True, ""))                        # unless you ask for it
        self.assertEqual((c2.state, c2.rect), ("need_crop", None))

    def test_no_depth_is_said_loudly(self):
        self.cam.has_depth = False
        self.assertTrue(any("NO DEPTH" in w for w in self.c.snapshot()["warnings"]))

    # ------------------------------------------------------------------ step 0 and a scene on the live stream
    def go(self):
        self.c.start()
        self.c.step()
        self.c.set_crop(*CROP)

    def test_step0_then_scenes_every_shot_is_colour_depth_intrinsics(self):
        self.go()
        n = self.step0()
        self.assertEqual(n, 7)                                   # an empty tray + the 6 tools
        prof = self.c.profiles
        self.assertIsNone(prof.next_step0())
        e = prof.entry("stick")
        self.assertAlmostEqual(e["length"], P.TOOLS["stick"]["L"], delta=0.15 * P.TOOLS["stick"]["L"])
        self.assertEqual(self.c.card["category"] != "step0", True)
        for _ in range(3):                                                  # three real cards
            self.shoot()
            if self.c.state == "same":
                self.c.keep_same(True)
            self.assertEqual(self.c.state, "ready", self.c.message)
        last = self.c.scenes[-1]
        sd = os.path.join(self.c.day_dir, last["dir"])
        self.assertEqual(sorted(os.listdir(sd)), ["scene.json", "shot_1", "shot_2", "shot_3"])
        self.assertEqual(sorted(os.listdir(os.path.join(sd, "shot_2"))), ["color.png", "depth_mm.png", "intrinsics.json", "shot.json"])
        col = cv2.imread(os.path.join(sd, "shot_2", "color.png"), cv2.IMREAD_UNCHANGED)
        dep = cv2.imread(os.path.join(sd, "shot_2", "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        self.assertEqual((col.shape, col.dtype), ((480, 640, 3), np.uint8))
        self.assertEqual((dep.shape, dep.dtype), ((480, 640), np.uint16))        # 16-bit, the same pixels as the colour
        self.assertTrue(400 <= int(np.median(dep)) <= 450)                       # millimetres
        with open(os.path.join(sd, "shot_2", "intrinsics.json")) as f:
            intr = json.load(f)
        for k in ("fx", "fy", "ppx", "ppy", "width", "height", "depth_scale_m_per_unit", "time", "crop_rect_x0_y0_x1_y1", "filters"):
            self.assertIn(k, intr)
        self.assertEqual(intr["crop_rect_x0_y0_x1_y1"], CROP)
        self.assertEqual(intr["filters"]["hole_filling"], "none")
        with open(os.path.join(sd, "shot_2", "shot.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["camera"], meta["depth"], meta["crop"]["rect_x0_y0_x1_y1"]), ("realsense_d415_usb", "depth_mm.png", CROP))
        self.assertEqual(sorted(t["tool"] for t in meta["truth"]["on_tray"]), sorted(self.c.scenes[-1] and
                         json.load(open(os.path.join(sd, "scene.json")))["card"]["tools"]))
        seqs = {json.load(open(os.path.join(sd, "shot_%d" % k, "intrinsics.json")))["frame_seq"] for k in (1, 2, 3)}
        self.assertEqual(len(seqs), 3)                                           # three different frames of the stream
        rows = open(os.path.join(self.c.day_dir, "index.csv")).read().splitlines()
        self.assertEqual(len(rows), 1 + len(self.c.scenes))
        self.assertIsNotNone(self.c.picture(last["dir"], "shot_1.jpg"))
        self.assertIsNone(self.c.picture("../x", "shot_1.jpg"))
        s = self.c.snapshot()
        self.assertIsNone(s["clean_pct"])                                        # the clean check is off
        self.assertEqual(s["usb"]["fps"], 30.0)
        self.assertEqual(self.c.undo(), (True, ""))                             # Undo as before
        self.assertFalse(os.path.exists(sd))
        # a repeated arrangement is still "the same scene" (the check looks inside the tray area only)
        self.shoot()
        card_before = self.c.card
        self.cam.arrange(self.c.scenes[-1] and card_before)
        self.assertEqual(self.c.state, "ready")

    def test_same_scene_check_works_on_the_live_frames(self):
        self.go()
        self.step0()
        self.shoot()
        self.assertEqual(self.c.state, "ready")
        n = len(self.c.scenes)
        self.c.card = dict(self.c.card)                                         # nobody moved a tool: same card, same picture
        self.assertEqual(self.c.ready(), (True, ""))
        self.c.step()
        self.assertEqual(self.c.state, "same")
        self.assertEqual(self.c.same_why, "picture")
        self.c.keep_same(False)
        self.assertEqual(len(self.c.scenes), n)

    def test_no_hands_out_countdown_ready_takes_the_3_shots_after_a_short_settle(self):
        c = UsbCollector(self.cam, Log(), root=self.root, profiles_path=self.ppath, rng=random.Random(2), plan_enabled=False)
        self.assertEqual((c.countdown, c.gap), (0.3, 0.3))                      # not the robot's 3 s
        c.start()
        t0 = time.monotonic()
        while c.state != "need_crop" and time.monotonic() - t0 < 3:
            c.step()
            time.sleep(0.02)
        self.assertLess(time.monotonic() - t0, 1.0)                               # the start is not 3 s either
        c.set_crop(*CROP)
        self.cam.arrange(c.card)
        self.assertEqual(c.ready(), (True, ""))
        self.assertEqual(c.snapshot()["countdown"]["n"], 1)                       # 0.3 s: the page hides it for usb
        t1 = time.monotonic()
        while c.state != "ready" or len(c.scenes) < 1:
            c.step()
            time.sleep(0.02)
            self.assertLess(time.monotonic() - t1, 5, c.message)
        took = time.monotonic() - t1
        self.assertTrue(0.8 <= took <= 2.0, took)                                 # 0.3 settle + 2 x 0.3 gaps, not 3 s + ...
        self.assertEqual(len(c.scenes), 1)

    # ------------------------------------------------------------------ the camera moved?
    def test_the_camera_moved_warning_compares_with_the_saved_empty_tray_picture(self):
        self.go()
        self.step0()
        self.assertTrue(os.path.isfile(os.path.join(self.root, "camera_reference", "color.png")))
        self.assertTrue(os.path.isfile(os.path.join(self.root, "camera_reference", "depth_mm.png")))
        self.c.stop()

        def session():
            c = self.make(seed=7)
            c.start()
            c.step()
            return c
        c = session()
        self.assertEqual((c.state, c.moved_warning), ("ready", ""))              # nothing moved: no warning
        self.assertFalse(any("camera moved" in w for w in c.snapshot()["warnings"]))
        c.stop()
        self.cam.shift = (7, 4)                                                  # bumped sideways
        c = session()
        self.assertIn("moved", c.moved_warning)
        self.assertIn("px", c.moved_warning)
        self.assertTrue(any("camera moved" in w for w in c.snapshot()["warnings"]))
        self.assertEqual(c.state, "ready")                                       # a warning, not a stop
        c.stop()
        self.cam.shift = (0, 0)
        self.cam.height = 470.0                                                  # raised 30 mm
        c = session()
        self.assertIn("height", c.moved_warning)

    # ------------------------------------------------------------------ old data, helpers
    def test_the_old_eyes_data_is_marked_as_another_camera(self):
        raw = os.path.join(self.root, "raw_eyes")
        os.makedirs(os.path.join(raw, "20261202"))
        self.assertEqual(mark_eyes_dataset(raw), 1)
        with open(os.path.join(raw, "20261202", "CAMERA.json")) as f:
            self.assertIn("Eyes", json.load(f)["camera"])
        self.assertEqual(mark_eyes_dataset(raw), 0)                              # once

    def test_depth_helpers_plane_colour_and_the_live_page_state(self):
        depth = np.full((480, 640), 440, np.uint16)
        pl = U.plane_fit(depth, INTR)
        self.assertAlmostEqual(pl["height_mm"], 440, delta=2)
        self.assertLess(pl["tilt_deg"], 0.5)
        yy = np.mgrid[0:480, 0:640][0]
        z = (440 + (yy - 240) * 440.0 / 610.0 * np.tan(np.radians(5.0))).astype(np.uint16)    # a table tilted 5 degrees
        self.assertAlmostEqual(U.plane_fit(z, INTR)["tilt_deg"], 5.0, delta=0.6)
        depth[:100] = 0
        cm = U.colorize_depth(depth, 300, 700)
        self.assertEqual(int(cm[:100].sum()), 0)                                 # no reading = black
        self.assertGreater(int(cm[200:].sum()), 0)
        live = U.UsbLive(self.cam, crop=lambda: CROP)
        st = live.state()
        self.assertEqual((st["camera"], st["usb"], st["fps"], st["crop"], st["width"]), ("Intel RealSense D415", "2.1", 30.0, CROP, 640))
        self.assertAlmostEqual(st["plane"]["height_mm"], 440, delta=3)
        self.assertTrue(live.color_jpeg().startswith(b"\xff\xd8"))
        self.assertTrue(live.depth_jpeg(300, 700).startswith(b"\xff\xd8"))


if __name__ == "__main__":
    unittest.main()
