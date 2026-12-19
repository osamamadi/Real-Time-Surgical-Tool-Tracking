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
from or_dashboard.camera import usb_camera as U                     # noqa: E402
from or_dashboard.collect_usb import UsbCollector, mark_eyes_dataset   # noqa: E402
from or_dashboard.tests.helpers import CROP, INTR, FakeUsbCam, Log   # noqa: E402,F401
import cv2                                               # noqa: E402
import numpy as np                                       # noqa: E402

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
