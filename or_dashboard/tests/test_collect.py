"""/collect against the fake v4 robot over a real socket: LOCATE once, then WATCH only; scenes saved with truth;
same-scene check; undo; targets; and the main screen and /collect never look at the same time.
Clean collection: the camera here draws REAL jpeg pictures (PicCam), so the CLEAN GUARD (white outlines, #n, red / green
axes, yellow frame -> not saved, red stop) and the pixel "same scene" check (Eyes finds nothing) run for real."""
import json
import os
import random
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard import collect_plan as P                # noqa: E402
from or_dashboard.collect import CATEGORIES, Collector       # noqa: E402
from or_dashboard.tests import test_main_screen as TMS       # noqa: E402
import cv2                                               # noqa: E402
import numpy as np                                       # noqa: E402
from or_dashboard import clean_guard                     # noqa: E402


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


class PicCam:
    """The camera feed with REAL jpeg pictures drawn from the fake tray (`tray` = {type: Detection}).
    drawn = Eyes' per-tool drawing (white outline, #n, red + green axis); frame = the yellow search frame + corner dots
    + the white corner numbers (ON by default: the real picture has them); frame_dx shifts the frame; extra(img) draws more;
    drawn_fn() decides `drawn` per grab (robot/versions/v5: WATCH pictures drawn, SNAP clean). Every grab has a little sensor
    noise, a small brightness change and a new phase of the tools' checkered texture (the moire the real camera shows)."""

    def __init__(self, tray, drawn_fn=None):
        self.tray, self.n, self.jpeg = tray, 0, None
        self.drawn, self.frame, self.broken, self.drawn_fn = False, True, False, drawn_fn
        self.frame_dx, self.extra = 0, None
        self.rng = np.random.RandomState(5)

    @staticmethod
    def uv(d):
        return int(426 + d.y * 1.5), int(240 + (d.x + 300) * 1.5)

    def _render(self):
        img = np.full((480, 853, 3), (150, 120, 85), np.uint8)               # a bluish tray
        ph = self.rng.randint(0, 6, 2)
        yy, xx = np.mgrid[0:480, 0:853]
        check = ((((xx + ph[0]) // 6) + ((yy + ph[1]) // 6)) % 2 * 36 - 18).astype(np.int16)[..., None]
        drawn = self.drawn_fn() if self.drawn_fn else self.drawn
        for i, d in enumerate(self.tray.values(), 1):
            u, v = self.uv(d)
            layer = np.zeros(img.shape[:2], np.uint8)
            if d.type == 3:                                                  # round box: teal disc
                cv2.circle(layer, (u, v), 40, 255, -1)
                col = (90, 110, 20)                                          # darker than the tray
            else:                                                            # stick / scissors: a bar
                a = np.radians(d.yaw)
                dx, dy = int(80 * np.cos(a)), int(80 * np.sin(a))
                cv2.line(layer, (u - dx, v + dy), (u + dx, v - dy), 255, 10 if d.type == 1 else 14)
                col = (200, 200, 190)                                        # bright metal
            m = layer > 0
            img[m] = np.clip(np.array(col, np.int16) + check[m], 0, 255).astype(np.uint8)
            if drawn:
                cv2.circle(img, (u, v), 55, (255, 255, 255), 2)
                cv2.putText(img, "#%d" % i, (u + 8, v - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                cv2.line(img, (u, v), (u + 60, v), (50, 40, 200), 2)         # red axis (BGR)
                cv2.line(img, (u, v), (u, v + 60), (40, 200, 50), 2)         # green axis
        if self.frame:
            dx = self.frame_dx
            corners = [(43 + dx, 24), (810 + dx, 24), (810 + dx, 456), (36 + dx, 451)]
            cv2.polylines(img, [np.array(corners, np.int32)], True, (60, 220, 230), 2)
            for q in corners:
                cv2.circle(img, q, 5, (60, 220, 230), -1)
            for t, pos in (("1", (50, 18)), ("2", (818, 18)), ("3", (818, 450)), ("4", (14, 448))):
                cv2.putText(img, t, (pos[0] + dx, pos[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if self.extra:
            self.extra(img)
        img = np.clip(img.astype(np.int16) + self.rng.normal(0, 2, img.shape).astype(np.int16)
                      + self.rng.randint(-3, 4), 0, 255).astype(np.uint8)
        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()

    fail_grabs = 0                                        # the next N grabs give no picture (the Eyes image server stalls)
    last_error = ""

    def grab(self):
        if self.fail_grabs > 0:
            self.fail_grabs -= 1
            self.last_error = "timed out (the Eyes box accepts or ignores the request but does not answer)"
            return False
        self.last_error = ""
        self.n += 1
        self.jpeg = b"\xff\xd8not-a-jpeg" if self.broken else self._render()
        return True

    def latest(self):
        return (self.jpeg, self.n) if self.n else (None, None)

    def page_url(self):
        return "/camera.jpg?n=%d" % self.n


class Collect(unittest.TestCase):
    tearDown_ = TMS.MainScreen.tearDown

    def setUp(self):
        TMS.MainScreen.setUp(self)
        self.eyes = self.cam                                  # what the fake robot's Eyes sees (tools dict)
        self.pic = PicCam(self.eyes.tools)                    # the camera picture feed: real pictures, no drawing
        self.root = tempfile.mkdtemp()
        self.profiles_path = os.path.join(tempfile.mkdtemp(), "tool_profiles.json")
        self.c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                           rng=random.Random(1), pic_pause=0.0, profiles_path=self.profiles_path, plan_enabled=False)
        seed_profiles(self.c.profiles)
        self.c.profiles.save()                                # a restarted Collector reads the same file
        self.m.collector = self.c

    def tearDown(self):
        self.tearDown_()
        shutil.rmtree(self.root, ignore_errors=True)

    def sent(self):
        return [c for c in self.robot.got if c in ("LOCATE", "WATCH") or c.startswith(("HOVER", "HOME", "PLACE"))]

    def scene(self):
        self.assertEqual(self.c.ready(), (True, ""))
        self.c.step()

    def written(self):
        day = os.path.join(self.root, self.c.day)
        return [x for x in os.listdir(day) if x.startswith("scene_")] if os.path.isdir(day) else []

    def test_locate_once_then_watch_only_and_saved_with_truth(self):
        self.assertEqual(self.c.start(), (True, ""))
        self.c.step()                                        # countdown over: the first look
        self.assertEqual(self.sent(), ["LOCATE"])
        self.assertEqual(self.c.state, "ready")
        card = self.c.card
        self.scene()
        self.assertEqual(self.sent(), ["LOCATE", "WATCH", "WATCH", "WATCH"])
        day = os.path.join(self.root, self.c.day)
        d = [x for x in os.listdir(day) if x.startswith("scene_")]
        self.assertEqual(len(d), 1)
        self.assertTrue(self.c.message.startswith("Saved \u2713 scene 1"))
        with open(os.path.join(day, "index.csv")) as f:
            rows = f.read().splitlines()
        self.assertEqual(len(rows), 2)                       # header + this scene
        self.assertIn(d[0], rows[1])
        with open(os.path.join(day, d[0], "scene.json")) as f:
            sk = json.load(f)["card"]["sketch"]
        self.assertEqual(sorted(t["tool"] for t in sk), sorted(card["tools"]))   # the sketch = the truth
        self.assertTrue(d[0].startswith("scene_001_" + card["category"]))
        files = sorted(os.listdir(os.path.join(day, d[0])))
        self.assertEqual(files, ["scene.json", "shot_1.jpg", "shot_1.json", "shot_1_crop.jpg", "shot_2.jpg",
                                 "shot_2.json", "shot_2_crop.jpg", "shot_3.jpg", "shot_3.json", "shot_3_crop.jpg"])
        with open(os.path.join(day, d[0], "shot_2.json")) as f:
            meta = json.load(f)
        self.assertEqual(meta["card"], card["title"])
        self.assertEqual(sorted(t["tool"] for t in meta["truth"]["on_tray"]), sorted(card["tools"]))
        self.assertEqual((meta["picture"], meta["picture_tag_from"], meta["clean_method"]),
                         ("clean", "pixels", "eyes_task_clean"))
        self.assertEqual((meta["clean_check"]["white"], meta["clean_check"]["red"], meta["clean_check"]["green"],
                          meta["clean_check"]["yellow"]), (0, 0, 0, 0))
        self.assertEqual(len(meta["eyes"]["items"]), 3)      # the fake tray: 3 tools seen
        self.assertIn(meta["scene"], ("overlap", "touching", "apart"))
        s = self.c.snapshot()
        self.assertEqual((s["scenes"], s["pictures"], s["saved_n"]), (1, 3, 1))
        self.assertTrue(s["picture"].startswith("/collect/pic?scene=scene_001_"))
        self.assertIsNotNone(self.c.picture(d[0], "shot_1.jpg"))
        self.assertIsNone(self.c.picture("../x", "shot_1.jpg"))

    def test_same_scene_is_caught_then_keep_or_discard(self):
        self.c.start()
        self.c.step()
        self.scene()
        self.scene()                                          # nothing moved on the fake tray
        self.assertEqual(self.c.state, "same")
        self.assertEqual(self.c.keep_same(False), (True, ""))
        self.assertEqual(len(self.c.scenes), 1)
        self.scene()
        self.assertEqual(self.c.keep_same(True), (True, ""))
        self.assertEqual(len(self.c.scenes), 2)
        del self.eyes.tools[1]                                # now really rearranged
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 3))

    def test_undo_deletes_the_last_scene(self):
        self.c.start()
        self.c.step()
        self.scene()
        self.assertEqual(self.c.undo(), (True, ""))
        self.assertEqual(sorted(os.listdir(os.path.join(self.root, self.c.day))),
                         ["SESSION_NOTES.md", "frame.json", "index.csv"])
        with open(os.path.join(self.root, self.c.day, "index.csv")) as f:
            self.assertEqual(len(f.read().splitlines()), 1)  # only the header left
        self.assertEqual(self.c.snapshot()["scenes"], 0)
        self.assertFalse(self.c.undo()[0])

    def test_save_failure_is_red_and_stops(self):
        self.c.start()
        self.c.step()

        def broken(p):
            raise OSError("disk full")
        self.c._write = broken
        self.scene()
        s = self.c.snapshot()
        self.assertEqual(s["state"], "stopped")
        self.assertTrue(s["save_error"])
        self.assertIn("SAVE FAILED: disk full", s["message"])

    def test_sketch_layouts_fit_in_the_crop_and_follow_the_relations(self):
        area = (73, 54, 780, 421)
        rng = random.Random(7)
        n_ok = 0
        for cat in P.MULTI:
            for _ in range(12):
                sp = P.make_spec(cat, rng)
                self.assertIsNotNone(sp, cat)
                sk = P.layout(sp, area, self.c.profiles, rng)
                if sk is None:                                 # a card that does not fit is simply not used
                    continue
                n_ok += 1
                self.assertEqual(sorted(t["tool"] for t in sk), sorted(sp.tools), cat)
                lv = sp.layers()
                for t in sk:
                    poly = P.place(P.hull_poly(t["tool"], self.c.profiles, t.get("face")), t["u"], t["v"], t["angle"])
                    self.assertTrue(P._poly_in(poly, area, 0.6), (cat, t["tool"]))      # inside the crop
                    self.assertEqual(t["layer"], lv[t["tool"]])
                for r in sp.relations:
                    a = next(t for t in sk if t["tool"] == r["a"])
                    b = next(t for t in sk if t["tool"] == r["b"])
                    pa = P.place(P.hull_poly(a["tool"], self.c.profiles, a.get("face")), a["u"], a["v"], a["angle"])
                    pb = P.place(P.hull_poly(b["tool"], self.c.profiles, b.get("face")), b["u"], b["v"], b["angle"])
                    gap = P.sat_gap(pa, pb)
                    if r["kind"] == "touching":
                        self.assertTrue(-0.2 <= gap <= 4.5, (r, gap))
                    else:
                        self.assertLess(gap, 0, r)                                      # lies on / goes through: overlaps
                        self.assertGreater(a["layer"], b["layer"])
        self.assertGreater(n_ok, 40)

    def test_targets_and_balanced_cards(self):
        self.assertEqual(self.c.targets, {"seen": 60, "top": 12, "under": 12, "alone": 6, "empty": 5})
        self.assertEqual(self.c.set_target("seen", 3), (True, ""))
        self.assertEqual(self.c.targets["seen"], 3)
        self.assertFalse(self.c.set_target("nonsense", 3)[0])
        with open(self.profiles_path) as f:
            self.assertEqual(json.load(f)["targets"]["tools"]["seen"], 3)          # kept for the next day
        for k in list(self.c.targets):
            self.c.set_target(k, 0)
        for k in P.CAT_MIN:
            self.c.set_target(k, 0)
        self.assertIsNone(self.c.next_card())                                       # everything reached
        self.c.set_target("empty", 2)
        self.assertEqual(self.c.next_card()["category"], "empty")
        self.c.set_target("empty", 0)
        self.c.set_target("alone", 2)
        card = self.c.next_card()
        self.assertEqual((card["category"], len(card["tools"])), ("alone", 1))

    def test_main_screen_and_collect_exclude_each_other(self):
        self.assertEqual(self.c.start(), (True, ""))
        ok, why = self.m.start()
        self.assertFalse(ok)
        self.assertIn("/collect", why)
        self.assertFalse(self.m.snapshot()["can_start"])
        self.c.stop()
        self.assertTrue(self.m.start()[0])
        ok, why = self.c.start()
        self.assertFalse(ok)
        self.assertIn("main screen", why)

    def test_arm_moved_stops_with_nothing_moved(self):
        self.c.start()
        self.c.step()
        self.robot.at_pose = False                            # someone moved the arm
        self.scene()
        self.assertEqual(self.c.state, "stopped")
        self.assertIn("Arm moved", self.c.message)
        self.assertEqual(self.sent(), ["LOCATE", "WATCH"])    # the robot refused the WATCH: no travel
        self.assertEqual(self.c.scenes, [])


    # ------------------------------------------------------------------ clean guard
    def test_drawn_picture_is_not_saved_red_stop(self):
        self.c.start()
        self.c.step()
        self.assertEqual(self.c.state, "ready")
        self.pic.drawn = True                                 # Eyes draws again
        self.scene()
        s = self.c.snapshot()
        self.assertEqual(s["state"], "stopped")
        self.assertIn("white", s["not_clean"]["found"])
        self.assertTrue(s["not_clean"]["reason"])
        self.assertEqual(s["not_clean"]["shot"], 1)
        self.assertTrue(s["message"].startswith("Picture not clean"))
        self.assertTrue(s["save_error"])
        self.assertEqual(self.c.scenes, [])
        self.assertEqual(self.written(), [])                 # not even a folder for the rejected scene
        self.assertEqual(self.sent(), ["LOCATE", "WATCH"])    # stopped at the first bad shot
        self.assertIn("_rejected", s["picture"])              # the page shows the rejected picture ...
        self.assertTrue(self.c.picture("_rejected", "shot_1.jpg").startswith(b"\xff\xd8"))   # ... from memory only
        self.pic.drawn = False
        self.assertEqual(self.c.start(), (True, ""))          # fixed: Start again clears the red box
        self.assertIsNone(self.c.snapshot()["not_clean"])

    def test_drawn_first_look_stops_before_any_scene(self):
        self.pic.drawn = True
        self.c.start()
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["not_clean"]["shot"]), ("stopped", 0))
        self.assertEqual(self.sent(), ["LOCATE"])
        self.assertEqual(self.c.scenes, [])

    def test_frame_found_once_saved_and_every_shot_saved_twice_original_and_crop(self):
        self.c.start()
        self.c.step()                                         # the first picture: the frame is detected, once
        day = os.path.join(self.root, self.c.day)
        with open(os.path.join(day, "frame.json")) as f:
            fr = json.load(f)
        want = [(43, 24), (810, 24), (810, 456), (36, 451)]
        for got, w in zip(fr["corners"], want):
            self.assertLessEqual(max(abs(got[0] - w[0]), abs(got[1] - w[1])), 1.5)
        x0, y0, x1, y1 = fr["crop_rect_x0_y0_x1_y1"]
        self.assertEqual((fr["margin_px"], fr["image"]), (12, [853, 480]))
        self.assertTrue(53 <= x0 <= 57 and 34 <= y0 <= 38 and 796 <= x1 <= 800 and 437 <= y1 <= 441, (x0, y0, x1, y1))
        self.assertIn("Search frame", open(os.path.join(day, "SESSION_NOTES.md"), encoding="utf-8").read())
        self.scene()
        d = os.path.join(day, self.c.scenes[0]["dir"])
        orig = cv2.imread(os.path.join(d, "shot_2.jpg"))
        crop = cv2.imread(os.path.join(d, "shot_2_crop.jpg"))
        self.assertEqual(orig.shape[:2], (480, 853))                      # the original keeps the frame
        self.assertEqual(crop.shape[:2], (y1 - y0, x1 - x0))              # the training picture = inside the frame
        with open(os.path.join(d, "shot_2.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["crop"]["rect_x0_y0_x1_y1"], meta["training_picture"]),
                         ([x0, y0, x1, y1], "shot_2_crop.jpg"))
        self.assertEqual(meta["clean_check"]["where"], "inside the crop (corner numbers ignored)")
        self.assertEqual(clean_guard.check(open(os.path.join(d, "shot_2.jpg"), "rb").read())["clean"], False)  # whole: frame
        self.assertTrue(clean_guard.check(open(os.path.join(d, "shot_2_crop.jpg"), "rb").read())["clean"])      # crop: clean

    def test_marks_outside_the_crop_are_ignored_inside_are_drawing(self):
        def outside(img):
            cv2.circle(img, (20, 240), 12, (255, 255, 255), 2)           # left of the crop (x0 is about 55)
            cv2.putText(img, "#9", (5, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self.pic.extra = outside
        self.c.start()
        self.c.step()
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        for name, f in (("white", lambda i: cv2.circle(i, (300, 100), 30, (255, 255, 255), 2)),
                        ("yellow", lambda i: cv2.line(i, (200, 300), (260, 300), (60, 220, 230), 3)),
                        ("green", lambda i: cv2.line(i, (400, 300), (400, 360), (40, 200, 50), 3))):
            self.pic.extra = f
            self.scene()
            s = self.c.snapshot()
            self.assertEqual(s["state"], "stopped", name)
            self.assertIn(name, s["not_clean"]["found"])
            self.assertEqual(len(self.c.scenes), 1)
            self.pic.extra = None
            self.assertEqual(self.c.start(), (True, ""))
            self.c.step()                                     # the first look again (no mark now)
        self.assertEqual(len(self.c.scenes), 1)

    def test_no_frame_in_the_first_picture_stops(self):
        self.pic.frame = False
        self.c.start()
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["not_clean"]["found"]), ("stopped", ["no frame"]))

    def test_frame_moved_later_stops_and_nothing_is_saved(self):
        self.c.start()
        self.c.step()
        self.pic.frame_dx = 15
        self.scene()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["not_clean"]["found"]), ("stopped", ["frame moved"]))
        self.assertEqual(self.written(), [])

    def test_a_different_frame_than_todays_saved_one_is_refused_at_the_next_start(self):
        self.c.start()
        self.c.step()
        self.c.stop()
        self.pic.frame_dx = 20
        self.assertEqual(self.c.start(), (True, ""))
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["not_clean"]["found"]), ("stopped", ["frame differs"]))

    def test_unreadable_picture_fails_closed(self):
        self.c.start()
        self.c.step()
        self.pic.broken = True
        self.scene()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["not_clean"]["found"]), ("stopped", ["unreadable"]))
        self.assertEqual(self.c.scenes, [])

    def test_a_scene_whose_later_shot_is_drawn_saves_none_of_it(self):
        self.c.start()
        self.c.step()
        n = [0]

        def third_is_drawn():
            n[0] += 1
            return n[0] == 3                                  # grabs of this scene: 1, 2 clean, 3 drawn
        self.pic.drawn_fn = third_is_drawn
        self.scene()
        self.assertEqual(self.c.snapshot()["not_clean"]["shot"], 3)
        self.assertEqual(self.c.scenes, [])
        self.assertEqual(self.written(), [])                 # not even a folder for the rejected scene

    def test_no_clean_check_no_collecting(self):
        import types
        c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                      guard=types.SimpleNamespace(available=lambda: (False, "needs numpy"), VERSION=1))
        self.assertEqual(c.start(), (False, "needs numpy"))
        self.assertFalse(c.active)

    # ------------------------------------------------------------------ Eyes finds nothing: same scene = the picture
    def blind(self):
        self.eyes.observe = lambda: []                        # Eyes lists no tool (ERR WATCH no_object); the tools are there

    def test_eyes_blind_clean_scenes_are_saved_and_same_scene_uses_the_picture(self):
        self.blind()
        self.c.start()
        self.c.step()
        self.scene()                                          # scene 1: Eyes lists nothing, the picture is clean
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        self.assertTrue(self.c.message.startswith("Saved"))
        d = os.path.join(self.root, self.c.day, self.c.scenes[0]["dir"])
        with open(os.path.join(d, "shot_1.json")) as f:
            self.assertEqual(json.load(f)["eyes"]["items"], [])
        self.assertEqual(self.sent(), ["LOCATE", "WATCH", "WATCH", "WATCH"])
        log = " | ".join(self.src.log.tail(100))
        self.assertIn("ERR LOCATE no_object", log)              # 0 items = a normal, successful look here
        self.assertIn("ERR WATCH no_object", log)
        self.scene()                                          # nothing moved: same picture
        self.assertEqual((self.c.state, self.c.snapshot()["same_why"]), ("same", "picture"))
        self.assertEqual(self.c.keep_same(False), (True, ""))
        self.assertEqual(len(self.c.scenes), 1)
        self.eyes.tools[2].y += 90.0                          # a tool really moved (135 px)
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 2))

    def test_eyes_blind_an_empty_tray_after_tools_is_a_different_picture(self):
        self.blind()
        self.c.start()
        self.c.step()
        self.scene()
        self.eyes.tools.clear()
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 2))

    def test_same_picture_is_still_caught_after_a_restart_of_the_program(self):
        self.blind()
        self.c.start()
        self.c.step()
        self.scene()
        self.c.stop()
        c2 = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                       rng=random.Random(3), profiles_path=self.profiles_path, plan_enabled=False)
        self.assertEqual(c2.start(), (True, ""))
        self.assertEqual(len(c2.scenes), 1)
        self.assertIsNone(c2.scenes[0]["sig"])                # nothing in memory: read back from shot_k.jpg
        c2.step()
        c2.ready()
        c2.step()
        self.assertEqual((c2.state, c2.same_why), ("same", "picture"))

    def test_a_global_brightness_change_is_not_a_moved_tool(self):
        a = clean_guard.signature([self.pic._render() for _ in range(3)])

        def brighter(jpeg):
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1).astype(np.int16) + 14
            return cv2.imencode(".jpg", np.clip(img, 0, 255).astype(np.uint8))[1].tobytes()
        same, n = clean_guard.same_picture(a, clean_guard.signature([brighter(self.pic._render()) for _ in range(3)]))
        self.assertTrue(same, n)

    def test_the_guard_each_sign_alone_and_bright_metal_is_fine(self):
        def jpg(f):
            img = np.full((480, 853, 3), (150, 120, 85), np.uint8)
            f(img)
            return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
        white = (255, 255, 255)
        cases = {
            "white": lambda i: (cv2.circle(i, (300, 200), 50, white, 2), cv2.putText(i, "#2", (350, 190), 0, 0.8, white, 2)),
            "red": lambda i: cv2.line(i, (300, 200), (380, 200), (50, 40, 200), 3),
            "green": lambda i: cv2.line(i, (300, 200), (300, 280), (40, 200, 50), 3),
            "yellow": lambda i: cv2.rectangle(i, (43, 24), (810, 456), (60, 220, 230), 2),
        }
        for sign, f in cases.items():
            v = clean_guard.check(jpg(f))
            self.assertEqual((v["clean"], sign in v["found"]), (False, True), (sign, v))

        def shiny(i):
            cv2.rectangle(i, (300, 200), (330, 215), (255, 255, 255), -1)      # a solid bright highlight
            cv2.circle(i, (500, 250), 40, (170, 175, 165), -1)                 # a grey metal disc
        self.assertTrue(clean_guard.check(jpg(shiny))["clean"])
        self.assertTrue(clean_guard.check(jpg(lambda i: None))["clean"])


    # ------------------------------------------------------------------ 0 items = Eyes drew nothing: relaxed check
    def glare(self, img):
        for i in range(8):                                    # thin bright strokes on shiny metal, inside the crop
            cv2.line(img, (300 + 15 * i, 150), (300 + 15 * i, 215), (255, 255, 255), 2)

    def test_robot_0_items_glare_is_not_a_drawing_and_the_answer_is_saved(self):
        self.blind()
        self.pic.extra = self.glare
        self.c.start()
        self.c.step()
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        d = os.path.join(self.root, self.c.day, self.c.scenes[0]["dir"])
        with open(os.path.join(d, "shot_2.json")) as f:
            meta = json.load(f)
        self.assertIn("ERR WATCH no_object", meta["robot_answer"])
        self.assertEqual(meta["robot_items"], 0)
        self.assertTrue(meta["clean_check"]["mode"].startswith("relaxed"))
        self.assertEqual(meta["clean_check"]["decided_by"], ["red", "green"])
        self.assertGreater(meta["clean_check"]["white"], 60)            # the glare is measured and saved ...
        self.assertEqual((meta["clean_check"]["red"], meta["clean_check"]["green"]), (0, 0))   # ... but not judged

    def test_robot_0_items_red_green_axes_still_stop(self):
        self.blind()
        self.pic.extra = lambda i: (cv2.line(i, (300, 200), (360, 200), (50, 40, 200), 3),
                                    cv2.line(i, (300, 200), (300, 260), (40, 200, 50), 3))
        self.c.start()
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual(s["state"], "stopped")
        self.assertEqual(sorted(s["not_clean"]["found"]), ["green", "red"])

    def test_robot_items_above_0_keep_the_full_strict_check(self):
        self.pic.extra = self.glare                           # the same glare, but the robot listed 3 tools
        self.c.start()
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual(s["state"], "stopped")
        self.assertIn("white", s["not_clean"]["found"])
        self.pic.extra = None
        self.assertEqual(self.c.start(), (True, ""))
        self.c.step()
        self.scene()                                          # a clean picture with 3 items: strict, saved
        d = os.path.join(self.root, self.c.day, self.c.scenes[0]["dir"])
        with open(os.path.join(d, "shot_1.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["clean_check"]["mode"], meta["robot_items"]), ("strict", 3))
        self.assertEqual(meta["clean_check"]["decided_by"], ["white", "red", "green", "yellow"])
        self.assertIn("OK WATCH items=3", meta["robot_answer"])

    def test_corner_number_reaching_into_the_crop_is_ignored_in_the_strict_check(self):
        self.pic.extra = lambda i: cv2.putText(i, "4", (45, 444), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        self.c.start()
        self.c.step()
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))      # strict (3 items) and still clean
        fr = clean_guard.find_frame(self.pic._render())
        self.assertGreater(clean_guard.check(self.pic._render(), clean_guard.crop_rect(fr), None, 3)["signs"]["white"], 0)   # it does reach in

    def test_the_real_first_picture_of_2_dec_passes_when_the_robot_says_0_items(self):
        path = os.path.join(os.path.dirname(__file__), "data", "real_clean_glare_20261202.jpg")
        with open(path, "rb") as f:
            real = f.read()
        fr = clean_guard.find_frame(real)
        self.assertIsNotNone(fr)
        self.assertEqual(clean_guard.crop_rect(fr), [72, 59, 738, 372])
        v = clean_guard.check(real, clean_guard.crop_rect(fr), clean_guard.corner_zones(fr), 0)
        self.assertTrue(v["clean"], v)
        self.assertGreater(v["signs"]["white"], 40)           # it has the glare that made the old check cry wolf

        class Real(PicCam):
            def _render(self):
                return real
        self.blind()
        self.pic = Real(self.eyes.tools)
        self.c.camera_of = lambda: self.pic
        self.c.start()
        self.c.step()
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1), self.c.message)


    # ------------------------------------------------------------------ no camera picture: retries, reasons, no partial scene
    def log_text(self):
        return "\n".join(self.src.log.tail(400))

    def test_a_stalled_camera_server_is_retried_and_the_picture_comes(self):
        self.c.start()
        self.c.step()
        self.pic.fail_grabs = 2                               # 2 misses, the 3rd fetch works
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        self.assertEqual(self.sent(), ["LOCATE", "WATCH", "WATCH", "WATCH"])     # no extra look needed
        self.assertIn("no picture after WATCH, try 1/3: timed out", self.log_text())
        self.assertIn("picture came on try 3/3", self.log_text())

    def test_three_misses_then_one_new_look_gets_the_picture(self):
        self.c.start()
        self.c.step()
        self.pic.fail_grabs = 3                               # all fetches of the first look fail ...
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        self.assertEqual(self.sent(), ["LOCATE", "WATCH", "WATCH", "WATCH", "WATCH"])   # ... so ONE more WATCH
        self.assertIn("still no picture, looking once more", self.log_text())

    def test_no_picture_at_all_saves_nothing_and_says_why(self):
        self.c.start()
        self.c.step()
        self.pic.fail_grabs = 99
        self.scene()
        s = self.c.snapshot()
        self.assertEqual((s["state"], s["scenes"]), ("ready", 0))
        self.assertIn("NOT saved", s["message"])
        self.assertIn("timed out", s["message"])
        self.assertIn("3 fetches + 1 new look", s["message"])
        self.assertEqual(self.written(), [])
        self.assertEqual(self.sent(), ["LOCATE", "WATCH", "WATCH"])             # 1 look + 1 more look, then it gives up
        self.assertIn("scene not saved: no camera picture", self.log_text())
        self.pic.fail_grabs = 0
        self.scene()                                          # the server is back: the next scene works
        self.assertEqual(len(self.c.scenes), 1)

    def test_a_scene_never_keeps_only_some_pictures(self):
        self.c.start()
        self.c.step()
        n = [0]
        real = self.pic.grab

        def third_picture_never_comes():
            n[0] += 1
            if n[0] >= 3:                                     # grabs of this scene: 1, 2 fine, then the server stalls
                self.pic.last_error = "connection refused (nothing listens on the Eyes box's image port 4444: its image server is down)"
                return False
            return real()
        self.pic.grab = third_picture_never_comes
        self.scene()
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 0))
        self.assertEqual(self.written(), [])                  # not even a scene with 2 of 3 pictures
        self.assertIn("connection refused", self.c.message)

    def test_no_picture_after_the_first_look_stops_at_once(self):
        self.pic.fail_grabs = 99
        self.c.start()
        self.c.step()
        s = self.c.snapshot()
        self.assertEqual(s["state"], "stopped")
        self.assertIn("No camera picture after the first look", s["message"])

    def test_camera_errors_are_explained_in_plain_words(self):
        import socket
        import urllib.error
        from or_dashboard.camera import explain
        self.assertIn("timed out", explain(socket.timeout("timed out")))
        self.assertIn("timed out", explain(urllib.error.URLError(socket.timeout("timed out"))))
        self.assertIn("image server is down", explain(urllib.error.URLError(ConnectionRefusedError(10061, "refused"))))


class CollectSnapV5(unittest.TestCase):
    """robot/versions/v5: every shot = WATCH + SNAP; the SNAP picture (no Eyes drawing) IS the shot; the drawn WATCH picture is
    not saved."""

    def setUp(self):
        from or_dashboard.monitor import Monitor
        from or_dashboard.sources import LookLog, RobotSource
        from or_dashboard.store import Store
        from or_dashboard.tests.test_armguide import FakeRobotV3
        from or_dashboard.tests.test_robot import FakeDashboard, free_port, wait_for
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(None)
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        eyes = TMS.Camera()
        self.robot = FakeRobotV3(self.robot_port, eyes, version="v5-snap", move_time=0.02)
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["ready"] and self.src.version == "v5-snap"))
        store = Store(":memory:")
        store.save_kit(TMS.KIT)
        self.m = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        # WATCH / LOCATE pictures carry Eyes' drawing, the SNAP picture does not
        self.pic = PicCam(eyes.tools, drawn_fn=lambda: self.robot.got[-1] != "SNAP")
        self.root = tempfile.mkdtemp()
        self.c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                           rng=random.Random(2), profiles_path=os.path.join(tempfile.mkdtemp(), "tool_profiles.json"),
                           plan_enabled=False)
        seed_profiles(self.c.profiles)

    def tearDown(self):
        self.src.close()
        self.dash.close()
        shutil.rmtree(self.root, ignore_errors=True)

    def test_watch_then_snap_and_clean_saved(self):
        self.c.start()
        self.c.step()
        self.c.ready()
        self.c.step()
        cmds = [c for c in self.robot.got if c in ("LOCATE", "WATCH", "SNAP")]
        # the first look (LOCATE) is followed by a SNAP too: its picture is the check that the clean task draws nothing
        self.assertEqual(cmds, ["LOCATE", "SNAP", "WATCH", "SNAP", "WATCH", "SNAP", "WATCH", "SNAP"])
        day = os.path.join(self.root, self.c.day)
        d = [x for x in os.listdir(day) if x.startswith("scene_")][0]
        files = sorted(os.listdir(os.path.join(day, d)))
        self.assertEqual(files, ["scene.json", "shot_1.jpg", "shot_1.json", "shot_1_crop.jpg", "shot_2.jpg",
                                 "shot_2.json", "shot_2_crop.jpg", "shot_3.jpg", "shot_3.json", "shot_3_crop.jpg"])
        with open(os.path.join(day, d, "shot_1.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["picture"], meta["clean_method"]), ("clean", "eyes_snap"))
        with open(os.path.join(day, d, "shot_1_crop.jpg"), "rb") as f:
            self.assertTrue(clean_guard.check(f.read())["clean"])
        self.assertTrue(self.c.message.startswith("Saved ✓"))

    def test_if_snap_does_not_clean_the_picture_nothing_is_saved(self):
        self.pic.drawn_fn = lambda: True                                 # the clean task draws too (wrong tablet setup)
        self.c.start()
        self.c.step()
        self.assertEqual(self.c.state, "stopped")
        self.assertEqual(self.c.snapshot()["not_clean"]["shot"], 0)

    def test_guard_snap_only_in_watch_mode(self):
        from robot_guard import is_allowed
        self.assertTrue(is_allowed("SNAP", allow_watch=True))
        self.assertFalse(is_allowed("SNAP"))
        self.assertFalse(is_allowed("SNAP", allow_arm=True))
        self.assertFalse(is_allowed("snap", allow_watch=True))


if __name__ == "__main__":
    unittest.main()
