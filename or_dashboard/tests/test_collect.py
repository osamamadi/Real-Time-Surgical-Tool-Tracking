"""/collect against the fake v4 robot over a real socket: LOCATE once, then WATCH only; scenes saved with truth;
same-scene check; undo; targets; and the main screen and /collect never look at the same time."""
import json
import os
import random
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard.collect import CATEGORIES, Collector       # noqa: E402
from or_dashboard.tests import test_main_screen as TMS       # noqa: E402
from or_dashboard.tests.test_sam import Cam                  # noqa: E402


class Collect(unittest.TestCase):
    tearDown_ = TMS.MainScreen.tearDown

    def setUp(self):
        TMS.MainScreen.setUp(self)
        self.eyes = self.cam                                  # what the fake robot's Eyes sees (tools dict)
        self.pic = Cam()                                      # the camera picture feed
        self.root = tempfile.mkdtemp()
        self.c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                           rng=random.Random(1))
        self.c.auto_clean = False                             # no background clean-up process in tests
        self.m.collector = self.c

    def tearDown(self):
        self.tearDown_()
        shutil.rmtree(self.root, ignore_errors=True)

    def sent(self):
        return [c for c in self.robot.got if c in ("LOCATE", "WATCH") or c.startswith(("HOVER", "HOME", "PLACE"))]

    def scene(self):
        self.assertEqual(self.c.ready(), (True, ""))
        self.c.step()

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
        self.assertEqual(files, ["scene.json", "shot_1.jpg", "shot_1.json", "shot_2.jpg", "shot_2.json",
                                 "shot_3.jpg", "shot_3.json"])
        with open(os.path.join(day, d[0], "shot_2.json")) as f:
            meta = json.load(f)
        self.assertEqual(meta["card"], card["title"])
        self.assertEqual(sorted(t["tool"] for t in meta["truth"]["on_tray"]), sorted(card["tools"]))
        self.assertIn(meta["picture"], ("clean", "eyes_drawing"))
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
        self.assertEqual(os.listdir(os.path.join(self.root, self.c.day)), ["index.csv"])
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

    def test_sketch_layouts_are_on_the_tray(self):
        from or_dashboard.collect import AREA, layout
        rng = random.Random(7)
        for k, _, _, cards in CATEGORIES:
            for title, tools, top, under, rel in cards:
                for _ in range(20):
                    sk = layout(rel, list(tools), top, under, rng) if tools else []
                    self.assertEqual(sorted(t["tool"] for t in sk), sorted(tools), title)
                    for t in sk:
                        self.assertTrue(AREA[0] - 120 <= t["u"] <= AREA[2] + 120 and AREA[1] - 120 <= t["v"] <= AREA[3] + 120)
                    if top:
                        self.assertGreater(next(t for t in sk if t["tool"] == top)["layer"],
                                           next(t for t in sk if t["tool"] == under)["layer"])

    def test_targets_and_balanced_cards(self):
        self.assertEqual({k: t for k, _, t, _ in CATEGORIES}["empty"], 5)
        self.assertIn("STICK ON BOX", [c[0] for k, _, _, cards in CATEGORIES for c in cards])
        for k in self.c.targets:
            self.c.set_target(k, 0)
        self.assertIsNone(self.c.next_card())
        self.c.set_target("alone", 2)
        self.assertEqual(self.c.next_card()["category"], "alone")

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


class CollectSnapV5(unittest.TestCase):
    """robot_v5: every shot = WATCH + SNAP; the SNAP picture is saved as shot_k_clean.jpg (no Eyes drawing)."""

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
        self.robot = FakeRobotV3(self.robot_port, TMS.Camera(), version="v5-snap", move_time=0.02)
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["ready"] and self.src.version == "v5-snap"))
        store = Store(":memory:")
        store.save_kit(TMS.KIT)
        self.m = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        self.pic = Cam()
        self.root = tempfile.mkdtemp()
        self.c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                           rng=random.Random(2))
        self.c.auto_clean = False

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
        self.assertEqual(cmds, ["LOCATE", "WATCH", "SNAP", "WATCH", "SNAP", "WATCH", "SNAP"])
        day = os.path.join(self.root, self.c.day)
        d = [x for x in os.listdir(day) if x.startswith("scene_")][0]
        files = sorted(os.listdir(os.path.join(day, d)))
        self.assertIn("shot_1_clean.jpg", files)
        self.assertIn("shot_3_clean.jpg", files)
        with open(os.path.join(day, d, "shot_1.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["clean_file"], meta["clean_method"]), ("shot_1_clean.jpg", "eyes_snap"))
        self.assertTrue(self.c.message.startswith("Saved ✓"))

    def test_guard_snap_only_in_watch_mode(self):
        from robot_guard import is_allowed
        self.assertTrue(is_allowed("SNAP", allow_watch=True))
        self.assertFalse(is_allowed("SNAP"))
        self.assertFalse(is_allowed("SNAP", allow_arm=True))
        self.assertFalse(is_allowed("snap", allow_watch=True))


if __name__ == "__main__":
    unittest.main()
