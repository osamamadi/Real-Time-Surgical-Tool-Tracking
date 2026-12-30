"""A tool that slips out of the fingers, on the fake lab (the real script v12 on a fake arm), for Auto and Manual; and Manual without extra clicks.
A passing fake robot is not proof."""
import json
import os
import time
import unittest

import numpy as np

from or_dashboard import control as C
from or_dashboard import paths
from or_dashboard.auto_mode import AutoMode
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_auto_integration import WholeRun as _Run
from or_dashboard.tests.test_v12_integration import ERR_MM, TABLE

THREE = (("scissors", -400.0, 150.0, 270.0), ("scissors_small", -340.0, 160.0, 90.0), ("round box", -240.0, 200.0, 0.0))


class _Slip(_Run):
    def begin(self, tools=THREE, slips=()):
        import or_dashboard.tests.test_auto_integration as I
        keep, I.TOOLS = I.TOOLS, tools
        try:
            super().begin()
        finally:
            I.TOOLS = keep
        self.robot.gripper.slips = list(slips)
        self.arm.grip_read = lambda: {"known": True, "position": self.robot.gripper.pos}          # (as GripperProbe.read_once)
        self.memory = os.path.join(self.tmp, "auto_memory.jsonl")
        self.auto.close()
        self.auto = AutoMode(self.arm, self.cam.detections, os.path.join(paths.CALIB_DIR, "tray_slots.json"), log=lambda s: None,
                             block=lambda: C.ControlApp.mode_block(self.app, "auto"), memory_path=self.memory)
        self.app.auto = self.auto
        self.addCleanup(self.auto.close)

    def rows(self):
        with open(self.memory, encoding="utf-8") as f:
            return [r for r in map(json.loads, f) if "tool" in r]

    def place_words(self):
        return [w for w in self.words() if w.startswith("PLACE")]


class AutoSlips(_Slip):
    def test_while_lifting(self):
        self.begin(slips=[("lift", None)])
        self.assertTrue(self.auto.start()["ok"])
        s = self.run_until_quiet(200.0)
        self.assertEqual((s["state"], s["progress"]["done"]), ("done", 3), s)
        self.assertEqual(self.rows()[0]["result"], "slipped")
        self.assertEqual(len(self.place_words()), 3)

    def test_on_the_way_to_the_tray_it_lies_somewhere_else(self):
        self.begin(slips=[("carry", (-300.0 + ERR_MM[0], 110.0 + ERR_MM[1]))])
        self.assertTrue(self.auto.start()["ok"])
        s = self.run_until_quiet(200.0)
        self.assertEqual((s["state"], s["progress"]["done"]), ("done", 3), s)
        a = self.rows()[0]
        self.assertEqual((a["result"], a["after"]["where"]), ("slipped", "moved"))
        self.assertLess(float(np.linalg.norm(np.array(a["after"]["xy_mm"]) - [-300.0, 110.0])), 12.0, a)
        self.assertEqual(len(self.place_words()), 3, "it went down with empty fingers")

    def test_it_disappears_on_the_way(self):
        self.begin(slips=[("carry", "gone")])
        self.assertTrue(self.auto.start()["ok"])
        s = self.run_until_quiet(200.0)
        self.assertEqual((s["progress"]["done"], len(s["missing"])), (2, 1), s)
        self.assertIn("lost - look for it", s["message"]["text"].lower())

    def test_stop_right_after_a_slip(self):
        self.begin(slips=[("carry", None)])
        self.robot.step_s = 0.03
        self.assertTrue(self.auto.start()["ok"])
        self.assertTrue(wait_until(lambda: self.robot.gripper.pos >= 225 and self.arm.moving and self.arm.moving["cmd"] == "VIEW", 60.0))
        self.auto.stop()
        s = self.run_until_quiet(20.0)
        self.assertEqual(s["state"], "stopped", s)
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 20.0))
        n = len(self.words())
        time.sleep(2.0)
        self.assertEqual(len(self.words()), n, "something moved after STOP")


class ManualWithoutExtraClicks(_Slip):
    def hand(self, tool, along):
        self.wait_still()
        p = self.arm.plan(*self.pixel(tool.base(along), TABLE + 4))
        self.assertTrue(p["allowed"], p["refused"])
        self.go(p)

    def put(self):
        self.wait_still()
        p = self.arm.plan(*self.arm.slot_pixel((-300.0, -100.0)))
        self.assertTrue(p["allowed"], p["refused"])
        self.go(p)

    def test_table_to_tray_ends_at_home(self):
        self.begin()
        self.hand(self.cam.tools[1], 60.0)
        self.assertTrue(self.arm.at_tray() and self.arm.held)
        self.put()
        r = self.arm.cycle.result
        self.assertEqual((r["code"], r["text"]), ("ok", "Placed small scissors in the tray"))
        self.assertFalse(self.arm.held or self.arm.at_tray())
        self.wait_still()
        self.assertEqual(self.words()[-1], "HOME")

    def test_empty_on_arrival_goes_home_and_says_so(self):
        self.begin(slips=[("carry", None)])
        self.hand(self.cam.tools[1], 60.0)
        r = self.arm.cycle.result
        self.assertEqual((r["code"], r["text"]), ("slipped", "The small scissors slipped out - click a tool again"))
        self.wait_still()
        self.assertFalse(self.arm.held or self.arm.at_tray())
        self.assertEqual(self.place_words(), [])

    def test_empty_before_the_put_down_does_not_go_down(self):
        self.begin()
        self.hand(self.cam.tools[1], 60.0)
        self.robot.gripper.pos = 230                                 # it slips while the person looks for a spot
        self.robot.gripper.held = None
        self.put()
        self.assertEqual(self.arm.cycle.result["code"], "slipped")
        self.assertEqual(self.place_words(), [])
        self.wait_still()
        self.assertFalse(self.arm.at_tray())

    def test_a_miss_is_ready_for_the_next_click(self):
        self.begin()
        self.robot.gripper.surprises = ["miss"]
        self.hand(self.cam.tools[1], 60.0)
        self.assertEqual(self.arm.cycle.result["code"], "miss")
        self.hand(self.cam.tools[1], 60.0)
        self.assertTrue(self.arm.held)


for cls in (AutoSlips, ManualWithoutExtraClicks):
    for name in [n for n in dir(_Run) if n.startswith("test_")]:
        setattr(cls, name, None)
del _Run, _Slip

if __name__ == "__main__":
    unittest.main()
