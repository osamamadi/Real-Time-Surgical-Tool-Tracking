"""The hooks Auto uses in the arm code (docs/AUTO_CONTRACT.md, sections 2 and 4), on the fake robot with script v12. A passing fake robot is not proof."""
import json
import math
import os
import time
import unittest
from types import SimpleNamespace

import numpy as np

from or_dashboard import control as C
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_v12_integration import ERR_MM, TABLE, WholeDay as _Day


class Hooks(_Day):
    def pick(self, tool, along, **kw):
        self.wait_still()
        p = self.arm.plan(*self.pixel(tool.base(along), TABLE + 4), source="auto", **kw)
        return p

    def test_the_middle_of_the_tool_lands_in_its_slot_and_home_again(self):
        self.day([F.Tool("scissors_small", -330.0, 140.0, 40.0)])
        self.arm.forced_direction = "table_to_tray"                  # (as Auto: it stays at TRAY after the put-down)
        self.go(self.pick(self.cam.tools[0], 60.0))
        self.assertEqual(self.arm.cycle.result["code"], "ok", self.arm.cycle.result)
        self.assertTrue(self.arm.at_tray())
        self.wait_still()
        self.assertTrue(self.arm.slot_ok("scissors_small", (-300.0, -100.0))[0])
        self.assertFalse(self.arm.slot_ok("scissors_small", (-445.0, -100.0))[0], "in the wall")
        px = self.arm.slot_pixel((-300.0, -100.0))
        p = self.arm.plan(*px, source="auto")
        self.assertTrue(p["allowed"], p["refused"])
        self.go(p)
        put = self.cam.tools[0]
        self.assertLess(float(np.linalg.norm(np.array(put.xy) - ERR_MM - [-300.0, -100.0])), 6.0, put.xy)      # (the calibration's frame is the world less the fingertip error)
        self.wait_still()
        o = self.arm.outline_of(self.cam.detections()[0])
        self.assertLess(float(np.linalg.norm(np.array(o["xy_mm"]) + ERR_MM - put.xy)), 6.0, o)
        self.assertLess(abs((o["heading_deg"] - put.deg + 180) % 360 - 180), 6.0)

    def test_miss_and_caught_more_say_so_and_the_other_way_round(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0)])
        self.robot.gripper.surprises = ["miss", "caught_more"]
        turns = []
        for code in ("miss", "caught_more"):
            p = self.pick(self.cam.tools[0], 75.0, avoid=turns)
            self.assertTrue(p["allowed"], p["refused"])
            turns.append(p["rot_deg"])
            self.go(p)
            self.assertEqual(self.arm.cycle.result["code"], code, self.arm.cycle.result)
            self.assertFalse(self.arm.held)
        self.assertGreater(abs((turns[0] - turns[1] + 180) % 360 - 180), 150)
        self.assertFalse(self.pick(self.cam.tools[0], 75.0, avoid=turns)["allowed"])

    def test_after_caught_more_the_next_try_is_2_mm_higher_once(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0)])
        heights = []
        self.robot.gripper.surprises = ["caught_more", "caught_more", ""]
        for _ in range(3):
            p = self.pick(self.cam.tools[0], 75.0)
            heights.append(p["dz_mm"])
            self.go(p)
        self.assertEqual(heights, [3, 5, 3])
        self.assertTrue(self.arm.held)
        self.assertEqual(self.arm.raise_next, {})

    def test_a_contact_is_told_apart_and_a_typed_height_stays(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0)])
        c, reply = self.arm.cycle, {"reply": "ERR PICK contact z=-9.0 held=0"}
        c._next_height({"class": "stick", "dz_mm": 1}, False, reply)
        self.assertEqual(self.arm.raise_next, {"stick": 5})
        self.assertEqual(self.pick(self.cam.tools[0], 75.0)["dz_mm"], 5)
        self.assertEqual(self.pick(self.cam.tools[0], 75.0, dz_mm=2)["dz_mm"], 2)
        self.arm.last, self.arm.held = reply, False
        c._stops = self.arm.stops
        c._send = lambda *a: (False, "Touched something", "bad")
        c._pick({"pick": ("PICKG#", {"class": "stick", "dz_mm": 5})})
        self.assertEqual((c.code, self.arm.raise_next), ("contact", {}))

    def test_another_point_along_the_tool(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0), F.Tool("scissors_small", -250.0, 200.0, 100.0)])
        stick, ring = self.cam.tools
        a, b = self.pick(stick, 75.0), self.pick(stick, 75.0, shift_mm=20)
        self.assertTrue(b["allowed"], b["refused"])
        self.assertAlmostEqual(math.hypot(a["x_mm"] - b["x_mm"], a["y_mm"] - b["y_mm"]), 20.0, delta=3.0)
        self.assertFalse(self.pick(stick, 75.0, shift_mm=90)["allowed"], "off the end")
        self.assertFalse(self.pick(ring, 60.0, shift_mm=-45)["allowed"], "into the rings")

    def test_careful_needs_less_room_but_never_lands_on_the_neighbour(self):
        got = {}
        for gap in (17.5, 14.5, 9.0):
            self.day([F.Tool("stick", -330.0, 140.0, 90.0), F.Tool("stick", -330.0 + 7.0 + gap, 140.0, 90.0)])
            got[gap] = [self.pick(self.cam.tools[0], 75.0, careful=c) for c in (False, True)]
        self.assertEqual({k: [p["allowed"] for p in v] for k, v in got.items()}, {17.5: [True, True], 14.5: [False, True], 9.0: [False, False]},
                         {k: [(p["refused"], p.get("clearance_mm")) for p in v] for k, v in got.items()})
        self.assertGreaterEqual(got[14.5][1]["clearance_mm"], 0.5)

    def test_a_tool_the_model_does_not_see_in_the_tray_is_still_in_the_way(self):
        self.day([F.Tool("stick", -330.0, 140.0, 40.0)])
        self.arm.forced_direction = "table_to_tray"
        self.go(self.pick(self.cam.tools[0], 75.0))
        self.wait_still()
        px = self.arm.slot_pixel((-300.0, -100.0))
        self.assertTrue(self.arm.plan(*px, source="auto")["allowed"])
        self.arm.known_in_tray = [("tweezers", [[-312.0, -160.0], [-292.0, -160.0], [-292.0, -40.0], [-312.0, -40.0]])]
        p = self.arm.plan(*px, source="auto")
        self.assertFalse(p["allowed"])
        self.assertIn("tweezers", p["refused"])
        self.assertTrue(self.arm.plan(*self.arm.slot_pixel((-240.0, -100.0)), source="auto")["allowed"])
        t = self.arm.clock()
        self.assertLessEqual(self.arm.plan(*self.arm.slot_pixel((-240.0, -100.0)), source="auto", announced=t - 60.0)["not_before"], self.arm.clock())

    def test_the_round_box_put_down_with_a_chosen_turn(self):
        self.day([F.Tool("round box", -330.0, 125.0, 0.0)])
        self.arm.direction = "tray_to_table"
        for turn in (180, 90):
            box = self.cam.tools[0]
            p = self.pick(box, 0.0)
            self.assertTrue(p["allowed"], p["refused"])
            self.go(p)
            self.assertEqual(self.arm.cycle.result["code"], "ok", self.arm.cycle.result)
            self.wait_still()
            p2 = self.arm.plan(*self.pixel((-300.0, 160.0)), put_turn=turn)
            self.assertTrue(p2["allowed"], p2["refused"])
            self.assertEqual((p2["turn_deg"] - p["rot_deg"]) % 360, turn)
            self.go(p2)
            self.assertLess(float(np.linalg.norm(np.array(self.cam.tools[0].xy) - [-300.0, 160.0])), 8.0)

    def test_the_arm_has_one_owner(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0)])
        self.arm.dry_run = False
        app = SimpleNamespace(arm_move=self.arm, auto=None)
        block = lambda m: C.ControlApp.mode_block(app, m)                                 # noqa: E731
        self.assertEqual([block(m) for m in ("manual", "auto", "calib", "collect")], [""] * 4)
        self.arm.owner = "auto"
        self.go(self.pick(self.cam.tools[0], 75.0))
        self.assertTrue(self.arm.held)
        self.assertEqual(block("auto"), "")
        for m in ("manual", "calib", "collect"):
            self.assertIn("Continue by hand", block(m))
        app.auto = SimpleNamespace(running=lambda: True)
        self.assertIn("Auto is running", block("manual"))
        self.arm.owner, app.auto = "manual", None
        self.assertIn("put it down in Manual", block("auto"))


for name in [n for n in dir(_Day) if n.startswith("test_")]:       # (the parent's own tests run in its own file)
    setattr(Hooks, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
