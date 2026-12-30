"""Picking from the TRAY by the rules of the TABLE (30 Dec 2026), on the fake robot with the script this PC works with. A passing fake robot is not proof."""
import math
import os
import re
import shutil
import tempfile
import unittest
from unittest import mock

from or_dashboard import arm_move as AM
from or_dashboard import finger_fit as FF
from or_dashboard import grasp_height as GH
from or_dashboard import tray as TR
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_v12_integration import ERR_MM, TABLE, WholeDay as _Day
from robot.tools import make_v15 as M

REAL_MM = 5.0                # the fake tray's real floor (measured: 3 - 6 mm)
AREA, ERROR_EDIT = TR.area, F.tcp_error_edit
ALONG = {"stick": 75.0, "tweezers": 20.0, "scissors": 70.0, "scissors_small": 60.0, "scissors_large": 105.0, "round box": 0.0}


class SameRules(_Day):
    def setUp(self):
        real = dict(GH.CLASS_MM)
        super().setUp()                                            # (the lab gives every tool 3 mm: here the real heights count)
        GH.CLASS_MM.update(real)

    @staticmethod
    def _both(edit):
        def both(name, text):
            text = edit(name, text)
            return M.script(text) if "-fast1\"" in text else text
        return both

    def begin(self, tools, v15=False, direction=AM.TO_TABLE, real_mm=REAL_MM):
        """v15: script v15 on BOTH sides (it is not the current one). real_mm: how high the cloth lies, for the fingers and in the depth picture."""
        if v15 and not os.path.dirname(TR.SCRIPT).endswith("v15"):
            folder = tempfile.mkdtemp()
            self.addCleanup(shutil.rmtree, folder, True)
            path = os.path.join(M.make(folder)[0], "setup.script")
            for mod, name, value in ((TR, "SCRIPT", path), (FF, "SCRIPT", path), (TR, "area", lambda script=path: AREA(script)),
                                     (F, "tcp_error_edit", lambda err, then=None: self._both(ERROR_EDIT(err, then)))):
                p = mock.patch.object(mod, name, value)
                p.start()
                self.addCleanup(p.stop)
        self.day(tools)
        self.arm.direction = direction
        self.robot.gripper.real_floor_mm = real_mm
        self.cam.cloth = (TR.footprint(os.path.join(self.tmp, "tray_position.json")) + ERR_MM[:2], real_mm)
        self.cam._cache = (None, None)

    def to_tray(self):
        self.arm.tray()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.wait_still()

    def pick(self, tool, tray=True):
        self.wait_still()
        p = self.arm.plan(*self.pixel(tool.base(ALONG[tool.cls]), TABLE + (TR.LIES_MM if tray else 0.0) + 4))
        self.assertTrue(p["allowed"], (tool.cls, p["refused"]))
        self.go(p)
        return p

    def test_a_floor_that_is_too_high_makes_every_thin_tool_a_miss(self):
        """What happened on 30 Dec 2026: 8 of 8, and lower is not possible (1 mm is the lowest height)."""
        self.begin([F.Tool("stick", -290.0, -95.0, 92.0)], real_mm=4.0)
        self.to_tray()
        heights = [self.pick(self.cam.tools[0])["dz_mm"] for _ in range(3)]
        self.assertEqual(heights, [GH.for_class("stick"), 1, 1])
        self.assertEqual(self.arm.cycle.result["code"], "miss")
        self.assertTrue(self.arm.at_tray() and not self.arm.held)

    def test_with_the_real_floor_every_tool_is_held_and_laid_on_the_table(self):
        """One after the other: tray -> table, by hand, same heights and grip as on the table."""
        for cls in ("stick", "tweezers", "scissors", "scissors_small", "scissors_large", "round box"):
            with self.subTest(cls):
                self.begin([F.Tool(cls, -290.0, -95.0, 92.0, tips=cls in ("stick", "tweezers", "scissors"))], True)
                self.assertEqual((TR.area()["floor"], TR.area()["pick_floor"]), (8.0, 4.0))
                self.to_tray()
                p = self.pick(self.cam.tools[0])
                self.assertEqual((p["floor_add_mm"], p["dz_mm"]), (1, GH.for_class(cls) + 1))
                self.assertTrue(self.arm.held, (self.arm.cycle.result, self.robot.sent[-3:]))
                self.wait_still()
                q = self.arm.plan(*self.pixel((-300.0, 240.0)))
                self.assertTrue(q["allowed"], q["refused"])
                self.go(q)
                self.assertFalse(self.arm.held)
                self.assertGreater(self.cam.tools[0].xy[1], 100.0)

    def test_the_same_tool_is_picked_the_same_way_in_both_places(self):
        """Grasp point on the tool, opening, height and the lowest width accepted: equal on the table and in the tray."""
        for cls in ("stick", "tweezers", "scissors", "scissors_small", "scissors_large", "round box"):
            with self.subTest(cls):
                got = []
                for tray, at in ((False, (-300.0, 200.0)), (True, (-290.0, -95.0))):
                    self.begin([F.Tool(cls, *at, 92.0, tips=cls in ("stick", "tweezers", "scissors"))], True)
                    if tray:
                        self.to_tray()
                    self.wait_still()
                    t = self.cam.tools[0]
                    p = self.arm.plan(*self.pixel(t.base(ALONG[cls]), TABLE + 4))
                    self.assertTrue(p["allowed"], p["refused"])
                    along = (p["x_mm"] - t.xy[0]) * math.cos(math.radians(t.deg)) + (p["y_mm"] - t.xy[1]) * math.sin(math.radians(t.deg))
                    got.append((along, p["opening_mm"], p["dz_mm"] - p["floor_add_mm"], p["m"]))
                a, b = got
                self.assertEqual(a[2], b[2])
                self.assertAlmostEqual(a[0], b[0], delta=25.0 if cls == "tweezers" else 5.0, msg=str(got))      # (tweezers: two points on the joined part score nearly the same, a pixel decides)
                self.assertAlmostEqual(a[1], b[1], delta=3.0, msg=str(got))
                self.assertAlmostEqual(a[3], b[3], delta=8, msg=str(got))

    def test_a_put_down_that_touches_something(self):
        """Auto: back to where it looked from, still holding, "place_contact". By hand: it stays, and nothing goes on by itself."""
        for direction, start, spot in ((AM.TO_TABLE, (-290.0, -95.0), (-300.0, 240.0)), (AM.TO_TRAY, (-300.0, 200.0), (-290.0, -95.0))):
            for auto in (True, False):
                with self.subTest(direction=direction, auto=auto):
                    self.begin([F.Tool("round box", *start, 0.0)], True, direction)
                    self.arm.forced_direction = direction if auto else None
                    if direction == AM.TO_TABLE:
                        self.to_tray()
                    self.pick(self.cam.tools[0], tray=direction == AM.TO_TABLE)
                    self.assertTrue(self.arm.held, self.arm.cycle.result)
                    self.wait_still()
                    q = self.arm.plan(*self.pixel(spot))
                    self.assertTrue(q["allowed"], q["refused"])
                    n = len(self.words())
                    self.robot.force_fn = lambda x: 40.0 if x.tcp[2] < (TABLE + 25.0) / 1000.0 else 0.0
                    self.go(q)
                    self.robot.force_fn = None
                    self.assertTrue(self.arm.held)
                    sent = [w.split("#")[0] for w in self.words()[n:]]
                    if auto:
                        self.assertEqual(self.arm.cycle.result["code"], "place_contact", self.arm.cycle.result)
                        self.assertEqual(sent[1:], ["HOME"] if direction == AM.TO_TABLE else ["HOME", "VIEW"])
                        self.wait_still()
                        q = self.arm.plan(*self.pixel((spot[0] + 50.0, spot[1])))
                        self.assertTrue(q["allowed"], q["refused"])
                        self.go(q)
                        self.assertFalse(self.arm.held)
                        self.assertEqual(self.arm.cycle.result["code"], "ok", self.arm.cycle.result)
                    else:
                        self.assertEqual(len(sent), 1, sent)
                        self.assertIn("press Home", self.arm.cycle.result["text"])

    def test_the_cloth_around_the_tool_is_added_and_lower_means_lower(self):
        """2 mm + 0 ... 3 for the cloth, 1 when the depth is no good; a miss: 1 mm lower than that, down to 1; a height typed by a person stays."""
        for real, add in ((2.0, 0), (4.0, 0), (5.0, 1), (6.0, 2), (12.0, 3), (None, 1)):
            with self.subTest(real):
                self.begin([F.Tool("stick", -290.0, -95.0, 92.0)], True, real_mm=real or 4.0)
                if real is None:
                    look = self.cam.look
                    self.cam.look = lambda: (look()[0], look()[1] * 0, look()[2])
                self.to_tray()
                self.wait_still()
                at = self.pixel(self.cam.tools[0].base(75.0), TABLE + 9)
                p = self.arm.plan(*at)
                self.assertEqual((p["floor_add_mm"], p["dz_mm"]), (add, 2 + add), p["refused"])
                self.assertEqual(self.arm.plan(*at, source="auto", dz_mm=3)["dz_mm"], 3 + add)
                self.assertEqual(self.arm.plan(*at, dz_mm=2)["dz_mm"], 2)
        self.begin([F.Tool("stick", -290.0, -95.0, 92.0)], True, real_mm=6.0)
        self.robot.gripper.surprises = ["miss"] * 4
        self.to_tray()
        self.assertEqual([self.pick(self.cam.tools[0])["dz_mm"] for _ in range(4)], [4, 3, 2, 1])

    def test_a_tool_from_the_tray_goes_down_on_the_table_at_the_right_height(self):
        """12:57:48: the round box, picked at 8 + 2 mm on a floor of 5, was pressed 2 mm into the table. The lowest fingertips less how far it hangs."""
        for v15 in (False, True):
            self.begin([F.Tool("round box", -290.0, -95.0, 0.0)], v15)
            self.to_tray()
            p = self.pick(self.cam.tools[0])
            hang = (TR.area()["pick_floor"] + p["dz_mm"]) - REAL_MM
            self.wait_still()
            q = self.arm.plan(*self.pixel((-300.0, 240.0)))
            self.go(q)
            self.assertFalse(self.arm.held)
            said = [t for t in self.robot.sent if t.startswith("OK PLACEAT")][-1]
            bottom = float(re.search(r" z=(-?[\d.]+)", said).group(1)) - TABLE - hang
            self.assertTrue(-0.1 <= bottom <= 3.0 if v15 else bottom < -1.0, (v15, bottom))

    def test_another_pick_floor_on_the_robot_than_on_the_pc_is_refused(self):
        self.begin([F.Tool("stick", -290.0, -95.0, 92.0)], True)
        self.assertFalse(self.arm.mixed())
        state = self.arm.robot.state()
        for text, bad in ((state["script"], False), (state["script"].replace("-pickfloor40", ""), True), (state["script"].replace("-pickfloor40", "-pickfloor45"), True)):
            with mock.patch.object(self.arm.robot, "state", lambda text=text: dict(state, script=text)):
                self.assertEqual(self.arm.mixed(), bad, text)


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(SameRules, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
