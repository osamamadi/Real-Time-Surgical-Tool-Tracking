"""The Tray button (robot script v10, VIEW#3#) and what the dashboard refuses around the tray."""
import json
import math
import os
import subprocess
import sys
import types
import unittest
from unittest import mock

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import control as CT
from or_dashboard import paths, tray
from or_dashboard.camera.still_gate import StillGate
from or_dashboard.tests.test_arm_move import Base, CAPTURE_FULL, wait_until


class Button(Base):
    def at(self, q_deg):
        self.cam.current_sample = lambda: {"q": [math.radians(v) for v in q_deg], "t": 0.0}

    def test_the_pose_is_the_one_written_in_the_robot_script(self):
        q = tray.joints_deg()
        self.assertTrue(tray.near(q, [-29.77, -84.11, 30.0, -37.37, -87.48, 239.25], 0.01), q)

    def test_tray_from_home_sends_view_3_and_nothing_else(self):
        self.at(CAPTURE_FULL["joints_deg"])
        self.arm.tray()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertEqual(self.link.sent, ["VIEW#3#"])

    def test_refused_from_another_pose_and_while_holding(self):
        q = list(CAPTURE_FULL["joints_deg"])
        q[0] += 5.0
        self.at(q)
        with self.assertRaisesRegex(AM.ArmError, "only from HOME or TRAY"):
            self.arm.tray()
        self.at(CAPTURE_FULL["joints_deg"])
        self.arm.held = True
        with self.assertRaisesRegex(AM.ArmError, "holding"):
            self.arm.tray()
        self.assertEqual(self.link.sent, [])

    def test_without_the_click_sequences_nothing_happens_at_the_tray(self):
        self.at(tray.joints_deg())
        self.assertTrue(self.arm.at_tray() and self.arm.state()["at_tray"])
        with self.assertRaisesRegex(AM.ArmError, "no tray area"):
            self.arm.plan(320, 300)
        self.assertEqual(self.link.sent, [])

    def test_a_target_on_the_saved_tray_is_refused_and_elsewhere_nothing_changes(self):
        before = self.arm.plan(320, 300)
        self.assertTrue(before["allowed"], before["refused"])
        x, y = before["x_mm"], before["y_mm"]
        with open(os.path.join(self.tmp, "tray_position.json"), "w", encoding="utf-8") as f:
            json.dump({"corners_mm": [[x - 50, y - 50], [x + 50, y - 50], [x + 50, y + 50], [x - 50, y + 50]]}, f)
        on = self.arm.plan(320, 300)
        self.assertEqual((on["allowed"], "on the tray" in on["refused"]), (False, True), on["refused"])
        with open(os.path.join(self.tmp, "tray_position.json"), "w", encoding="utf-8") as f:
            json.dump({"corners_mm": [[x + 200, y], [x + 300, y], [x + 300, y + 100], [x + 200, y + 100]]}, f)
        self.assertTrue(self.arm.plan(320, 300)["allowed"])


class Gate(unittest.TestCase):
    def test_pictures_count_at_home_and_at_tray_and_nowhere_else(self):
        home, t = CAPTURE_FULL["joints_deg"], tray.joints_deg()
        gate = StillGate(None, None, capture_q_deg=home, also_q_deg=[t])
        sample = lambda q: {"q": [math.radians(v) for v in q]}                  # noqa: E731
        self.assertFalse(gate._off_capture(sample(home))[0])
        self.assertFalse(gate._off_capture(sample(t))[0])
        half = [(a + b) / 2 for a, b in zip(home, t)]
        self.assertTrue(gate._off_capture(sample(half))[0])
        self.assertTrue(StillGate(None, None, capture_q_deg=home)._off_capture(sample(t))[0])     # without it: HOME only, as before


class OnlyTheTray(unittest.TestCase):
    def test_at_the_tray_only_what_lies_inside_it_counts(self):
        color = np.full((480, 640, 3), 170, np.uint8)
        color[40:440, 135:605] = (150, 170, 40)
        arm = types.SimpleNamespace(at_tray=lambda: True, cam=types.SimpleNamespace(newest=lambda: types.SimpleNamespace(color=color)))
        inside = CT.ControlApp._tray_only(types.SimpleNamespace(arm_move=arm))
        self.assertTrue(inside((300, 200)))
        self.assertFalse(inside((40, 60)))
        arm.at_tray = lambda: False
        self.assertIsNone(CT.ControlApp._tray_only(types.SimpleNamespace(arm_move=arm)))


class Page(unittest.TestCase):
    def test_the_button_is_beside_home(self):
        with open(os.path.join(paths.REPO, "or_dashboard", "static", "control.html"), encoding="utf-8") as f:
            html = f.read()
        self.assertLess(html.index('id="arm-home"'), html.index('id="arm-tray"'))


if __name__ == "__main__":
    unittest.main()
