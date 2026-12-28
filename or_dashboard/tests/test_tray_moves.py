"""Clicks at the TRAY pose: the command sent, that nothing but that command is sent (no HOME), and what is refused before anything moves."""
import json
import math
import os
import re
import time
import types
import unittest

import numpy as np

from or_dashboard import grasp as G
from or_dashboard import tray
from or_dashboard import viewpose as V
from or_dashboard.tests.test_arm_move import Base, CAPTURE_FULL, INTR, T_CAP, TCP_AT_CAPTURE, TCP_OFFSET, FakeLink, wait_until

TCP_AT_TRAY = [-0.30669, -0.00458, 0.27825, 0.03086, -3.10027, 0.03153]
TRAY_SCRIPT = "v4-monitor-robotiq-move-pick-put-rot-dz1-view-safestop3-tray2-open1-short1"
AREA = tray.area()
CENTRE_MM = ((AREA["x_lo"] + AREA["x_hi"]) / 2.0, (AREA["y_lo"] + AREA["y_hi"]) / 2.0)


class Lab(Base):
    def setUp(self):
        super().setUp()
        self.link.script = TRAY_SCRIPT
        self.dets = []
        grasp = os.path.join(self.tmp, "grasp.json")                          # as on this robot: the fingers close along tool x
        with open(grasp, "w", encoding="utf-8") as f:
            json.dump({"jaw_axis": "x", "jaw_axis_verified": True}, f)
        with open(os.path.join(self.tmp, "orientation.json"), "w", encoding="utf-8") as f:
            json.dump({"rotate": True}, f)
        self.arm = self.make_arm(tools=lambda: self.dets, fresh_tools=lambda: [], sequences=True, classes=("stick", "round box"), grasp_path=grasp)
        self.go_to(self.arm.tray_deg(), TCP_AT_TRAY)

    def go_to(self, q_deg, tcp):
        """The arm stands there, wrist 3 wound as the script stores its poses (W3_BACK)."""
        if self.arm.home_deg()[5] < 0 < q_deg[5]:
            q_deg = list(q_deg[:5]) + [q_deg[5] - 360.0]
        self.cam.tcp = list(tcp)
        self.cam.q = [math.radians(v) for v in q_deg]
        self.cam.current_sample = lambda: {"q": [math.radians(v) for v in q_deg], "t": time.time()}

    def pixel(self, x, y):
        """Where the point (x, y) on the tray floor is in the picture."""
        T = self.cam.flange() @ self.arm.limits()[0]["T_fc"]
        u, v = G.pixel_of([x, y, self.arm.limits()[0]["table_z_mm"] + AREA["floor"]], T, INTR)
        return float(u), float(v)

    def click(self, x, y, turn=0):
        u, v = self.pixel(x, y)
        return self.arm.plan(u, v, turn=turn)

    def tool(self, x, y, name="stick", length=60.0, width=10.0, along=0.0):
        """A detection: a length x width bar on the floor at (x, y), its long axis `along` degrees from base x."""
        c, s = math.cos(math.radians(along)), math.sin(math.radians(along))
        pts = [self.pixel(x + c * a - s * b, y + s * a + c * b) for a, b in ((-length / 2, -width / 2), (length / 2, -width / 2), (length / 2, width / 2), (-length / 2, width / 2))]
        import cv2
        m = np.zeros((480, 640), np.uint8)
        cv2.fillPoly(m, [np.int32(np.round(pts))], 1)
        return types.SimpleNamespace(mask=m.astype(bool), class_name=name, score=0.9)

    def run_cycle(self, p):
        time.sleep(max(0.0, p["countdown_s"]) + 0.05)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 30.0))
        return self.link.sent

class InTray(Lab):
    def test_empty_click_is_the_test_descent_and_returns_to_the_tray(self):
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertEqual((p["kind"], "confirm" in p, p["countdown_s"]), ("move", False, self.arm.countdown_s))
        self.assertGreater(p["countdown_s"], 0.0)
        self.assertRegex(p["command"], r"^TDIP#-\d+#-?\d+#-?\d+#$")
        self.assertEqual(self.run_cycle(p), [p["command"]])

    def test_near_a_wall_is_refused_and_nothing_is_sent(self):
        p = self.click(CENTRE_MM[0], AREA["y_hi"] - 12.0)
        self.assertFalse(p["allowed"])
        self.assertIn("tray floor", p["refused"])
        self.assertTrue(p["draw"]["pads"])                                    # drawn all the same: it shows why
        self.assertEqual(self.link.sent, [])

    def test_a_tool_in_the_tray_is_picked_with_a_partial_opening(self):
        self.dets = [self.tool(*CENTRE_MM)]
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        m = re.match(r"^PICK#(-?\d+)#(-?\d+)#(\d+)#(-?\d+)#(\d+)#(\d+)#$", p["command"])
        self.assertTrue(m, p["command"])
        self.assertEqual(int(m.group(5)), p["g"])                             # as far open as there is room
        self.assertGreater(int(m.group(6)), 100)                              # ... and closed it may not stay much wider than the tool
        self.assertEqual(self.run_cycle(p), [p["command"]])

    def test_the_fingers_must_not_touch_a_neighbour(self):
        self.dets = [self.tool(*CENTRE_MM)]                                    # the fingers close along base y
        alone = self.click(*CENTRE_MM)
        self.dets.append(self.tool(CENTRE_MM[0], CENTRE_MM[1] + 28.0, "round box", 60.0, 8.0))
        beside = self.click(*CENTRE_MM)
        self.assertTrue(beside["allowed"], beside["refused"])                  # room for a finger between them: opened less far
        self.assertLess(beside["opening_mm"], alone["opening_mm"])
        self.assertGreaterEqual(beside["clearance_mm"], 2.0)
        self.dets[1] = self.tool(CENTRE_MM[0], CENTRE_MM[1] + 13.0, "round box", 60.0, 8.0)
        p = self.click(*CENTRE_MM)                                             # 4 mm between them: no finger fits
        self.assertFalse(p["allowed"], p["command"])
        self.assertEqual(self.arm.status()["text"], "Too close - no room for the fingers")
        self.assertTrue(p["draw"]["pads"])
        self.assertEqual(self.link.sent, [])

    def test_holding_a_click_shows_a_put_down_that_turns(self):
        self.arm.held, self.arm.held_name = True, "stick"
        self.arm.held_info = {"rot": 0, "dz": 2, "width_mm": 10.0, "shape": [[-40, -5], [40, -5], [40, 5], [-40, 5]], "tool_deg": 0, "length_mm": 80}
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertRegex(p["command"], r"^PLACEAT#-\d+#-?\d+#-?\d+#\d+#$")
        self.assertTrue(p["draw"]["held"] and p["draw"]["pads"])
        self.assertEqual(p["countdown_s"], self.arm.countdown_s)
        flipped = self.click(*CENTRE_MM, turn=180)
        self.assertTrue(flipped["allowed"], flipped["refused"])
        a, b = (int(c["command"].split("#")[3]) for c in (p, flipped))
        self.assertEqual(abs(a - b), 180)
        self.assertNotEqual(flipped["draw"]["held"], p["draw"]["held"])
        self.assertEqual(self.run_cycle(flipped), [flipped["command"]])

    def test_the_held_tool_may_not_land_on_another_or_on_the_wall(self):
        self.arm.held, self.arm.held_name = True, "stick"
        self.arm.held_info = {"rot": 0, "dz": 2, "width_mm": 10.0, "shape": [[-60, -5], [60, -5], [60, 5], [-60, 5]]}
        self.assertIn("over the wall", self.click(CENTRE_MM[0], AREA["y_hi"] - 30.0)["refused"])      # it lies along base y: straight
        self.dets = [self.tool(CENTRE_MM[0], CENTRE_MM[1] + 50.0, "round box", 20.0, 20.0)]
        self.assertIn("lie on the round box", self.click(*CENTRE_MM)["refused"])

    def test_an_old_script_cannot_touch_the_tray(self):
        self.link.script = "v4-monitor-robotiq-move-pick-put-rot-dz1-view-safestop3"
        with self.assertRaises(Exception) as e:
            self.click(*CENTRE_MM)
        self.assertIn("script", str(e.exception))
        self.assertEqual(self.link.sent, [])


class Table(Lab):
    def test_a_table_pick_then_goes_to_the_tray_holding(self):
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
        self.dets = [types.SimpleNamespace(mask=self.bar(), class_name="stick", score=0.9)]
        p = self.arm.plan(320, 240)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertRegex(p["command"], r"^PICKG#-?\d+#-?\d+#\d+#%d#%d#%d#$" % (p["rot_deg"], p["g"], p["m"]))
        self.link.motion = lambda cmd, *a, **k: (self.link.sent.append(cmd), (True, "OK PICK pos=220 held=1" if cmd.startswith("PICKG") else "OK VIEW 3"))[1]
        self.assertEqual(self.run_cycle(p), [p["command"], "VIEW#3#"])

    def bar(self):
        m = np.zeros((480, 640), bool)
        m[234:246, 280:360] = True
        return m


if __name__ == "__main__":
    unittest.main()
