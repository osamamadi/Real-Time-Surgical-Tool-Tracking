"""feat/scissors (ring-tool grasp point) + feat/orientation (turning the gripper) together in arm_move.plan.
Dry-run, fake link, synthetic scissors. Physical rotation stays OFF: no orientation.json, ROTATE_OK False on the robot."""
import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import grasp as G                              # noqa: E402
from or_dashboard import grasp_orientation as O                  # noqa: E402
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, AgedCam, Base   # noqa: E402
from or_dashboard.tests.test_calib import INTR                   # noqa: E402
from or_dashboard.tests.test_grasp_point import SMALL, Synth, det          # noqa: E402
from or_dashboard.tests.test_pick import PickLink                # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PPM = 1.215                                                      # pixels per mm in the test calibration (camera 494 mm above the table)


class ColorCam(AgedCam):
    color = None

    def newest(self):
        f = AgedCam.newest(self)
        if self.color is not None:
            f.color = self.color
        return f


class Integrated(Base):
    def setUp(self):
        super().setUp()
        self.cam = ColorCam()
        self.link = PickLink()
        self.tools = []
        self.arm = AM.ArmMove(self.cam, CAPTURE_FULL, self.path, robot=self.link, stop_channel=self.stop, log=lambda s: None,
                              log_path=os.path.join(self.tmp, "arm.jsonl"), countdown_s=0.1, tools=lambda: self.tools)

    def put(self, deg, cx=350, cy=200):
        s = Synth(SMALL, cx, cy, deg, ppm=PPM)
        self.cam.color = s.color
        self.tools = [det(s.mask, "scissors_small")]
        return s

    def write_cfg(self, name, doc):
        with open(os.path.join(self.tmp, name), "w") as f:
            json.dump(doc, f)

    def jaw_deg(self, axis):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        jpx, _ = G.jaw_in_picture(350, 200, lim["T"], dict(INTR),
                                  lim["table_z_mm"], G.jaw_direction(lim["ref_rotvec"], axis))
        return math.degrees(math.atan2(jpx[1], jpx[0]))

    # ---- rotation is OFF
    def test_rotation_is_off_by_default_on_the_pc_and_on_the_robot(self):
        self.assertFalse(O.DEFAULTS["rotate"])
        with open(os.path.join(HERE, "..", "..", "robot", "versions", "v9", "setup.script"), encoding="utf-8") as fh:
            self.assertRegex(fh.read(), r"global ROTATE_OK = False")
        self.put(0)
        p = self.arm.plan(350, 200)
        self.assertFalse(p["orient"]["rotate"] or p["orient"]["applied"])
        self.assertRegex(p["command"], r"^PICK#-?\d+#-?\d+#10#$")                    # no angle field
        self.assertEqual(self.link.sent, [])

    # ---- the two features agree on the jaw line
    def test_scissors_across_the_fixed_jaw_line_get_the_ring_point_and_an_orientation_preview(self):
        for axis in ("y", "x"):                                                      # x = the provisional offline assumption
            self.write_cfg("grasp.json", {"jaw_axis": axis})
            self.put(self.jaw_deg(axis) + 90.0)                                      # long axis across the jaw line
            p = self.arm.plan(350, 200)
            self.assertTrue(p["allowed"], (axis, p["refused"]))
            self.assertEqual((p["jaw_axis"], p["grasp_rule"]), (axis, "grasp_point.select"))
            self.assertGreater(p["grasp_quality"], 0.8)
            self.assertIn("pads", p["grasp_debug"])
            self.assertIsNotNone(p["orient"])
            self.assertFalse(p["orient"]["applied"])                                  # shown, not applied
            self.assertEqual(self.link.sent, [])

    def test_scissors_along_the_fixed_jaw_line_are_refused_while_rotation_is_off(self):
        self.write_cfg("grasp.json", {"jaw_axis": "x"})
        self.put(self.jaw_deg("x"))
        p = self.arm.plan(350, 200)
        self.assertFalse(p["allowed"])
        self.assertIn("perpendicular", p["refused"])
        self.assertIn("grasp_debug", p)

    def test_with_rotation_on_in_the_plan_the_ring_point_follows_the_turned_jaw_line_and_nothing_is_sent(self):
        self.write_cfg("grasp.json", {"jaw_axis": "x"})
        self.write_cfg("orientation.json", {"rotate": True})                              # PC side only: the robot's ROTATE_OK stays False
        ok = 0
        for deg in (10, 40, 75, 110, 150):
            s = self.put(deg)
            p = self.arm.plan(350, 200)
            if not p["allowed"]:                                                      # a wrist limit may refuse some angles: then with its reason
                self.assertIn("turn", (p["orient"] or {}).get("refused", "") + p["refused"], (deg, p["refused"]))
                continue
            ok += 1
            self.assertEqual(p["grasp_rule"], "grasp_point.select")
            u, v = p["pixel"]
            self.assertTrue(s.mask[int(round(v)), int(round(u))] and not s.holes[int(round(v)), int(round(u))], deg)
            self.assertAlmostEqual(s.along((u, v)), 0.4 * SMALL["L"], delta=9.0, msg=deg)
            self.assertTrue(p["orient"]["applied"], deg)
            if p["orient"]["rot_deg"]:
                self.assertTrue(p["command"].endswith("#%d#" % p["orient"]["rot_deg"]), p["command"])
            json.dumps(p)
        self.assertGreaterEqual(ok, 3)
        self.assertEqual(self.link.sent, [])

    def test_other_classes_still_use_the_old_point_and_the_orientation(self):
        s = self.put(0)
        self.tools = [det(s.mask, "tweezers")]
        p = self.arm.plan(350, 200)
        self.assertNotIn("grasp_debug", p)
        self.assertIn("orient", p)


if __name__ == "__main__":
    unittest.main()
