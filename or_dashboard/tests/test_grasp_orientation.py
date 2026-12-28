"""Orientation-aware grasping on the PC (grasp_orientation.py + its hook in arm_move.plan): synthetic rotated tools, dry-run only, no robot.
Tools are rectangles laid on the table plane in BASE millimetres, turned about their own centre, and photographed through the calibration
(so the picture's own orientation never enters the test: the axis must come out in the base frame)."""
import json
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                       # noqa: E402
import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import grasp as G                              # noqa: E402
from or_dashboard import grasp_orientation as O                  # noqa: E402
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, Base, hand_eye_doc   # noqa: E402
from or_dashboard.tests.test_calib import INTR                   # noqa: E402
from or_dashboard.tests.test_pick import PICK_SCRIPT, PickLink, det   # noqa: E402

REF = [2.1774, 2.2573, -0.0857]
T = np.array(hand_eye_doc()["T_base_cam"])
TZ = -14.14
Q_CAP = CAPTURE_FULL["joints_rad"]
ANGLES = (0, 30, 45, 60, 90, 135, 180)
JAW_REF = O.jaw_angle_deg(REF, "y")                              # the default jaw axis, about 2 deg in this calibration


def tool_mask(centre_px, deg, length=120.0, width=12.0, camera=T):
    """A straight tool of length x width mm centred where pixel `centre_px` meets the table, its long axis at `deg` in the BASE frame."""
    c = G.table_points(centre_px[0], centre_px[1], camera, INTR, TZ)[0][:2]
    a = math.radians(deg)
    d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    corners = [c + s * length / 2 * d + t * width / 2 * n for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    px = np.array([G.pixel_of([p[0], p[1], TZ], camera, INTR) for p in corners])
    m = np.zeros((480, 640), np.uint8)
    cv2.fillPoly(m, [np.round(px).astype(np.int32)], 1)
    return m.astype(bool)


def line_diff(a, b):
    """Angle between two LINES (no direction), degrees, 0 ... 90."""
    d = abs((a - b) % 180.0)
    return min(d, 180.0 - d)


class Maths(unittest.TestCase):
    def test_a_line_has_no_direction_so_turns_are_taken_in_minus_90_to_90(self):
        for a, want in ((0, 0), (90, 90), (-90, 90), (91, -89), (180, 0), (-179, 1), (270, 90), (45, 45), (-45, -45)):
            self.assertAlmostEqual(O.wrap90(a), want, places=9, msg=a)

    def test_the_turn_puts_the_jaw_line_across_the_tool(self):
        for tool in range(0, 180, 7):
            t = O.rotation_for(tool, JAW_REF)
            self.assertTrue(-90 < t <= 90, t)
            self.assertAlmostEqual(line_diff(JAW_REF + t, tool + 90.0), 0.0, places=9, msg=tool)

    def test_the_jaw_line_is_the_tool_y_axis_at_ref_seen_from_above(self):
        self.assertAlmostEqual(JAW_REF, 2.02, delta=0.05)                               # tool y ~ base x with the hand-eye reference orientation
        self.assertAlmostEqual(line_diff(O.jaw_angle_deg(REF, "x"), JAW_REF), 90.0, delta=2.0)
        self.assertAlmostEqual(O.jaw_angle_deg(REF, "y", 30.0), JAW_REF + 30.0, places=9)

    def test_the_rotation_is_a_matrix_product_about_the_table_normal(self):
        from robot.tcp_offset import rotvec_to_matrix, matrix_to_rotvec
        R0 = rotvec_to_matrix(REF)
        self.assertTrue(np.allclose(O.rotated_matrix(REF, 0), R0, atol=1e-12))
        for deg in (30, 45, 90, -60, 135, 180):
            R = O.rotated_matrix(REF, deg)
            self.assertTrue(np.allclose(R @ R.T, np.eye(3), atol=1e-12) and abs(np.linalg.det(R) - 1) < 1e-12)
            self.assertAlmostEqual(R[2, 2], R0[2, 2], places=12, msg="the tool's tilt from the vertical does not change")
            self.assertAlmostEqual(line_diff(math.degrees(math.atan2(R[1, 1], R[0, 1])), math.degrees(math.atan2(R0[1, 1], R0[0, 1])) + deg), 0.0, places=6)
            rv = matrix_to_rotvec(R)                                                      # as a rotation vector it is the same rotation ...
            self.assertTrue(np.allclose(rotvec_to_matrix(rv), R, atol=1e-9))
            self.assertFalse(np.allclose(rotvec_to_matrix([REF[0], REF[1], REF[2] + math.radians(deg)]), R, atol=1e-3), "... and NOT rz + deg")

    def test_the_dead_zone_and_the_target_jaw(self):
        ok = {"reliable": True}
        near = dict(ok, angle_deg=(JAW_REF + 90.0 + 2.0) % 180)                          # a tool across the jaws within 2 deg: no turn
        self.assertEqual(O.turn_for(near, JAW_REF), 0)
        self.assertIsNone(O.target_jaw(REF, "y", near))
        along = dict(ok, angle_deg=JAW_REF)                                                # along the jaws: a quarter turn
        self.assertAlmostEqual(abs(O.turn_for(along, JAW_REF)), 90, delta=1)
        j = O.target_jaw(REF, "y", along)
        self.assertAlmostEqual(line_diff(math.degrees(math.atan2(j[1], j[0])), JAW_REF + 90.0), 0.0, delta=1.0)
        self.assertEqual(O.turn_for({"reliable": False, "angle_deg": 33.0}, JAW_REF), 0)


class Axis(unittest.TestCase):
    def test_the_long_axis_comes_out_in_the_base_frame_at_every_angle(self):
        for deg in ANGLES + (-40, 100):
            ax = O.tool_axis(tool_mask((320, 200), deg), T, INTR, TZ)
            self.assertTrue(ax["reliable"], (deg, ax))
            self.assertLess(line_diff(ax["angle_deg"], deg), 1.0, (deg, ax))
            self.assertAlmostEqual(ax["length_mm"], 120.0, delta=4.0)
            self.assertAlmostEqual(ax["width_mm"], 12.0, delta=3.0)
            self.assertGreater(ax["elongation"], 5)

    def test_the_camera_orientation_is_taken_from_the_calibration_not_from_the_picture(self):
        """The same PICTURE under a camera turned 30 deg about the vertical: the tool is 30 deg different in the base frame."""
        mask = tool_mask((320, 200), 20.0)
        base = O.tool_axis(mask, T, INTR, TZ)["angle_deg"]
        c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
        Rz = np.eye(4)
        Rz[:2, :2] = [[c, -s], [s, c]]
        turned = O.tool_axis(mask, Rz @ T, INTR, TZ)["angle_deg"]
        self.assertAlmostEqual(line_diff(turned, base + 30.0), 0.0, delta=0.2)

    def test_unreliable_axes_are_rejected_with_a_reason(self):
        round_ = O.tool_axis(tool_mask((320, 200), 0, length=40, width=40), T, INTR, TZ)
        short = O.tool_axis(tool_mask((320, 200), 0, length=18, width=6), T, INTR, TZ)
        tiny_mask = np.zeros((480, 640), bool)
        tiny_mask[200:208, 300:315] = True
        tiny = O.tool_axis(tiny_mask, T, INTR, TZ)
        cut = O.tool_axis(tool_mask((20, 200), 90, length=200, width=12), T, INTR, TZ)          # (base y is the picture's horizontal here)
        empty = O.tool_axis(np.zeros((480, 640), bool), T, INTR, TZ)
        for name, ax, why in (("round", round_, "too round"), ("short", short, "mm long"), ("tiny", tiny, "pixels"), ("cut off", cut, "edge"), ("empty", empty, "pixels")):
            self.assertFalse(ax["reliable"], name)
            self.assertIn(why, ax["reason"], name)
        self.assertEqual(O.turn_for(round_, JAW_REF), 0)


class Reach(unittest.TestCase):
    """The arm's start is the capture pose (wrist 3 at 285 deg); turning the jaws by theta moves wrist 3 by about -theta (offline UR3e kinematics)."""

    XY = (-300.0, 100.0)

    def test_a_turn_the_wrist_can_do_is_used_as_it_is(self):
        r = O.choose(Q_CAP, REF, self.XY, TZ, 10, -30.0)
        self.assertEqual((r["ok"], r["deg"], r["tried"]), (True, -30, [-30]))
        self.assertLess(r["max_joint_deg"], 350.0)
        none = O.wrist_path(Q_CAP, REF, self.XY, TZ, 10, 0)                              # the trip there without a turn
        self.assertAlmostEqual(r["q6_end_deg"] - none["q6_end_deg"], 30.0, delta=5.0)     # wrist 3 does about +30 deg for a -30 deg turn ...
        r = O.choose(Q_CAP, REF, self.XY, TZ, 10, 88.0)
        self.assertEqual((r["ok"], r["deg"]), (True, 88))
        self.assertAlmostEqual(r["q6_end_deg"] - none["q6_end_deg"], -88.0, delta=5.0)    # ... and about -88 deg for +88 (the 3 deg tilt and the TCP offset add a little)

    def test_a_turn_that_would_wind_wrist_3_past_350_deg_uses_the_half_turn_away_grasp(self):
        for theta, alt in ((-62, 118), (-47, 133), (-85, 95)):
            r = O.choose(Q_CAP, REF, self.XY, TZ, 10, float(theta))
            self.assertTrue(r["ok"], r)
            self.assertEqual((r["deg"], r["tried"]), (alt, [theta, alt]))
            self.assertIn("half-turn-away", r["why"])
            self.assertLess(r["max_joint_deg"], 350.0)
            self.assertEqual(line_diff(JAW_REF + theta, JAW_REF + alt), 0.0)           # the same line: the two fingers swap sides
            self.assertLess(abs(r["q6_end_deg"]), 360.0)

    def test_nothing_is_possible_out_of_reach_or_with_a_tighter_limit(self):
        r = O.choose(Q_CAP, REF, (-900.0, 100.0), TZ, 10, 45.0)
        self.assertFalse(r["ok"])
        self.assertIsNone(r["deg"])
        self.assertIn("cannot reach", r["why"])
        r = O.choose(Q_CAP, REF, self.XY, TZ, 10, 45.0, j_limit_deg=200.0)               # start wrist 3 is 285 deg: beyond a 200 deg limit
        self.assertIsNone(r["deg"])
        self.assertIn("joint 6", r["why"])


class Flow(Base):
    """arm_move.plan with the orientation: dry-run, a fake link, rotated tools photographed through the test calibration."""

    CENTRE = (320, 200)

    def setUp(self):
        super().setUp()
        self.link = PickLink()
        self.tools = []
        self.arm = self.make_arm(countdown_s=0.1, tools=lambda: self.tools, dry_run=True)

    def rotate_on(self, **kw):
        with open(os.path.join(self.tmp, "orientation.json"), "w") as f:
            json.dump(dict({"rotate": True}, **kw), f)
        with open(os.path.join(self.tmp, "grasp.json"), "w") as f:          # the fingers have been checked: they close along y here
            json.dump({"jaw_axis": "y", "jaw_axis_verified": True}, f)

    def test_without_a_verified_jaw_axis_nothing_turns(self):
        for doc in (None, {"jaw_axis": "y"}, {"jaw_axis": "y", "jaw_axis_verified": False}):
            with open(os.path.join(self.tmp, "orientation.json"), "w") as f:
                json.dump({"rotate": True}, f)
            if doc is not None:
                with open(os.path.join(self.tmp, "grasp.json"), "w") as f:
                    json.dump(doc, f)
            p = self.plan_for(60.0)
            self.assertEqual((p["rot_deg"], p["orient"]["applied"], p["draw"]["turn"]), (0, False, "jaw axis not verified"), doc)
            self.assertNotRegex(p["command"], r"#3#-?\d+#$")
            self.assertTrue(any("jaw axis is not verified" in w for w in p["warnings"]), p["warnings"])

    def plan_for(self, deg, **kw):
        self.tools = [det(tool_mask(self.CENTRE, deg, **kw), "tweezers")]
        return self.arm.plan(*self.CENTRE)

    def test_rotating_a_tool_about_its_centre_changes_only_the_angle_not_the_target_position(self):
        self.rotate_on()
        ref = None
        for deg in ANGLES:
            p = self.plan_for(deg)
            o = p["orient"]
            self.assertTrue(p["allowed"], (deg, p["refused"]))
            self.assertTrue(o["reliable"] and o["applied"] or abs(o["rot_deg"]) == 0, (deg, o))
            if ref is None:
                ref = (p["x_mm"], p["y_mm"])
            self.assertLessEqual(abs(p["x_mm"] - ref[0]), 1, deg)                    # the grasp POINT does not move ...
            self.assertLessEqual(abs(p["y_mm"] - ref[1]), 1, deg)
            self.assertLess(line_diff(JAW_REF + o["rot_deg"], deg + 90.0), 1.5 if o["rot_deg"] else O.MIN_TURN_DEG, (deg, o["rot_deg"]))   # ... only the angle follows the tool
            self.assertLess(line_diff(o["tool_deg"], deg), 1.0, deg)
            self.assertEqual(p["command"], "PICKG#%d#%d#3#%d#%d#%d#" % (p["x_mm"], p["y_mm"], o["rot_deg"], p["g"], p["m"]), deg)
            json.dumps(p)                                                             # the page gets it as JSON
        self.assertEqual(self.link.sent, [])                                          # dry-run: nothing was sent

    def test_the_gripper_turn_is_within_90_deg_unless_wrist_3_needs_the_other_side(self):
        self.rotate_on()
        seen = set()
        for deg in range(0, 180, 15):
            p = self.plan_for(deg)
            o = p["orient"]
            self.assertTrue(p["allowed"], (deg, p["refused"]))
            seen.add(abs(o["rot_deg"]) > 90)
            if abs(o["rot_deg"]) > 90:
                self.assertIn("half-turn-away", o["note"])
                self.assertTrue(any("half-turn-away" in w for w in p["warnings"]))
            self.assertLess((o["wrist"] or {}).get("max_joint_deg") or 0, 350.0, deg)
        self.assertEqual(seen, {True, False}, "both kinds of turn occur in a full half-circle of tool angles")

    def test_a_tool_along_the_jaws_is_refused_without_rotation_and_grasped_with_it(self):
        p = self.plan_for(JAW_REF)                                                     # along the REF jaw line: no point across it
        self.assertFalse(p["allowed"])
        self.assertIn("no grasp point", p["refused"])
        self.rotate_on()
        p = self.plan_for(JAW_REF)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertAlmostEqual(abs(p["orient"]["rot_deg"]), 90, delta=3)
        self.assertEqual(p["command"], "PICKG#%d#%d#3#%d#%d#%d#" % (p["x_mm"], p["y_mm"], p["orient"]["rot_deg"], p["g"], p["m"]))
        self.assertFalse(any("ALONG" in w for w in p["warnings"]), p["warnings"])         # the jaws will turn: no warning

    def test_rotation_is_off_by_default_the_page_only_shows_it_and_the_command_is_the_old_one(self):
        p = self.plan_for(60.0)
        o = p["orient"]
        self.assertFalse(o["rotate"] or o["applied"])
        self.assertNotEqual(o["rot_deg"], 0)                                          # what it WOULD do is shown
        self.assertRegex(p["command"], r"^PICKG#-?\d+#-?\d+#3#0#\d+#\d+#$")
        self.assertEqual((len(o["fingers_px"]), len(o["axis_px"]), len(o["close_px"]), len(o["center_px"])), (2, 2, 2, 2))
        self.assertTrue(all(len(f) == 4 for f in o["fingers_px"]))

    def test_an_unreliable_axis_leaves_the_jaws_at_ref_and_says_why(self):
        self.rotate_on()
        self.tools = [det(tool_mask(self.CENTRE, 40.0, length=34.0, width=20.0), "round box")]
        p = self.arm.plan(*self.CENTRE)
        o = p["orient"]
        if p["allowed"]:                                                               # (a grasp point may exist across such a short tool)
            self.assertFalse(o["reliable"])
            self.assertEqual((o["rot_deg"], o["applied"]), (0, False))
            self.assertRegex(p["command"], r"^PICKG#-?\d+#-?\d+#3#0#\d+#\d+#$")
            self.assertTrue(any("orientation not used" in w for w in p["warnings"]), p["warnings"])

    def test_a_rotation_the_arm_cannot_make_refuses_the_plan_when_rotation_is_on(self):
        self.rotate_on(j_limit_deg=200)                                               # wrist 3 starts at 285 deg: no turn fits
        p = self.plan_for(60.0)
        self.assertFalse(p["allowed"])
        self.assertIn("must turn", p["refused"])
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        p = self.plan_for(JAW_REF + 90.0)                                              # across the REF jaws already: no turn needed, no refusal
        self.assertTrue(p["allowed"], p["refused"])
        self.assertEqual(p["orient"]["rot_deg"], 0)

    def test_the_frozen_pose_is_what_is_sent_and_nothing_else_is_asked_of_the_robot(self):
        self.rotate_on()
        self.arm = self.make_arm(countdown_s=0.1, tools=lambda: self.tools)                 # live
        p = self.plan_for(60.0)
        want = p["command"]
        self.assertTrue(p["orient"]["applied"] and want.endswith("#%d#" % p["orient"]["rot_deg"]), want)
        time.sleep(self.arm.countdown_s + 0.05)
        self.arm.go(p["token"])
        self.assertTrue(self.wait(lambda: self.arm.moving is None))
        self.assertEqual(self.link.sent, [want])                                       # exactly the planned (x, y, dz, angle)

    def wait(self, fn, secs=3.0):
        end = time.time() + secs
        while time.time() < end and not fn():
            time.sleep(0.01)
        return fn()

    def test_a_bad_orientation_json_is_ignored_with_a_warning_and_rotation_stays_off(self):
        with open(os.path.join(self.tmp, "orientation.json"), "w") as f:
            f.write("{nope")
        p = self.plan_for(60.0)
        self.assertFalse(p["orient"]["rotate"])
        self.assertTrue(any("orientation.json" in w for w in p["warnings"]), p["warnings"])
        cfg, err = O.settings(os.path.join(self.tmp, "orientation.json"))
        self.assertEqual((cfg, bool(err)), (O.DEFAULTS, True))
        with open(os.path.join(self.tmp, "orientation.json"), "w") as f:
            json.dump({"rotate": "yes", "j_limit_deg": 10, "x": 1}, f)
        cfg, err = O.settings(os.path.join(self.tmp, "orientation.json"))
        self.assertEqual(cfg, O.DEFAULTS)
        self.assertIn("rotate", err)


if __name__ == "__main__":
    unittest.main()
