"""v11: the moving badge (CSS), the closing-axis rule, the rotation gate report, grasp height layers, tweezers ends. No robot, no camera."""
import os
import re
import sys
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                                       # noqa: E402

from or_dashboard import arm_move as AM                                  # noqa: E402
from or_dashboard import grasp_height as GH                              # noqa: E402
from or_dashboard import grasp_orientation as O                          # noqa: E402
from or_dashboard import rotation_gate as RG                             # noqa: E402
from or_dashboard import tweezers as TW                                  # noqa: E402
from or_dashboard.tests.test_calib import INTR                           # noqa: E402
from or_dashboard.tests.test_pick import PICK_SCRIPT, T, TABLE_Z, Flow, bar, det  # noqa: E402
from robot import robot_guard as RGD                                     # noqa: E402

STATIC = os.path.join(os.path.dirname(os.path.dirname(__file__)), "static")
PPM = INTR["fx"] / 494.14


class MovingBadge(unittest.TestCase):
    def test_the_badge_has_its_own_class_and_no_stretching_offsets(self):
        html = open(os.path.join(STATIC, "control.html"), encoding="utf-8").read()
        css = open(os.path.join(STATIC, "control.css"), encoding="utf-8").read()
        live = open(os.path.join(STATIC, "live.css"), encoding="utf-8").read()
        self.assertIn('class="movebadge" id="moving"', html)
        self.assertNotIn('class="moving"', html)                       # live.css .moving = full-width banner with inset-inline:0 / bottom:0: never reuse it here
        self.assertRegex(live, r"\.moving \{[^}]*inset-inline: 0")
        rule = re.search(r"\.live \.movebadge \{([^}]*)\}", css).group(1)
        for need in ("left: auto", "bottom: auto", "width: auto", "height: auto", "pointer-events: none", "font-size: 13px"):
            self.assertIn(need, rule)
        self.assertNotRegex(css, r"\.live \.moving")


class ClosingAxis(unittest.TestCase):
    def test_the_closing_axis_is_perpendicular_to_the_tool_axis_mod_180(self):
        for tool, close in ((0, 90), (30, 120), (45, 135), (90, 0), (135, 45), (170, 80)):
            self.assertAlmostEqual(RG.closing_axis_deg(tool), close)

    def test_the_turn_puts_the_jaw_line_across_the_tool_for_every_angle_and_either_jaw_axis(self):
        for jaw_ref in (-3.0, 87.0, 12.5):
            for tool in range(0, 180, 7):
                th = O.rotation_for(tool, jaw_ref)
                self.assertTrue(-90 < th <= 90)
                self.assertAlmostEqual(((jaw_ref + th) - RG.closing_axis_deg(tool) + 90) % 180 - 90, 0, places=6)

    def test_a_synthetic_tool_at_30_degrees_is_found_and_asked_for_a_closing_axis_of_120(self):
        import math
        m = np.zeros((480, 640), bool)
        ys, xs = np.mgrid[0:480, 0:640]
        # a 140 x 12 px bar rotated 30 deg in the BASE frame: build it from base points through the same calibration
        from or_dashboard import grasp as G
        for s in np.linspace(-70, 70, 400):
            for t in np.linspace(-6, 6, 8):
                a = math.radians(30)
                p = np.array([-250 + s * math.cos(a) - t * math.sin(a), 150 + s * math.sin(a) + t * math.cos(a), TABLE_Z])
                u, v = G.pixel_of(p, T, INTR)
                m[int(round(v)), int(round(u))] = True
        import cv2
        m = cv2.dilate(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        ax = O.tool_axis(m, T, INTR, TABLE_Z)
        self.assertTrue(ax["reliable"], ax)
        self.assertAlmostEqual(ax["angle_deg"], 30.0, delta=2.0)
        self.assertAlmostEqual(RG.closing_axis_deg(ax["angle_deg"]), 120.0, delta=2.0)


class Gates(unittest.TestCase):
    def orient(self, **kw):
        o = {"reliable": True, "reason": "", "tool_deg": 30.0, "closing_deg": 120.0, "length_mm": 120.0, "width_mm": 8.0, "jaw_ref_deg": 2.0, "rot_deg": 28,
             "theta0_deg": 28, "refused": "", "wrist": {"q6_end_deg": 250.0}, "applied": False}
        o.update(kw)
        return o

    def test_default_state_is_blocked_by_an_intentional_gate_first(self):
        r = RG.report(self.orient(), False, False, False)
        self.assertEqual((r["state"], r["blocked_by"], r["intentional"]), ("blocked", "file", True))
        self.assertIn("intentional", r["reason"])
        self.assertEqual((r["tool_deg"], r["closing_deg"], r["planned_deg"]), (30.0, 120.0, 28))
        self.assertEqual([g["key"] for g in r["gates"]], ["axis", "needed", "file", "jaw", "reach", "robot"])

    def test_unverified_jaw_axis_and_robot_flag_are_reported_in_order(self):
        self.assertEqual(RG.report(self.orient(), True, False, True)["blocked_by"], "jaw")
        self.assertEqual(RG.report(self.orient(), True, True, False)["blocked_by"], "robot")
        self.assertEqual(RG.report(self.orient(), True, True, True)["state"], "enabled")

    def test_a_problem_is_not_called_intentional(self):
        r = RG.report(self.orient(refused="joint 6 would reach 360 deg"), True, True, True)
        self.assertEqual((r["state"], r["blocked_by"], r["intentional"]), ("blocked", "reach", False))
        r = RG.report(self.orient(reliable=False, reason="the mask touches the picture's edge", tool_deg=None), True, True, True)
        self.assertEqual((r["state"], r["blocked_by"], r["intentional"]), ("blocked", "axis", False))

    def test_already_across_needs_no_turn(self):
        self.assertEqual(RG.report(self.orient(theta0_deg=0, rot_deg=0), False, False, False)["state"], "not_needed")

    def test_the_repo_script_has_rotate_ok_true(self):
        self.assertIs(RG.robot_rotate_ok_in_source(), True)


class Height(unittest.TestCase):
    def test_resolve_accepts_1_to_60_and_refuses_the_rest_without_changing_anything(self):
        for dz in (1, 2, 3, 10, "60", 60):
            d = GH.resolve(dz)
            self.assertTrue(d["valid"], dz)
            self.assertEqual(d["requested"], int(dz))
            self.assertEqual(d["ambiguity"], "")
        for dz in (-1, 0, 61, 2.5, "x", float("nan"), float("inf")):
            d = GH.resolve(dz)
            self.assertFalse(d["valid"], dz)
            self.assertIsNone(d["requested"])
            self.assertEqual(d["status"], "Grasp height must be 1 to 60 mm")
        self.assertEqual(GH.resolve("")["requested"], 3)

    def test_the_guard_only_lets_1_to_60_through(self):
        for dz in (1, 2, 3, 9, 10, 59, 60):
            self.assertTrue(RGD.is_allowed("PICK#-300#100#%d#" % dz, allow_motion=True), dz)
        for dz in (0, 61, 100, 999):
            self.assertFalse(RGD.is_allowed("PICK#-300#100#%d#" % dz, allow_motion=True), dz)
        self.assertFalse(RGD.is_allowed("PICK#-300#100#-1#", allow_motion=True))
        self.assertTrue(RGD.is_allowed("PICK#-300#100#1#-30#", allow_motion=True))

    def test_no_hidden_3_mm_minimum_is_left(self):
        from robot import motion_constants as MC
        self.assertEqual((MC.PICK_DZ_MIN_MM, MC.PICK_DZ_MAX_MM, MC.PICK_DZ_DEFAULT_MM), (1, 60, 3))
        self.assertEqual((GH.MIN_MM, GH.MAX_MM, GH.DEFAULT_MM, AM.DZ_MIN_MM), (1, 60, 3, 1))
        html = open(os.path.join(STATIC, "control.html"), encoding="utf-8").read()
        self.assertIn('min="1" max="60" step="1" value="" placeholder="auto"', html)
        js = open(os.path.join(STATIC, "control.js"), encoding="utf-8").read()
        self.assertNotIn("|| 3;", js)
        self.assertNotIn("[3, 60]", js)
        src = open(RG.ROBOT_SOURCE, encoding="utf-8").read()
        self.assertIn("dz_out_of_range", src)
        self.assertNotIn("dz_clamped_from", src)


class HeightInThePlanner(Flow):
    def test_1_and_2_mm_are_planned_live_and_in_dry_run_0_is_refused_in_both(self):
        for dry in (False, True):
            arm = self.arm if not dry else self.make_arm(countdown_s=0.1, tools=lambda: self.tools, dry_run=True)
            self.assertEqual(arm.state()["dz_range_mm"], [1, 60])
            for dz in (1, 2, 3):
                p = arm.plan(300, 150, dz_mm=dz)
                self.assertEqual(p["dz_mm"], dz)
                self.assertTrue(p["command"].split("#")[3] == str(dz))
                self.assertEqual(p["dz_report"]["ambiguity"], "")
                self.assertFalse(any("grasp height" in w for w in p["warnings"]))
            for bad in (0, -1, 61):
                with self.assertRaisesRegex(AM.ArmError, "from 1 to 60"):
                    arm.plan(300, 150, dz_mm=bad)

    def test_an_empty_height_field_gives_each_tool_its_own_height(self):
        real = {"scissors": 1, "scissors_large": 1, "scissors_small": 2, "stick": 2, "tweezers": 2, "round box": 2}
        import importlib.util
        spec = importlib.util.spec_from_file_location("gh_fresh", GH.__file__, submodule_search_locations=None)
        fresh = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fresh)
        self.assertEqual(fresh.CLASS_MM, real)
        with mock.patch.dict(GH.CLASS_MM, real):
            for name, mm in list(real.items()) + [("something else", 3)]:
                self.assertEqual(GH.for_class(name), mm, name)
            self.assertEqual(self.arm.plan(300, 150, dz_mm="")["dz_mm"], 1)              # the test tool is "scissors"
            self.assertEqual(self.arm.plan(300, 150, dz_mm=7)["dz_mm"], 7)               # a typed number wins

    def test_a_live_send_below_3_mm_needs_the_script_with_the_1_mm_floor(self):
        self.link.script = PICK_SCRIPT                                   # the v10 script: clamps 1 / 2 up to 3
        self.assertIn("the script with the 1 mm floor", " ".join(self.arm.not_ready("PICK", False, True)))
        self.assertEqual([w for w in self.arm.not_ready("PICK", False, False) if "1 mm floor" in w], [])
        self.link.script = PICK_SCRIPT + "-dz1"
        self.assertEqual([w for w in self.arm.not_ready("PICK", False, True) if "1 mm floor" in w], [])

    def test_a_forged_plan_with_a_bad_height_is_refused_at_go(self):
        p = self.arm.plan(300, 150, dz_mm=5)
        self.arm.plan_["dz_mm"] = 0
        time.sleep(self.arm.countdown_s + 0.05)
        with self.assertRaisesRegex(AM.ArmError, "outside 1 ... 60"):
            self.arm.go(p["token"])
        self.assertEqual(self.link.sent, [])


class RingToolGuard(unittest.TestCase):
    """A ring tool's grasp point is judged across the jaw line; with an unverified jaw axis a LIVE pick is refused, rotation on or off."""
    def setUp(self):
        from or_dashboard.tests.test_arm_move import Base
        from or_dashboard.tests import test_grasp_point as GPT
        self.b = Base("run")
        self.b.setUp()
        self.b.link.script = PICK_SCRIPT
        s = GPT.Synth(GPT.SMALL, 350, 200, 0, ppm=1.215)
        self.b.cam.color = s.color
        self.tools = [GPT.det(s.mask, "scissors_small")]
        self.live = self.b.make_arm(countdown_s=0.1, tools=lambda: self.tools)
        self.dry = self.b.make_arm(countdown_s=0.1, tools=lambda: self.tools, dry_run=True)

    def verified(self, value):
        import json
        with open(self.live.grasp_path, "w", encoding="utf-8") as f:
            json.dump({"jaw_axis": "y"} if value is None else {"jaw_axis": "y", "jaw_axis_verified": value}, f)

    def test_live_ring_pick_is_refused_while_jaw_axis_verified_is_false_or_missing(self):
        for value in (None, False):
            self.verified(value)
            p = self.live.plan(350, 200)
            self.assertFalse(p["allowed"], value)
            self.assertIn("jaw_axis_verified is false", p["refused"])
        self.assertEqual(self.live.state()["status"]["text"], "Jaw axis not checked yet - can't pick a ring tool")

    def test_rotation_off_or_on_makes_no_difference_to_the_guard(self):
        import json
        self.verified(False)
        with open(os.path.join(os.path.dirname(self.live.grasp_path), "orientation.json"), "w", encoding="utf-8") as f:
            json.dump({"rotate": True}, f)
        self.assertIn("jaw_axis_verified is false", self.live.plan(350, 200)["refused"])

    def test_a_verified_axis_lifts_the_guard_and_dry_run_only_warns(self):
        p = self.dry.plan(350, 200)
        self.assertTrue(p["allowed"])
        self.assertTrue(any("jaw axis not verified" in w for w in p["warnings"]))
        self.verified(True)
        p = self.live.plan(350, 200)
        self.assertTrue(p["allowed"], p["refused"])

    def test_a_plan_made_while_verified_is_refused_at_go_when_the_file_changes_back(self):
        self.verified(True)
        p = self.live.plan(350, 200)
        self.assertTrue(p["allowed"], p["refused"])
        self.verified(False)
        time.sleep(self.live.countdown_s + 0.05)
        with self.assertRaisesRegex(AM.ArmError, "jaw_axis_verified is false"):
            self.live.go(p["token"])
        self.assertEqual(self.b.link.sent, [])


class TweezersUsedWithRotation(Flow):
    """With rotation ON (and a verified jaw axis) the plan's grasp pixel is the joined-end point of tweezers.py; with rotation off it is only advice."""
    def tweezers_mask(self):
        m = np.zeros((480, 640), bool)
        L, w, gap, x0, y0 = int(120 * PPM), int(3 * PPM), int(10 * PPM), 200, 240
        m[y0 - gap // 2 - w:y0 + gap // 2 + w, x0:x0 + int(35 * PPM)] = True          # joined part, connected to both arms
        m[y0 - gap // 2 - w:y0 - gap // 2, x0 + int(35 * PPM):x0 + L] = True
        m[y0 + gap // 2:y0 + gap // 2 + w, x0 + int(35 * PPM):x0 + L] = True
        return m

    def setup_files(self, rotate):
        import json
        base = os.path.dirname(self.arm.grasp_path)
        with open(self.arm.grasp_path, "w", encoding="utf-8") as f:
            json.dump({"jaw_axis": "y", "jaw_axis_verified": True}, f)
        with open(os.path.join(base, "orientation.json"), "w", encoding="utf-8") as f:
            json.dump({"rotate": rotate}, f)

    def test_rotation_on_uses_the_joined_end_point_and_rotation_off_does_not(self):
        m = self.tweezers_mask()
        self.tools = [det(m, "tweezers")]
        expect = TW.analyze(m, T, INTR, TABLE_Z)
        self.assertTrue(expect["ok"])
        self.setup_files(True)
        on = self.arm.plan(240, 240)
        off_arm = None
        self.assertIn("tweezers: grasp", " ".join(on["warnings"]), on["warnings"])
        self.assertAlmostEqual(on["pixel"][0], round(expect["grasp_px"][0]), delta=1.0)
        self.assertAlmostEqual(on["pixel"][1], round(expect["grasp_px"][1]), delta=1.0)
        self.setup_files(False)
        off = self.arm.plan(240, 240)
        self.assertIn("used when rotation is on", " ".join(off["warnings"]))
        self.assertNotAlmostEqual(off["pixel"][0], on["pixel"][0], delta=3.0)        # the usual point (narrowest across the fixed jaws) is elsewhere


class PlanReportsRotation(Flow):
    def test_the_plan_carries_the_gate_report(self):
        p = self.arm.plan(300, 150)
        r = p["rotation"]
        self.assertEqual(r["state"], "blocked" if r["tool_deg"] is not None and r["planned_deg"] else r["state"])
        self.assertEqual([g["key"] for g in r["gates"]][:1], ["axis"])
        self.assertIn(r["state"], ("blocked", "not_needed"))
        self.assertRegex(p["command"], r"^PICK#-?\d+#-?\d+#3#$")


class Tweezers(unittest.TestCase):
    def tweezers(self, flip=False, transpose=False, closed=False):
        m = np.zeros((480, 640), bool)
        L, w, gap, x0, y0 = int(120 * PPM), int(3 * PPM), int(10 * PPM), 200, 240
        m[y0 - gap // 2 - w:y0 + gap // 2 + w, x0:x0 + int(35 * PPM)] = True          # the joined part: as wide as both arms and the gap
        if closed:
            m[y0 - w:y0 + w, x0:x0 + L] = True
        else:
            m[y0 - gap // 2 - w:y0 - gap // 2, x0 + int(35 * PPM):x0 + L] = True
            m[y0 + gap // 2:y0 + gap // 2 + w, x0 + int(35 * PPM):x0 + L] = True
        m = m[:, ::-1] if flip else m
        return m.T.copy() if transpose else m.copy()

    def test_joined_end_and_tips_are_told_apart_whichever_way_it_lies(self):
        for kw, joined_x_low in (({}, True), ({"flip": True}, False)):
            r = TW.analyze(self.tweezers(**kw), T, INTR, TABLE_Z)
            self.assertTrue(r["ok"], r)
            jx, tx, gx = r["joined_px"][0], r["tip_px"][0], r["grasp_px"][0]
            self.assertEqual(jx < tx, joined_x_low)
            self.assertLess(abs(gx - jx), abs(gx - tx))                  # the grasp is nearer the joined end
            self.assertLess(r["s_from_joined_mm"], r["split_from_joined_mm"] - TW.FINGER_W_MM / 2 + 0.01)   # both pads stay on the solid part
            self.assertEqual(r["pads"]["contact"], [1.0, 1.0])
        r = TW.analyze(self.tweezers(transpose=True), T, INTR, TABLE_Z)
        self.assertTrue(r["ok"] and r["joined_px"][1] < r["tip_px"][1])

    def test_closed_tweezers_give_no_advice(self):
        r = TW.analyze(self.tweezers(closed=True), T, INTR, TABLE_Z)
        self.assertFalse(r["ok"])
        self.assertIn("cannot be told apart", r["reason"])

    def test_a_joined_part_too_short_for_both_pads_is_refused(self):
        m = np.zeros((480, 640), bool)
        w, gap = int(3 * PPM), int(10 * PPM)
        m[240 - gap // 2 - w:240 + gap // 2 + w, 200:200 + int(15 * PPM)] = True              # 15 mm joined: a 22 mm pad does not fit
        m[240 - gap // 2 - w:240 - gap // 2, 200 + int(15 * PPM):200 + int(120 * PPM)] = True
        m[240 + gap // 2:240 + gap // 2 + w, 200 + int(15 * PPM):200 + int(120 * PPM)] = True
        self.assertFalse(TW.analyze(m, T, INTR, TABLE_Z)["ok"])


# ---------------------------------------------------------------------------------------------------------------- Task 4 (experimental, offline)
from or_dashboard import tilt_planner as TP                              # noqa: E402
from or_dashboard.tests.synth_tilt import scene                          # noqa: E402


class TiltPlanner(unittest.TestCase):
    def plan(self, axis, rise, hole=0.0, noise=0.5):
        m, d = scene(axis, rise, noise, hole)
        return TP.plan(m, d, T, INTR, TABLE_Z, axis, (-250.0, 150.0), 10.0)

    def test_a_flat_tool_rotated_in_the_picture_stays_vertical_for_every_angle(self):
        for axis in (0, 25, 40, 90, 150):
            r = self.plan(axis, 0)
            self.assertEqual(r["chosen"], "vertical", axis)
            self.assertFalse(r["tilt_considered"])
            self.assertLess(abs(r["axis3d"]["elevation_deg"]), 1.0)
            self.assertAlmostEqual(r["closing_deg"], (axis + 90) % 180, delta=0.1)

    def test_a_raised_end_is_measured_but_a_lean_still_has_to_win(self):
        r = self.plan(40, 90)
        self.assertTrue(r["tilt_considered"])
        self.assertAlmostEqual(r["axis3d"]["elevation_deg"], 34.7, delta=1.5)
        self.assertEqual([c["label"] for c in r["candidates"]][0], "vertical")
        self.assertGreater(len(r["candidates"]), 3)

    def test_unreliable_depth_never_allows_a_lean(self):
        for rise in (0, 90):
            r = self.plan(40, rise, hole=0.7)
            self.assertFalse(r["depth"]["ok"])
            self.assertFalse(r["tilt_considered"])
            self.assertEqual((r["chosen"], len(r["candidates"])), ("vertical", 1))
            self.assertIn("depth is not reliable", r["reasons"][0])

    def test_below_table_readings_are_glare(self):
        m, d = scene(40, 0, 0.0)
        d = d.copy()
        d[m] = d[m] * 1.02                                               # 2 % too far = about 9 mm below the table
        r = TP.plan(m, d, T, INTR, TABLE_Z, 40, (-250.0, 150.0), 10.0)
        self.assertFalse(r["depth"]["ok"])

    def test_nothing_is_ever_executable_and_every_lean_is_over_the_robots_limit(self):
        r = self.plan(40, 140)
        self.assertFalse(r["executable"])
        self.assertEqual(r["physical_tilt_limit_deg"], 2.9)
        for c in r["candidates"][1:]:
            self.assertGreater(c["tilt_deg"], 2.9)
        self.assertEqual(r["candidates"][0]["tilt_deg"], 0.0)

    def test_the_grasp_centre_is_kept_for_every_candidate(self):
        b = np.array([25.0, 0.0, 200.0])
        C = np.array([-250.0, 150.0, TABLE_Z + 5.0])
        for pitch, roll in ((0, 0), (20, 0), (-24, 0), (10, 10), (30, -10)):
            R = TP.gripper_frame(130.0, pitch, roll, 40.0)
            self.assertTrue(np.allclose(TP.flange_position(C, R, b) + R @ b, C))        # the TCP point stays on C
            self.assertAlmostEqual(abs(np.linalg.det(R) - 1.0), 0.0, places=9)

    def test_yaw_only_compensation_does_not_cover_a_lean(self):
        ref = TP.gripper_frame(130.0)
        self.assertAlmostEqual(TP.centre_shift_mm(TP.gripper_frame(175.0), ref, [0.0, 0.0, 3.0]), 0.0, places=9)    # a turn about z: a TCP LENGTH error does not matter
        self.assertGreater(TP.centre_shift_mm(TP.gripper_frame(130.0, 20.0, 0.0), ref, [0.0, 0.0, 3.0]), 0.9)       # a lean: it does (3 mm * sin 20 deg)

    def test_the_table_and_a_low_start_are_checked(self):
        C = np.array([-250.0, 150.0, TABLE_Z + 0.0])
        R = TP.gripper_frame(130.0, 0.0, 25.0, 40.0)                     # a sideways lean at dz = 0: the low pad goes under the table
        chk = TP.check_candidate(C, R, 10.0, TABLE_Z, (25.0, 0.0, 200.0), T, INTR)
        self.assertFalse(chk["ok"])
        self.assertTrue(any("below the table plane" in p for p in chk["problems"]), chk["problems"])
        self.assertTrue(TP.check_candidate(C, TP.gripper_frame(130.0), 10.0, TABLE_Z, (25.0, 0.0, 200.0), T, INTR)["ok"])

    def test_the_prototype_is_isolated_from_the_arm(self):
        for mod in ("arm_move", "cycle", "robot_link", "__main__", "server", "control"):
            src = open(os.path.join(os.path.dirname(STATIC), mod + ".py"), encoding="utf-8").read()
            self.assertNotIn("tilt_planner", src, mod)
            self.assertNotIn("tilt_view", src, mod)


if __name__ == "__main__":
    unittest.main()
