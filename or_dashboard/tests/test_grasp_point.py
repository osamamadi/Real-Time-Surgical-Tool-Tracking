"""The class-specific grasp point of the ring tools (grasp_point.py) on SYNTHETIC scissors (drawn here, so the truth is known), the
old rule's failure on them, and the hook in arm_move.plan. No robot, no dashboard, no camera."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                       # noqa: E402
import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import grasp as G                              # noqa: E402
from or_dashboard import grasp_point as GP                       # noqa: E402
from or_dashboard.detector import Detected                       # noqa: E402
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, Base, hand_eye_doc   # noqa: E402
from or_dashboard.tests.test_calib import INTR                   # noqa: E402

PPM = 1.37
SMALL = {"L": 128.0, "ring_c": 14.0, "ring_dy": 11.0, "ring_r": 13.0, "hole_r": 7.5, "shank": 4.5, "apex": None}
LARGE = {"L": 164.0, "ring_c": 16.0, "ring_dy": 24.0, "ring_r": 17.0, "hole_r": 11.0, "shank": 4.0, "apex": 66.0}
BG, DARK, FACE = (128, 128, 128), (55, 55, 55), (95, 95, 95)


class Synth:
    """A drawn ring tool: .mask (filled, like a YOLO mask), .color (BGR), .rings (disks of the ring walls + holes), .holes (true holes)."""

    def __init__(self, spec, cx, cy, axis_deg, ppm=PPM, shape=(480, 640)):
        self.spec, self.ppm = spec, ppm
        th = math.radians(axis_deg)
        self.a = np.array([math.cos(th), math.sin(th)])
        self.b = np.array([-self.a[1], self.a[0]])
        self.o = np.array([cx, cy], float) - self.a * (spec["L"] / 2.0) * ppm       # the ring end
        h, w = shape
        self.color = np.full((h, w, 3), BG, np.uint8)
        self.mask = np.zeros((h, w), np.uint8)
        self.ringdisk = np.zeros((h, w), np.uint8)
        self.holes = np.zeros((h, w), np.uint8)
        s = spec
        for sg in (-1, 1):
            c = self.px(s["ring_c"], sg * s["ring_dy"])
            for img, col, r in ((self.color, DARK, s["ring_r"]), (self.mask, 1, s["ring_r"]), (self.ringdisk, 1, s["ring_r"])):
                cv2.circle(img, c, int(round(r * ppm)), col, -1, cv2.LINE_8)
            cv2.circle(self.color, c, int(round(s["hole_r"] * ppm)), BG, -1)
            cv2.circle(self.holes, c, int(round(s["hole_r"] * ppm)), 1, -1)
        if s["apex"] is None:                                                       # closed: one shank from the rings to the tip
            self.poly(self.mask, [(s["ring_c"], -s["shank"]), (s["L"], -s["shank"] * 0.8), (s["L"], s["shank"] * 0.8), (s["ring_c"], s["shank"])], 1)
            self.poly(self.color, [(s["ring_c"], -s["shank"]), (s["L"], -s["shank"] * 0.8), (s["L"], s["shank"] * 0.8), (s["ring_c"], s["shank"])], FACE)
        else:                                                                       # open handles: two bars meet at the apex, air between them
            ap, rc, dy = s["apex"], s["ring_c"], s["ring_dy"]
            self.poly(self.mask, [(rc, -dy), (34, -10), (ap, -3.5), (ap, 3.5), (34, 10), (rc, dy)], 1)
            for sg in (-1, 1):                                                      # each handle: ring -> neck -> the apex, 4.5 mm of metal
                pts = [self.px(rc, sg * dy), self.px(34, sg * 8), self.px(ap, sg * 2.5)]
                cv2.polylines(self.color, [np.array(pts, np.int32)], False, DARK, int(round(4.5 * ppm)))
            self.poly(self.mask, [(ap, -4.0), (s["L"], -3.5), (s["L"], 3.5), (ap, 4.0)], 1)
            self.poly(self.color, [(ap, -4.0), (s["L"], -3.5), (s["L"], 3.5), (ap, 4.0)], FACE)
            gap = np.zeros(shape, np.uint8)
            self.poly(gap, [(38, -5.0), (38, 5.0), (ap - 3, 1.5), (ap - 3, -1.5)], 1)
            self.holes |= gap
            self.color[gap > 0] = BG
        self.mask = self.mask > 0
        self.ringdisk = self.ringdisk > 0
        self.holes = self.holes > 0

    def px(self, x_mm, y_mm):
        p = self.o + self.a * x_mm * self.ppm + self.b * y_mm * self.ppm
        return int(round(p[0])), int(round(p[1]))

    def poly(self, img, pts_mm, col):
        cv2.fillPoly(img, [np.array([self.px(*p) for p in pts_mm], np.int32)], col)

    def at(self, x_mm, y_mm=0.0):
        return self.o + self.a * x_mm * self.ppm + self.b * y_mm * self.ppm

    def along(self, uv):
        return float((np.asarray(uv, float) - self.o) @ self.a / self.ppm)


def pad_mask(debug, shape):
    m = np.zeros(shape, np.uint8)
    for q in debug.get("pads", []):
        cv2.fillPoly(m, [np.round(np.array(q)).astype(np.int32)], 1)
    return m > 0


def det(mask, name="scissors_small", score=0.9):
    ys, xs = mask.nonzero()
    return Detected(4, name, score, [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], [], mask)


class Holes(unittest.TestCase):
    def test_a_filled_mask_hides_the_holes_the_picture_shows(self):
        s = Synth(SMALL, 320, 240, 20)
        self.assertEqual(int((s.mask & s.holes).sum()), int(s.holes.sum()))          # the mask covers the holes (as a YOLO mask does)
        h = GP.find_holes(s.mask, s.color, PPM)
        rings = [x for x in h if x["kind"] == "ring"]
        self.assertEqual((len(h), len(rings)), (2, 2))
        for r in rings:
            self.assertAlmostEqual(r["area_mm2"], math.pi * SMALL["hole_r"] ** 2, delta=0.3 * math.pi * SMALL["hole_r"] ** 2)

    def test_open_handles_have_two_ring_holes_and_a_long_gap(self):
        s = Synth(LARGE, 320, 240, 200)
        kinds = sorted(x["kind"] for x in GP.find_holes(s.mask, s.color, PPM))
        self.assertEqual(kinds, ["gap", "ring", "ring"])

    def test_without_a_picture_nothing_is_found_and_a_ring_tool_is_not_grasped_blind(self):
        s = Synth(SMALL, 320, 240, 0)
        self.assertIsNone(GP.find_holes(s.mask, None, PPM))
        r = GP.select("scissors_small", s.mask, None, None, PPM)
        self.assertFalse(r["ok"])
        self.assertIn("no colour picture", r["reject"])


class SmallScissors(unittest.TestCase):
    def test_the_point_is_on_the_solid_shank_near_the_pivot_clear_of_the_rings_at_any_angle(self):
        for ang in (0, 35, 90, 150, 200, 300):
            s = Synth(SMALL, 330, 250, ang)
            r = GP.select("scissors_small", s.mask, s.color, None, PPM)
            self.assertTrue(r["ok"], (ang, r["reject"]))
            u, v = r["u"], r["v"]
            self.assertTrue(s.mask[int(round(v)), int(round(u))] and not s.holes[int(round(v)), int(round(u))], ang)
            self.assertAlmostEqual(s.along((u, v)), 0.4 * SMALL["L"], delta=8.0)        # around the pivot (40 % of the length)
            self.assertFalse((pad_mask(r["debug"], s.mask.shape) & s.ringdisk).any(), ang)    # no fingertip on a ring
            self.assertGreater(r["quality"], 0.85, ang)
            self.assertAlmostEqual(r["width_mm"], 2 * SMALL["shank"], delta=2.5)
            self.assertEqual(r["reject"], "")
            c1, c2 = (np.array(c) for c in r["debug"]["contacts"])                      # both fingertips touch, on opposite sides
            self.assertGreater(float((c1 - np.array([u, v])) @ (c2 - np.array([u, v]))), -1e9)
            self.assertLess(float((c1 - np.array([u, v])) @ (c2 - np.array([u, v]))), 0.0)
            for k in ("old", "ring_end", "blade_end", "pivot", "closing_line", "pads", "contacts", "axis", "holes"):
                self.assertIn(k, r["debug"])

    def test_ring_end_and_blade_end_are_told_apart(self):
        s = Synth(SMALL, 330, 250, 123)
        r = GP.select("scissors_small", s.mask, s.color, None, PPM)
        ring, blade = np.array(r["debug"]["ring_end"]), np.array(r["debug"]["blade_end"])
        self.assertLess(np.linalg.norm(ring - s.at(0)), 8)
        self.assertLess(np.linalg.norm(blade - s.at(SMALL["L"])), 8)

    def test_the_lab_failure_old_rule_in_a_ring_when_the_tool_lies_along_the_jaw_line(self):
        jaw = (0.0, 1.0)                                                             # the jaw line, vertical in the picture
        s = Synth(SMALL, 294, 272, 99)                                               # long axis 9 deg from the jaw line (the lab log: 7-9)
        old = G.grasp_point(s.mask, jaw, PPM)
        self.assertIsNotNone(old)
        iu, iv = int(round(old["u"])), int(round(old["v"]))
        self.assertTrue(s.ringdisk[iv, iu], old)                                     # the old point is in the ring area ...
        self.assertTrue(s.holes[iv, iu], old)                                        # ... in the hole itself (air)
        self.assertAlmostEqual(old["width_mm"], 2 * SMALL["ring_r"], delta=4.0)      # the lab log: width 25.7 / 27.9 mm = a ring, not the 9 mm shank
        self.assertLess(s.along((old["u"], old["v"])), 28.0)
        refused = GP.select("scissors_small", s.mask, s.color, jaw, PPM, None, (old["u"], old["v"]))
        self.assertFalse(refused["ok"])                                              # the new rule does not grasp along the tool ...
        self.assertIn("perpendicular", refused["reject"])
        ok = GP.select("scissors_small", s.mask, s.color, None, PPM, None, (old["u"], old["v"]))
        self.assertTrue(ok["ok"])                                                    # ... and finds the shank once the gripper is turned
        self.assertAlmostEqual(s.along((ok["u"], ok["v"])), 0.4 * SMALL["L"], delta=8.0)
        self.assertEqual(ok["debug"]["old"], [round(old["u"], 1), round(old["v"], 1)])

    def test_check_point_condemns_the_old_ring_point_and_passes_the_new_one(self):
        s = Synth(SMALL, 294, 272, 90)
        bad = GP.check_point("scissors_small", s.mask, s.color, None, PPM, s.at(14.0, 0.0))        # between the two rings
        self.assertFalse(bad["ok"])
        self.assertTrue(bad["on_hole"] or bad["reject"] in ("hole_near", "not_flat", "hollow"), bad)
        good = GP.select("scissors_small", s.mask, s.color, None, PPM)
        self.assertTrue(GP.check_point("scissors_small", s.mask, s.color, None, PPM, (good["u"], good["v"]))["ok"])
        shank_at_neck = GP.check_point("scissors_small", s.mask, s.color, None, PPM, s.at(32.0))    # the shank, but the pad strip touches a ring
        self.assertFalse(shank_at_neck["ok"])

    def test_another_tool_in_the_way_moves_the_point_or_refuses(self):
        s = Synth(SMALL, 330, 250, 0)
        r0 = GP.select("scissors_small", s.mask, s.color, None, PPM)
        bar = np.zeros_like(s.mask)
        c = s.at(0.4 * SMALL["L"] - 2)                                               # a bar lying across the tool's pivot, 6 mm thick
        bar[int(c[1]) - 60:int(c[1]) + 60, int(c[0]) - 4:int(c[0]) + 4] = True
        bar &= ~s.mask
        r1 = GP.select("scissors_small", s.mask, s.color, None, PPM, bar)
        self.assertTrue(r1["ok"], r1["reject"])
        self.assertFalse((pad_mask(r1["debug"], s.mask.shape) & bar).any())
        self.assertGreater(abs(r1["u"] - r0["u"]), 10)                              # it stepped away from the bar
        wall = np.zeros_like(s.mask)
        for x in range(30, 124, 12):                                                 # bars across the whole shank
            c = s.at(x)
            wall[int(c[1]) - 60:int(c[1]) + 60, int(c[0]) - 4:int(c[0]) + 4] = True
        r2 = GP.select("scissors_small", s.mask, s.color, None, PPM, wall & ~s.mask)
        self.assertFalse(r2["ok"])
        self.assertIn("blocked", r2["reject"])


class LargeScissors(unittest.TestCase):
    def test_the_centroid_of_the_open_pair_is_air_and_the_new_point_is_solid_beyond_the_gap(self):
        for ang in (0, 60, 135, 250):
            s = Synth(LARGE, 330, 250, ang)
            ys, xs = s.mask.nonzero()
            self.assertTrue(s.holes[int(ys.mean()), int(xs.mean())], ang)           # the filled mask's centroid is in the V gap
            r = GP.select("scissors_large", s.mask, s.color, None, PPM)
            self.assertTrue(r["ok"], (ang, r["reject"]))
            iu, iv = int(round(r["u"])), int(round(r["v"]))
            self.assertTrue(s.mask[iv, iu] and not s.holes[iv, iu], ang)
            self.assertGreaterEqual(s.along((r["u"], r["v"])), LARGE["apex"] + GP.PAD_WIDTH_MM / 2 + GP.HOLE_CLEAR_MM - 4.0, ang)   # pad strip clear of the gap
            self.assertFalse((pad_mask(r["debug"], s.mask.shape) & (s.ringdisk | s.holes)).any(), ang)
            self.assertEqual(r["debug"]["pivot_how"], "gap apex")
            self.assertAlmostEqual(s.along(r["debug"]["pivot"]), LARGE["apex"], delta=6.0)

    def test_the_old_rule_puts_the_fingers_across_the_gap(self):
        s = Synth(LARGE, 330, 250, 0)
        old = G.grasp_point(s.mask, (0.0, 1.0), PPM)
        self.assertTrue(s.holes[int(round(old["v"])), int(round(old["u"]))])
        bad = GP.check_point("scissors_large", s.mask, s.color, None, PPM, (old["u"], old["v"]))
        self.assertFalse(bad["ok"])


class Hook(Base):
    """arm_move.plan: ring tools get the new point, every other class keeps grasp.grasp_point exactly."""

    def setUp(self):
        super().setUp()

        self.tools = []
        self.arm = self.make_arm(countdown_s=0.1, tools=lambda: self.tools, robot=None, stop_channel=None, dry_run=True)

    def test_scissors_across_the_jaws_get_the_class_specific_point_and_the_debug_layer(self):
        s = Synth(SMALL, 350, 200, 0, ppm=1.215)                                      # lies across the (vertical) jaw line
        self.cam.color = s.color
        self.tools = [det(s.mask, "scissors_small")]
        p = self.arm.plan(350, 200)
        self.assertEqual((p["kind"], p["class"], p["allowed"], p["grasp_rule"]), ("pick", "scissors_small", True, "grasp_point.select"))
        u, v = p["pixel"]
        self.assertTrue(s.mask[int(round(v)), int(round(u))] and not s.holes[int(round(v)), int(round(u))])
        self.assertAlmostEqual(s.along((u, v)), 0.4 * SMALL["L"], delta=8.0)
        self.assertGreater(p["grasp_quality"], 0.8)
        for k in ("old", "pivot", "ring_end", "blade_end", "pads", "contacts", "closing_line"):
            self.assertIn(k, p["grasp_debug"])
        self.assertIsNotNone(p["grasp_debug"]["old"])
        self.assertEqual(p["jaw_axis"], "y")                                          # nothing about the jaw / orientation changed

    def test_scissors_lying_along_the_jaw_line_are_refused_with_the_reason(self):
        s = Synth(SMALL, 350, 220, 99, ppm=1.215)
        self.cam.color = s.color
        self.tools = [det(s.mask, "scissors_small")]
        p = self.arm.plan(350, 220)
        self.assertFalse(p["allowed"])
        self.assertIn("perpendicular", p["refused"])
        self.assertIn("grasp_debug", p)                                               # the overlay still shows why

    def test_other_classes_keep_todays_behaviour_exactly(self):
        s = Synth(SMALL, 350, 200, 0, ppm=1.215)
        self.cam.color = s.color
        for name in ("tweezers", "stick", "round box"):          # (the scissors are held at the blades since 30 Dec 2026: test_blade_grip.py)
            self.tools = [det(s.mask, name)]
            p = self.arm.plan(350, 200)
            lim = AM.load_limits(self.path, CAPTURE_FULL)
            jaw = G.jaw_direction(lim["ref_rotvec"], "y")
            ys, xs = s.mask.nonzero()
            jpx, ppm = G.jaw_in_picture(xs.mean(), ys.mean(), lim["T"], dict(INTR), lim["table_z_mm"], jaw)
            g = G.grasp_point(s.mask, jpx, ppm)
            self.assertNotIn("grasp_debug", p, name)
            self.assertNotIn("grasp_rule", p, name)
            self.assertEqual(p["pixel"], [round(g["u"], 1), round(g["v"], 1)], name)
            self.assertEqual(p["width_mm"], round(g["width_mm"], 1), name)

    def test_no_picture_means_no_blind_grasp_of_a_ring_tool(self):
        s = Synth(SMALL, 350, 200, 0, ppm=1.215)
        self.cam.color = None
        self.tools = [det(s.mask, "scissors_small")]
        p = self.arm.plan(350, 200)
        self.assertTrue(p["allowed"] is False or "grasp_debug" in p)
        self.assertFalse(p["allowed"])

    def test_the_page_draws_pads_and_contacts_in_the_one_overlay(self):
        here = os.path.dirname(os.path.abspath(__file__))
        text = ""
        for name in ("view.js", "control.css"):                  # the drawing is shared with the Auto page (view.js)
            with open(os.path.join(here, "..", "static", name), encoding="utf-8") as fh:
                text += fh.read()
        for needle in ("drawPlan", "d.pads", "d.contacts", "#over .pad", "#over .contact"):
            self.assertIn(needle, text)
        s_ = Synth(SMALL, 350, 200, 0, ppm=1.215)
        self.cam.color = s_.color
        self.tools = [det(s_.mask, "scissors_small")]
        p = self.arm.plan(350, 200)
        a, b = (np.mean(q, 0) for q in p["draw"]["pads"])                          # the two fingers at the REAL opening, drawn once ...
        self.assertLess(np.linalg.norm((a + b) / 2 - np.array(p["pixel"])), 2.0)   # ... one on each side of the grasp point
        self.assertAlmostEqual(np.linalg.norm(a - b) / 1.215, p["opening_mm"] + 10.0, delta=3.0)
        self.assertEqual(p["draw"]["contacts"], p["grasp_debug"]["contacts"])

if __name__ == "__main__":
    unittest.main()
