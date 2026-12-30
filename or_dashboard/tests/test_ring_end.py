"""Which end has the rings: shape first, holes confirm, templates when the holes are not seen (grasp_point.py, ring_templates.py), and the pictures of
refusals (refused_pictures.py). Drawn tools: the truth is known. No robot, no camera."""
import json
import os
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                       # noqa: E402
import numpy as np                                               # noqa: E402

from or_dashboard import grasp_point as GP                       # noqa: E402
from or_dashboard import plain as P                              # noqa: E402
from or_dashboard import refused_pictures as RP                  # noqa: E402
from or_dashboard import ring_templates as RT                    # noqa: E402
from or_dashboard.tests.test_grasp_point import BG, LARGE, PPM, SMALL, Synth   # noqa: E402


def no_holes(s):
    """The same tool with rings that look like metal: nothing to find in the picture."""
    c = s.color.copy()
    c[s.mask & (s.color == BG).all(axis=2)] = (55, 55, 55)
    return c


def strip(s, r):
    """Distance (mm) from the pads' strip to the nearest true ring hole."""
    ys, xs = np.nonzero(s.holes)
    along = (np.stack([xs, ys], 1) - s.o) @ s.a / s.ppm
    return float(np.abs(along - s.along((r["u"], r["v"]))).min()) - GP.PAD_WIDTH_MM / 2


class Templates(unittest.TestCase):
    def test_all_six_tools_have_one(self):
        t = RT.load()
        self.assertEqual(set(t), {"stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers"})
        for name, v in t.items():
            self.assertEqual(len(v["widths_mm"]), RT.BINS)
            self.assertEqual(v["ring_zone"] is not None, name.startswith("scissors"), name)
            self.assertLess(v["grasp_zone"][0], v["grasp_zone"][1])
            if v["ring_zone"]:                                    # the pads clear of the rings by the full distance, wherever the zone allows them
                self.assertGreaterEqual(v["grasp_zone"][0] - GP.PAD_WIDTH_MM / 2 - v["ring_zone"][1], GP.HOLE_CLEAR_MM - 0.05, name)
            self.assertAlmostEqual(v["length_mm"], GP.CLASS_LENGTH_MM.get(name, v["length_mm"]), delta=4)

    def test_a_missing_or_broken_file_is_no_crash(self):
        self.assertEqual(RT.load(os.path.join(tempfile.gettempdir(), "no_such_templates.json")), {})
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "t.json")
            with open(p, "w") as f:
                f.write("{broken")
            self.assertEqual(RT.load(p), {})


class RingEnd(unittest.TestCase):
    def test_no_hole_seen_the_shape_decides_and_the_fingers_stay_off_the_rings(self):
        for spec, name in ((SMALL, "scissors_small"), (LARGE, "scissors_large")):
            for ang in (0, 90, 135, 200, 285):
                s = Synth(spec, 320, 240, ang)
                r = GP.select(name, s.mask, no_holes(s), None, PPM)
                self.assertTrue(r["ok"] and r["end_known"], (name, ang, r["reject"]))
                self.assertEqual(r["debug"]["ends_from"], "shape")
                self.assertLess(np.linalg.norm(np.array(r["debug"]["ring_end"]) - s.at(0)), 8)
                self.assertGreaterEqual(strip(s, r), GP.HOLE_CLEAR_MM - 0.8, (name, ang))

    def test_a_third_round_spot_on_the_blade_is_ignored(self):
        s = Synth(SMALL, 320, 240, 20)
        c = s.color.copy()
        cv2.circle(c, s.px(95, 0), int(4 * PPM), BG, -1)
        r = GP.select("scissors_small", s.mask, c, None, PPM)
        self.assertTrue(r["ok"] and r["end_known"], r["reject"])
        self.assertEqual(r["debug"]["rings_seen"], 2)

    def test_holes_against_the_shape_is_unclear_and_never_a_guess(self):
        s = Synth(SMALL, 320, 240, 0)
        c = no_holes(s)
        s.mask[:, :] |= cv2.circle(np.zeros(s.mask.shape, np.uint8), s.px(118, 0), int(8 * PPM), 1, -1) > 0
        cv2.circle(c, s.px(118, 0), int(8 * PPM), (55, 55, 55), -1)
        cv2.circle(c, s.px(118, 0), int(6 * PPM), BG, -1)          # a ring at the narrow end, none at the wide one
        r = GP.select("scissors_small", s.mask, c, None, PPM)
        self.assertFalse(r["end_known"])
        self.assertIsNone(r["debug"].get("ring_end"))
        self.assertFalse(GP.which_end("scissors_small", s.mask, c, ppm=PPM)["known"])

    def test_end_unknown_the_point_is_safe_for_both_ends(self):
        s = Synth(SMALL, 320, 240, 30)
        with mock.patch.object(RT, "end_by_shape", lambda *a: (0, {})):
            r = GP.select("scissors_small", s.mask, no_holes(s), None, PPM)
            self.assertTrue(r["ok"], r["reject"])
            self.assertFalse(r["end_known"])
            zone = RT.get("scissors_small")["ring_zone"][1] + GP.HOLE_CLEAR_MM + GP.PAD_WIDTH_MM / 2
            at = s.along((r["u"], r["v"]))
            self.assertTrue(zone - 1 <= at <= SMALL["L"] - zone + 1, at)
            big = Synth(LARGE, 320, 240, 30)                       # its V leaves no point that is safe both ways round
            r = GP.select("scissors_large", big.mask, no_holes(big), None, PPM)
            self.assertFalse(r["end_known"])                       # ... or just the one in the very middle
            if r["ok"]:
                self.assertGreaterEqual(strip(big, r), GP.HOLE_CLEAR_MM - 1.0)
                self.assertAlmostEqual(big.along((r["u"], r["v"])), LARGE["L"] / 2, delta=2)
            longer = dict(RT.get("scissors_large"), gap_zone=[33.0, 80.0])       # a V that reaches the middle: no point left
            with mock.patch.object(RT, "get", lambda name: longer):
                r = GP.select("scissors_large", big.mask, no_holes(big), None, PPM)
            self.assertFalse(r["ok"])
            self.assertIn("which end", P.ring_refused("scissors_large", r["reject"]))

    def test_dim_warm_and_shadowed_pictures_give_the_same_holes(self):
        s = Synth(SMALL, 320, 240, 90)
        ramp = np.linspace(1.0, 0.45, 480)[:, None, None]          # the arm's shadow: darker towards the rings
        for f in (0.6, 1.4, np.array([0.82, 1.0, 1.15]), ramp, ramp[::-1], ramp * 0.6):
            c = np.clip(s.color * f, 0, 255).astype(np.uint8)
            rings = [h for h in GP.find_holes(s.mask, c, PPM) if h["kind"] == "ring"]
            self.assertEqual(len(rings), 2)
            both = rings[0]["mask"] | rings[1]["mask"]
            self.assertGreater((both & s.holes).sum() / s.holes.sum(), 0.85)

    def test_shadow_inside_the_rings(self):
        s = Synth(SMALL, 320, 240, 90)
        c = s.color.copy()
        c[s.holes] = (104, 104, 104)
        self.assertEqual(sum(h["kind"] == "ring" for h in GP.find_holes(s.mask, c, PPM)), 2)


    def test_ring_points_reach_as_far_seen_or_not(self):
        s = Synth(SMALL, 320, 240, 40)
        true = max(s.along(p) for p in np.argwhere(s.holes)[:, ::-1])
        for c in (s.color, no_holes(s)):
            far = max(s.along(p) for p in GP.ring_points("scissors_small", s.mask, c, PPM))
            self.assertGreaterEqual(far, true - 1.5)
            self.assertLess(far, true + 6)
        self.assertIsNone(GP.ring_points("scissors", s.mask, None, PPM))


class FakeLab(unittest.TestCase):
    """The fake lab's picture: a blade that is only a little darker than the table, as real metal in dim light. It is never a hole."""

    def test_every_heading_in_any_light(self):
        import math
        from or_dashboard.tests import fake_stack as F
        from or_dashboard.tests.test_calib import INTR
        with open(os.path.join(RT.paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
            he = json.load(f)
        T, z = np.array(he["T_base_cam"]), float(he["table_z_mm"])
        for name in ("scissors_small", "scissors_large"):
            for deg in range(0, 360, 15):
                tool = F.Tool(name, -330.0, 150.0, deg)
                color, _depth, masks = F.render([tool], T, dict(INTR), z)
                mask = masks[0][1] > 0
                ppm = np.linalg.norm(F.G.pixel_of([*tool.base(60), z], T, INTR) - F.G.pixel_of([*tool.base(10), z], T, INTR)) / 50.0
                for f in (1.0, 0.6, 1.3):
                    r = GP.select(name, mask, np.clip(color * f, 0, 255).astype(np.uint8), None, ppm)
                    self.assertTrue(r["ok"] and r["end_known"], (name, deg, f, r["reject"]))
                    to_tip = np.array(r["debug"]["blade_end"]) - np.array(r["debug"]["ring_end"])
                    want = F.G.pixel_of([*tool.base(100), z], T, INTR) - F.G.pixel_of([*tool.base(10), z], T, INTR)
                    self.assertGreater(to_tip @ want / np.linalg.norm(to_tip) / np.linalg.norm(want), math.cos(math.radians(10)), (name, deg))


    def test_a_blade_like_the_table_is_still_metal(self):
        for deg in range(0, 360, 15):
            s = Synth(SMALL, 320, 240, deg + 5)
            for face in (95, 110, 120, 128):                       # 128: exactly the table's colour, even the rings
                c = s.color.copy()
                c[(s.color == 95).all(axis=2)] = face
                if face == 128:
                    c[:] = 128
                r = GP.select("scissors_small", s.mask, c, None, PPM)
                self.assertTrue(r["ok"] and r["end_known"], (deg, face, r["reject"]))
                self.assertLess(np.linalg.norm(np.array(r["debug"]["ring_end"]) - s.at(0)), 8)
                self.assertGreaterEqual(strip(s, r), GP.HOLE_CLEAR_MM - 0.8, (deg, face))


class WhichEnd(unittest.TestCase):
    def test_every_heading_without_a_scale(self):
        for ang in range(0, 360, 45):
            s = Synth(SMALL, 320, 240, ang)
            for c, by in ((s.color, "both"), (no_holes(s), "shape"), (None, "shape")):
                e = GP.which_end("scissors_small", s.mask, c)
                self.assertTrue(e["known"], ang)
                self.assertEqual(e["by"], by)
                self.assertLess(np.linalg.norm(np.array(e["ring_px"]) - s.at(0)), 8)
                self.assertLess(np.linalg.norm(np.array(e["tip_px"]) - s.at(SMALL["L"])), 8)

    def test_cut_off_other_tools_and_nothing(self):
        s = Synth(SMALL, 320, 240, 0)
        x = np.arange(640)[None, :]
        for keep in (x > s.at(45)[0], x < s.at(60)[0]):
            m = s.mask & keep
            e = GP.which_end("scissors_small", m, no_holes(s), ppm=PPM)
            self.assertFalse(e["known"])
        no = {"known": False, "ring_px": None, "tip_px": None, "by": ""}
        for args in (("round box", s.mask, s.color), ("tweezers", s.mask, None), ("scissors_small", np.zeros((480, 640), bool), s.color), ("scissors_small", None, None)):
            self.assertEqual(GP.which_end(*args), no)


class Refused(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        s = Synth(SMALL, 320, 240, 0)
        self.color, self.det = s.color, SimpleNamespace(class_name="scissors_small", score=0.91, mask=s.mask)

    def test_picture_and_json(self):
        p = RP.save(self.color, [self.det], self.det, (320.0, 240.0), "why", "Sentence", extra={"a": np.float32(1)}, folder=self.dir.name)
        self.assertTrue(RP.wait())
        self.assertTrue(np.array_equal(cv2.imread(p), self.color))
        with open(p[:-4] + ".json", encoding="utf-8") as f:
            d = json.load(f)
        self.assertEqual((d["reason"], d["sentence"], d["pixel"], d["extra"]["a"]), ("why", "Sentence", [320.0, 240.0], 1.0))
        self.assertTrue(d["detections"][0]["clicked"])
        again = np.zeros(self.det.mask.shape, np.uint8)
        cv2.fillPoly(again, [np.array(q, np.int32) for q in d["detections"][0]["polygons"]], 1)
        self.assertGreater((again.astype(bool) & self.det.mask).sum() / self.det.mask.sum(), 0.99)

    def test_never_raises_never_waits(self):
        self.assertIsNone(RP.save(None, None, None, None, "", ""))
        blocked = os.path.join(self.dir.name, "file")
        open(blocked, "w").close()
        t = time.time()
        for _ in range(40):                                        # (more than the queue holds: dropped, not waited for)
            RP.save(self.color, [self.det], None, None, "", "", folder=blocked)
        self.assertLess(time.time() - t, 1.0)
        self.assertTrue(RP.wait())

    def test_keeps_the_newest_and_deletes_only_its_own(self):
        open(os.path.join(self.dir.name, "mine.png"), "w").close()
        with mock.patch.object(RP, "KEEP", 3):
            for _ in range(6):
                RP.save(self.color, [], None, (1, 2), "", "", folder=self.dir.name)
                RP.wait()
                time.sleep(0.003)
        left = os.listdir(self.dir.name)
        self.assertIn("mine.png", left)
        self.assertEqual(len([n for n in left if n.endswith("_spot.png")]), 3)
        self.assertEqual(len([n for n in left if n.endswith("_spot.json")]), 3)


if __name__ == "__main__":
    unittest.main()
