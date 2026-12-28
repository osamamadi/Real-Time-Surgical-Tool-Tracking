"""finger_fit.py on synthetic masks: a camera 445 mm straight above the plane z = 0, base x = picture right, base y = picture up."""
import math
import os
import re
import time
import types
import unittest

import cv2
import numpy as np

from or_dashboard import finger_fit as F
from or_dashboard import tray as TR
from or_dashboard import tweezers as TW

INTR = {"width": 640, "height": 480, "fx": 610.0, "fy": 610.0, "ppx": 320.0, "ppy": 240.0}
T = np.array([[1.0, 0, 0, 0], [0, -1.0, 0, 0], [0, 0, -1.0, 445.0], [0, 0, 0, 1.0]])
PPM = 610.0 / 445.0


def px(x, y):
    return 320.0 + PPM * x, 240.0 - PPM * y


def poly(*pts):
    m = np.zeros((480, 640), np.uint8)
    cv2.fillPoly(m, [np.int32(np.round([px(*p) for p in pts]))], 1)
    return m > 0


def rect(x0, x1, y0, y1):
    return poly((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def det(mask, name="stick"):
    return types.SimpleNamespace(mask=mask, class_name=name)


def at(x, y, width=10.0):
    u, v = px(x, y)
    return {"u": u, "v": v, "width_mm": width}


STICK = rect(-5, 5, -70, 70)                       # 10 mm wide, 140 mm long, along base y; the jaws close along base x (jaw_deg 0)


def fit(others=(), start=None, mask=STICK, name="stick", jaw=0.0, **kw):
    return F.fit_pick(name, mask, list(others), T, INTR, 0.0, jaw, start or at(0, 0), **kw)


def beside(gap, width=10.0, side=1, y0=-70, y1=70):
    a, b = 5.0 + gap, 5.0 + gap + width
    return det(rect(a, b, y0, y1) if side > 0 else rect(-b, -a, y0, y1), "tweezers")


def touches(r, *masks):
    """The drawn fingers cover a pixel of one of the masks."""
    zone = np.zeros((480, 640), np.uint8)
    for p in r["pads_px"]:
        cv2.fillPoly(zone, [np.int32(np.round(p))], 1)
    return any(bool((zone > 0)[m].any()) for m in masks)


class Scale(unittest.TestCase):
    def test_round_trip(self):
        self.assertEqual((F.open_mm(0), F.open_mm(3), F.open_mm(230), F.open_mm(255)), (85.0, 85.0, 0.0, 0.0))
        self.assertEqual((F.g_for(85), F.g_for(200), F.g_for(0)), (0, 0, 230))
        for mm in np.arange(0.0, 85.0, 0.7):
            g = F.g_for(mm)
            self.assertGreaterEqual(F.open_mm(g), mm - 1e-6)
            self.assertLess(F.open_mm(g), mm + 0.4)
        for g in range(3, 231):
            self.assertEqual(F.g_for(F.open_mm(g)) or 3, g)

    def test_same_numbers_as_the_robot(self):
        with open(F.SCRIPT, encoding="utf-8") as f:
            c = dict(re.findall(r"^global (\w+)\s*=\s*([\d.]+)", f.read(), re.M))
        self.assertEqual((F.WIDE, F.SHUT, F.STROKE), (float(c["RQ_WIDE"]), float(c["RQ_SHUT"]), 1000 * float(c["TRAY_STROKE"])))
        self.assertEqual((F.FINGER_T, F.FINGER_W), (1000 * float(c["FINGER_T"]), 1000 * float(c["FINGER_W"])))
        self.assertTrue(os.path.exists(F.SCRIPT))


class Pick(unittest.TestCase):
    def test_alone_opens_fully(self):
        r = fit()
        self.assertTrue(r["ok"], r)
        self.assertEqual((r["g"], r["opening_mm"], r["moved_along_mm"], r["shift_mm"], r["neighbour"], r["how"]), (0, 85.0, 0.0, 0.0, None, "start"))
        self.assertAlmostEqual(r["u"], 320, delta=0.1)
        self.assertAlmostEqual(r["span_mm"], 10, delta=1.5)

    def test_neighbours_at_30_20_and_17(self):
        last = 85.0
        for gap in (30, 20, 17):
            o = beside(gap)
            r = fit([o])
            self.assertTrue(r["ok"], (gap, r))
            self.assertLess(r["opening_mm"], last)
            self.assertGreaterEqual(r["opening_mm"], r["span_mm"] + 2 * F.SIDE_ROOM_MM - 0.01)
            self.assertGreaterEqual(r["clearance_mm"], F.NEIGHBOUR_MM)
            self.assertFalse(touches(r, STICK, o.mask))
            last = r["opening_mm"]
        self.assertGreaterEqual(fit([beside(30)])["clearance_mm"], F.PREFER_MM)

    def test_16_is_the_limit(self):
        """4 + 10 + 2 mm = the whole gap: ok or refused by a pixel, but never a finger on either tool."""
        o = beside(16)
        r = fit([o])
        self.assertFalse(touches(r, STICK, o.mask))
        self.assertTrue(r["ok"] or r["sentence"] == F.TOO_CLOSE)

    def test_12_is_refused(self):
        r = fit([beside(12)])
        self.assertFalse(r["ok"])
        self.assertEqual((r["sentence"], r["neighbour"]), ("Too close - no room for the fingers", "tweezers"))
        self.assertAlmostEqual(r["gap_mm"], 12, delta=1.6)
        self.assertIn("tweezers", r["reason"])
        self.assertAlmostEqual(r["u"], 320, delta=0.1)
        self.assertEqual([len(p) for p in r["pads_px"]], [4, 4])

    def test_both_sides(self):
        a, b = beside(20), beside(24, side=-1)
        r = fit([a, b])
        self.assertTrue(r["ok"], r)
        self.assertFalse(touches(r, STICK, a.mask, b.mask))
        self.assertFalse(fit([a, beside(10, side=-1)])["ok"])

    def test_a_tool_between_the_fingers_is_seen(self):
        """20 mm open fingers stand past a thin neighbour; the closing fingers would sweep it up: the strip counts, not only the tips."""
        self.assertFalse(fit([beside(4, width=3)])["ok"])

    def test_moves_along_the_tool(self):
        r = fit([beside(5, y0=-20, y1=70)])
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["how"], "along")
        self.assertGreater(r["moved_along_mm"], 20 + F.FINGER_W / 2)
        self.assertGreater(r["v"], 240 + 30 * PPM)
        self.assertLess(r["moved_along_mm"], 45)
        self.assertGreaterEqual(r["clearance_mm"], F.PREFER_MM)

    def test_cut_off_tool_does_not_move(self):
        self.assertFalse(fit([beside(5, y0=-20, y1=70)], class_info={"cut": True})["ok"])

    def test_shift(self):
        """The start lies 4 mm off the middle, the neighbour leaves 18 mm: only a shift gets the room on both sides."""
        r = fit([beside(18)], start=at(4, 0), class_info={"cut": True})
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["how"], "shift")
        self.assertLessEqual(abs(r["shift_mm"]), 5.0)
        self.assertLess(r["shift_mm"], 0)
        self.assertFalse(touches(r, STICK))

    def test_same_tool_under_another_name(self):
        self.assertEqual(fit([det(rect(-5, 5, -60, 70), "scissors_large")])["opening_mm"], 85.0)

    def test_turned_jaws(self):
        for a in (30.0, 117.0):
            c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
            turn = lambda x0, x1: poly(*[(c * x - s * y, s * x + c * y) for x, y in ((x0, -60), (x1, -60), (x1, 60), (x0, 60))])      # noqa: E731,B023
            m, o = turn(-5, 5), det(turn(27, 37))
            r = fit([o], mask=m, jaw=a)
            self.assertTrue(r["ok"], r)
            self.assertLess(r["opening_mm"], 45)
            self.assertFalse(touches(r, m, o.mask))

    def test_bad_masks(self):
        r = fit([det(None), det(np.zeros((10, 10), bool))])
        self.assertTrue(r["ok"])
        self.assertIn("2 detection", r["reason"])
        for m in (None, np.zeros((480, 640), bool), np.zeros((3, 4, 5), bool)):
            self.assertFalse(fit(mask=m)["ok"])

    def test_m(self):
        r = fit()
        self.assertGreaterEqual(F.open_mm(r["m"]), r["span_mm"] + F.MORE_TOL_MM - 0.1)
        self.assertGreater(F.g_for(10.0), r["m"])                       # held alone
        self.assertLess(F.g_for(10.0 + 12.0), r["m"])                   # a 12 mm tool caught with it

    def test_quick(self):
        t = time.perf_counter()
        for _ in range(5):
            fit([beside(5), beside(5, side=-1)])
        self.assertLess((time.perf_counter() - t) / 5, 0.3)


class Classes(unittest.TestCase):
    def scissors(self):
        """scissors_small, 129 mm: rings at the bottom (holes in table colour), a shank 9 mm wide upwards."""
        m, img = np.zeros((480, 640), np.uint8), np.full((480, 640, 3), 150, np.uint8)
        P = lambda x, y: tuple(int(round(c)) for c in px(x, y))                                                                      # noqa: E731
        for x in (-14, 14):
            cv2.circle(m, P(x, -50), int(14 * PPM), 1, -1)
        cv2.fillPoly(m, [np.int32([P(-20, -44), P(20, -44), P(4.5, -10), P(-4.5, -10)])], 1)
        cv2.rectangle(m, P(-4.5, 65), P(4.5, -20), 1, -1)
        img[m > 0] = (60, 60, 60)
        for x in (-14, 14):
            cv2.circle(img, P(x, -50), int(9 * PPM), (150, 150, 150), -1)
        return m > 0, img

    def test_ring_tool_with_a_blocked_shank(self):
        m, img = self.scissors()
        kw = {"mask": m, "name": "scissors_small", "color": img, "start": at(0, 0, 9.0)}
        self.assertEqual(fit(**kw)["how"], "start")
        r = fit([det(rect(8, 18, -14, 14))], **kw)
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["how"], "along")
        self.assertLess(r["v"], 240 - 20 * PPM)                         # towards the tip, not to the rings
        self.assertGreaterEqual(r["hole_clear_mm"], 6.0)
        r = fit([det(rect(8, 18, -14, 70))], **kw)                       # the whole shank blocked: never the rings
        self.assertFalse(r["ok"])
        self.assertEqual(r["sentence"], F.TOO_CLOSE)
        self.assertFalse(fit([det(rect(8, 18, -14, 14))], **dict(kw, color=None))["ok"])
        r = fit([det(rect(22, 32, -14, 70))], mask=m, name="scissors_small", color=img, start={"u": None, "v": None, "width_mm": None})
        self.assertTrue(r["ok"], r)                                     # no start point: from the pivot

    def test_plain_scissors_keep_off_the_rings(self):
        m, img = self.scissors()
        r = fit([det(rect(8, 18, -14, 70))], mask=m, name="scissors", color=img)
        self.assertFalse(r["ok"], r)

    def test_tweezers_stay_on_the_joined_part(self):
        m = poly((-4, 60), (4, 60), (4, 0), (9, -60), (6, -60), (0, -2), (-6, -60), (-9, -60), (-4, 0))
        tw = TW.analyze(m, T, INTR, 0.0)
        self.assertTrue(tw["ends_known"], tw)
        s = {"u": tw["grasp_px"][0], "v": tw["grasp_px"][1], "width_mm": 8.0} if tw["ok"] else at(0, 25, 8.0)
        kw = {"mask": m, "name": "tweezers", "start": s, "class_info": {"tweezers": tw}}
        self.assertEqual(fit(**kw)["how"], "start")
        r = fit([det(rect(9, 19, 0, 70))], **kw)                         # the joined part blocked, the tips free
        self.assertFalse(r["ok"], r)
        r = fit([det(rect(9, 19, -10, 14))], **kw)
        self.assertTrue(r["ok"], r)
        self.assertLess(r["v"], 240 - 5 * PPM)
        self.assertFalse(fit([det(rect(9, 19, -10, 40))], mask=m, name="tweezers", start=s)["ok"])       # ends not known: no other point


class Tray(unittest.TestCase):
    WALLS = {"x_lo": -130.0, "x_hi": 30.0, "y_lo": -100.0, "y_hi": 100.0}

    def test_wall(self):
        r = fit(walls=self.WALLS)
        self.assertTrue(r["ok"], r)
        self.assertLessEqual(r["opening_mm"] / 2 + F.FINGER_T, 30.01)
        self.assertGreater(r["opening_mm"], 38)
        self.assertTrue(TR.inside_area(r["pads_mm"], self.WALLS))
        r = fit(walls=dict(self.WALLS, x_hi=16.0))
        self.assertEqual((r["ok"], r["sentence"], r["neighbour"]), (False, "The fingers would hit the tray wall", None))

    def test_links_stay_off_the_rim(self):
        rim = np.float32([(-150, 120), (50, 120), (50, -120), (-150, -120)])
        r = fit(walls=self.WALLS, keepout=rim)
        self.assertTrue(r["ok"], r)
        self.assertLessEqual(r["opening_mm"] / 2 + F.BODY_T, 50 - F.RIM_LIP_MM + 0.01)
        self.assertEqual(fit(walls=self.WALLS, keepout=rim[::-1])["g"], r["g"])         # either way round
        self.assertEqual(fit(walls=self.WALLS, keepout=rim + np.float32([20, 0]))["g"], fit(walls=self.WALLS)["g"])

    def test_keepout_on_the_table(self):
        tray = lambda x: np.float32([(x, 150), (x + 300, 150), (x + 300, -150), (x, -150)])                                         # noqa: E731
        self.assertEqual(fit(keepout=tray(80))["g"], 0)
        r = fit(keepout=tray(50))
        self.assertTrue(r["ok"], r)
        self.assertLessEqual(r["opening_mm"] / 2 + F.BODY_T, 50.01)
        self.assertFalse(TR.near_outline([[np.array(c) for c in p] for p in r["pads_mm"]], tray(50)))
        r = fit(keepout=tray(20))
        self.assertEqual((r["ok"], r["sentence"]), (False, "Too close to the tray for the fingers"))
        beside_ = np.float32([(-150, 17), (150, 17), (150, 300), (-150, 300)])          # the tray along the closing line, 17 mm away
        self.assertEqual(fit(keepout=beside_, class_info={"cut": True})["g"], 0)


class Release(unittest.TestCase):
    def rel(self, others=(), width=10.0, pos=None, **kw):
        return F.fit_release((0.0, 0.0), width, F.g_for(10.0) if pos is None else pos, list(others), T, INTR, 0.0, 0.0, **kw)

    def test_opens_partly(self):
        r = self.rel()
        self.assertTrue(r["ok"], r)
        self.assertAlmostEqual(r["opening_mm"], 25, delta=0.5)
        self.assertLess(r["g"], F.g_for(10.0))
        self.assertEqual(r["m"], 0)

    def test_narrower_beside_a_neighbour_or_wall(self):
        r = self.rel([beside(15)])
        self.assertTrue(r["ok"], r)
        self.assertLess(r["opening_mm"], 22)
        self.assertGreaterEqual(r["opening_mm"], 14)
        self.assertGreaterEqual(r["clearance_mm"], F.NEIGHBOUR_MM)
        r = self.rel(walls=dict(Tray.WALLS, x_hi=19.0))
        self.assertTrue(r["ok"], r)
        self.assertLessEqual(r["opening_mm"], 18)
        self.assertEqual(self.rel([beside(8)])["sentence"], F.TOO_CLOSE)
        self.assertEqual(self.rel(walls=dict(Tray.WALLS, x_hi=12.0))["sentence"], F.WALL)

    def test_wide_cup_and_unknown_width(self):
        r = self.rel(width=56.0, pos=106)                               # held at 46 mm near its foot, 56 mm at its rim
        self.assertGreaterEqual(r["opening_mm"], 60)
        self.assertLess(r["g"], 106)
        self.assertTrue(self.rel(width=None)["ok"])
        self.assertFalse(self.rel(pos=0)["ok"])


if __name__ == "__main__":
    unittest.main()
