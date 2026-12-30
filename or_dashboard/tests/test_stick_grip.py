"""The stick is held on its widest stretch, 60 mm from its thick end (stick_grip.py): whichever end is up, on the table and in the tray, partly covered or not;
not sure = None, the old point. Drawn with its real outline (the median of 45 pictures, tool_templates.json)."""
import math
import unittest
from unittest import mock

import cv2
import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import auto_mode as A
from or_dashboard import grasp as G
from or_dashboard import ring_templates as RT
from or_dashboard import stick_grip as SG
from or_dashboard.auto_memory import Memory
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_v12_integration import TABLE, WholeDay as _Day

INTR = {"width": 640, "height": 480, "fx": 609.3, "fy": 608.3, "ppx": 317.6, "ppy": 246.9}
HOOKED = hasattr(AM, "SG") and hasattr(A, "SG")               # the calls in arm_move.py and auto_mode.py


def outline():
    """(x from the thick end, y) of the stick's outline, mm."""
    t = RT.get("stick")
    w = np.array(t["widths_mm"])
    x = (np.arange(len(w)) + 0.5) * t["length_mm"] / len(w)
    x[0], x[-1] = 0.0, t["length_mm"]
    return np.r_[np.c_[x, w / 2.0], np.c_[x, -w / 2.0][::-1]]


def camera(tilt_deg=3.0, spin_deg=0.0, high=440.0):
    """A camera above the plane z = 0, a little tilted."""
    a, b = math.radians(tilt_deg), math.radians(spin_deg)
    down = np.diag([1.0, -1.0, -1.0])
    rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    rz = np.array([[math.cos(b), -math.sin(b), 0], [math.sin(b), math.cos(b), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3], T[2, 3] = rz @ rx @ down, high
    return T


def seen(T, z, at, deg, cut=None, fatter=0.0):
    """The mask of a stick with its middle at `at`, pointing (thick -> thin) to deg. cut: (from, to) mm that is covered."""
    a = math.radians(deg)
    d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    p = outline()
    p[:, 1] += np.sign(p[:, 1]) * fatter / 2.0
    half = RT.get("stick")["length_mm"] / 2.0
    px = lambda q: np.int32([np.round(G.pixel_of([*(np.array(at) + d * (x - half) + n * y), z], T, INTR)) for x, y in q])      # noqa: E731
    m = np.zeros((480, 640), np.uint8)
    cv2.fillPoly(m, [px(p)], 1)
    if cut:
        cv2.fillPoly(m, [px([(cut[0], -20), (cut[1], -20), (cut[1], 20), (cut[0], 20)])], 0)
    return m > 0, lambda uv: float((G.table_points(uv[0], uv[1], T, INTR, z)[0][:2] - at) @ d) + half


class Point(unittest.TestCase):
    def test_every_direction_at_both_poses(self):
        for z, spin in ((0.0, 0.0), (8.0, 58.0)):                # the table from HOME; the tray's floor from TRAY
            T = camera(spin_deg=spin)
            for deg in range(0, 360, 15):
                m, along = seen(T, z, (5.0, 10.0), deg)
                g = SG.find("stick", m, T, INTR, z)
                self.assertIsNotNone(g, (z, deg))
                self.assertAlmostEqual(along((g["u"], g["v"])), SG.START_MM, delta=4.5, msg=str((z, deg)))
                self.assertLess(along(g["thick_px"]), along(g["thin_px"]))
                self.assertTrue(m[int(round(g["v"])), int(round(g["u"]))])

    def test_the_sides_are_more_parallel_than_at_the_old_middle(self):
        x, w = np.array(outline()[:40]).T
        taper = lambda at: abs(np.polyfit(*(k[np.abs(x - at) <= 11] for k in (x, w)), 1)[0]) * 22                    # noqa: E731
        self.assertLess(taper(SG.START_MM), 0.6 * taper(72.0))
        self.assertLess(taper(72.0), taper(84.0))

    def test_fat_and_thin_masks(self):
        T = camera()
        for fatter in (-1.0, 1.0, 2.0):
            m, along = seen(T, 0.0, (0.0, 0.0), 40.0, fatter=fatter)
            self.assertAlmostEqual(along(SG_uv(SG.find("stick", m, T, INTR, 0.0))), SG.START_MM, delta=6.0, msg=str(fatter))

    def test_an_end_covered(self):
        T = camera()
        for cut in ((-5, 20), (141, 170), (-5, 30), (131, 170)):
            for deg in (0, 70, 200, 290):
                m, along = seen(T, 0.0, (0.0, 0.0), deg, cut=cut)
                g = SG.find("stick", m, T, INTR, 0.0)
                if g is not None:                                   # never the wrong side of the middle
                    self.assertAlmostEqual(along(SG_uv(g)), SG.START_MM, delta=15.0, msg=str((cut, deg)))

    def test_not_sure_means_the_old_rule(self):
        T = camera()
        m, _ = seen(T, 0.0, (0.0, 0.0), 30.0, cut=(80, 170))
        self.assertIsNone(SG.find("stick", m, T, INTR, 0.0), "only half of it is seen")
        bar = np.zeros((480, 640), np.uint8)
        cv2.rectangle(bar, (200, 200), (410, 211), 1, -1)
        self.assertIsNone(SG.find("stick", bar > 0, T, INTR, 0.0), "a plain bar: no thick end")
        whole, _ = seen(T, 0.0, (0.0, 0.0), 30.0)
        self.assertIsNone(SG.find("tweezers", whole, T, INTR, 0.0))
        self.assertIsNone(SG.find("stick", np.zeros((480, 640), bool), T, INTR, 0.0))
        self.assertIsNone(SG.find("stick", None, T, INTR, 0.0))


def SG_uv(g):
    return g["u"], g["v"]


@unittest.skipUnless(HOOKED, "arm_move.py / auto_mode.py do not call stick_grip.py yet")
class Planned(_Day):
    """Through the real plan(), the stick drawn with its real outline."""

    def setUp(self):
        super().setUp()
        plain = F.render

        def render(tools, T, intr, table_z):
            color, depth, masks = plain([t for t in tools if t.cls != "stick"], T, intr, table_z)
            for t in tools:
                if t.cls == "stick":
                    m, shift = np.zeros(depth.shape, np.uint8), (RT.get("stick")["length_mm"] - F.F_length("stick")) / 2.0
                    cv2.fillPoly(m, [np.int32([np.round(G.pixel_of([*t.base(x - shift, y), table_z + t.thick], T, intr)) for x, y in outline()])], 1)
                    color[m > 0], masks = F.DARK, masks + [(t, m > 0)]
                    depth[m > 0] = np.clip(depth[m > 0].astype(int) - int(t.thick), 0, 65535)
            return color, depth, masks
        p = mock.patch.object(F, "render", render)
        p.start()
        self.addCleanup(p.stop)

    def plan(self, tool, **kw):
        self.cam.tools = [tool]
        self.wait_still()
        return self.arm.plan(*self.pixel(tool.base(F.F_length("stick") / 2.0), TABLE + 4), **kw)

    def from_thick(self, tool, p):
        at = np.array([p["x_mm"], p["y_mm"]], float) + 1000.0 * np.array(F.home_of("v14")["TCP_ERR"])
        d = np.array([math.cos(math.radians(tool.deg)), math.sin(math.radians(tool.deg))])
        return float((at - np.array(tool.xy)) @ d) + RT.get("stick")["length_mm"] / 2.0

    def test_the_first_try_and_the_other_points(self):
        self.day([])
        for deg in (30.0, 100.0, 210.0, 280.0):
            t = F.Tool("stick", -280.0, 230.0, deg)
            p = self.plan(t)
            self.assertTrue(p["allowed"], (deg, p["refused"]))
            self.assertAlmostEqual(self.from_thick(t, p), SG.START_MM, delta=6.0, msg=str(deg))
            self.assertEqual(p["stick"]["from_thick_mm"], SG.START_MM)
            for shift in (-12.0, 12.0):
                q = self.plan(t, shift_mm=shift)
                self.assertTrue(q["allowed"], (deg, shift, q["refused"]))
                self.assertAlmostEqual(self.from_thick(t, q) - self.from_thick(t, p), shift, delta=3.0, msg=str((deg, shift)))


@unittest.skipUnless(HOOKED, "arm_move.py / auto_mode.py do not call stick_grip.py yet")
class Order(unittest.TestCase):
    def ways(self, rows):
        m = Memory(None, lambda: 1000.0, lambda: "", lambda s: None)
        for r in rows:
            m.add(**r)
        return A.AutoMode._ways(type("X", (), {"memory": m})(), A._Tool("stick", np.array([-300.0, 200.0])))

    def test_the_old_middle_says_nothing_about_the_new_point(self):
        old = [dict(tool="stick", before=[-300.0, 200.0], way=[0.0, False, 0], height_mm=2, result="slipped")] * 3
        self.assertEqual(self.ways(old)[:2], [(0.0, False, 0), (-12.0, False, 0)])
        self.assertNotEqual(self.ways([dict(r, grip=SG.GRIP) for r in old])[0], (0.0, False, 0))


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(Planned, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
