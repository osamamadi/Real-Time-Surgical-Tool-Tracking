"""The heights in the tray have ONE source, the robot script: TRAY_FLOOR (put-downs) and, from v15 on, TRAY_PICK_FLOOR (picks). v14 keeps 8 mm for both.
make_v15.py changes only that. tray_depth.py: the cloth around a tool from the depth picture. On the fake arm: no proof."""
import contextlib
import io
import os
import re
import shutil
import tempfile
import unittest

import cv2
import numpy as np

from or_dashboard import grasp as G
from or_dashboard import tray as TR
from or_dashboard import tray_depth as TD
from or_dashboard import tray_path as TP
from robot import current
from robot.tools import make_v15 as M
from robot.tools import tray_floor_check as C

V14, V15 = (os.path.join(M.VERSIONS, v, "setup.script") for v in ("v14", "v15"))


def raw(path):
    with open(path, "rb") as f:
        return f.read()


class OneSource(unittest.TestCase):
    def test_the_script_says_it_and_the_pc_follows(self):
        for path, pick in ((V14, 8.0), (V15, 4.0)):
            a, c = TR.area(path), TP.constants(path)
            self.assertEqual((a["floor"], a["pick_floor"], a["measured"]), (8.0, pick, path == V15))
            self.assertAlmostEqual(1000 * c["TRAY_FLOOR"], 8.0)
            self.assertAlmostEqual(1000 * c["TRAY_PICK_FLOOR"], pick)

    def test_no_floor_in_the_script_is_a_refusal_not_a_guess(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, True)
        path = os.path.join(tmp, "none.script")
        with open(path, "w", encoding="utf-8") as g:
            g.write(re.sub(r"(?m)^global TRAY_FLOOR.*\n", "", M.read(V14)))
        self.assertIsNone(TR.area(path))
        n = C.numbers(os.path.dirname(V14))
        r = TP.check(n["VIEW_Q3"], [n["REF_R" + s] for s in "XYZ"], (-294, -94), 115, -14.14, "pick", 2, c=TP.constants(path))
        self.assertFalse(r["ok"])
        self.assertIn("tray's floor", r["detail"])

    def test_the_written_down_number_fits_the_camera_plane(self):
        self.assertFalse(TR.note_differs())

    def test_the_robots_version_tells_its_pick_floor(self):
        v14, v15 = (re.search(r'global VERSION = "([^"]*)"', raw(p).decode()).group(1) for p in (V14, V15))
        self.assertEqual((TR.pick_floor_of_version(v14), TR.pick_floor_of_version(v15), TR.pick_floor_of_version("")), (8.0, 4.0, 8.0))
        self.assertEqual([TR.floor_differs(v14, V14), TR.floor_differs(v15, V14), TR.floor_differs(v14, V15), TR.floor_differs(v15, V15), TR.floor_differs("", V15)],
                         [False, True, True, False, False])


class V15Script(unittest.TestCase):
    def test_it_is_v14_with_only_these_changes(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, True)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(M.main(["--out", tmp]), 0)
        for n in ("setup.script", "wait_cmd.script", "collect.script", "report.script"):
            self.assertEqual(raw(os.path.join(tmp, "v15", n)), raw(os.path.join(os.path.dirname(V15), n)), "robot/versions/v15 is not what make_v15.py writes")
        diff = raw(os.path.join(tmp, "v14_to_v15.diff"))
        self.assertEqual(diff.replace(b"\r\n", b"\n"), raw(os.path.join(M.REPO, "docs", "v14_to_v15.diff")).replace(b"\r\n", b"\n"))
        self.assertEqual(len([s for s in diff.decode().splitlines() if re.match(r"\+(?!\+\+)", s)]), 10)
        self.assertEqual(C.static(os.path.dirname(V15)), [])
        with self.assertRaises(SystemExit):
            M.make(tmp)

    def test_v14_is_still_the_script_of_this_pc(self):
        self.assertEqual(current.VERSION, "v14")

    def test_the_paths_do_not_get_worse(self):
        before, got = (C.pc_check(os.path.dirname(p), 4, 3) for p in (V14, V15))
        self.assertEqual({k: len(v) for k, v in got["refused"].items()}, {k: len(v) for k, v in before["refused"].items()})
        self.assertEqual(got["slots"], before["slots"])

    def test_the_script_itself(self):
        """Slots, corners, tray <-> table, miss, empty test, refusals, force guard; never below the table."""
        folder = os.path.dirname(V15)
        self.assertEqual(C.script_check(folder), [])
        r, _said = C.arm_run(folder, ["PICK#-294#-94#1#115#150#0#"])
        self.assertGreater(min(float(np.array(list(t[1]))[2]) for t in r.trace), C.numbers(folder)["TABLE_Z"])


class Cloth(unittest.TestCase):
    """A flat table 3.5 mm too high in the camera's eyes, a tray with cloth that rises to one side, a tool in it."""
    T = np.array([[1.0, 0, 0, -280.0], [0, -1.0, 0, -105.0], [0, 0, -1.0, 440.0], [0, 0, 0, 1.0]])
    INTR = {"fx": 610.0, "fy": 610.0, "ppx": 320.0, "ppy": 240.0}
    CORNERS = np.float32([[-120.0, -232.0], [-441.0, -243.0], [-440.0, 28.0], [-127.0, 29.0]])

    def floor(self, height, at=(-280.0, -95.0), spoil=None):
        a, z0 = TR.area(V15), -14.14
        vs, us = np.indices((480, 640), dtype=float)
        h = np.full(us.shape, 3.5)
        x = self.T[0, 3] + (us - 320.0) / 610.0 * 450.0
        m = np.zeros(us.shape, np.uint8)
        cv2.fillPoly(m, [np.int32([G.pixel_of([p[0], p[1], z0], self.T, self.INTR) for p in self.CORNERS])], 1)
        h[m > 0] = 3.5 + height + 0.02 * (x[m > 0] + 280.0)
        u, v = (int(k) for k in G.pixel_of([at[0], at[1], z0], self.T, self.INTR))
        tool = np.zeros(us.shape, bool)
        tool[max(0, v - 90):v + 90, max(0, u - 6):u + 6] = True
        h[tool] += 6.0
        depth = np.uint16(np.round(440.0 - z0 - h + np.random.default_rng(1).normal(0, 0.8, h.shape)))
        if spoil is not None:
            depth = spoil(depth)
        return TD.floor_mm(depth, tool, [], self.T, self.INTR, z0, a, self.CORNERS)

    def test_the_floor_around_the_tool_against_the_table(self):
        for height in (3.0, 5.0, 7.0):
            self.assertAlmostEqual(self.floor(height), height, delta=0.4)
        self.assertGreater(self.floor(5.0, (-200.0, -95.0)), self.floor(5.0, (-370.0, -95.0)) + 2.0)

    def test_no_good_depth(self):
        def hole(d):
            d[100:400, 150:500] = 0
            return d
        self.assertIsNone(self.floor(5.0, spoil=lambda d: d * 0))
        self.assertIsNone(self.floor(5.0, spoil=hole))
        self.assertIsNone(self.floor(30.0))
        self.assertIsNone(TD.floor_mm(None, np.ones((480, 640), bool), [], self.T, self.INTR, 0.0, TR.area(V15), self.CORNERS))

    def test_what_is_added(self):
        self.assertEqual([TD.add_mm(f, 4.0) for f in (None, -1.0, 3.0, 4.4, 4.9, 6.0, 7.0, 12.0)], [1, 0, 0, 0, 1, 2, 3, 3])


if __name__ == "__main__":
    unittest.main()
