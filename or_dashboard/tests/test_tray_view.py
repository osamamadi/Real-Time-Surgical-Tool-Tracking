"""The "position the tray" view: margins, the advice in table directions, and no arm move while it is open."""
import math
import time
import types
import unittest
import urllib.request

import numpy as np

from or_dashboard.tests.test_view_test import Lab, FakeCamera
from or_dashboard.tools import tray_view as TV

TEAL = (150, 170, 40)                                                        # BGR of the rim / cloth
# the TRAY camera: picture right = base -x, picture down = base +y, looking straight down from 451 mm
T = np.array([[-1.0, 0, 0, -263], [0, 1.0, 0, -106], [0, 0, -1.0, 437], [0, 0, 0, 1.0]])
INTR = {"fx": 609.0, "fy": 608.0, "ppx": 317.6, "ppy": 246.9}


def picture(x0, y0, x1, y1):
    color = np.full((480, 640, 3), 170, np.uint8)
    color[max(0, y0):y1, max(0, x0):x1] = TEAL
    depth = np.full((480, 640), 451 - 8, np.uint16)
    depth[max(0, y0):y1, max(0, x0):x1] = 451 - 58
    return color, depth


def look(x0, y0, x1, y1):
    color, depth = picture(x0, y0, x1, y1)
    return TV.analyze(color, depth, T, INTR, -14.14)


class Margins(unittest.TestCase):
    def test_a_centred_tray_is_green(self):
        info = look(135, 40, 605, 440)
        self.assertTrue(info["ok"], info["margins"])
        self.assertEqual(sorted(info["margins"]), ["bottom", "left", "right", "top"])
        self.assertGreaterEqual(min(info["margins"].values()), 20)
        self.assertIn("tray ok", TV.advice(info)[0])

    def test_left_margin_counts_from_the_no_depth_strip(self):
        info = look(100, 40, 570, 440)
        self.assertFalse(info["ok"])
        self.assertLess(info["margins"]["left"], 20)

    def test_too_far_right_and_up_says_toward_the_base_and_toward_the_stickers(self):
        info = look(170, 0, 640, 400)                                          # runs out at the right and the top
        self.assertFalse(info["ok"])
        self.assertEqual(sorted(info["cut"]), ["right", "top"])
        self.assertGreater(info["move"]["base_mm"], 10)                        # left in the picture = +x = toward the base
        self.assertGreater(info["move"]["stickers_mm"], 10)                    # down in the picture = +y = toward the stickers
        words = " ".join(TV.advice(info))
        self.assertIn("toward the base", words)
        self.assertIn("toward the stickers", words)

    def test_too_far_left_and_down_says_the_opposite(self):
        words = " ".join(TV.advice(look(97, 80, 540, 480)))
        self.assertIn("away from the base", words)
        self.assertIn("away from the stickers", words)

    def test_no_tray(self):
        info = TV.analyze(np.full((480, 640, 3), 170, np.uint8), None, T, INTR, -14.14)
        self.assertEqual((info["found"], info["ok"]), (False, False))
        self.assertEqual(TV.draw(np.zeros((480, 640, 3), np.uint8), info).shape, (830, 960, 3))


class TrayCamera(FakeCamera):
    def newest(self):
        color, depth = picture(135, 40, 605, 440)
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=color, depth_mm=depth, intr=INTR)


class NoMoveWhileOpen(Lab):
    def test_the_view_is_only_for_tray_and_no_arm_move_while_it_is_open(self):
        s = self.lab()
        s.camera, s.view_setup = TrayCamera(), (np.eye(4), -14.14)
        self.assertIn("only for the TRAY pose", s.view("on", port=0)["error"])
        self.assertTrue(s.move("TRAY")["ok"])
        got = s.view("on", port=0)
        self.addCleanup(s.view, "off")
        self.assertTrue(got["ok"], got)
        self.assertTrue(s.status()["view_open"])
        sent = len(self.robot.joint_moves)
        for how in ({}, {"stoptest": True}, {"hbtest": True}, {"spacetest": True}):
            self.assertIn("tray view is open", s.move("HOME", **how)["error"])
        self.assertIn("tray view is open", s.batch(["A", "HOME"], lambda r: None)["error"] if s.where() == "HOME" else s.move("HOME")["error"])
        self.assertEqual((len(self.robot.joint_moves), s.locked), (sent, ""))
        page = urllib.request.urlopen(got["url"], timeout=5).read()
        self.assertIn(b"/stream", page)
        with urllib.request.urlopen(got["url"] + "stream", timeout=5) as r:
            self.assertIn(b"image/jpeg", r.read(200))
        self.assertTrue(s.view("off")["ok"])
        self.assertTrue(s.move("HOME")["ok"])


if __name__ == "__main__":
    unittest.main()
