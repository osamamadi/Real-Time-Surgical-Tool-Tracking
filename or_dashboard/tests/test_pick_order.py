"""The "take first" mark: the highest tool, seen by a camera looking straight down from 450 mm."""
import types
import unittest

import numpy as np

from or_dashboard import pick_order as PO

T = np.array([[1.0, 0, 0, 0], [0, -1.0, 0, 0], [0, 0, -1.0, 450.0], [0, 0, 0, 1.0]])
INTR = {"fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0}


def scene(*heights):
    """One 40 x 40 pixel tool per height (mm above the table at base z 0)."""
    depth = np.full((480, 640), 450, np.uint16)
    tools = []
    for i, h in enumerate(heights):
        mask = np.zeros((480, 640), bool)
        mask[100:140, 100 + 80 * i:140 + 80 * i] = True
        depth[mask] = 450 - h
        tools.append(types.SimpleNamespace(mask=mask, class_name="tool%d" % i))
    return tools, depth


class TakeFirst(unittest.TestCase):
    def first(self, tools, depth, previous=None):
        return PO.first(tools, depth, T, INTR, 0.0, previous)

    def test_the_highest_tool_is_marked(self):
        got = self.first(*scene(4, 38, 9))
        self.assertEqual((got["class"], got["height_mm"], got["level"]), ("tool1", 38, False))
        self.assertTrue(100 <= got["at"][1] < 140 and 180 <= got["at"][0] < 220)

    def test_tools_of_about_the_same_height_are_said_to_be_level_and_the_mark_does_not_flicker(self):
        tools, depth = scene(6, 7)
        self.assertTrue(self.first(tools, depth)["level"])
        before = self.first(*scene(7, 6))
        self.assertEqual(self.first(tools, depth, before)["class"], "tool0")          # 1 mm higher is not enough to move it
        self.assertEqual(self.first(*scene(6, 20), previous=before)["class"], "tool1")

    def test_no_tools_or_no_depth_gives_no_mark(self):
        tools, depth = scene(10)
        self.assertIsNone(self.first([], depth))
        self.assertIsNone(self.first(tools, np.zeros_like(depth)))
        self.assertIsNone(self.first(tools, None))


if __name__ == "__main__":
    unittest.main()
