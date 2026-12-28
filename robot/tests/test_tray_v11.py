"""The tray rules of robot script v11, run on the fake robot: heights, what the fingers do, and every refusal before anything moves."""
import json
import os
import re
import unittest

from robot.tests.test_motion_v9 import CAPTURE_TCP, REPO, Rig
from robot.tests.test_rotate_v9 import ON, real_kinematics

TABLE = -0.01414
FLOOR = TABLE + 0.008
UP = TABLE + 0.090
with open(os.path.join(REPO, "robot", "versions", "v11", "setup.script"), encoding="utf-8") as fh:
    SCRIPT = fh.read()
CONST = {k: float(v) for k, v in re.findall(r"^global (TRAY_\w+)\s*=\s*(-?[\d.]+)", SCRIPT, re.M)}
CENTRE = "%d#%d" % (-294, -94)


def rig(*commands, at=200, version="v11", **kw):
    r = real_kinematics(Rig(list(commands), edit=ON, version=version, **kw))          # the UR3e's own joints along every path: limits and configuration
    r.gripper.object_at = at
    return r


def lines(r):
    return [s for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


def legs(r):
    return [(list(m[1]), list(m[2]), m[3], m[4]) for m in r.moves if m[0] == "movel"]


def positions(r):
    return [int(m.group(1)) for s in r.gripper.sets for m in [re.search(r"SET POS (\d+)", s)] if m]


class Heights(unittest.TestCase):
    def check_path(self, r):
        """Across only at the travel height or above; down and up only vertically."""
        for a, b, _v, _a in legs(r):
            sideways = abs(a[0] - b[0]) > 0.0005 or abs(a[1] - b[1]) > 0.0005
            if sideways:
                self.assertGreaterEqual(min(a[2], b[2]), UP - 1e-6, (a[:3], b[:3]))

    def test_pick_in_the_tray(self):
        r = rig("PICK#%s#2#180#140#" % CENTRE)
        r.run()
        self.assertTrue(lines(r)[0].startswith("OK PICK"), lines(r))
        self.check_path(r)
        self.assertAlmostEqual(min(b[2] for _a, b, _v, _c in legs(r)), FLOOR + 0.002, places=5)
        self.assertGreaterEqual(legs(r)[-1][1][2], TABLE + 0.099)              # lifted straight up to the travel height
        self.assertEqual(positions(r), [140, 255])                             # opened only that far, then closed

    def test_from_the_table_into_the_tray_and_back(self):
        r = rig("PICK#-300#100#2#", "HOME", "PLACEAT#%s#180#150#" % CENTRE)     # as the page does it: HOME between
        r.run()
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        self.assertIn(" z=-3.14", lines(r)[2])                                 # floor 8 mm + DZ_PUT_MIN 3 mm
        self.assertEqual(positions(r)[-1], 150)                                # a small opening, not 0
        self.check_path(r)
        r = rig("PICK#-294#-32#4#0#140#", "HOME", "PLACEAT#-300#100#")        # (the fake has no true joints after a turned pick)
        r.run()
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        self.assertIn(" z=-10.14", lines(r)[2])                                # 4 mm above the TABLE, the tray floor taken off
        self.assertEqual(positions(r)[-1], 0)

    def test_empty_descent(self):
        r = rig("TDIP#%s#180#" % CENTRE, at=None)
        r.run()
        self.assertTrue(lines(r)[0].startswith("OK TDIP z=13.86"), lines(r))   # 20 mm above the floor
        self.check_path(r)
        self.assertEqual(positions(r), [])                                     # the fingers are not touched
        self.assertGreaterEqual(legs(r)[-1][1][2], UP)


class WristLimit(unittest.TestCase):
    def test_far_in_the_tray_the_gripper_must_be_turned_and_it_turns_before_it_goes_across(self):
        far = "%d#%d" % (-294, -136)
        r = rig("TDIP#%s#0#" % far, at=None)                   # in the REF orientation wrist 3 would pass 350 deg there
        r.run()
        self.assertEqual((r.moves, r.gripper.sets), ([], []))
        self.assertIn("turn_joint_limit joint=6" if "turn_" in lines(r)[0] else "joint_limit", lines(r)[0])
        r = rig("TDIP#%s#180#" % far, at=None)
        r.run()
        self.assertTrue(lines(r)[0].startswith("OK TDIP"), lines(r))
        path = legs(r)
        turns = [i for i, (a, b, _v, _a) in enumerate(path) if a[3:] != b[3:]]
        across = [i for i, (a, b, _v, _a) in enumerate(path) if abs(a[1] - b[1]) > 0.1]
        self.assertTrue(turns and across and max(turns) < min(across), (turns, across))

    def test_after_a_put_down_in_the_tray_nothing_turns_back_over_it(self):
        r = rig("PICK#-300#100#2#", "HOME", "PLACEAT#-294#-136#180#150#")
        r.run()
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        a, b = legs(r)[-1][:2]
        self.assertTrue(abs(a[1] - b[1]) < 0.001 and b[2] > a[2] and a[3:] == b[3:], (a, b))     # the last leg: straight up, not turned


class Refusals(unittest.TestCase):
    def refused(self, command, why, at=200):
        r = rig(command, at=at)
        r.run()
        self.assertEqual((r.moves, r.gripper.sets), ([], []), command)
        self.assertIn(why, lines(r)[0])

    def test_nothing_moves_when_the_fingers_would_hit_a_wall(self):
        for x, y in ((CONST["TRAY_X_LO"] * 1000 + 8, -94), (CONST["TRAY_X_HI"] * 1000 - 8, -94), (-294, CONST["TRAY_Y_HI"] * 1000 - 25),
                     (-294, CONST["TRAY_Y_LO"] * 1000 + 25), (-294, 100)):
            self.refused("PICK#%d#%d#2#0#140#" % (x, y), "tray_wall")
            self.refused("TDIP#%d#%d#0#" % (x, y), "tray_wall")

    def test_an_opening_that_is_no_opening(self):
        self.refused("PICK#%s#2#0#250#" % CENTRE, "bad_opening")

    def test_a_put_down_that_would_not_let_go_or_is_outside(self):
        for cmd, why in (("PLACEAT#%s#0#230#" % CENTRE, "bad_opening"), ("PLACEAT#-160#-94#0#150#", "tray_wall")):
            r = rig("PICK#-300#100#2#", cmd)
            r.run()
            self.assertIn(why, lines(r)[1])
            self.assertTrue(r.moves and len(lines(r)) == 2)
            self.assertEqual(positions(r), [0, 255])

    def test_the_test_descent_needs_empty_fingers(self):
        r = rig("PICK#-300#100#2#", "TDIP#%s#0#" % CENTRE)
        r.run()
        self.assertIn("already_holding", lines(r)[1])

    def test_only_the_tray_view_may_be_entered_holding(self):
        for n, ok in ((3, True), (1, False)):
            r = rig("PICK#-300#100#2#", "HOME", "VIEW#%d#" % n)
            r.run()
            self.assertEqual(lines(r)[-1].startswith("OK VIEW"), ok, lines(r))
            if not ok:
                self.assertIn("holding_object", lines(r)[-1])


class Unchanged(unittest.TestCase):
    def test_on_the_table_the_arm_moves_as_with_v10(self):
        def moves(version):
            r = rig("PICK#-300#100#2#", "HOME", "PLACEAT#-350#150#", "HOME", version=version)
            r.run()
            self.assertTrue(all(s.startswith("OK") for s in lines(r)), (version, lines(r)))
            return [(m[0], [round(float(v), 5) for v in m[2]], m[3], m[4]) for m in r.moves], positions(r)
        self.assertEqual(moves("v11"), moves("v10"))

    def test_the_floor_area_lies_inside_the_saved_tray(self):
        path = os.path.join(REPO, "data", "calib", "tray_position.json")
        if not os.path.exists(path):
            self.skipTest("no tray saved on this PC")
        with open(path, encoding="utf-8") as f:
            c = json.load(f)["corners_mm"]
        xs, ys = sorted(p[0] for p in c), sorted(p[1] for p in c)
        self.assertGreater(CONST["TRAY_X_LO"] * 1000, xs[1] + 10)
        self.assertLess(CONST["TRAY_X_HI"] * 1000, xs[2] - 10)
        self.assertGreater(CONST["TRAY_Y_LO"] * 1000, ys[1] + 10)
        self.assertLess(CONST["TRAY_Y_HI"] * 1000, ys[2] - 10)


if __name__ == "__main__":
    unittest.main()
