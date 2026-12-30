"""v14 = v13, only faster: exactly the listed changes, the slow and guarded parts as before, no joint move over 0.7 rad/s while holding, the force by the
tool, and the same answers as v13. On the fake arm: no proof."""
import os
import unittest

from robot.tools import make_v14 as M
from robot.tools import move_times as T


def text(v, name="setup.script"):
    with open(os.path.join(M.VERSIONS, v, name), encoding="utf-8", newline="") as f:
        return f.read().replace("\r\n", "\n")


class V14(unittest.TestCase):
    def test_it_is_v13_with_the_listed_changes_and_nothing_else(self):
        self.assertEqual(M.script(text("v13")), text("v14"))
        for n in ("wait_cmd.script", "collect.script", "report.script"):
            self.assertEqual(text("v13", n), text("v14", n))

    def test_what_must_not_change(self):
        a, b = T.consts("v13"), T.consts("v14")
        for k in ("F_LIMIT", "F_SAMPLES", "F_ZERO_MAX", "V_SLOW", "A_SLOW", "A_STOP", "HB_MAX", "HB_OK", "J_LIM", "J_STEP", "W3_MAX", "JOINT_TOL", "DZ_ABOVE", "DZ_VIEW", "JP_CLEAR", "TRAY_RIM",
                  "ZONE_R_MAX", "ZONE_X_HI", "ZONE_Y_HI", "TCP_ERR_X", "TCP_ERR_Y", "DZ_PICK_MIN", "DZ_RETREAT"):
            self.assertEqual(a[k], b[k], k)

    def test_speeds_of_a_table_pick(self):
        for cmd, legs in (("PICKG#-305#142#3#17#19#183#", 1), ("PICKG#-347#219#3#40#45#55#", 1), ("PICKG#-350#264#3#127#181#184#", 2)):
            log, said = T.run("v14", [cmd, "VIEW#3#"])
            self.assertTrue(said[0].startswith("OK PICK") and said[1].startswith("OK VIEW"), said)
            shut = [i for i, m in enumerate(log) if m[0] == "g" and m[1] == "close"][0]
            lines = [m for m in log[:shut] if m[0] == "l"]
            self.assertEqual(len(lines), legs + 2, "one go (per 90 deg), then the two parts of the descent")
            upper, last = lines[-2], lines[-1]
            self.assertEqual((upper[3], upper[2]), (0.10, 0.3))
            self.assertEqual((last[3], round(last[1], 4)), (0.02, 0.015))
            self.assertEqual(max(m[3] for m in log if m[0] == "l"), 0.30)
            self.assertEqual(log[shut + 1][3], 0.10, "the lift")
            self.assertEqual([m[3] for m in log if m[0] == "j"], [0.7], "to TRAY, holding")
            self.assertIn("FOR %d " % (60 if cmd.endswith("#55#") else 120), log[shut][2])

    def test_empty_joint_moves_and_the_hand_button(self):
        log, _said = T.run("v14", ["VIEW#3#", "HOME", "GRIP", "RELEASE"])
        self.assertEqual({m[3] for m in log if m[0] == "j"}, {1.0})
        self.assertIn("FOR 60 ", [m[2] for m in log if m[0] == "g"][0])

    def test_in_the_tray(self):
        log, said = T.run("v14", ["PICK#-300#-100#3#115#150#183#", "PLACEAT#-300#-90#115#150#"], tray=True)
        self.assertTrue(all(s.startswith("OK") for s in said), said)
        self.assertEqual([m[3] for m in log if m[0] == "j"], [1.0, 0.7, 0.7, 1.0])

    def test_the_same_answers_as_v13(self):
        cmds = ["PICKG#%d#%d#3#%d#100#0#" % (x, y, a) for x, y in ((-330, 125), (-450, 150), (-120, 300), (-70, 200), (-200, 400), (-300, 40), (-470, 130)) for a in (0, 90, -130, 175)]
        differ = []
        for c in cmds:
            a, b = (T.run(v, [c])[1][-1].split(" w3=")[0].split(" hb_max")[0] for v in ("v13", "v14"))
            if a != b:
                differ.append((c, a, b))
        self.assertEqual(differ, [])

    def test_faster(self):
        c = T.consts("v14")
        for cmd, real in T.REAL[:5]:
            self.assertLess(T.seconds(T.run("v14", [cmd])[0], c), 0.6 * real, cmd)


if __name__ == "__main__":
    unittest.main()
