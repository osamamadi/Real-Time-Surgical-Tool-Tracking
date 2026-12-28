"""PICK#x#y#dz#a# (orientation-aware grasping) on the fake robot: the real script text, a fake arm and gripper, DRY of any real motion.
ROTATE_OK is False in the script as shipped: these tests switch it on in a COPY of the text only. Wrist-limit cases run the script's own
joint-following (mv_follow) against the UR3e's nominal kinematics (robot/tools/ur3e_ik.py); the real robot's kinematics differ by 1-2 mm."""
import math
import os
import re
import sys
import unittest

import numpy as np

from .urscript_fake import REPO, P, _matrix, _rotvec
from .test_motion_v9 import CAPTURE_TCP, CAP_Q, REF, TABLE_Z, Z_ABOVE, set_const
from .test_pick_v9 import CLOSE, OPEN, Z_GRASP, Z_LIFTED, pick_rig

sys.path.insert(0, REPO)
from robot.tcp_offset import pose_to_matrix, rotvec_to_matrix       # noqa: E402
from robot.tools import ur3e_ik as K                                  # noqa: E402

ON = set_const("ROTATE_OK", "ROTATE_OK = False", "ROTATE_OK = True")
R_REF = rotvec_to_matrix(REF)
GOAL = (-0.3, 0.1)                                                    # PICK#-300#100#..: a spot the nominal kinematics reach


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def turned(deg):
    return rz(deg) @ R_REF


def same_rotation(rotvec, deg, tol=1e-6):
    return np.allclose(np.array(_matrix(list(rotvec))), turned(deg), atol=tol)


def real_kinematics(rig):
    """get_inverse_kin of the fake = the UR3e's own (nominal) IK, followed from qnear: what mv_follow needs to be tested for real."""
    off = np.eye(4)
    off[:3, 3] = K.TCP[:3]

    def ik(pose, qnear):
        q, _ok = K.solve(pose_to_matrix(list(pose)) @ np.linalg.inv(off), np.array(qnear, float))
        return q
    rig.ik_fn = ik
    return rig


def flat(rig):
    """Joints that never move: the geometry tests (positions, orientations, order of legs) do not depend on any joint limit. The limits are WristLimits."""
    rig.ik_fn = lambda pose, qnear: list(CAP_Q)
    rig.joints = lambda: list(CAP_Q)                  # ... and the arm reports the same ones wherever it is (a put-down starts away from capture)
    return rig


def turn_legs(moves):
    """The movel legs that only turn (the position of the leg before is unchanged, the rotation is not)."""
    out, prev = [], None
    for m in moves:
        if m[0] == "movel":
            if prev is not None and np.allclose(m[2][:3], prev[:3], atol=1e-9) and not np.allclose(_matrix(list(m[2][3:])), _matrix(list(prev[3:])), atol=1e-9):
                out.append(m)
            prev = m[2]
    return out


class Shipped(unittest.TestCase):
    def test_rotate_ok_is_on_as_shipped_and_nothing_turns_a_pick_without_it(self):
        with open(os.path.join(REPO, "robot", "versions", "v9", "setup.script"), encoding="utf-8") as fh:
            self.assertRegex(fh.read(), r"global ROTATE_OK = True\b")            # switched on 28 Dec 2026
        r = pick_rig("PICK#-300#100#10#90#")
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK rotation_disabled"), r.says())
        self.assertEqual((r.moves, r.gripper.sets), ([], []))                    # nothing moved, the gripper did not even open

    def test_a_pick_without_an_angle_or_with_angle_0_is_the_old_pick(self):
        for cmd in ("PICK#-300#100#10#", "PICK#-300#100#10#0#"):
            r = pick_rig(cmd)
            r.run()
            self.assertEqual(r.says(), ["OK PICK pos=153 z=-4.14 dz=10 held=1"], cmd)
            self.assertTrue(all(list(m[2][3:]) == REF for m in r.moves), cmd)     # exactly REF, not recomputed
            self.assertEqual(r.moves and len(turn_legs(r.moves)), 0)


class Turning(unittest.TestCase):
    def pick(self, deg, **kw):
        r = flat(pick_rig("PICK#-300#100#10#%d#" % deg, edit=ON, **kw))
        r.run()
        return r

    def test_the_gripper_turns_about_the_table_normal_through_the_tcp_before_it_goes_down(self):
        r = self.pick(60)
        self.assertEqual(r.says(), ["OK PICK pos=153 z=-4.14 dz=10 rot=60 held=1"])
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])
        legs = [m[2] for m in r.moves if m[0] == "movel"]
        cx, cy = CAPTURE_TCP[0], CAPTURE_TCP[1]
        self.assertEqual([[round(v, 5) for v in l[:3]] for l in legs],
                         [[cx, cy, round(Z_ABOVE + 0.030, 5)], [cx, cy, round(Z_ABOVE, 5)],                 # down at the capture x y (REF)
                          [GOAL[0], GOAL[1], round(Z_ABOVE, 5)],                                            # across at +100 mm (REF)
                          [GOAL[0], GOAL[1], round(Z_ABOVE, 5)],                                            # TURN ON THE SPOT, above the table
                          [GOAL[0], GOAL[1], round(Z_GRASP + 0.030, 5)], [GOAL[0], GOAL[1], round(Z_GRASP, 5)],     # then down
                          [GOAL[0], GOAL[1], round(Z_LIFTED, 5)]])
        self.assertTrue(all(list(l[3:]) == REF for l in legs[:3]))                                          # up to the turn it is the REF orientation
        self.assertTrue(all(same_rotation(l[3:], 60) for l in legs[3:]), "turn, descent and lift all in Rz(60) * R_REF")
        self.assertEqual([(m[3], m[4]) for m in r.moves][3], (0.2, 0.1))                                   # the turn: V_ROT, A_ROT

    def test_the_orientation_is_composed_with_matrices_not_by_adding_to_rz(self):
        r = self.pick(90)
        end = [m[2] for m in r.moves if m[0] == "movel"][-1]
        self.assertTrue(same_rotation(end[3:], 90))
        self.assertFalse(np.allclose(_matrix([end[3], end[4], end[5] + math.pi / 2]), turned(90), atol=1e-3), "rz + 90 deg would be a different rotation")
        z_tool = np.array(_matrix(list(end[3:])))[:, 2]
        self.assertAlmostEqual(float(z_tool[2]), float(R_REF[2, 2]), places=9)                              # the tool's tilt from the vertical is the REF's: unchanged
        self.assertTrue(np.allclose(z_tool[:2], (rz(90) @ R_REF[:, 2])[:2], atol=1e-9))                     # ... its direction turned with the jaws (REF has 3 deg of tilt)

    def test_every_angle_changes_only_the_orientation_never_the_grasp_position(self):
        for deg in (0, 30, 45, 60, 90, 135, 180, -30, -90, -135, -180):
            r = self.pick(deg)
            self.assertTrue(r.says()[0].startswith("OK PICK"), (deg, r.says()))
            self.assertEqual(" rot=%d " % deg in r.says()[0], deg != 0, deg)
            moves = [m for m in r.moves if m[0] == "movel"]
            grasp = min(moves, key=lambda m: m[2][2])[2]
            self.assertEqual([round(v, 6) for v in grasp[:3]], [GOAL[0], GOAL[1], round(Z_GRASP, 6)], deg)
            self.assertTrue(same_rotation(grasp[3:], deg), deg)
            turns = turn_legs(r.moves)
            self.assertEqual(len(turns), 0 if deg == 0 else (2 if abs(deg) > 90 else 1), deg)                  # more than 90 deg: two legs
            for t in turns:                                                                                    # on the spot: x, y and z do not change
                self.assertEqual([round(v, 6) for v in t[2][:3]], [GOAL[0], GOAL[1], round(Z_ABOVE, 6)], deg)
            if turns:
                self.assertTrue(same_rotation(turns[-1][2][3:], deg), deg)
            self.assertTrue(r.gripper.sets == [OPEN, CLOSE], deg)

    def test_jaw_direction_follows_the_turn(self):
        for deg in (0, 45, 90, -60):
            r = self.pick(deg)
            R = np.array(_matrix(list(min((m for m in r.moves if m[0] == "movel"), key=lambda m: m[2][2])[2][3:])))
            y0, y1 = R_REF[:2, 1], R[:2, 1]                                                                    # tool y seen from above (the default jaw axis)
            ang = math.degrees(math.atan2(y0[0] * y1[1] - y0[1] * y1[0], y0 @ y1))
            self.assertAlmostEqual(ang, deg, places=4)

    def places(self, r, n_pick):
        return [m for m in r.moves[n_pick:] if m[0] == "movel"]

    def test_put_down_keeps_the_orientation_of_the_pick_and_then_turns_back_to_ref(self):
        for deg in (90, -60, 135, 180):
            only_pick = self.pick(deg)
            n_pick = len(only_pick.moves)
            r = flat(pick_rig("PICK#-300#100#10#%d#" % deg, "PLACEAT#-250#150#", edit=ON))
            r.run()
            self.assertEqual(r.says()[1], "OK PLACEAT x=-250 y=150 z=-4.14 rot=%d held=0" % deg, (deg, r.says()))
            legs = self.places(r, n_pick)
            down = min(range(len(legs)), key=lambda i: legs[i][2][2])
            self.assertEqual([round(v, 6) for v in legs[down][2][:3]], [-0.25, 0.15, round(Z_GRASP, 6)], deg)
            self.assertTrue(all(same_rotation(m[2][3:], deg) for m in legs[:down + 2]), "rise, across, descent and lift turned as picked")
            back = legs[down + 2:]                                                                    # straight up, then turn back on the spot
            self.assertEqual([[round(v, 6) for v in m[2][:3]] for m in back], [[-0.25, 0.15, round(Z_ABOVE, 6)]] * (3 if abs(deg) > 90 else 2), deg)
            self.assertTrue(same_rotation(back[0][2][3:], deg) and same_rotation(back[-1][2][3:], 0), deg)
            self.assertEqual(turn_legs(r.moves[n_pick - 1:n_pick + down + 2]), [], "no turn on the way there: already turned")
            self.assertEqual(r.gripper.sets, [OPEN, CLOSE, OPEN])

    def test_after_a_turned_put_down_the_next_command_is_accepted(self):
        r = flat(pick_rig("PICK#-300#100#10#90#", "PLACEAT#-250#150#", "MOVEABOVE#-300#100#", "PICK#-300#100#10#-30#", edit=ON))
        r.run()
        self.assertEqual([x.split()[:2] for x in r.says()], [["OK", "PICK"], ["OK", "PLACEAT"], ["OK", "MOVEABOVE"], ["OK", "PICK"]], r.says())

    def test_put_down_from_home_turns_to_the_pick_orientation_above_the_spot(self):
        r = flat(pick_rig("PICK#-300#100#10#90#", "HOME", "PLACEAT#-250#150#", edit=ON))
        r.run()
        self.assertEqual([x.split()[:2] for x in r.says()], [["OK", "PICK"], ["OK", "HOME"], ["OK", "PLACEAT"]], r.says())
        i = max(i for i, m in enumerate(r.moves) if m[0] == "movej")
        legs = [m for m in r.moves[i + 1:] if m[0] == "movel"]
        turn = turn_legs([r.moves[i]] + legs) or turn_legs(r.moves[i:])
        self.assertTrue(turn and same_rotation(turn[0][2][3:], 90), turn)
        self.assertEqual([round(v, 6) for v in turn[0][2][:2]], [-0.25, 0.15])                          # turned above the put-down spot
        grasp = min(legs, key=lambda m: m[2][2])[2]
        self.assertTrue(same_rotation(grasp[3:], 90))

    def test_put_down_refuses_from_any_other_orientation_before_anything_moves(self):
        def tilt(rob):
            rob.tcp = P(list(rob.tcp[:3]) + [float(v) for v in _rotvec(turned(40))])
        r = flat(pick_rig("PICK#-300#100#10#90#", tilt, "PLACEAT#-250#150#", edit=ON))
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT orientation_not_ref held=1")

    def test_a_turned_miss_opens_then_turns_back_to_ref(self):
        r = flat(pick_rig("PICK#-300#100#10#90#", "MOVEABOVE#-300#100#", at=None, edit=ON))
        r.run()
        self.assertTrue(r.says()[0].startswith("MISS pos=228"), r.says())
        self.assertEqual(r.says()[1].split()[:2], ["OK", "MOVEABOVE"], r.says())
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE, OPEN])

    def test_after_a_turned_pick_move_above_is_refused_until_home(self):
        r = flat(pick_rig("PICK#-300#100#10#90#", "RELEASE", "MOVEABOVE#-300#100#", edit=ON))
        r.run()
        self.assertEqual(r.says()[-1], "ERR MOVEABOVE orientation_not_ref")


class FinalAngle(unittest.TestCase):
    """PLACEAT#x#y#a#: put down with the turn asked for (the object's final angle), not the one it was picked with."""

    def test_the_put_down_turn_can_differ_from_the_pick_turn_in_both_directions(self):
        for pick, final in ((60, -30), (-60, 90), (0, 45), (90, 0)):
            r = flat(pick_rig("PICK#-300#100#10#%d#" % pick, "HOME", "PLACEAT#-250#150#%d#" % final, edit=ON))
            r.run()
            says = r.says()[-1]
            self.assertTrue(says.startswith("OK PLACEAT"), (pick, final, r.says()))
            i = max(i for i, m in enumerate(r.moves) if m[0] == "movej")                 # only the put-down, after HOME
            legs = [m for m in r.moves[i:] if m[0] == "movel"]
            down = min(legs, key=lambda m: m[2][2])[2]
            self.assertEqual([round(v, 6) for v in down[:3]], [-0.25, 0.15, round(Z_GRASP, 6)], (pick, final))
            self.assertTrue(same_rotation(down[3:], final), (pick, final))
            self.assertTrue(same_rotation(legs[-1][2][3:], 0), "and back to REF")

    def test_a_different_angle_needs_rotate_ok_and_stays_within_270(self):
        r = pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#45#")                       # shipped script: ROTATE_OK False
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT rotation_disabled (ROTATE_OK is False in setup.script) held=1")
        r = pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#0#")                        # the angle it was picked with: no rotation needed
        r.run()
        self.assertTrue(r.says()[1].startswith("OK PLACEAT"), r.says())
        r = flat(pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#181#", edit=ON))
        r.run()
        self.assertTrue(r.says()[1].startswith("OK PLACEAT"), r.says())                # up to 270: the long way round
        r = flat(pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#271#", edit=ON))
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT rotation_too_big (at most 270 deg) held=1")

    def test_the_long_way_round_is_made_in_legs_of_at_most_90_deg(self):
        r = flat(pick_rig("PICK#-300#100#10#", "HOME", "PLACEAT#-250#150#268#", edit=ON))
        r.run()
        self.assertTrue(r.says()[-1].startswith("OK PLACEAT"), r.says())
        i = max(i for i, m in enumerate(r.moves) if m[0] == "movej")
        turns = turn_legs(r.moves[i:])
        there = turns[:3]                                                              # 268 in 3 legs ...
        for leg, want in zip(there, (268.0 / 3, 2 * 268.0 / 3, 268.0)):
            self.assertTrue(same_rotation(leg[2][3:], want), (want, leg))
        for leg, want in zip(turns[3:], (2 * 268.0 / 3, 268.0 / 3, 0.0)):                 # ... and back the same way
            self.assertTrue(same_rotation(leg[2][3:], want), (want, leg))


class TcpError(unittest.TestCase):
    """TCP_ERR_X / _Y = (real jaw centre) - (TCP point) in the REF orientation (tablet test). Not measured = 0 = no compensation."""

    B = (0.004, -0.003)

    @staticmethod
    def edit(file, text):
        text = ON(file, text)
        text = set_const("TCP_ERR_X", "TCP_ERR_X = 0.0", "TCP_ERR_X = 0.004")(file, text)
        return set_const("TCP_ERR_Y", "TCP_ERR_Y = 0.0", "TCP_ERR_Y = -0.003")(file, text)

    def test_a_turn_about_the_tcp_does_not_move_the_real_jaw_centre(self):
        for deg in (30, 90, -60, 135, 180, -180):
            r = flat(pick_rig("PICK#-300#100#10#%d#" % deg, edit=self.edit))
            r.run()
            self.assertTrue(r.says()[0].startswith("OK PICK"), (deg, r.says()))
            grasp = min((m for m in r.moves if m[0] == "movel"), key=lambda m: m[2][2])[2]
            b = np.array(self.B)
            jaw_centre = np.array(grasp[:2]) + rz(deg)[:2, :2] @ b                         # TCP + Rz * b
            self.assertTrue(np.allclose(jaw_centre, np.array(GOAL) + b, atol=1e-9), (deg, jaw_centre))   # where it is at REF: p + b
            self.assertAlmostEqual(grasp[2], Z_GRASP, places=9)
            self.assertTrue(same_rotation(grasp[3:], deg), deg)
            self.assertEqual(r.says()[0].split(" rot=")[0], "OK PICK pos=153 z=-4.14 dz=10")     # it arrived where it was sent (no not_at_above_point)

    def test_not_measured_means_the_tcp_is_exactly_where_the_point_is(self):
        r = flat(pick_rig("PICK#-300#100#10#90#", edit=ON))
        r.run()
        grasp = min((m for m in r.moves if m[0] == "movel"), key=lambda m: m[2][2])[2]
        self.assertEqual([round(v, 9) for v in grasp[:2]], [GOAL[0], GOAL[1]])


class Refusals(unittest.TestCase):
    def refused(self, cmd, want, edit=ON, setup=None):
        r = pick_rig(cmd, edit=edit)
        if setup:
            setup(r)
        r.run()
        self.assertTrue(r.says()[0].startswith(want), (cmd, r.says()))
        self.assertEqual((r.moves, r.gripper.sets), ([], []), "nothing moved, the gripper did not open: %s" % cmd)
        return r

    def test_a_turn_over_180_or_a_malformed_angle_is_refused(self):
        self.refused("PICK#-300#100#10#181#", "ERR PICK rotation_too_big")
        self.refused("PICK#-300#100#10#-181#", "ERR PICK rotation_too_big")
        for bad in ("PICK#-300#100#10#9#8#7#6#", "PICK#-300#100#10#90", "PICK#-300#100#10#x#", "PICK#-300#100#10#12345#"):
            self.refused(bad, "ERR PICK bad_arguments")

    def test_a_pose_the_arm_cannot_reach_turned_is_refused_before_anything_moves(self):
        def only_ref(r):                                         # reachable in the REF orientation only
            r.ik_ok = lambda pose, tol=None: float(np.linalg.norm(np.array(_matrix(list(pose[3:]))) - R_REF)) < 1e-3
        self.refused("PICK#-300#100#10#90#", "ERR PICK unreachable", setup=only_ref)
        r = pick_rig("PICK#-300#100#10#", edit=ON)
        only_ref(r)
        r.run()
        self.assertEqual(r.says(), ["OK PICK pos=153 z=-4.14 dz=10 held=1"])                                    # the unturned pick is unaffected

    def test_a_turned_grasp_that_is_only_unreachable_at_the_bottom_is_refused_too(self):
        def not_down_turned(r):
            r.ik_ok = lambda pose, tol=None: pose[2] > TABLE_Z + 0.04 or float(np.linalg.norm(np.array(_matrix(list(pose[3:]))) - R_REF)) < 1e-3
        self.refused("PICK#-300#100#10#45#", "ERR PICK grasp_unreachable", setup=not_down_turned)

    def test_the_arm_must_start_in_the_ref_orientation(self):
        def tilted(r):
            r.tcp = P(list(r.tcp[:3]) + [REF[0] + 0.1, REF[1], REF[2]])
        self.refused("PICK#-300#100#10#45#", "ERR PICK orientation_not_ref", setup=tilted)


class WristLimits(unittest.TestCase):
    """Real (nominal UR3e) kinematics: wrist 3 is at 285 deg at the capture pose and 315 deg above this spot; a turn of -theta needs +theta."""

    def pick(self, deg, **kw):
        r = real_kinematics(pick_rig("PICK#-300#100#10#%d#" % deg, edit=ON, **kw))
        r.run()
        return r

    def test_a_turn_that_winds_wrist_3_past_350_degrees_is_refused_with_nothing_moved(self):
        for deg in (-60, -90, -45):
            r = self.pick(deg)
            self.assertTrue(r.says()[0].startswith("ERR PICK turn_joint_limit joint=6"), (deg, r.says()))
            self.assertEqual((r.moves, r.gripper.sets), ([], []), deg)

    def test_the_half_turn_away_grasp_closes_on_the_same_line_inside_the_limits(self):
        for deg, mirror in ((-60, 120), (-45, 135), (-90, 90)):
            r = self.pick(mirror)
            self.assertTrue(r.says()[0].startswith("OK PICK"), (mirror, r.says()))
            self.assertTrue(np.allclose(turned(deg)[:2, 1], -turned(mirror)[:2, 1], atol=1e-9), "same jaw line, fingers swapped")

    def test_turns_inside_the_limits_are_done(self):
        for deg in (30, 60, 90, 135, 180, -30):
            r = self.pick(deg)
            self.assertTrue(r.says()[0].startswith("OK PICK"), (deg, r.says()))

    def test_a_change_of_configuration_is_refused(self):
        def flips(r):
            inner = r.ik_fn
            r.ik_fn = lambda pose, qnear: [v + (1.5 if i == 0 and float(np.linalg.norm(np.array(_matrix(list(pose[3:]))) - R_REF)) > 0.5 else 0.0)
                                           for i, v in enumerate(inner(pose, qnear))]
        r = real_kinematics(pick_rig("PICK#-300#100#10#90#", edit=ON))
        flips(r)
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK turn_configuration_change joint=1"), r.says())
        self.assertEqual((r.moves, r.gripper.sets), ([], []))

    def test_no_turn_no_joint_check_the_old_pick_is_unchanged_on_real_kinematics(self):
        r = real_kinematics(pick_rig("PICK#-300#100#10#", edit=ON))
        r.run()
        self.assertEqual(r.says(), ["OK PICK pos=153 z=-4.14 dz=10 held=1"])


if __name__ == "__main__":
    unittest.main()
