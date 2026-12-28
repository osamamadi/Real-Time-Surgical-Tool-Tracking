"""Robot script v12, the tray in one motion: TRAY -> above the spot -> straight down, open or close, straight up -> TRAY. The real script text on
the fake robot with the UR3e's nominal joints. A passing fake robot is not proof: the first run on the real arm is at the tablet."""
import math
import os
import re
import threading
import unittest

import numpy as np

from robot.robot_guard import is_allowed
from robot.tests.kin_rig import TCP_ERR, VIEW_Q3, KinRig
from robot.tests.test_motion_v9 import CAP_Q
from robot.tests.urscript_fake import REPO, Later
from robot.tools import tray_path_check as T

TABLE = -0.01414
FLOOR = TABLE + 0.008
RIM_CLEAR = TABLE + 0.0574 + 0.020
SPOT = "-294#-94"
CORNERS = [(-370, -180), (-370, -10), (-220, -180), (-220, -10)]


def lines(r):
    return [s for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


def positions(r):
    return [int(m.group(1)) for s in r.gripper.sets for m in [re.search(r"SET POS (\d+)", s)] if m]


def kinds(r):
    return [m[0] for m in r.moves]


def q_of(line):
    return [float(v) for v in re.search(r" q=(\S+)", line).group(1).split(",")]


def lowest_finger(tcp):
    """The lowest corner of the fully open fingers (they stand 25 mm beside the TCP)."""
    from robot.tcp_offset import pose_to_matrix
    return min((pose_to_matrix(list(tcp)) @ np.array([-0.025 + s * 0.0525, t * 0.011, 0.0, 1.0]))[2] for s in (-1, 1) for t in (-1, 1))


def jaw(tcp, deg):
    """The jaw centre of a pose turned deg from REF (at_turn the other way round)."""
    a, (ex, ey) = math.radians(deg), TCP_ERR
    return tcp[0] - ex + math.cos(a) * ex - math.sin(a) * ey, tcp[1] - ey + math.sin(a) * ex + math.cos(a) * ey


class Tray(unittest.TestCase):
    BACK = False                                                # W3_BACK: test_tray_v12_back.py runs the same tests with it switched on

    def kin(self, commands, **kw):
        return KinRig(commands, back=self.BACK, **kw)

    def tray_q(self):
        return VIEW_Q3[:5] + [VIEW_Q3[5] - (2 * math.pi if self.BACK else 0.0)]

    def run_rig(self, *commands, **kw):
        r = self.kin(commands, **kw)
        r.run()
        self.assertEqual(r.runtime_error, "")
        return r

    def at_tray(self, r, line=None):
        self.assertLess(max(abs(a - b) for a, b in zip(r.q, self.tray_q())), 0.00035)
        if line:
            for a, b in zip(q_of(line), self.tray_q()):
                self.assertAlmostEqual(a, math.degrees(b), delta=0.03)

    def one_motion(self, r, x, y, deg, z):
        """movej, straight down (2 legs), straight up, movej: nothing else, nothing sideways below the clear height."""
        self.assertEqual(kinds(r)[-5:], ["movej", "movel", "movel", "movel", "movej"])
        self.assertEqual(set(r.jv), {(0.3, 0.3)})
        for kind, tcp, _q in r.trace[-50:]:
            if kind == "movel":
                self.assertTrue(np.allclose(jaw(tcp, deg), (x / 1000.0, y / 1000.0), atol=1e-4), (tcp, x, y))
            else:
                self.assertGreater(lowest_finger(tcp), RIM_CLEAR)
        self.assertAlmostEqual(min(t[1][2] for t in r.trace[-50:]), z, places=5)


class OneMotion(Tray):
    def test_pick(self):
        for (x, y) in CORNERS + [(-294, -94)]:
            for deg in (90, -90) if (x, y) != (-294, -94) else (90, -90, 60, 120, 180):
                r = self.run_rig("PICK#%d#%d#2#%d#150#" % (x, y, deg))
                self.assertTrue(lines(r)[0].startswith("OK PICK pos=200 z=-4.14 dz=2 rot=%d held=1" % deg), (x, y, deg, lines(r)))
                self.assertEqual((len(r.moves), positions(r)), (5, [150, 255]))
                self.one_motion(r, x, y, deg, FLOOR + 0.002)
                self.at_tray(r, lines(r)[0])

    def test_place_straight_and_flipped_a_tool_picked_in_the_tray(self):
        for deg in (90, -90, -94, 86):
            r = self.run_rig("PICK#%s#4#90#150#" % SPOT, "PLACEAT#-250#-60#%d#140#" % deg)
            self.assertTrue(lines(r)[1].startswith("OK PLACEAT x=-250 y=-60 z=-2.14 rot=%d held=0" % deg), lines(r))
            self.assertEqual((len(r.moves), positions(r)), (10, [150, 255, 140]))
            self.one_motion(r, -250, -60, deg, FLOOR + 0.004)
            self.at_tray(r, lines(r)[1])
            turn = max(abs(q[5] - self.tray_q()[5]) for q in r.joint_moves)
            self.assertLess(turn, 3.5)

    def test_from_the_table_into_the_tray_and_back_to_the_table(self):
        r = self.run_rig("PICK#-300#100#2#40#", "HOME", "VIEW#3#", "PLACEAT#%s#90#150#" % SPOT, "HOME", q=CAP_Q, harsh=False)
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        self.assertIn(" z=-3.14", lines(r)[3])                                  # never lower than 3 mm above the floor
        r = self.run_rig("PICK#%s#4#90#150#" % SPOT, "HOME", "PLACEAT#-300#100#0#", harsh=False)
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        self.assertIn(" z=-10.14", lines(r)[2])
        self.assertEqual(positions(r)[-1], 0)

    def test_empty_descent(self):
        r = self.run_rig("TDIP#%s#90#" % SPOT, at=None)
        self.assertTrue(lines(r)[0].startswith("OK TDIP z=13.86 held=0"), lines(r))
        self.one_motion(r, -294, -94, 90, FLOOR + 0.020)
        self.assertEqual(positions(r), [])
        self.at_tray(r, lines(r)[0])

    def test_a_miss_comes_back_to_tray(self):
        r = self.run_rig("PICK#%s#2#90#150#" % SPOT, at=None)
        self.assertTrue(lines(r)[0].startswith("MISS pos=228 z=-4.14 dz=2 rot=90 held=0"), lines(r))
        self.assertEqual((len(r.moves), positions(r)), (5, [150, 255, 150]))
        self.at_tray(r, lines(r)[0])

    def test_the_lowest_accepted_position(self):
        r = self.run_rig("PICK#%s#2#90#150#201#" % SPOT, "PICK#%s#2#90#150#200#" % SPOT, at=200)
        self.assertTrue(lines(r)[0].startswith("ERR PICK caught_more pos=200 held=0"), lines(r))
        self.assertTrue(lines(r)[1].startswith("OK PICK pos=200"), lines(r))
        self.assertEqual(positions(r), [150, 255, 150, 150, 255])
        self.at_tray(r, lines(r)[0])
        opened = r.sent.index("STEP Gripper opening", 3)
        self.assertLess(opened, r.sent.index("STEP Arm -> lifting"))            # let go down there, not from above
        r = self.run_rig("PICK#%s#2#90#150#201#" % SPOT, at=None)
        self.assertTrue(lines(r)[0].startswith("MISS"), lines(r))

    def test_a_joint_move_that_ends_a_little_off_is_corrected(self):
        r = self.kin(["PICK#%s#2#90#150#" % SPOT])
        real, off = r.movej, [0.002, 0.0, 0.002]

        def movej(q, a, v):
            real([v_ + (off.pop(0) if off and i == 0 else 0.0) for i, v_ in enumerate(q)], a, v)
        r.movej = movej
        r.run()
        self.assertTrue(lines(r)[0].startswith("OK PICK"), lines(r))
        self.assertEqual(kinds(r).count("movej"), 4)
        self.at_tray(r)

    def test_never_back_at_tray_is_told(self):
        r = self.kin(["PICK#%s#2#90#150#" % SPOT])
        real = r.movej

        def movej(q, a, v):
            real([v_ + (0.002 if i == 0 and abs(q[5] - self.tray_q()[5]) < 1e-6 else 0.0) for i, v_ in enumerate(q)], a, v)
        r.movej = movej
        r.run()
        self.assertTrue(lines(r)[0].startswith("ERR PICK not_back_at_tray held=1"), lines(r))


class ArmSide(Tray):
    def test_the_plain_nearest_ik_would_swing_the_arm_over_and_the_script_does_not_ask_that(self):
        c = T.load(back=self.BACK)
        q, _h = T.target(c, -0.306, -0.094, -90, c["VIEW_Q3"], naive=True)
        self.assertFalse(T.same_side(q, c["VIEW_Q3"]))                          # the trap is there
        r = self.run_rig("PICK#-306#-94#2#-90#150#")
        self.assertTrue(lines(r)[0].startswith("OK PICK"), lines(r))
        self.assertTrue(all(T.same_side(q, VIEW_Q3) for _k, _t, q in r.trace))

    def test_an_ik_that_answers_with_the_other_side_is_refused(self):
        c = T.load(back=self.BACK)
        wrong, _h = T.target(c, -0.306, -0.094, -90, c["VIEW_Q3"], naive=True)
        r = self.kin(["PICK#-306#-94#2#-90#150#"])
        r.ik_fn = lambda pose, qnear: [float(v) for v in wrong]
        r.run()
        self.assertEqual((r.moves, r.gripper.sets), ([], []))
        self.assertRegex(lines(r)[0], "ERR PICK (unreachable .other arm side|wrist_turn)")

    def test_the_python_study_and_the_script_agree(self):
        c = T.load(back=self.BACK)
        for x, y in CORNERS:
            for deg in (90, -90):
                q, h = T.target(c, x / 1000.0, y / 1000.0, deg, c["VIEW_Q3"])
                r = self.run_rig("TDIP#%d#%d#%d#" % (x, y, deg), at=None)
                self.assertTrue(np.allclose(r.joint_moves[0], q, atol=1e-5), (x, y, deg, r.joint_moves[0], q))
                self.assertAlmostEqual(h, 0.100)


class TableOpening(Tray):
    """PICKG / PLACEATG: the table PICK / PLACEAT with another opening, nothing else."""

    def path(self, r):
        return [(m[0], [round(float(v), 6) for v in m[2]], m[3], m[4]) for m in r.moves]

    def test_the_old_table_commands_move_exactly_as_with_v11(self):
        for turn, put in ((None, ""), (40, "0#"), (-20, "-100#"), (90, "45#")):
            cmds = ["PICK#-300#100#2#" + ("" if turn is None else "%d#" % turn), "PLACEAT#-250#150#" + put, "HOME"]
            new, old = [KinRig(cmds, q=CAP_Q, harsh=False, version=v).run() for v in ("v12", "v11")]
            told = [[s.split(" held=")[0] for s in lines(r)] for r in (new, old)]                 # (a refusal, if any, is the same one too)
            self.assertEqual(told[0], told[1])
            self.assertTrue(told[0][0].startswith("OK PICK"))
            self.assertEqual((self.path(new), positions(new)), (self.path(old), positions(old)))

    def test_a_put_down_is_the_old_one_opening_to_g(self):
        old = self.run_rig("PICK#-300#100#2#40#", "PLACEAT#-250#150#0#", q=CAP_Q, harsh=False)
        new = self.run_rig("PICK#-300#100#2#40#", "PLACEATG#-250#150#0#130#", q=CAP_Q, harsh=False)
        self.assertTrue(all(s.startswith("OK") for s in lines(new)), lines(new))
        self.assertEqual(self.path(new), self.path(old))
        self.assertEqual((positions(old), positions(new)), ([0, 255, 0], [0, 255, 130]))
        self.assertTrue(lines(new)[1].startswith("OK PLACEAT x=-250 y=150"))

    def test_a_pick_goes_down_as_the_old_one_opening_to_g(self):
        for deg in (0, 40, -20):
            old = self.run_rig("PICK#-300#100#2#%d#" % deg, q=CAP_Q, harsh=False)
            new = self.run_rig("PICKG#-300#100#2#%d#140#180#" % deg, q=CAP_Q, harsh=False)
            self.assertTrue(lines(new)[0].startswith("OK PICK pos=200 z=-12.14 dz=2"), lines(new))
            self.assertEqual(self.path(new)[:-1], self.path(old)[:-1])           # all but the lift
            self.assertEqual(self.path(new)[-1][1][:2], self.path(old)[-1][1][:2])
            self.assertEqual((positions(old), positions(new)), ([0, 255], [140, 255]))

    def test_a_miss_and_more_than_one_end_the_same_way_turned_back_above_the_spot(self):
        miss = self.run_rig("PICKG#-300#100#2#40#140#201#", q=CAP_Q, harsh=False, at=None)
        many = self.run_rig("PICKG#-300#100#2#40#140#201#", "PICKG#-300#100#2#40#140#0#", q=CAP_Q, harsh=False)
        self.assertTrue(lines(miss)[0].startswith("MISS pos=228"), lines(miss))
        self.assertTrue(lines(many)[0].startswith("ERR PICK caught_more pos=200 held=0"), lines(many))
        self.assertTrue(lines(many)[1].startswith("OK PICK"), lines(many))       # REF again, nothing held: the next pick just goes
        n = len(miss.moves)
        self.assertEqual(self.path(many)[:n], self.path(miss))
        self.assertEqual(positions(many)[:3], [140, 255, 140])

    def test_stop_while_letting_go_of_two_says_held(self):
        r = self.kin(["PICKG#-300#100#2#40#140#201#"], q=CAP_Q, harsh=False)
        real = r.gripper.set

        def put(line):
            if "POS 140" in line and any("POS 255" in s for s in r.gripper.sets):
                r.gripper.moving = 10 ** 6                                       # the fingers are still opening when STOP comes
                real(line)
                r.stop_in.put("STOP")
            else:
                real(line)
        r.gripper.set = put
        r.run()
        self.assertRegex(lines(r)[0], "^ERR PICK release (stopped|still_moving) held=1")

    def test_refusals(self):
        for cmd, why in (("PICKG#-300#100#2#40#225#0#", "bad_opening"), ("PICKG#-300#100#2#40#140#225#", "bad_opening"),
                         ("PICKG#-300#100#2#40#140#", "bad_arguments"), ("PICKG#-300#100#2#", "bad_arguments"), ("PICKG#-300#100#61#40#140#0#", "dz_out")):
            r = self.run_rig(cmd, q=CAP_Q)
            self.assertEqual((r.moves, r.gripper.sets), ([], []), cmd)
            self.assertIn("ERR PICK " + why, lines(r)[0])
        for cmd, why in (("PLACEATG#-250#150#0#200#", "bad_opening"), ("PLACEATG#-250#150#0#", "bad_arguments"), ("PLACEATG#-250#150#", "bad_arguments")):
            r = self.run_rig("PICK#-300#100#2#", cmd, q=CAP_Q, harsh=False)
            self.assertIn("ERR PLACEAT " + why, lines(r)[1])
            self.assertIn("held=1", lines(r)[1])
            self.assertEqual(positions(r), [0, 255])
        r = self.run_rig("PICKG#%s#2#0#140#0#" % SPOT)                           # from TRAY: not in the REF orientation
        self.assertIn("ERR PICK orientation_not_ref", lines(r)[0])


class Refusals(Tray):
    def refused(self, command, why, **kw):
        r = self.run_rig(command, **kw)
        self.assertEqual((r.moves, r.gripper.sets), ([], []), command)
        self.assertIn(why, lines(r)[0])
        return r

    def test_only_from_the_tray_pose_whole_turns_count(self):
        near = [v + 0.017 for v in VIEW_Q3]
        self.assertTrue(lines(self.run_rig("PICK#%s#2#90#150#" % SPOT, q=near))[0].startswith("OK PICK"))
        far = VIEW_Q3[:3] + [VIEW_Q3[3] + 0.018] + VIEW_Q3[4:]
        for q in (CAP_Q, far, VIEW_Q3[:5] + [VIEW_Q3[5] - 2 * math.pi]):
            self.refused("PICK#%s#2#90#150#" % SPOT, "ERR PICK not_at_tray", q=q)
            self.refused("PICK#%s#2#90#150#180#" % SPOT, "ERR PICK not_at_tray", q=q)
            self.refused("TDIP#%s#90#" % SPOT, "ERR TDIP not_at_tray", q=q)
        r = self.run_rig("PICK#-300#100#2#", "HOME", "PLACEAT#%s#90#150#" % SPOT, q=CAP_Q, harsh=False)
        self.assertIn("ERR PLACEAT not_at_tray held=1", lines(r)[2])
        self.assertEqual(len(r.gripper.sets), 2)

    def test_walls_with_the_new_opening(self):
        c = T.load(back=self.BACK)
        for g, mm in ((0, 85.0), (3, 85.0), (100, 85.0 * 130 / 227), (200, 85.0 * 30 / 227), (224, 85.0 * 6 / 227)):
            reach = (mm / 2.0 + 10.0) * abs(math.cos(math.radians(2.107))) + 11.0 * math.sin(math.radians(2.107))      # closing line of REF + 90
            x = -1000.0 * -c["TRAY_X_LO"] + reach
            self.refused("PICK#%d#-94#2#90#%d#" % (math.floor(x), g), "tray_wall")
            self.assertTrue(lines(self.run_rig("PICK#%d#-94#2#90#%d#" % (math.ceil(x), g), at=226 if g > 200 else 215))[0].startswith(("OK", "MISS")), g)

    def test_a_grasp_so_high_that_the_tool_would_hang_into_the_rim(self):
        r = self.run_rig("PICK#%s#16#90#150#" % SPOT)
        self.assertTrue(lines(r)[0].startswith("OK PICK"), lines(r))
        self.refused("PICK#%s#17#90#150#" % SPOT, "joint_path_too_low")

    def test_a_tool_gripped_high_on_the_table_does_not_go_into_the_tray(self):
        r = self.run_rig("PICK#-300#100#20#", "HOME", "VIEW#3#", "PLACEAT#%s#90#150#" % SPOT, q=CAP_Q, harsh=False)
        self.assertIn("ERR PLACEAT joint_path_too_low", lines(r)[3])
        self.assertIn("held=1", lines(r)[3])
        self.at_tray(r)

    def test_limits_turned_into_their_reasons(self):
        def const(name, old, new):
            def edit(file, text):
                if file == "setup":
                    self.assertRegex(text, r"global %s\s*= %s\b" % (name, re.escape(old)))
                    text = re.sub(r"(global %s\s*= )%s\b" % (name, re.escape(old)), r"\g<1>" + new, text)
                return text
            return edit
        self.refused("PICK#%s#2#-90#150#" % SPOT, "wrist_turn_too_big", edit=const("W3_MAX", "3.5", "2.0"))
        self.refused("PICK#%s#2#90#150#" % SPOT, "wrist_turn_too_big", edit=const("J_LIM", "6.10", "1.6" if self.BACK else "4.2"))
        self.refused("PICK#%s#2#90#150#" % SPOT, "joint_path_too_low", edit=const("JP_CLEAR", "0.020", "0.050"))
        r = self.kin(["PICK#%s#2#90#150#" % SPOT])
        r.ik_ok = lambda pose, tol=None: False
        r.run()
        self.assertEqual((r.moves, r.gripper.sets), ([], []))
        self.assertIn("ERR PICK unreachable", lines(r)[0])

    def test_openings(self):
        self.refused("PICK#%s#2#90#225#" % SPOT, "bad_opening")
        self.refused("PICK#%s#2#90#150#225#" % SPOT, "bad_opening")
        for g in (200, 230):
            r = self.run_rig("PICK#%s#2#90#150#" % SPOT, "PLACEAT#%s#90#%d#" % (SPOT, g))
            self.assertIn("ERR PLACEAT bad_opening", lines(r)[1])
            self.assertEqual((len(r.moves), len(r.gripper.sets)), (5, 2))

    def test_the_checks_of_v11_are_still_there(self):
        self.refused("PICK#%s#0#90#150#" % SPOT, "dz_out_of_range")
        self.refused("PICK#%s#61#90#150#" % SPOT, "dz_out_of_range")
        r = self.run_rig("PICK#%s#2#90#150#" % SPOT, "PICK#%s#2#90#150#" % SPOT, "TDIP#%s#90#" % SPOT)
        self.assertIn("already_holding", lines(r)[1])
        self.assertIn("already_holding", lines(r)[2])
        r = self.run_rig("PLACEAT#%s#90#150#" % SPOT)
        self.assertIn("nothing_held", lines(r)[0])


class Stops(Tray):
    def stopped(self, commands, nth, what="STOP"):
        """STOP (or a lost heartbeat) during the nth motion; HOME afterwards."""
        r = self.kin(commands + [lambda x: (x._quiet.clear(), __import__("time").sleep(0.05)), Later("PING"), "HOME"], step_s=0.012)
        n = [0]

        def on(kind):
            real = getattr(r, kind)

            def move(*a, **k):
                n[0] += 1
                if n[0] == nth:
                    threading.Timer(0.04, (lambda: r.stop_in.put("STOP")) if what == "STOP" else r.silence).start()
                real(*a, **k)
            setattr(r, kind, move)
        on("movel")
        on("movej")
        r.run()
        self.assertEqual(r.runtime_error, "")
        return r

    def test_stop_in_every_motion_of_a_pick_then_home_goes_up_first_and_stays_clear(self):
        for nth, held in ((1, 0), (2, 0), (3, 0), (4, 1), (5, 1)):
            r = self.stopped(["PICK#%s#2#90#150#" % SPOT], nth)
            self.assertRegex(lines(r)[0], r"^ERR PICK stopped.* held=%d" % held, nth)
            self.assertEqual(len(r.stopls), 1, nth)
            self.assertTrue(lines(r)[-1].startswith("OK HOME"), (nth, lines(r)))
            i = max(k for k, m in enumerate(r.moves) if m[0] == "movej")         # HOME's joint move
            start = r.moves[i][1]
            self.assertGreaterEqual(start[2], RIM_CLEAR + 0.0026)                 # risen before it went across
            self.assertGreater(min(lowest_finger(t[1]) for t in r.trace[-10:]), RIM_CLEAR)

    def test_stop_while_putting_down(self):
        for nth, held in ((6, 1), (7, 1), (9, 0), (10, 0)):
            r = self.stopped(["PICK#%s#2#90#150#" % SPOT, Later("PLACEAT#-250#-60#-90#140#")], nth)
            self.assertRegex(lines(r)[1], r"^ERR PLACEAT stopped.* held=%d" % held, nth)
            self.assertTrue(lines(r)[-1].startswith("OK HOME"), (nth, lines(r)))

    def test_a_lost_heartbeat_ends_the_joint_move(self):
        r = self.kin(["PICK#%s#2#90#150#" % SPOT], step_s=0.1)
        real = r.movej

        def movej(q, a, v):
            r.silence()
            real(q, a, v)
        r.movej = movej
        r.run()
        self.assertIn("ERR PICK stopped (above) held=0", lines(r)[0])
        self.assertEqual((len(r.stopls), r.runtime_error), (1, ""))

    def test_a_contact_on_the_way_down_retreats_and_stays_there(self):
        r = self.kin(["PICK#%s#2#90#150#" % SPOT, Later("HOME")], step_s=0.012)
        r.force_fn = lambda x: 40.0 if x.tcp[2] < FLOOR + 0.020 else 0.0
        r.run()
        self.assertIn("ERR PICK contact held=0", lines(r)[0])
        self.assertEqual((len(r.stopls), r.runtime_error), (1, ""))
        self.assertTrue(lines(r)[1].startswith("OK HOME"), lines(r))

    def test_a_side_thread_that_moves_the_arm_kills_the_program(self):
        def edit(file, text):
            if file == "setup":
                self.assertIn('  textmsg("STOP: ", why)', text)
                text = text.replace('  textmsg("STOP: ", why)', '  movej(VIEW_Q3, a=0.1, v=0.1)\n  textmsg("STOP: ", why)')
            return text
        r = self.kin(["PING", lambda x: x.stop_in.put("STOP"), lambda x: __import__("time").sleep(0.1), "PING"], edit=edit)
        r.run()
        self.assertIn("Another thread", r.runtime_error)


class NoUselessTurning(Tray):
    def carry(self, *more, spot="-300#100", turn=40, **kw):
        kw.setdefault("q", CAP_Q)
        kw.setdefault("harsh", False)
        return self.run_rig("PICKG#%s#2#%d#140#180#" % (spot, turn), *more, **kw)

    def test_a_carry_is_one_joint_move_straight_to_tray(self):
        r = self.carry("VIEW#3#", "PLACEAT#%s#90#150#" % SPOT)
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        i = kinds(r).index("movej")
        self.assertTrue(all(k == "movel" for k in kinds(r)[:i]))
        self.assertAlmostEqual(r.moves[i][1][2], TABLE + 0.100, places=5)        # it had lifted to its own above height
        self.assertEqual(kinds(r)[i:], ["movej", "movej", "movel", "movel", "movel", "movej"])
        self.assertTrue(all(lowest_finger(t[1]) - 0.002 > RIM_CLEAR for t in r.trace if t[0] == "movej"))
        self.at_tray(r, lines(r)[2])

    def test_only_right_after_a_holding_pickg(self):
        no = "ERR VIEW not_at_home_or_a_view_pose"
        self.assertIn(no, lines(self.run_rig("PICK#-300#100#2#40#", "VIEW#3#", q=CAP_Q, harsh=False))[1])       # the old pick
        r = self.carry("VIEW#3#", at=None)                                       # a miss
        self.assertIn("MISS", lines(r)[0])
        self.assertIn(no, lines(r)[1])
        self.assertIn(no, lines(self.carry("RELEASE", "VIEW#3#"))[2])
        self.assertIn("ERR VIEW holding_object", lines(self.carry("VIEW#1#"))[1])
        self.assertIn(no, lines(self.carry("PLACEAT#-250#150#0#", "VIEW#3#"))[2])

        def pushed(x):                                                           # somebody moved the arm by hand
            x.stand([x.q[0] + 0.05] + x.q[1:])
        self.assertIn(no, lines(self.carry(pushed, "VIEW#3#"))[1])
        r = self.carry(lambda x: x.stop_in.put("STOP"), lambda x: __import__("time").sleep(0.1), "VIEW#3#")
        self.assertIn(no, lines(r)[1])

    def test_the_carry_is_checked(self):
        r = self.run_rig("PICKG#-300#100#17#40#140#0#", "VIEW#3#", q=CAP_Q, harsh=False)
        self.assertIn("ERR VIEW joint_path_too_low", lines(r)[1])
        self.assertNotIn("movej", kinds(r))
        limit = lambda f, t: t.replace("global W3_MAX     = 3.5", "global W3_MAX     = 0.1")                       # noqa: E731
        r = self.carry("VIEW#3#", edit=limit)
        self.assertIn("ERR VIEW wrist_turn_too_big", lines(r)[1])
        self.assertNotIn("movej", kinds(r))

    def test_the_other_commands(self):
        r = self.run_rig("MOVEABOVE#-300#100#", "LOWER", "HOME", "VIEW#1#", "VIEW#2#", "VIEW#3#", "HOME", "PICK#-300#100#2#", "PLACEAT#-250#150#", "HOME",
                         q=CAP_Q, harsh=False)
        self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
        self.assertLess(max(abs(a[5] - b[5]) for a, b in zip(r.joint_moves, r.joint_moves[1:])), math.radians(50))       # never a full turn

    def test_stop_while_carrying_then_home(self):
        r = self.kin(["PICKG#-300#100#2#40#140#0#", Later("VIEW#3#"), Later("PING"), "HOME"], q=CAP_Q, harsh=False, step_s=0.012)
        real, first = r.movej, []

        def movej(q, a, v):
            if not first:
                first.append(1)
                threading.Timer(0.04, lambda: r.stop_in.put("STOP")).start()
            real(q, a, v)
        r.movej = movej
        r.run()
        self.assertIn("ERR VIEW stopped", lines(r)[1])
        self.assertTrue(lines(r)[-1].startswith("OK HOME"), lines(r))
        self.assertEqual((len(r.stopls), r.g["st"][r.g["S_HELD"]]), (1, 1))

    def test_wrist_3_is_in_the_replies(self):
        home, tray = (285.4, 239.2) if not self.BACK else (-74.6, -120.8)
        r = self.carry("VIEW#3#", "PLACEAT#%s#90#150#" % SPOT, "HOME", "PICK#-300#100#2#")
        w = [[float(v) for v in m.group(1).split(",")] if m else None for m in (re.search(r" w3=(-?[\d.]+,-?[\d.]+,-?[\d.]+)", s) for s in lines(r))]
        self.assertEqual((w[1], w[3]), (None, None))
        self.assertAlmostEqual(w[0][0], home, delta=0.11)
        self.assertAlmostEqual(w[0][1], w[0][2], delta=1.0)
        self.assertAlmostEqual(w[2][0], tray, delta=0.11)
        self.assertAlmostEqual(w[2][2], tray, delta=0.11)
        self.assertAlmostEqual(w[2][1], math.degrees(r.joint_moves[1][5]), delta=0.2)
        self.assertIsNotNone(w[4])
        self.assertEqual(round(w[0][1] * 10) / 10.0, w[0][1])


class SwitchedOn(unittest.TestCase):
    """W3_BACK has just been switched on, the arm still stands one turn further (+285 deg)."""

    def test_off_as_shipped(self):
        with open(os.path.join(REPO, "robot", "versions", "v12", "setup.script"), encoding="utf-8") as f:
            self.assertRegex(f.read(), r"(?m)^global W3_BACK    = False$")

    def test_only_home_unwinds_it_everything_from_a_stored_pose_waits_for_that(self):
        up = lambda q: list(q[:5]) + [q[5] + 2 * math.pi]                       # noqa: E731   (KinRig takes one turn off)
        r = KinRig(["VIEW#3#", "HOME", "VIEW#3#"], q=up(CAP_Q), back=True, harsh=False)
        r.run()
        self.assertIn("ERR VIEW not_at_home", lines(r)[0])
        self.assertTrue(lines(r)[1].startswith("OK HOME") and lines(r)[2].startswith("OK VIEW 3"), lines(r))
        self.assertAlmostEqual(math.degrees(r.joint_moves[0][5]), -74.58, places=1)
        zs = [t[1][2] for t in r.trace[:10]]
        self.assertGreater(min(zs), TABLE + 0.27)
        for cmd in ("PICK#%s#2#90#150#" % SPOT, "TDIP#%s#90#" % SPOT):
            r = KinRig([cmd], q=up(VIEW_Q3), back=True)
            r.run()
            self.assertIn("not_at_tray", lines(r)[0])
            self.assertEqual((r.moves, r.gripper.sets), ([], []))


class Study(unittest.TestCase):
    def test_carries_over_the_table_box(self):
        c = T.load(back=True)
        for (x, y, deg) in ((-300, 100, 40), (-300, 100, -60), (-250, 200, 20)):       # the study follows the same joints as the script
            r = KinRig(["PICKG#%d#%d#2#%d#140#0#" % (x, y, deg), "VIEW#3#"], q=CAP_Q, back=True, harsh=False)
            r.run()
            self.assertTrue(all(s.startswith("OK") for s in lines(r)), lines(r))
            self.assertAlmostEqual(T.carry(c, np.array([t for t in r.trace if t[0] == "movel"][-1][2]))[1] * 1000, 14.6, delta=0.6)

    def test_all_56_spots_directly_both_ways(self):
        c = T.load()
        for deg, lo, hi in ((90, 229, 287), (-90, 50, 113)):
            r = T.study(c, deg)
            self.assertEqual((r["n"], r["bad"]), (56, []))
            self.assertTrue(lo < min(r["w3"]) and max(r["w3"]) < hi, (min(r["w3"]), max(r["w3"])))
            self.assertGreater(1000 * min(r["finger"]), 97.0)
            self.assertGreater(1000 * min(r["home"]), 99.0)
            self.assertAlmostEqual(1000 * r["max_hang"], 16.6, delta=0.3)


class Scripts(unittest.TestCase):
    def test_the_older_versions_are_history(self):
        with open(os.path.join(REPO, "robot", "versions", "v11", "setup.script"), encoding="utf-8") as f:
            self.assertIn('safestop3-tray1"', f.read())

    def test_static_check_and_version(self):
        import glob
        from urscript_check import check_files
        self.assertEqual(check_files(sorted(glob.glob(os.path.join(REPO, "robot", "versions", "v12", "*.script")))), [])
        with open(os.path.join(REPO, "robot", "versions", "v12", "setup.script"), encoding="utf-8") as f:
            self.assertRegex(f.read(), r'global VERSION = "[^"]*-tray2[-"]')

    def test_the_guard_lets_the_six_numbers_through(self):
        self.assertTrue(is_allowed("PICK#-294#-94#2#90#150#180#", allow_motion=True))
        for bad in ("PICK#-294#-94#2#90#150#180#1#", "PICK#-294#-94#2#90#150#-1#", "PICK#-294#-94#2#90#150#1800#", "PICK#-294#-94#2#90#150#180"):
            self.assertFalse(is_allowed(bad, allow_motion=True), bad)
        for good in ("PICKG#-300#100#2#-40#150#180#", "PLACEATG#-300#100#-140#150#"):
            self.assertTrue(is_allowed(good, allow_motion=True), good)
            for kw in ({}, {"allow_arm": True}, {"allow_watch": True}, {"allow_gripper": True}, {"allow_motion": True, "allow_gripper": True}):
                self.assertFalse(is_allowed(good, **kw), kw)
        for bad in ("PICKG#-300#100#2#40#150#", "PICKG#-300#100#2#40#", "PICKG#-300#100#0#40#150#0#", "PICKG#-300#100#61#40#150#0#", "PICKG#-300#100#2#40#-1#0#",
                    "PICKG#-300#100#2#40#150#0#1#", "PICKG#-300#100#2#40#150#0", "pickg#-300#100#2#40#150#0#", "PLACEATG#-300#100#40#", "PLACEATG#-300#100#",
                    "PLACEATG#-300#100#40#150#1#", "PLACEATG#-300#100#40#-5#", "PLACEATG#-300#100#40#1500#", "XPICKG#-300#100#2#40#150#0#", "PICKG", "PLACEATG"):
            self.assertFalse(is_allowed(bad, allow_motion=True), bad)


if __name__ == "__main__":
    unittest.main()
