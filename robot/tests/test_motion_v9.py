"""Robot script v9 (MOVEABOVE / LOWER / HOME / STOP) run on the fake robot: the limits are checked against the real script text.
The fake is not a URScript compiler (PolyScope is the judge of syntax); thread, stopl and kill_thread semantics on the REAL robot
are an assumption that the deploy checklist tests at low speed."""
import json
import math
import os
import sys
import threading
import time
import unittest

from .urscript_fake import REPO, P, ScriptRobot, joints_of

sys.path.insert(0, os.path.join(REPO, "robot"))
sys.path.insert(0, REPO)
from urscript_check import check_files, check_text              # noqa: E402
from robot import motion_constants as MC                        # noqa: E402
from robot.robot_guard import SafetyViolation, guarded_send, guarded_stop_send, is_allowed    # noqa: E402

TABLE_Z = -0.01414
Z_ABOVE, Z_LOW = TABLE_Z + 0.100, TABLE_Z + 0.020
REF = [2.1774, 2.2573, -0.0857]
CAPTURE_TCP = [-0.19949, 0.17132, 0.26575, 2.17739, 2.2573, -0.0857]
CAP_Q = [-1.26676, -1.617394, 0.726052, -0.650314, -1.518608, 4.981518]
V9 = os.path.join(REPO, "robot", "versions", "v9")
OK_VERSION = "v4-monitor-robotiq-move"


class Rig(ScriptRobot):
    """A v9 robot at the capture pose, with a heartbeat from a pretend PC (stop it with .silence())."""

    def __init__(self, commands, step_s=0.0, edit=None, heartbeat=True, start_tcp=CAPTURE_TCP, **kw):
        super().__init__(version="v9", commands=commands, step_s=step_s, edit=edit, **kw)
        self.tcp = P(start_tcp)
        # real-looking joints: at the capture pose they ARE the capture joints (the fake maps joints to the TCP 1:1 plus this bias)
        self.joint_bias = [c - b for c, b in zip(CAP_Q, joints_of(self.flange()))]
        self._hb = heartbeat
        self._quiet = threading.Event()

    def get_forward_kin(self, q, tcp=None):
        return super().get_forward_kin([a - b for a, b in zip(q, self.joint_bias)], tcp)

    def silence(self, robot=None):
        self._quiet.set()

    def _beat(self):
        while not self.shutdown:
            if not self._quiet.is_set():
                self.stop_in.put("HB")
            time.sleep(0.004)

    def run(self):
        if self._hb:
            threading.Thread(target=self._beat, daemon=True).start()
        return super().run()

    def says(self):
        return [s for s in self.sent if s.startswith(("OK", "ERR"))]

    def targets(self):
        return [m[2] for m in self.moves if m[0] == "movel"]


def run(*commands, **kw):
    return Rig(list(commands), **kw).run()


def set_const(name, old, new):
    def edit(file, text):
        if file == "setup":
            assert ("global %s" % name) in text and old in text, name
            text = text.replace(old, new)
        return text
    return edit


class Limits(unittest.TestCase):
    def test_the_v9_scripts_pass_the_static_check_and_the_constants_match_hand_eye(self):
        import glob
        self.assertEqual(check_files(sorted(glob.glob(os.path.join(V9, "*.script")))), [])
        he = os.path.join(REPO, "data", "calib", "hand_eye.json")
        if os.path.exists(he):                                      # data/ is git-ignored: only on the lab PC
            self.assertEqual(MC.main(["--check", "--hand-eye", he]), 0)

    def test_the_constants_are_made_from_hand_eye_json(self):
        doc = {"saved": "t", "table_z_mm": -14.14, "reference_orientation": {"rotvec": REF},
               "capture_pose": {"joints_rad": CAP_Q}, "tcp_offset_mm": [25.0, 0.0, 200.0],
               "points": [{"robot_mm": [-210.1, 239.54, -14.8]}, {"robot_mm": [-492.04, 236.29, -14.5]}, {"robot_mm": [-203.92, -13.4, -15.3]},
                          {"robot_mm": [-474.9, -51.05, -13.8]}, {"robot_mm": [-350.0, 100.0, -13.0]}, {"robot_mm": [-300.0, 50.0, -14.0]}]}
        c = MC.constants(doc)
        self.assertEqual(c["table_z_m"], -0.01414)
        self.assertEqual(c["box_m"], {"x_lo": -0.5221, "x_hi": -0.1739, "y_lo": -0.0811, "y_hi": 0.2696})     # bbox +- 30 mm, outward
        self.assertEqual(c["ref_rotvec"], REF)
        self.assertEqual(c["tcp_off_m"], [0.025, 0.0, 0.2])
        self.assertIn("global TCP_OFF  = [0.025, 0.0, 0.2]", MC.block(c))
        self.assertIn("global TABLE_Z  = -0.01414", MC.block(c))
        with self.assertRaises(MC.ConstantsError):
            MC.constants({"points": []})

    def test_the_script_holds_the_limits_and_speeds_the_user_asked_for(self):
        with open(os.path.join(V9, "setup.script"), encoding="utf-8") as fh:
            text = fh.read()
        for needle in ("global V_MOVE    = 0.05", "global V_LOWER   = 0.01", "global V_CAP     = 0.10", "global A_MOVE    = 0.2",
                       "global DZ_ABOVE  = 0.100", "global DZ_LOW    = 0.020", "global XY_TOL"):
            self.assertIn(needle, text)

    def test_the_guard_only_lets_the_three_motion_words_through_with_allow_motion(self):
        ok = ["MOVEABOVE#-210#240#", "MOVEABOVE#0#0#", "LOWER", "HOME", "PING"]
        bad = ["MOVEABOVE#1.5#2#", "MOVEABOVE#1#2#3#", "MOVEABOVE#12345#1#", "MOVEABOVE#1#2", "MOVEABOVE#a#2#", "moveabove#1#2#", "LOWER#",
               "MOVEABOVE#1#2#REF", "STOP", "MOVEL#1#2#3#", "MOVEABOVE#1#2#\nLOWER", "MOVEABOVE#--1#2#"]
        for c in ok:
            self.assertTrue(is_allowed(c, allow_motion=True), c)
        for c in bad:
            self.assertFalse(is_allowed(c, allow_motion=True), c)
        for c in ("MOVEABOVE#1#2#", "LOWER"):                       # without the flag: refused
            self.assertFalse(is_allowed(c), c)
        self.assertFalse(is_allowed("LOWER", allow_motion=True, allow_gripper=True))
        self.assertFalse(is_allowed("LOWER", allow_motion=True, allow_arm=True))

        class Conn:
            sent = b""

            def sendall(self, b):
                self.sent += b
        c = Conn()
        guarded_send(c, "MOVEABOVE#-300#100#", allow_motion=True)
        self.assertEqual(c.sent, b"<MOVEABOVE#-300#100#>\n")
        with self.assertRaises(SafetyViolation):
            guarded_send(c, "MOVEABOVE#-300#100#")
        self.assertEqual(c.sent, b"<MOVEABOVE#-300#100#>\n")

    def test_the_stop_channel_carries_only_stop_and_hb(self):
        class Conn:
            sent = b""

            def sendall(self, b):
                self.sent += b
        c = Conn()
        guarded_stop_send(c, "STOP")
        guarded_stop_send(c, "HB")
        self.assertEqual(c.sent, b"<STOP>\n<HB>\n")
        for w in ("MOVEABOVE#1#2#", "LOWER", "stop", "STOP ", ""):
            with self.assertRaises(SafetyViolation):
                guarded_stop_send(c, w)
        self.assertEqual(c.sent, b"<STOP>\n<HB>\n")


class MoveAbove(unittest.TestCase):
    def test_from_the_capture_pose_across_at_the_current_height_then_down_with_the_reference_orientation(self):
        r = run("MOVEABOVE#-300#100#")
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100"])
        t = r.targets()
        self.assertEqual(len(t), 2)
        self.assertEqual([round(v, 5) for v in t[0][:3]], [-0.3, 0.1, CAPTURE_TCP[2]])      # across first, at the height it has
        self.assertEqual([round(v, 5) for v in t[1][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])   # then straight down to TABLE_Z + 100 mm
        for m in r.moves:
            self.assertEqual(list(m[2][3:]), REF)                                          # always the reference orientation
            self.assertEqual((m[3], m[4]), (0.2, 0.05))                                    # a = 0.2, v = 0.05
        self.assertIn("cmd: MOVEABOVE#-300#100#", r.texts)

    def test_nothing_outside_the_box_is_ever_commanded(self):
        for x, y in ((-523, 100), (-173, 100), (-300, -82), (-300, 271), (0, 0), (-9999, 9999), (-100, 100)):
            r = run("MOVEABOVE#%d#%d#" % (x, y))
            self.assertEqual(r.says(), ["ERR MOVEABOVE outside_box"], (x, y))
            self.assertEqual(r.moves, [], (x, y))
        for x, y in ((-522, -81), (-174, 270), (-522, 270), (-174, -81)):                  # the corners (inclusive) are fine
            r = run("MOVEABOVE#%d#%d#" % (x, y))
            self.assertEqual(r.says(), ["OK MOVEABOVE x=%d y=%d" % (x, y)], (x, y))

    def test_bad_arguments_and_unknown_shapes_do_not_move(self):
        for c in ("MOVEABOVE#1.5#2#", "MOVEABOVE##5#", "MOVEABOVE#5#", "MOVEABOVE#5#6#7#", "MOVEABOVE#1#2#x", "MOVEABOVE#12345#1#",
                  "MOVEABOVE#-#1#", "MOVEABOVE#1#2#3", "MOVEABOVE#1#--2#"):
            r = run(c)
            self.assertEqual(r.says(), ["ERR MOVEABOVE bad_arguments (MOVEABOVE#x#y# whole mm)"], c)
            self.assertEqual(r.moves, [], c)
        r = run("MOVEABOVE", "MOVEABOVE 1 2", "moveabove#1#2#")
        self.assertEqual(r.says(), ["ERR unknown_command MOVEABOVE", "ERR unknown_command MOVEABOVE 1 2", "ERR unknown_command moveabove#1#2#"])
        self.assertEqual(r.moves, [])

    def test_refused_when_the_gripper_is_not_activated_or_faulty_or_the_driver_is_gone(self):
        for field, value, expect in (("act", 0, "ERR MOVEABOVE gripper_not_activated"), ("sta", 1, "ERR MOVEABOVE gripper_not_activated"),
                                     ("flt", 5, "ERR MOVEABOVE gripper_fault"), ("driver", False, "ERR MOVEABOVE no_gripper_driver")):
            r = Rig(["MOVEABOVE#-300#100#"])
            setattr(r.gripper, field, value)
            r.run()
            self.assertEqual(r.says(), [expect], field)
            self.assertEqual((r.moves, r.gripper.sets), ([], []), field)                 # and it never touches the fingers

    def test_refused_without_a_stop_channel_or_with_a_silent_one(self):
        r = Rig(["MOVEABOVE#-300#100#", "LOWER", "HOME", "PING"])
        r.stop_channel = False
        r.run()
        self.assertEqual(r.says(), ["ERR MOVEABOVE no_stop_channel", "ERR LOWER no_stop_channel", "ERR HOME no_stop_channel", "OK PING " + OK_VERSION])
        self.assertEqual(r.moves, [])
        r = Rig([lambda robot: time.sleep(0.2), "MOVEABOVE#-300#100#"], heartbeat=False)   # connected, but the PC sends no heartbeat
        r.run()
        self.assertEqual(r.says(), ["ERR MOVEABOVE stop_channel_silent"])
        self.assertEqual(r.moves, [])

    def test_a_different_active_tcp_refuses_every_motion(self):
        # TABLE_Z is the height of THIS tool tip; with the 174 mm TCP the real fingertip would be 26 mm lower than the limits think
        for off in ([0.0, 0.0, 0.174], [0.025, 0.0, 0.199], [0.03, 0.0, 0.2]):
            r = Rig(["MOVEABOVE#-300#100#", "LOWER", "HOME"])
            r.offset = off
            r.run()
            self.assertEqual(r.says(), ["ERR MOVEABOVE active_tcp_is_not_the_calibrated_one", "ERR LOWER active_tcp_is_not_the_calibrated_one",
                                        "ERR HOME active_tcp_is_not_the_calibrated_one"], off)         # HOME is exempt from the gripper only
            self.assertEqual(r.moves, [], off)
        r = Rig(["MOVEABOVE#-300#100#"])
        r.offset = [0.0254, 0.0, 0.2004]                                                   # within 0.5 mm: fine
        r.run()
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100"])

    def test_unreachable_targets_and_a_turned_tool_do_not_move(self):
        r = Rig(["MOVEABOVE#-300#100#"])
        r.ik_ok = False
        r.run()
        self.assertEqual((r.says(), r.moves), (["ERR MOVEABOVE unreachable"], []))
        r = run("MOVEABOVE#-300#100#", start_tcp=CAPTURE_TCP[:3] + [CAPTURE_TCP[3] * 1.0, CAPTURE_TCP[4] * 1.0, CAPTURE_TCP[5] + 0.2])
        self.assertEqual((r.says(), r.moves), (["ERR MOVEABOVE orientation_not_ref"], []))     # it never turns the tool by itself

    def test_a_low_arm_rises_first_and_never_sweeps_across_below_the_above_height(self):
        r = run("MOVEABOVE#-300#100#", start_tcp=[-0.25, 0.05, Z_LOW, *REF])
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100"])
        t = r.targets()
        self.assertEqual([round(v, 5) for v in t[0][:3]], [-0.25, 0.05, round(Z_ABOVE, 5)])   # straight up, same x y
        self.assertEqual([round(v, 5) for v in t[1][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])
        self.assertEqual(len(t), 2)

    def test_the_speed_is_capped_at_0_1_whatever_the_constant_says(self):
        r = run("MOVEABOVE#-300#100#", edit=set_const("V_MOVE", "global V_MOVE    = 0.05", "global V_MOVE    = 0.5"))
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100"])
        self.assertEqual({m[4] for m in r.moves}, {0.1})


class Lower(unittest.TestCase):
    def test_lower_only_from_the_above_point_straight_down_to_table_plus_20_mm_at_1_cm_per_second(self):
        r = run("LOWER", "MOVEABOVE#-300#100#", "LOWER", "LOWER")
        self.assertEqual(r.says()[0], "ERR LOWER not_at_an_above_point (MOVEABOVE first)")
        self.assertEqual(r.says()[1], "OK MOVEABOVE x=-300 y=100")
        self.assertTrue(r.says()[2].startswith("OK LOWER z=0.00586"), r.says())
        self.assertEqual(r.says()[3], "ERR LOWER not_at_an_above_point (MOVEABOVE first)")       # never lower in this version
        last = r.targets()[-1]
        self.assertEqual([round(v, 5) for v in last[:3]], [-0.3, 0.1, round(Z_LOW, 5)])
        self.assertEqual(list(last[3:]), REF)
        low = [m for m in r.moves if m[2][2] < Z_ABOVE - 1e-6]
        self.assertEqual(len(low), 1)
        self.assertEqual((low[0][3], low[0][4]), (0.05, 0.01))                                 # a = 0.05, v = 0.01
        self.assertTrue(all(m[2][2] >= Z_LOW - 1e-9 for m in r.moves))                          # nothing below TABLE_Z + 20 mm, ever

    def test_lower_is_refused_if_the_arm_is_not_at_the_above_height_or_the_gripper_is_off(self):
        r = Rig(["MOVEABOVE#-300#100#", lambda robot: robot.tcp.__setitem__(2, 0.2), "LOWER"])
        r.run()
        self.assertEqual(r.says()[1], "ERR LOWER not_at_the_above_height")
        r = Rig(["MOVEABOVE#-300#100#", lambda robot: setattr(robot.gripper, "act", 0), "LOWER"])
        r.run()
        self.assertEqual(r.says()[1], "ERR LOWER gripper_not_activated")
        self.assertEqual(len(r.moves), 2)

    def test_a_new_moveabove_after_lower_rises_first(self):
        r = run("MOVEABOVE#-300#100#", "LOWER", "MOVEABOVE#-250#150#")
        self.assertEqual(r.says()[2], "OK MOVEABOVE x=-250 y=150")
        after = r.targets()[3:]
        self.assertEqual([round(v, 5) for v in after[0][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])   # straight up first
        self.assertEqual([round(v, 5) for v in after[1][:3]], [-0.25, 0.15, round(Z_ABOVE, 5)])


class Home(unittest.TestCase):
    def test_home_from_the_above_point_goes_to_the_capture_joints(self):
        r = run("MOVEABOVE#-300#100#", "HOME")
        self.assertEqual(r.says()[-1], "OK HOME")
        q = r.joint_moves[-1]
        for a, b in zip(q, CAP_Q):
            self.assertAlmostEqual(a, b, places=5)
        self.assertEqual(len([m for m in r.moves if m[0] == "movel"]), 2)                       # no extra rise: it is not lower
        self.assertEqual(r.moves[-1][0], "movej")

    def test_home_from_lowered_goes_up_first_then_the_joint_move(self):
        r = run("MOVEABOVE#-300#100#", "LOWER", "HOME")
        self.assertEqual(r.says()[-1], "OK HOME")
        kinds = [m[0] for m in r.moves]
        self.assertEqual(kinds, ["movel", "movel", "movel", "movel", "movej"])
        up = r.moves[3]
        self.assertEqual([round(v, 5) for v in up[2][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])
        self.assertEqual(r.says().count("OK HOME"), 1)

    def test_wrist_3_takes_the_turn_closest_to_where_it_is_no_full_turns(self):
        for bias, want in ((0.0, CAP_Q[5]), (2 * math.pi, CAP_Q[5] + 2 * math.pi), (-2 * math.pi, CAP_Q[5] - 2 * math.pi), (0.4, CAP_Q[5])):
            r = Rig(["HOME"])
            r.joint_bias[5] += bias
            r.run()
            self.assertEqual(r.says()[-1].split()[0:2], ["OK", "HOME"], bias)
            self.assertAlmostEqual(r.joint_moves[-1][5], want, places=5, msg=bias)
            self.assertLess(abs(r.joint_moves[-1][5] - (CAP_Q[5] + bias)), math.pi + 1e-6, bias)

    def test_home_refuses_a_joint_path_that_dips_toward_the_table(self):
        class LowRig(Rig):
            def get_inverse_kin(self, pose, qnear=None):
                return [0.0, 0.0, 0.0, 0, 0, 0]          # after the rise the arm would be "at the table": the joint path samples low
        r = LowRig(["HOME"], start_tcp=[-0.25, 0.05, Z_LOW, *REF])
        r.run()
        self.assertEqual(r.says(), ["ERR HOME joint_path_too_low"])
        self.assertEqual(r.moves, [])

    def test_home_does_not_need_the_gripper_but_keeps_every_other_check(self):
        for field, value in (("act", 0), ("sta", 1), ("flt", 5), ("driver", False)):
            r = Rig(["MOVEABOVE#-300#100#", "HOME"])
            r.run()
            self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100", "OK HOME"])
            r = Rig(["HOME"], start_tcp=[-0.25, 0.05, Z_ABOVE, *REF])
            setattr(r.gripper, field, value)
            r.run()
            self.assertEqual(r.says(), ["OK HOME"], field)                              # the fingers are not needed to get out
            self.assertEqual(r.gripper.sets, [], field)                                # ... and are never touched
            r = Rig(["MOVEABOVE#-300#100#", "LOWER"])
            setattr(r.gripper, field, value)
            r.run()
            self.assertTrue(r.says()[0].startswith("ERR MOVEABOVE"), field)            # MOVEABOVE / LOWER still need them
            self.assertEqual(r.moves, [], field)
        r = Rig(["HOME"])
        r.stop_channel = False
        r.run()
        self.assertEqual(r.says(), ["ERR HOME no_stop_channel"])                       # the other checks are unchanged
        r = Rig([lambda robot: time.sleep(0.2), "HOME"], heartbeat=False)             # no heartbeat for a moment
        r.run()
        self.assertEqual(r.says(), ["ERR HOME stop_channel_silent"])
        r = Rig(["HOME"])
        r.offset = [0.0, 0.0, 0.174]
        r.run()
        self.assertEqual(r.says(), ["ERR HOME active_tcp_is_not_the_calibrated_one"])
        self.assertEqual(r.moves, [])


class Stop(unittest.TestCase):
    def inject_stop(self, delay=0.06):
        def stop(robot):
            time.sleep(delay)
            robot.stop_in.put("STOP")
            time.sleep(0.3)                                                               # the move is over before the next command is read
        return stop

    def test_stop_during_a_move_stops_the_arm_kills_the_thread_and_answers_stopped(self):
        r = Rig(["MOVEABOVE#-300#100#", None, "PING", "LOWER"], step_s=0.03)
        r.commands[1] = self.inject_stop()
        r.run()
        self.assertEqual(r.stop_out, ["STOPPED"])
        self.assertEqual(r.says(), ["ERR MOVEABOVE stopped", "OK PING " + OK_VERSION, "ERR LOWER not_at_an_above_point (MOVEABOVE first)"])
        self.assertGreaterEqual(len(r.stopls), 2)                                           # stopl, kill_thread, stopl
        self.assertEqual(len(r.killed_threads), 1)
        self.assertLessEqual(len([m for m in r.moves if m[0] == "movel"]), 1)               # the descent never started
        self.assertGreater(r.tcp[2], Z_ABOVE + 0.05)                                        # it is still up there
        self.assertFalse(math.isclose(r.tcp[0], -0.3, abs_tol=1e-4) and math.isclose(r.tcp[1], 0.1, abs_tol=1e-4))

    def test_stop_during_lower_stops_where_it_is_and_clears_the_above_flag(self):
        r = Rig(["MOVEABOVE#-300#100#", "LOWER", None, "LOWER"], step_s=0.0)
        slow = {"on": False}
        orig = r.movel

        def movel(pose, a, v):
            if pose[2] < Z_ABOVE - 1e-6:
                r.step_s = 0.04
            orig(pose, a, v)
        r.movel = movel
        r.g_movel = movel
        r.commands[2] = self.inject_stop(0.08)
        r.run()
        self.assertIn("ERR LOWER stopped", r.says())
        self.assertEqual(r.stop_out, ["STOPPED"])
        self.assertGreater(r.tcp[2], Z_LOW + 0.001)                                          # stopped on the way down
        self.assertEqual(r.says()[-1], "ERR LOWER not_at_an_above_point (MOVEABOVE first)")

    def test_stop_with_nothing_moving_is_answered_and_harmless(self):
        r = Rig(["PING", lambda robot: robot.stop_in.put("STOP"), lambda robot: time.sleep(0.05), "PING"])
        r.run()
        self.assertEqual(r.stop_out, ["STOPPED"])
        self.assertEqual(r.says(), ["OK PING " + OK_VERSION, "OK PING " + OK_VERSION])
        self.assertEqual(r.moves, [])

    def test_a_silent_stop_channel_stops_the_move(self):
        r = Rig(["MOVEABOVE#-300#100#"], step_s=0.05)
        r.commands.insert(1, lambda robot: (time.sleep(0.05), robot.silence()))
        r.run()
        self.assertEqual(r.says(), ["ERR MOVEABOVE stopped"])
        self.assertEqual(r.stop_out, [])                                                    # nobody to answer: only the arm stops
        self.assertIn("STOP: stop channel lost", r.texts)
        self.assertGreater(r.tcp[2], Z_ABOVE + 0.05)

    def test_other_commands_during_a_move_are_answered_busy_and_ping_still_works(self):
        r = Rig(["MOVEABOVE#-300#100#", "GRIP", "PING", "HOME"], step_s=0.02)
        r.run()
        self.assertEqual(r.says(), ["ERR GRIP busy", "OK PING " + OK_VERSION, "ERR HOME busy", "OK MOVEABOVE x=-300 y=100"])
        self.assertEqual(r.gripper.sets, [])                                                # a busy GRIP never reached the fingers
        self.assertEqual(len(r.moves), 2)


class NotUrscript(unittest.TestCase):
    """21 Dec 2026: Play failed with "Compile error: name 'kill_thread' is not defined" because the fake robot handed the script a
    kill_thread() that does not exist in URScript (threads are `thrd = run f()`, `kill thrd`). The checker and the fake now refuse such names."""

    def setup_edit(self, old, new):
        def edit(file, text):
            if file == "setup":
                assert old in text, old
                text = text.replace(old, new)
            return text
        return edit

    def test_the_fake_refuses_a_name_that_is_not_a_urscript_builtin(self):
        for old, new, name in (("sp_hd = run stop_thread()", "sp_hd = start_thread(stop_thread)", "start_thread"),
                               ("    kill mv_hd", "    kill_thread(mv_hd)", "kill_thread"),
                               ("stopl(A_STOP)                                      # then", "abs(A_STOP)                                      # then", "abs")):
            with self.assertRaises(AssertionError) as cm:
                Rig(["PING"], edit=self.setup_edit(old, new))
            self.assertIn(name, str(cm.exception))
            self.assertIn("not URScript", str(cm.exception))

    def test_the_static_check_flags_them_with_what_to_write_instead(self):
        text = "def f():\n  h = start_thread(g)\n  kill_thread(h)\n  join_thread(h)\nend\n"
        probs = check_text("x.script", text)
        self.assertEqual(len([p for p in probs if "unknown function" in p]), 3, probs)
        self.assertTrue(any("kill thrd" in p for p in probs), probs)
        self.assertTrue(any("run myThread()" in p for p in probs), probs)
        good = "thread t():\n  sync()\nend\n\ndef f():\n  h = run t()\n  kill h\n  join h\nend\n"
        self.assertEqual(check_text("x.script", good), [])
        self.assertTrue(check_text("x.script", "def f():\n  h = run nothing()\nend\n"))          # run needs a thread defined in the program
        self.assertTrue(check_text("x.script", "def f():\n  kill 5\nend\n"))
        self.assertTrue(check_text("x.script", "def f():\n  x = min(1, 2)\nend\n"))              # Python's min() is not URScript

    def test_v9_starts_and_stops_threads_the_urscript_way(self):
        with open(os.path.join(V9, "setup.script"), encoding="utf-8") as fh:
            text = fh.read()
        for word in ("start_thread", "kill_thread", "join_thread"):
            self.assertNotIn(word, text)
        self.assertIn("sp_hd = run stop_thread()", text)
        self.assertIn("mv_hd = run motion_thread()", text)
        self.assertIn("kill mv_hd", text)

    def test_every_builtin_the_scripts_call_is_in_the_5_22_manual_list(self):
        from urscript_builtins import BUILTINS
        import re
        used = set()
        for version in ("v3", "v4", "v7", "v8", "v9"):
            for name in ("setup", "wait_cmd", "collect", "report"):
                with open(os.path.join(REPO, "robot", "versions", version, name + ".script"), encoding="utf-8") as fh:
                    for line in fh:
                        code = re.sub(r'"[^"]*"', '""', line.split("#")[0] if line.lstrip().startswith("#") else re.sub(r"#.*$", "", re.sub(r'"[^"]*"', '""', line)))
                        used |= set(re.findall(r"\b([A-Za-z_]\w*)\s*\(", code))
        ours = {"say", "check_pose", "guide_check", "clean", "reachable", "line_ok", "at_camera_pose", "near_camera", "gripper_move",
                "taught_q", "pick_reachable", "pick_line_ok", "pick_check", "pick_up", "pick_sequence", "pick_test", "gripper_do", "rq_read",
                "arm_halt", "arm_run", "gripper_ready", "tcp_ok", "arm_pre", "mv_limit", "mv_line", "ref_dev", "dig", "parse_xy", "near_turn",
                "do_moveabove", "do_lower", "do_home", "stop_thread", "motion_thread"}
        kw = {"if", "elif", "while", "p", "and", "or", "not"}
        self.assertEqual(sorted(used - BUILTINS - ours - kw), [])
        for real in ("stopl", "get_tcp_offset", "get_inverse_kin", "get_forward_kin", "get_inverse_kin_has_solution", "textmsg", "sync", "socket_read_string"):
            self.assertIn(real, BUILTINS)
        for fake in ("kill_thread", "start_thread", "join_thread"):
            self.assertNotIn(fake, BUILTINS)


class StillWorks(unittest.TestCase):
    def test_v7_commands_still_work_in_v9(self):
        r = run("PING", "RELEASE", "GRIP", "NOPE")
        self.assertEqual(r.says(), ["OK PING " + OK_VERSION, "OK RELEASE pos=3 object=no", "OK GRIP pos=228 object=no", "ERR unknown_command NOPE"])
        self.assertIn("cmd: GRIP", r.texts)

    def test_the_program_starts_without_a_stop_channel_but_refuses_every_motion(self):
        r = Rig(["PING", "MOVEABOVE#-300#100#"])
        r.stop_channel = False
        r.run()
        self.assertEqual(r.says()[0], "OK PING " + OK_VERSION)
        self.assertTrue(any("NO stop channel" in t for t in r.texts))


if __name__ == "__main__":
    unittest.main()
