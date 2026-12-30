"""Robot script v9 (MOVEABOVE / LOWER / HOME / STOP) run on the fake robot: the limits are checked against the real script text.
The fake is not a URScript compiler (PolyScope is the judge of syntax); thread, stopl and kill_thread semantics on the REAL robot
are an assumption that the deploy checklist tests at low speed."""
import json
import math
import os
import re
import sys
import threading
import time
import unittest

from .urscript_fake import Later, REPO, P, ScriptRobot, joints_of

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
if os.path.basename(os.environ.get("STOP_TEST_VERSION", "")) in ("v13", "v14", "v15"):                # test_stop_v10 on v13: the fake arm stands at the new HOME, turned as its REF
    from robot.tools.make_home import HOME_TURN_DEG, turn_pose, turned_rotvec
    REF, CAPTURE_TCP = turned_rotvec(REF), turn_pose(CAPTURE_TCP)
    CAP_Q = [CAP_Q[0] + math.radians(HOME_TURN_DEG)] + CAP_Q[1:]
OK_VERSION = "v4-monitor-robotiq-move-pick-put-rot-dz1-view-safestop3-tray2-open1-short1"      # these tests run the newest script (v12)


class Rig(ScriptRobot):
    """A v9 robot at the capture pose, with a heartbeat from a pretend PC (stop it with .silence())."""

    def __init__(self, commands, step_s=0.0, edit=None, heartbeat=True, start_tcp=CAPTURE_TCP, version="v12", back=False, **kw):
        def turn(file, text):                                     # these tests stand at the calibration's own joints (+285 deg): W3_BACK off
            if file == "setup" and not back:
                text = text.replace("global W3_BACK    = True", "global W3_BACK    = False")
            return edit(file, text) if edit else text
        super().__init__(version=version, commands=commands, step_s=step_s, edit=turn, **kw)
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
        """the robot's OK / ERR lines, without the diagnostics tail (hb_max, HOME's final joints and error: tested on their own)"""
        return [re.sub(r" (hb_max=\d+|w3=[-\d.,]+|q=[-\d.,e]+|err_deg=[-\d.e+]+)", "", s) for s in self.sent if s.startswith(("OK", "ERR", "MISS"))]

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
        he = os.path.join(REPO, "data", "calib", "backup_old_home", "hand_eye.json")
        if os.path.exists(he):                                      # data/ is git-ignored: only on the lab PC
            self.assertEqual(MC.main(["--check", "--hand-eye", he, "--capture", os.path.join(os.path.dirname(he), "capture_pose.json")]), 0)

    def test_cap_q_comes_from_capture_pose_json_and_another_pose_is_refused(self):
        deg = [-72.58, -92.6698, 41.5997, -37.2603, -87.0098, 285.4199]
        pts = [{"robot_mm": [-210.0 - 10 * i, 100.0 + 5 * i, -14.0]} for i in range(6)]
        doc = {"saved": "t", "table_z_mm": -14.14, "reference_orientation": {"rotvec": REF}, "tcp_offset_mm": [25.0, 0.0, 200.0], "points": pts,
               "capture_pose": {"joints_deg": deg, "joints_rad": [round(math.radians(v), 6) for v in deg]}}
        c = MC.constants(doc, capture={"joints_deg": deg})
        for q, d in zip(c["capture_q_rad"], deg):
            self.assertAlmostEqual(math.degrees(q), d, places=5)                    # wrist 3 = 285.42, not -74.58
        self.assertGreater(c["capture_q_rad"][5], 4.9)
        with self.assertRaisesRegex(MC.ConstantsError, "another capture pose"):
            MC.constants(doc, capture={"joints_deg": deg[:3] + [deg[3] + 0.5] + deg[4:]})
        with self.assertRaises(MC.ConstantsError):
            MC.constants(doc, capture={})
        real = os.path.join(REPO, "data", "calib", "backup_old_home", "capture_pose.json")
        if os.path.exists(real):                                                      # the lab PC: the script holds exactly the file's joints
            with open(os.path.join(V9, "setup.script"), encoding="utf-8") as fh:
                q = [float(v) for v in re.search(r"CAP_Q\s*=\s*\[([^\]]*)\]", fh.read()).group(1).split(",")]
            with open(real, encoding="utf-8") as fh:
                for a, b in zip(q, json.load(fh)["joints_deg"]):
                    self.assertAlmostEqual(math.degrees(a), b, delta=0.001)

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
        for needle in ("global V_MOVE    = 0.10", "global A_MOVE    = 0.3", "global V_CAP     = 0.15", "global V_SLOW    = 0.02",
                       "global DZ_SLOW   = 0.030", "global JV_HOME   = 0.3", "global DZ_PICK_MIN = 0.001", "global DZ_PICK_MAX = 0.060",
                       "global DZ_LIFT   = 0.050", "global F_LIMIT   = 15.0", "global RQ_MISS_POS = 225",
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
    def test_from_the_capture_pose_first_straight_down_then_across_with_the_reference_orientation(self):
        r = run("MOVEABOVE#-300#100#")
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100 z=85.86"])
        t = r.targets()
        self.assertEqual(len(t), 3)
        self.assertEqual([round(v, 5) for v in t[0][:3]], [CAPTURE_TCP[0], CAPTURE_TCP[1], round(Z_ABOVE + 0.030, 5)])   # straight down where it stands ...
        self.assertEqual([round(v, 5) for v in t[1][:3]], [CAPTURE_TCP[0], CAPTURE_TCP[1], round(Z_ABOVE, 5)])           # ... the last 30 mm slow ...
        self.assertEqual([round(v, 5) for v in t[2][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])                              # ... then across at TABLE_Z + 100 mm
        for m in r.moves:
            self.assertEqual(list(m[2][3:]), REF)                                          # always the reference orientation
        self.assertEqual([(m[3], m[4]) for m in r.moves], [(0.3, 0.1), (0.1, 0.02), (0.3, 0.1)])   # travel 0.10 / a 0.3, slow 0.02
        self.assertIn("cmd: MOVEABOVE#-300#100#", r.texts)
        self.assertTrue(all(m[2][2] >= Z_ABOVE - 1e-9 for m in r.moves))                   # never lower than the above height

    def test_nothing_outside_the_box_is_ever_commanded(self):
        for x, y in ((-523, 100), (-173, 100), (-300, -82), (-300, 271), (0, 0), (-9999, 9999), (-100, 100)):
            r = run("MOVEABOVE#%d#%d#" % (x, y))
            self.assertEqual(r.says(), ["ERR MOVEABOVE outside_box"], (x, y))
            self.assertEqual(r.moves, [], (x, y))
        for x, y in ((-522, -81), (-174, 270), (-522, 270), (-174, -81)):                  # the corners (inclusive) are fine
            r = run("MOVEABOVE#%d#%d#" % (x, y))
            self.assertEqual(r.says(), ["OK MOVEABOVE x=%d y=%d z=85.86" % (x, y)], (x, y))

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
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100 z=85.86"])

    def test_unreachable_targets_and_a_turned_tool_do_not_move(self):
        r = Rig(["MOVEABOVE#-300#100#"])
        r.ik_ok = False
        r.run()
        self.assertEqual(r.moves, [])
        self.assertTrue(r.says()[0].startswith("ERR MOVEABOVE unreachable (tried z=65.86 ... 85.86 mm) leg=1 sample=0"), r.says())
        r = run("MOVEABOVE#-300#100#", start_tcp=CAPTURE_TCP[:3] + [CAPTURE_TCP[3] * 1.0, CAPTURE_TCP[4] * 1.0, CAPTURE_TCP[5] + 0.2])
        self.assertEqual((r.says(), r.moves), (["ERR MOVEABOVE orientation_not_ref"], []))     # it never turns the tool by itself

    def test_a_low_arm_rises_first_and_never_sweeps_across_below_the_above_height(self):
        r = run("MOVEABOVE#-300#100#", start_tcp=[-0.25, 0.05, Z_LOW, *REF])
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100 z=85.86"])
        t = r.targets()
        self.assertEqual([round(v, 5) for v in t[0][:3]], [-0.25, 0.05, round(Z_ABOVE, 5)])   # straight up, same x y
        self.assertEqual([round(v, 5) for v in t[1][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])
        self.assertEqual(len(t), 2)

    def test_the_speed_is_capped_at_0_15_whatever_the_constant_says(self):
        r = run("MOVEABOVE#-300#100#", edit=set_const("V_MOVE", "global V_MOVE    = 0.10", "global V_MOVE    = 0.5"))
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100 z=85.86"])
        self.assertEqual({m[4] for m in r.moves}, {0.15, 0.02})


class Reach(unittest.TestCase):
    """21 Dec 2026, lab: MOVEABOVE#-345#245# answered "ERR MOVEABOVE unreachable". Offline UR3e kinematics: the above-point is reachable (36 solutions) but
    a sideways move at the capture height (z 266 mm) is not (no solution from about halfway), so the arm now goes straight down first and across at the
    above height; if even that is out of reach it tries 5 mm lower, down to TABLE_Z + 80 mm and never lower, and says which height it used."""

    FAR = (-0.345, 0.245)

    @staticmethod
    def high_is_far(q, tol=None):                       # a stand-in for the real limit: far away AND high = out of reach
        return not (q[2] > 0.15 and math.hypot(q[0], q[1]) > 0.40)

    def test_the_reply_names_the_height_and_the_robots_view_of_the_stop_channel(self):
        r = Rig(["MOVEABOVE#-300#100#"])
        r.run()
        self.assertRegex(r.sent[-1], r"^OK MOVEABOVE x=-300 y=100 z=85\.86 hb_max=\d+$")
        step = [s for s in r.sent if s.startswith("STEP Arm -> above target")][0]
        self.assertRegex(step, r"z=85\.86 ch=1 hb_age=\d+$")

    def test_a_target_that_is_only_reachable_when_going_down_first_is_reached(self):
        r = Rig(["MOVEABOVE#-345#245#"])
        r.ik_ok = self.high_is_far
        r.run()
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-345 y=245 z=85.86"])
        t = r.targets()
        self.assertEqual([round(v, 5) for v in t[1][:3]], [CAPTURE_TCP[0], CAPTURE_TCP[1], round(Z_ABOVE, 5)])
        self.assertEqual([round(v, 5) for v in t[2][:3]], [-0.345, 0.245, round(Z_ABOVE, 5)])
        r = Rig(["MOVEABOVE#-345#245#"])                                           # and the OLD order (across at capture height) would not have worked
        r.ik_ok = self.high_is_far
        self.assertFalse(self.high_is_far([-0.345, 0.245, CAPTURE_TCP[2]]))

    def test_unreachable_at_100_mm_steps_down_5_mm_at_a_time_and_uses_the_highest_height_that_works(self):
        asked = []

        def ok(q, tol=None):
            asked.append(q[2])
            return not (q[2] > TABLE_Z + 0.0905 and math.hypot(q[0], q[1]) > 0.30 and q[2] < 0.2)     # far target: only up to +90 mm
        mark = []
        r = Rig(["MOVEABOVE#-345#245#", lambda robot: mark.append(len(asked)), "LOWER"])
        r.ik_ok = ok
        r.run()
        self.assertEqual(r.says()[0], "OK MOVEABOVE x=-345 y=245 z=75.86")                  # TABLE_Z + 90 mm
        self.assertEqual([round(v, 5) for v in r.targets()[2][:3]], [-0.345, 0.245, round(TABLE_Z + 0.090, 5)])
        self.assertTrue(r.says()[1].startswith("OK LOWER"), r.says())                      # LOWER starts from the height that was used
        self.assertTrue(all(z >= TABLE_Z + 0.080 - 1e-9 for z in asked[:mark[0]]))         # MOVEABOVE never even asks about a height below +80 mm

    def test_out_of_reach_at_every_height_says_where_and_nothing_moves(self):
        def ok(q, tol=None):
            return math.hypot(q[0], q[1]) < 0.30 or q[2] > 0.2
        r = Rig(["MOVEABOVE#-345#245#"])
        r.ik_ok = ok
        r.run()
        self.assertEqual(r.moves, [])
        msg = r.says()[0]
        self.assertRegex(msg, r"^ERR MOVEABOVE unreachable \(tried z=65\.86 \.\.\. 85\.86 mm\) leg=2 sample=\d+ x=-?[\d.]+ y=[\d.]+ z=[\d.]+ loose_ik=0$")
        r = Rig(["MOVEABOVE#-345#245#"])                                                    # a loose tolerance would have found a solution
        r.ik_ok = lambda q, tol=None: tol is not None
        r.run()
        self.assertTrue(r.says()[0].endswith("loose_ik=1"), r.says())
        self.assertEqual(r.moves, [])

    def test_home_rises_as_high_as_it_can_when_100_mm_is_out_of_reach_and_never_traps_the_arm(self):
        class FlatRig(Rig):                              # joints = 3 * x y z + the capture wrist: a simple, consistent fake arm for this one test
            q = None

            def get_forward_kin(self, q, tcp=None):
                return P([q[0] / 3, q[1] / 3, q[2] / 3, *REF])

            def get_inverse_kin(self, pose, qnear=None):
                return [pose[0] * 3, pose[1] * 3, pose[2] * 3, *CAP_Q[3:]]

            def movej(self, q, a, v):
                self.q = list(q)
                super().movej(q, a, v)

            def joints(self):
                if self.q is not None and all(abs(a - b) < 1e-9 for a, b in zip(self.tcp[:3], self.get_forward_kin(self.q)[:3])):
                    return list(self.q)
                return [self.tcp[0] * 3, self.tcp[1] * 3, self.tcp[2] * 3, *CAP_Q[3:]]
        r = FlatRig(["HOME"], start_tcp=[-0.345, 0.245, Z_LOW, *REF])
        r.ik_ok = lambda q, tol=None: q[2] <= TABLE_Z + 0.0705 or math.hypot(q[0], q[1]) < 0.3
        r.run()
        self.assertEqual(r.says(), ["OK HOME"])
        self.assertEqual([round(v, 5) for v in r.targets()[0][:3]], [-0.345, 0.245, round(TABLE_Z + 0.070, 5)])
        self.assertTrue(any("rise_to_z=55.86" in s for s in r.sent), r.sent)


class Lower(unittest.TestCase):
    def test_lower_only_from_the_above_point_straight_down_to_table_plus_20_mm_the_last_30_mm_slow(self):
        r = run("LOWER", "MOVEABOVE#-300#100#", "LOWER", "LOWER")
        self.assertEqual(r.says()[0], "ERR LOWER not_at_an_above_point (MOVEABOVE first)")
        self.assertEqual(r.says()[1], "OK MOVEABOVE x=-300 y=100 z=85.86")
        self.assertTrue(r.says()[2].startswith("OK LOWER z=0.00586"), r.says())
        self.assertEqual(r.says()[3], "ERR LOWER not_at_an_above_point (MOVEABOVE first)")       # never lower from there
        low = r.moves[3:]                                                                       # after the three MOVEABOVE legs
        self.assertEqual([[round(v, 5) for v in m[2][:3]] for m in low], [[-0.3, 0.1, round(Z_LOW + 0.030, 5)], [-0.3, 0.1, round(Z_LOW, 5)]])
        self.assertEqual([(m[3], m[4]) for m in low], [(0.3, 0.1), (0.1, 0.02)])
        self.assertTrue(all(list(m[2][3:]) == REF for m in low))
        self.assertTrue(all(m[2][2] >= Z_LOW - 1e-9 for m in r.moves))                          # nothing below TABLE_Z + 20 mm
        self.assertEqual(r.zeros, 1)                                                            # the force guard was zeroed for this descent

    def test_lower_is_refused_if_the_arm_is_not_at_the_above_height_or_the_gripper_is_off(self):
        r = Rig(["MOVEABOVE#-300#100#", lambda robot: robot.tcp.__setitem__(2, 0.2), "LOWER"])
        r.run()
        self.assertEqual(r.says()[1], "ERR LOWER not_at_the_above_height")
        r = Rig(["MOVEABOVE#-300#100#", lambda robot: setattr(robot.gripper, "act", 0), "LOWER"])
        r.run()
        self.assertEqual(r.says()[1], "ERR LOWER gripper_not_activated")
        self.assertEqual(len(r.moves), 3)

    def test_a_new_moveabove_after_lower_rises_first(self):
        r = run("MOVEABOVE#-300#100#", "LOWER", "MOVEABOVE#-250#150#")
        self.assertEqual(r.says()[2], "OK MOVEABOVE x=-250 y=150 z=85.86")
        after = r.targets()[5:]
        self.assertEqual([round(v, 5) for v in after[0][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])   # straight up first
        self.assertEqual([round(v, 5) for v in after[1][:3]], [-0.25, 0.15, round(Z_ABOVE, 5)])


class Home(unittest.TestCase):
    def test_home_from_the_above_point_goes_to_the_capture_joints(self):
        r = run("MOVEABOVE#-300#100#", "HOME")
        self.assertEqual(r.says()[-1], "OK HOME")
        q = r.joint_moves[-1]
        for a, b in zip(q, CAP_Q):
            self.assertAlmostEqual(a, b, places=5)
        self.assertEqual(len([m for m in r.moves if m[0] == "movel"]), 3)                       # no extra rise: it is not lower
        self.assertEqual(r.moves[-1][0], "movej")

    def test_home_from_lowered_goes_up_first_then_the_joint_move(self):
        r = run("MOVEABOVE#-300#100#", "LOWER", "HOME")
        self.assertEqual(r.says()[-1], "OK HOME")
        kinds = [m[0] for m in r.moves]
        self.assertEqual(kinds, ["movel"] * 6 + ["movej"])
        up = r.moves[5]
        self.assertEqual([round(v, 5) for v in up[2][:3]], [-0.3, 0.1, round(Z_ABOVE, 5)])
        self.assertEqual(r.says().count("OK HOME"), 1)

    def test_wrist_3_always_returns_to_the_capture_turn_the_other_joints_take_the_nearest(self):
        for bias in (0.0, -2 * math.pi, 0.4, -3.2):                 # -3.2: nearer to the capture angle MINUS a turn: still the capture turn
            r = Rig(["HOME"])
            r.joint_bias[5] += bias
            r.run()
            self.assertEqual(r.says()[-1].split()[0:2], ["OK", "HOME"], bias)
            self.assertAlmostEqual(r.joint_moves[-1][5], CAP_Q[5], places=5, msg=bias)
        r = Rig(["HOME"])
        r.joint_bias[0] += 2 * math.pi                              # the base a full turn away: the same pose, taken as it is
        r.run()
        self.assertAlmostEqual(r.joint_moves[-1][0], CAP_Q[0] + 2 * math.pi, places=5)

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
            self.assertEqual(r.says(), ["OK MOVEABOVE x=-300 y=100 z=85.86", "OK HOME"])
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


class ShortRig(Rig):
    """A joint move that ends short on J4, as if cut short: the first `short_moves` movej end `short_deg` away from their target."""
    short_deg, short_moves = 0.69, 1
    movejs = 0

    def movej(self, q, a, v):
        super().movej(q, a, v)
        self.movejs += 1

    def joints(self):
        j = super().joints()
        if 0 < self.movejs <= self.short_moves:
            j[3] += math.radians(self.short_deg)
        return j


class HomeEndsAtTheCaptureJoints(unittest.TestCase):
    """21 Dec 2026: after "OK HOME" the pose gate said "J4 is 0.69 deg off the capture pose" (limit 0.1). HOME accepted 0.57 deg."""

    def line(self, r):
        return [s for s in r.sent if s.startswith(("OK HOME", "ERR HOME"))][-1]

    def test_the_reply_carries_the_final_joints(self):
        r = Rig(["HOME"])
        r.run()
        m = re.match(r"^OK HOME q=([-\d.,]+) err_deg=([-\d.e+]+) hb_max=\d+$", self.line(r))
        self.assertTrue(m, self.line(r))
        for got, cap in zip(m.group(1).split(","), CAP_Q):
            self.assertAlmostEqual(float(got), math.degrees(cap), delta=0.02)
        self.assertLess(float(m.group(2)), 0.02)

    def test_a_move_that_ends_short_is_corrected_before_ok(self):
        r = ShortRig(["HOME"])
        r.run()
        self.assertEqual(r.says(), ["OK HOME"])
        self.assertEqual(r.movejs, 2)                                                 # the same joints, commanded again
        self.assertEqual(r.joint_moves[0], r.joint_moves[1])
        self.assertTrue(any(t.startswith("HOME: correcting, off by deg 0.69") for t in r.texts), r.texts)

    def test_if_it_cannot_get_there_it_says_err_with_where_it_is(self):
        r = ShortRig(["HOME"])
        r.short_moves = 99
        r.run()
        self.assertEqual(r.movejs, 3)                                                 # two corrections, then give up
        self.assertRegex(self.line(r), r"^ERR HOME not_at_capture_pose err_deg=0\.69\d* q=[-\d.,]+ hb_max=\d+$")
        r = ShortRig(["HOME"])
        r.short_moves, r.short_deg = 99, 0.03                                        # 0.03 deg is over the 0.02 limit
        r.run()
        self.assertTrue(self.line(r).startswith("ERR HOME not_at_capture_pose"), self.line(r))
        r = ShortRig(["HOME"])
        r.short_moves, r.short_deg = 99, 0.015                                       # within 0.02: fine, no correction
        r.run()
        self.assertTrue(self.line(r).startswith("OK HOME"), self.line(r))
        self.assertEqual(r.movejs, 1)


class Stop(unittest.TestCase):
    def inject_stop(self, delay=0.06):
        def stop(robot):
            time.sleep(delay)
            robot.stop_in.put("STOP")
            time.sleep(0.3)                                                               # the move is over before the next command is read
        return stop

    def test_stop_during_a_move_stops_the_arm_kills_the_thread_and_answers_stopped(self):
        # STOP comes from the PC, on its own thread: the MAIN program must stay free, it is the one that stops the arm (v10)
        r = Rig(["MOVEABOVE#-300#100#", None, Later("PING"), "LOWER"], step_s=0.03)
        r.commands[1] = lambda robot: threading.Timer(0.06, lambda: robot.stop_in.put("STOP")).start()
        r.run()
        self.assertEqual(r.stop_out, ["STOPPED"])
        self.assertEqual(r.says(), ["ERR MOVEABOVE stopped", "OK PING " + OK_VERSION, "ERR LOWER not_at_an_above_point (MOVEABOVE first)"])
        self.assertEqual((len(r.stopls), r.runtime_error), (1, ""))                          # kill_thread, THEN one stopl
        self.assertEqual(len(r.killed_threads), 1)
        self.assertEqual(r.threads[r.killed_threads[0]]._target_name, "motion_thread")     # the MOTION thread, not the stop thread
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
        self.assertEqual(r.says(), ["ERR GRIP busy", "OK PING " + OK_VERSION, "ERR HOME busy", "OK MOVEABOVE x=-300 y=100 z=85.86"])
        self.assertEqual(r.gripper.sets, [])                                                # a busy GRIP never reached the fingers
        self.assertEqual(len(r.moves), 3)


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
                               ("    stopl(A_STOP)", "    abs(A_STOP)", "abs")):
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
                "arm_halt", "arm_run", "gripper_ready", "tcp_ok", "plan_above", "why_unreachable", "arm_pre", "mv_limit", "mv_line", "ref_dev", "dig", "parse_xy", "near_turn",
                "do_moveabove", "do_lower", "do_home", "stop_thread", "motion_thread", "force_thread", "gripper_run", "gripper_holding",
                "cmd_begin", "parse_nums", "with_z", "add_leg", "add_down", "find_above", "rep_tail", "descend", "pick_run", "do_pick", "do_place_at", "home_error", "joints_text",
                "orient_dev", "at_turn", "mv_follow", "follow_path", "follow_back", "add_back", "turn_count", "add_turns"}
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
