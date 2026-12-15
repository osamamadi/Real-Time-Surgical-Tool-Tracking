"""Robot scripts v8 (PICKTEST, GRIP / RELEASE / NUDGE), robot_guard and gripper_test.py, on the fake robot."""
import contextlib
import io
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import threading
import unittest

from .urscript_fake import (ACTIVE_TCP, CAMERA, DOWN, REPO, P, ScriptRobot, _apply, _matrix, joints_of,
                            pose_trans, strip_comment)

sys.path.insert(0, os.path.join(REPO, "tray_brain"))
sys.path.insert(0, os.path.join(REPO, "robot"))
import gripper_test                                              # noqa: E402
from ports import listen                                         # noqa: E402
from urscript_check import check_files                           # noqa: E402
from robot_guard import SafetyViolation, guarded_send, is_allowed    # noqa: E402


def run(*commands, **kw):
    return ScriptRobot(commands=commands, **kw).run()


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def shift(dz=0.0, dx=0.0, rz=0.0):
    def move(robot):
        robot.tcp[0] += dx
        robot.tcp[2] += dz
        robot.tcp[3] += rz
    return move


class Gripper(unittest.TestCase):
    OPEN = "SET POS 0 SPE 128 FOR 0 GTO 1"
    CLOSE = "SET POS 255 SPE 128 FOR 0 GTO 1"

    def test_release_and_grip_with_the_lowest_force_and_the_arm_does_not_move(self):
        r = run("RELEASE", "GRIP")
        self.assertEqual(r.gripper.sets, [self.OPEN, self.CLOSE])
        self.assertEqual(r.replies(), ["OK RELEASE pos=3 object=no", "OK GRIP pos=228 object=no"])
        self.assertEqual(r.moves, [])

    def test_an_object_is_reported_and_mm_only_when_the_model_is_set(self):
        r = ScriptRobot(commands=["GRIP", lambda robot: robot.g.__setitem__("GRIP_STROKE_MM", 50), "GRIP"])
        r.gripper.object_at = 153
        r.run()
        self.assertEqual(r.replies(), ["OK GRIP pos=153 object=yes", "OK GRIP pos=153 mm=20 object=yes"])

    def test_not_activated_or_faulty_sends_nothing_to_the_fingers(self):
        for field, value, expect in (("act", 0, "ERR GRIP not_activated"), ("sta", 0, "ERR GRIP not_activated"),
                                     ("sta", 1, "ERR GRIP not_activated"), ("flt", 7, "ERR GRIP fault=7"),
                                     ("driver", False, "ERR GRIP no_gripper_driver")):
            r = ScriptRobot(commands=["GRIP", "PING"])
            setattr(r.gripper, field, value)
            r.run()
            self.assertTrue(r.replies()[0].startswith(expect), (field, r.replies()))
            self.assertEqual(r.replies()[-1], "OK PING v4-monitor-pick")     # the program keeps running
            self.assertEqual((r.gripper.sets, r.moves), ([], []), field)        # above all: never activates

    def test_a_doubtful_command_stops_the_fingers(self):
        for field, value, expect in (("answers", False, "ERR GRIP no_answer_from_driver"),
                                     ("takes", False, "ERR GRIP command_not_taken"),
                                     ("moving", 10 ** 6, "ERR GRIP still_moving")):
            r = ScriptRobot(commands=["GRIP"])
            setattr(r.gripper, field, value)
            r.run()
            self.assertEqual(r.replies(), [expect], field)
            self.assertEqual(r.gripper.sets, [self.CLOSE, "SET GTO 0"], field)

    def test_nothing_in_v8_calls_the_onrobot_gripper_or_activates(self):
        for name in ("setup", "wait_cmd", "collect", "report"):
            with open(os.path.join(REPO, "robot", "versions", "v8", name + ".script"), encoding="utf-8") as f:
                code = "\n".join(strip_comment(line) for line in f)
            for word in ("twofg", "on_tool_xmlrpc", "SET ACT", "rq_activate", "rq_reset", "rq_move"):
                self.assertNotIn(word, code, name)


class Nudge(unittest.TestCase):
    def test_down_up_home_from_the_camera_pose(self):
        r = run("LOCATE", "NUDGE#z#-10#", "NUDGE#z#10#", "HOME")
        self.assertIn("ERR LOCATE no_object look=1", r.replies())    # the camera finding nothing is fine
        self.assertEqual([x for x in r.replies() if "NUDGE" in x or "HOME" in x],
                         ["OK NUDGE cmd=NUDGE#z#-10#", "OK NUDGE cmd=NUDGE#z#10#", "OK HOME"])
        (k1, a1, b1, acc, vel), (_, a2, b2, _, _) = r.arm_moves()
        self.assertEqual((k1, acc, vel), ("movel", 0.2, 0.05))       # HOVER's speeds
        self.assertAlmostEqual(b1[2] - a1[2], -0.010)
        self.assertAlmostEqual(dist(a1, b1), 0.010)
        self.assertAlmostEqual(dist(b2, CAMERA), 0.0)

    def test_every_axis_and_20_mm_is_the_most(self):
        for axis in "xyz":
            for mm in (-20, -1, 1, 20):
                r = run("LOCATE", "NUDGE#%s#%d#" % (axis, mm))
                (move,) = r.arm_moves()
                self.assertAlmostEqual(move[2]["xyz".index(axis)] - move[1]["xyz".index(axis)], mm / 1000.0)
                self.assertAlmostEqual(dist(move[1], move[2]), abs(mm) / 1000.0)

    def test_repeated_nudges_cannot_walk_away(self):
        r = run("LOCATE", "NUDGE#z#-10#", "NUDGE#z#-10#", "NUDGE#z#-1#", "NUDGE#x#5#")
        self.assertEqual(len(r.arm_moves()), 2)
        self.assertEqual(r.replies().count("ERR NUDGE too_far_from_camera_pose"), 2)
        self.assertGreaterEqual(min(m[2][2] for m in r.arm_moves()), CAMERA[2] - 0.0201)

    def test_refused_without_camera_pose_or_away_from_it(self):
        for cmds in (["NUDGE#z#-10#"],
                     ["LOCATE", shift(dz=-0.05), "NUDGE#z#10#"],
                     ["LOCATE", shift(dx=0.03), "NUDGE#x#-20#"],        # the target would be near, the start is not
                     ["LOCATE", shift(rz=0.2), "NUDGE#z#-10#"]):
            r = run(*cmds)
            self.assertEqual(r.arm_moves(), [], cmds)
            self.assertTrue(r.replies()[-1].startswith("ERR NUDGE"), r.replies())

    def test_no_ik_solution_means_no_motion(self):
        r = run("LOCATE", lambda robot: setattr(robot, "ik_ok", False), "NUDGE#z#-10#")
        self.assertEqual(r.arm_moves(), [])
        self.assertEqual(r.replies()[-1], "ERR NUDGE unreachable")

    def test_home_after_a_nudge_goes_straight_back_without_lifting(self):
        low = [0.0, -0.30, 0.15] + DOWN                               # a camera pose below SAFE_UP (200 mm)
        r = run("LOCATE", "NUDGE#z#-10#", "HOME", camera=low)
        self.assertEqual(r.replies()[-1], "OK HOME")
        self.assertLessEqual(max(m[2][2] for m in r.arm_moves()), low[2] + 1e-9)

    def test_no_nudge_above_a_tool(self):
        tool = [0.02, -0.28, 0.01] + DOWN
        r = run("LOCATE", "HOVER#1#L1#", "NUDGE#z#-10#", "HOME", items=[tool])
        self.assertIn("OK HOVER item=1", r.replies())
        self.assertIn("ERR NUDGE arm_not_home (send HOME first)", r.replies())
        self.assertEqual(len([m for m in r.arm_moves() if m[0] == "movel"]), 2)
        self.assertEqual(r.replies()[-1], "OK HOME")


class Exact(unittest.TestCase):
    BAD = ["GRIPX", "XGRIP", "REGRIP", "grip", "GRIP ", "RELEASE#", "RELEASEGRIP", "NUDGE", "NUDGE#z#0#",
           "NUDGE#z#21#", "NUDGE#z#-21#", "NUDGE#z#-10", "NUDGE#z#-10#X", "NUDGE#w#5#", "NUDGE#z#5.5#",
           "NUDGE#z#05#", "NUDGE#z#+5#", "XNUDGE#z#5#", "MOVE", "REMOVE"]

    def test_the_robot_does_nothing_for_anything_else(self):
        for cmd in self.BAD:
            r = run("LOCATE", cmd)
            self.assertEqual((r.arm_moves(), r.gripper.sets), ([], []), cmd)
            self.assertEqual(r.replies()[-1], "ERR unknown_command " + cmd)

    def test_the_guard(self):
        for cmd in ("GRIP", "RELEASE", "HOME", "NUDGE#z#-10#", "NUDGE#x#20#", "NUDGE#y#1#", "PING", "LOCATE", "QUIT"):
            self.assertTrue(is_allowed(cmd, allow_gripper=True), cmd)
        for cmd in self.BAD + ["HOVER#1#L1#", "PLACE#1#", "WATCH", "GRIP\n"]:
            self.assertFalse(is_allowed(cmd, allow_gripper=True), repr(cmd))
        for cmd in ("GRIP", "RELEASE", "NUDGE#z#-10#"):               # no other mode may send them
            for mode in ({}, {"allow_arm": True}, {"allow_watch": True}, {"allow_watch": True, "allow_gripper": True}):
                self.assertFalse(is_allowed(cmd, **mode), (cmd, mode))
            with self.assertRaises(SafetyViolation), contextlib.redirect_stdout(io.StringIO()):
                guarded_send(None, cmd, allow_arm=True)


# ------------------------------------------------------------------ PICKTEST (v8)
GRASP = [0.0, -0.30, 0.03] + DOWN                                    # fingertips, on the table
LENGTH = 0.174                                                       # flange to fingertips


def flange_of(tip):
    d = _apply(_matrix(tip[3:]), [0.0, 0.0, LENGTH])
    return [tip[i] - d[i] for i in range(3)] + list(tip[3:])


def taught(tip=GRASP):
    return {"1": {"q": joints_of(flange_of(tip))}}


def ready(tip=GRASP, confirmed=True):
    """The v8 setup.script with one taught pose (written by the real teach code) and the TCP measured."""
    def edit(name, text):
        if name != "setup":
            return text
        text = text.replace("\r\n", "\n")
        if confirmed:
            assert "global RQ_TCP_OK   = False" in text
            text = text.replace("global RQ_TCP_OK   = False", "global RQ_TCP_OK   = True")
        return gripper_test.BLOCK_RE.sub(lambda m: m.group(1) + gripper_test.taught_block(taught(tip)) + m.group(3),
                                         text)
    return edit


def place(dz=0.12, dx=0.0, tilt=0.0, tip=GRASP):
    """Somebody freedrives the fingertips to dz above (dx beside) the spot."""
    def move(robot):
        rot = pose_trans(P([0, 0, 0, tilt, 0, 0]), P([0, 0, 0] + list(tip[3:])))[3:]
        target = [tip[0] + dx, tip[1], tip[2] + dz] + list(rot)
        robot.tcp = robot._shift(flange_of(target), robot.offset, 1)
    return move


def pick(*before, tip=GRASP, object_at=153, on_move=None, confirmed=True, **place_kw):
    r = ScriptRobot(commands=[place(tip=tip, **place_kw), *before, "PICKTEST#1#"], edit=ready(tip, confirmed))
    r.gripper.object_at, r.on_move = object_at, on_move
    return r.run()


class Pick(unittest.TestCase):
    OPEN, CLOSE = "SET POS 0 SPE 128 FOR 0 GTO 1", "SET POS 255 SPE 128 FOR 0 GTO 1"

    def heights(self, r):
        return [round(m[2][2] - GRASP[2], 4) for m in r.arm_moves()]

    def never_below_and_straight(self, r):
        for kind, a, b, acc, vel in r.arm_moves():
            self.assertEqual((kind, acc, vel), ("movel", 0.2, 0.05))     # HOVER's speeds
            self.assertGreaterEqual(b[2], GRASP[2] - 1e-6)
        for _, a, b, _, _ in r.arm_moves()[1:]:                          # after the approach: up and down only
            self.assertAlmostEqual(a[0], b[0])
            self.assertAlmostEqual(a[1], b[1])

    def test_the_whole_pick_and_put_back(self):
        r = pick()
        self.assertEqual(r.replies()[-1], "OK PICKTEST 1 held=yes")
        self.assertEqual(self.heights(r), [0.08, 0.0, 0.05, 0.0, 0.08])
        self.assertEqual(r.gripper.sets, [self.OPEN, self.CLOSE, self.OPEN])
        self.assertAlmostEqual(r.arm_moves()[1][2][0], GRASP[0], 5)      # fingertips end on the taught spot
        self.assertAlmostEqual(r.arm_moves()[1][2][1], GRASP[1], 5)
        self.never_below_and_straight(r)
        self.assertEqual(r.offset, ACTIVE_TCP)                           # the TCP is put back

    def test_no_object_opens_goes_up_and_reports(self):
        r = pick(object_at=None)
        self.assertEqual(r.replies()[-1], "ERR PICKTEST no_object (fingers opened)")
        self.assertEqual(self.heights(r), [0.08, 0.0, 0.08])
        self.assertEqual(r.gripper.sets, [self.OPEN, self.CLOSE, self.OPEN])

    def test_a_tool_lost_in_the_air_is_reported(self):
        def drop(robot, pose):
            if abs(pose[2] - GRASP[2] - 0.05) < 1e-6:
                robot.gripper.obj = 3
        self.assertEqual(pick(on_move=drop).replies()[-1], "OK PICKTEST 1 held=no")

    def test_gripper_errors_stop_the_fingers_and_go_straight_up(self):
        def stuck(robot, pose):
            if abs(pose[2] - GRASP[2]) < 1e-6:
                robot.gripper.moving = 10 ** 6
        r = pick(on_move=stuck)
        self.assertEqual(r.replies()[-1], "ERR PICKTEST grip_failed: still_moving")
        self.assertEqual(self.heights(r), [0.08, 0.0, 0.08])
        self.assertEqual(r.gripper.sets[-2:], [self.CLOSE, "SET GTO 0"])

        def silent(robot, pose):
            if abs(pose[2] - GRASP[2] - 0.05) < 1e-6:
                robot.gripper.answers = False
        r = pick(on_move=silent)
        self.assertTrue(r.replies()[-1].startswith("ERR PICKTEST release_failed_tool_may_be_held"), r.replies())
        self.assertEqual(self.heights(r)[-2:], [0.0, 0.08])
        self.assertEqual(r.gripper.sets[-1], "SET GTO 0")

    def test_nothing_moves_unless_every_check_passes(self):
        def no_ik(robot):
            robot.ik_ok = False

        def other_shape(robot):
            robot.joint_bias[5] = 2.0

        def not_active(robot):
            robot.gripper.act = 0
        tilted = [0.0, -0.30, 0.03] + list(pose_trans(P([0, 0, 0, 0.3, 0, 0]), P([0, 0, 0] + DOWN))[3:])
        for why, kw, before in (("tcp_not_confirmed", {"confirmed": False}, ()),
                                ("start_too_low", {"dz": 0.05}, ()),
                                ("start_too_high", {"dz": 0.25}, ()),
                                ("start_too_far_sideways", {"dx": 0.12}, ()),
                                ("start_turned", {"tilt": 0.5}, ()),
                                ("start_arm_shape_differs", {}, (other_shape,)),
                                ("gripper_not_vertical", {"tip": tilted}, ()),
                                ("grasp_pose_outside_workspace", {"tip": [0.0, -0.15, 0.03] + DOWN}, ()),
                                ("grasp_pose_outside_workspace", {"tip": [0.0, -0.43, 0.03] + DOWN}, ()),
                                ("grasp_pose_outside_workspace", {}, (no_ik,)),
                                ("open_failed: not_activated", {}, (not_active,))):
            r = pick(*before, **kw)
            self.assertTrue(r.replies()[-1].startswith("ERR PICKTEST " + why), (why, r.replies()))
            self.assertEqual((r.arm_moves(), r.gripper.sets), ([], []), why)
            self.assertEqual(r.offset, ACTIVE_TCP, why)

    def test_only_taught_numbers_and_exact_words(self):
        r = ScriptRobot(commands=["PICKTEST#2#"], edit=ready()).run()
        self.assertEqual(r.replies()[-1], "ERR PICKTEST no_taught_pose (teach, then deploy)")
        for cmd in ("PICKTEST#0#", "PICKTEST#6#", "PICKTEST#1", "PICKTEST#1#X", "XPICKTEST#1#", "PICKTEST", "PICK#1#"):
            r = ScriptRobot(commands=[place(), cmd], edit=ready()).run()
            self.assertEqual(r.replies()[-1], "ERR unknown_command " + cmd)
            self.assertEqual((r.arm_moves(), r.gripper.sets), ([], []), cmd)
            self.assertFalse(is_allowed(cmd, allow_gripper=True), cmd)
        self.assertTrue(is_allowed("PICKTEST#1#", allow_gripper=True))
        for mode in ({}, {"allow_arm": True}, {"allow_watch": True}):
            self.assertFalse(is_allowed("PICKTEST#1#", **mode), mode)


class Teach(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.poses = os.path.join(self.tmp, "taught_poses.json")
        self.setup = os.path.join(self.tmp, "setup.script")
        shutil.copy(os.path.join(REPO, "robot", "versions", "v8", "setup.script"), self.setup)
        self.addCleanup(shutil.rmtree, self.tmp)

    def teach(self, keys, running="STOPPED test.urp", states=None, number=1, setup=None):
        answers = iter(keys)
        states = states or (lambda: (taught()["1"]["q"], GRASP))
        with contextlib.redirect_stdout(io.StringIO()) as out:
            code = gripper_test.teach(number, ask=lambda prompt="": next(answers), state=states,
                                      running=lambda: running, poses_file=self.poses, setup_file=setup or self.setup)
        return code, out.getvalue()

    def test_t_saves_the_joints_into_the_script_and_the_pick_uses_them(self):
        code, out = self.teach(["x", "t"])
        self.assertEqual(code, 0, out)
        with open(self.poses, encoding="utf-8") as f:
            self.assertEqual(len(json.load(f)["1"]["q"]), 6)
        self.assertEqual(check_files([self.setup]), [])
        with open(self.setup, encoding="utf-8") as f:
            text = f.read().replace("global RQ_TCP_OK   = False", "global RQ_TCP_OK   = True")
        self.assertIn("global N_TAUGHT = 1", text)
        r = ScriptRobot(commands=[place(), "PICKTEST#1#"], edit=lambda n, t: text if n == "setup" else t)
        r.gripper.object_at = 153
        self.assertEqual(r.run().replies()[-1], "OK PICKTEST 1 held=yes")

    def test_refusals_save_nothing(self):
        moving = iter([([0.0] * 6, GRASP), ([0.1] * 6, GRASP)])
        for kw in ({"running": "PLAYING test.urp", "keys": []}, {"keys": ["q"]},
                   {"keys": ["t", "q"], "states": lambda: next(moving)}, {"keys": ["t"], "number": 2}):
            self.teach(**kw)
            self.assertFalse(os.path.exists(self.poses), kw)
        with open(self.setup, encoding="utf-8") as f:
            self.assertIn("global N_TAUGHT = 0", f.read())

    def test_an_older_script_is_not_edited(self):
        old = os.path.join(self.tmp, "old.script")
        shutil.copy(os.path.join(REPO, "robot", "versions", "v7", "setup.script"), old)
        with open(old, "rb") as f:
            before = f.read()
        code, out = self.teach(["t"], setup=old)
        self.assertEqual(code, 1, out)
        with open(old, "rb") as f:
            self.assertEqual(f.read(), before)

    def test_the_state_reader_only_listens(self):
        q, pose = [0.1, -1.2, 1.3, -1.6, -1.57, 0.2], [0.01, -0.3, 0.2, 0.0, 3.14, 0.0]
        packet = bytearray(1220)
        struct.pack_into(">i", packet, 0, len(packet))
        struct.pack_into(">6d", packet, 252, *q)
        struct.pack_into(">6d", packet, 444, *pose)
        server = listen(0, "127.0.0.1")
        got = []

        def serve():
            conn, _ = server.accept()
            conn.sendall(bytes(packet))
            conn.settimeout(5)
            got.append(conn.recv(100))                      # b"" = the reader closed without sending a byte
            conn.close()
        thread = threading.Thread(target=serve, daemon=True)
        thread.start()
        self.assertEqual(gripper_test.read_state("127.0.0.1", server.getsockname()[1]), (q, pose))
        thread.join(5)
        server.close()
        self.assertEqual(got, [b""])


class Tool(unittest.TestCase):
    def session(self, answers, version="v8"):
        server = listen(0, "127.0.0.1")
        robot = ScriptRobot(version=version, port=server.getsockname()[1])
        thread = threading.Thread(target=robot.run, daemon=True)
        thread.start()
        keys = iter(answers)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = gripper_test.main(ask=lambda prompt="": next(keys), server=server)
        thread.join(10)
        return code, out.getvalue(), robot

    def test_the_gripper_sequence(self):
        code, out, robot = self.session(["1", "2", "1", "q"])
        self.assertEqual(code, 0, out)
        self.assertEqual([line.split()[2] for line in robot.gripper.sets], ["0", "255", "0"])
        self.assertEqual(robot.moves, [])

    def test_a_motion_needs_yes_and_shows_the_camera_reminder(self):
        code, out, robot = self.session(["p", "no", "p", "", "3", "y", "0", "", "q"])
        self.assertEqual((code, robot.moves, robot.gripper.sets), (0, [], []), out)
        self.assertEqual(out.count(gripper_test.CAMERA), 3)
        self.assertNotIn("robot: STEP", out)
        self.assertNotIn("LOCATE", gripper_test.MENU)
        self.assertNotIn("LOCATE", gripper_test.COMMANDS.values())

    def test_p_sends_the_pick_test(self):
        code, out, robot = self.session(["p", "yes", "q"])
        self.assertIn("ERR PICKTEST tcp_not_confirmed", out)            # as deployed: until the TCP is measured
        self.assertEqual((code, robot.moves), (0, []), out)

    def test_an_old_script_gets_no_command(self):
        for old in ("v4", "v7"):
            code, out, robot = self.session([], version=old)
            self.assertEqual(code, 1, old)
            self.assertEqual((robot.moves, robot.gripper.sets), ([], []), old)
            self.assertIn("Nothing was sent", out)


if __name__ == "__main__":
    unittest.main()
