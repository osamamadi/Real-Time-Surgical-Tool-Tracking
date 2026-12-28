"""VIEW#n# (robot script v10) and the view_test tool, against the fake robot on nominal UR3e kinematics, over real sockets."""
import difflib
import math
import os
import tempfile
import threading
import time
import types
import unittest

import numpy as np

from or_dashboard.arm_move import StopChannel
from or_dashboard.robot_link import RobotLink
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.helpers import free_port
from or_dashboard.tools import view_test as VT
from robot.robot_guard import is_allowed
from robot.tests.test_motion_v9 import REPO, Rig, set_const

QUIET = lambda s: None                                                             # noqa: E731
POSES = VT.poses()


class JointRobot(F.KinematicRobot):
    """movej as the real arm makes it: every joint goes linearly to its target."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.joint_moves = []

    def movej(self, q, a, v):
        start, to, me = self.joints(), [float(x) for x in q], threading.get_ident()
        self.joint_moves.append((list(start), to, a, v))
        self._stopped.discard(me)
        self._movers.add(me)
        try:
            for i in range(1, 21):
                self._check_killed()
                if me in self._stopped:
                    return
                time.sleep(self.step_s)
                self._check_killed()
                if me in self._stopped:
                    return
                with self._klock:
                    self.q = [s + (t - s) * i / 20.0 for s, t in zip(start, to)]
                    self.tcp = self.get_forward_kin(self.q)
                    self._q_for = list(self.tcp)
        finally:
            self._movers.discard(me)


class FakeCamera:
    def __init__(self):
        self.seq = 0

    def newest(self):
        return types.SimpleNamespace(seq=self.seq)

    def wait_new(self, after, timeout=1.0):
        self.seq = after + 1
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((48, 64, 3), np.uint8),
                                     depth_mm=np.full((48, 64), 450, np.uint16), intr={"fx": 1.0, "fy": 1.0, "ppx": 1.0, "ppy": 1.0})


class Lab(unittest.TestCase):
    version = "v10"

    def lab(self, step_s=0.002, edit=None):
        pc, sp = free_port(), free_port()
        link = RobotLink("127.0.0.1", port=pc, dash_port=free_port(), log=QUIET, poll_every=30.0, bind="127.0.0.1").start()
        stop = StopChannel("127.0.0.1", port=sp, bind="127.0.0.1", log=QUIET, hb_every=0.05).start()
        robot = JointRobot(pc, sp, step_s=step_s, edit=edit, at_capture_joints=True, version=self.version).start()
        self.addCleanup(lambda: (robot.stop(), link.close(), stop.close()))
        end = time.time() + 10
        while (link.conn is None or not link.version or not stop.connected()) and time.time() < end:
            time.sleep(0.02)
        self.assertTrue(link.conn is not None and stop.connected())
        self.robot, self.link, self.stop_ch = robot, link, stop
        sample = lambda: {"q": robot.joints(), "qd": [0.0] * 6, "tcp": list(robot.tcp), "offset": [0.025, 0, 0.2, 0, 0, 0]}      # noqa: E731
        self.s = VT.Session(link, stop, lambda: ([math.degrees(v) for v in robot.joints()], 0.0), POSES, camera=FakeCamera(),
                            out=tempfile.mkdtemp(), log=QUIET, sample=sample)
        return self.s

    def at(self, name, tol=0.05):
        got = [math.degrees(v) for v in self.robot.joints()]
        self.assertTrue(VT.near(got, POSES[name], tol), (name, [round(v, 2) for v in got]))

    def raw(self, cmd):
        """Past the PC's own checks: what does the ROBOT answer?"""
        return self.link.motion(cmd, timeout=10.0, first_reply_timeout=5.0)


class Moves(Lab):
    def test_every_pair_of_poses_in_both_directions(self):
        s = self.lab()
        route = ["A", "B2", "A", "C", "B2", "C", "A", "HOME", "B2", "HOME", "C", "HOME"]
        pairs, here = set(), "HOME"
        for to in route:
            res = s.move(to)
            self.assertTrue(res["ok"], (here, to, res))
            self.at(to)
            pairs.add((here, to))
            here = to
        self.assertEqual(len(pairs), 12)
        for start, target, a, v in self.robot.joint_moves:                        # HOME's speed, never faster
            self.assertLessEqual((a, v), (0.3, 0.3))
        self.assertEqual(self.robot.gripper.sets, [])                             # the fingers are never touched

    def test_the_speed_and_the_targets_are_the_ones_written_in_the_script(self):
        s = self.lab()
        for name in ("A", "B2", "C"):
            s.move(name)
            self.assertTrue(VT.near([math.degrees(v) for v in self.robot.joint_moves[-1][1]], POSES[name], 0.001))
            s.move("HOME")
        report = {"A": [-29.5, -76.8, 20.0, -32.8, -87.3, 238.8], "B2": [-28.2, -74.5, 20.0, -34.1, -87.5, 239.6],
                  "C": [-29.8, -84.1, 30.0, -37.4, -87.5, 239.3]}
        for name, q in report.items():
            self.assertTrue(VT.near(POSES[name], q, 0.06), name)          # the report is rounded to 0.1 deg


class Stops(Lab):
    def test_the_stop_test_stops_half_way_then_home_works(self):
        s = self.lab(step_s=0.03)
        res = s.move("A", stoptest=True)
        self.assertTrue(res["ok"], res)
        self.assertIn("ERR VIEW stopped", res["reply"])
        got = [math.degrees(v) for v in self.robot.joints()]
        self.assertFalse(VT.near(got, POSES["A"], 5.0))
        self.assertFalse(VT.near(got, POSES["HOME"], 5.0))
        self.assertEqual(s.locked, "")
        self.assertTrue(s.move("HOME")["ok"])
        self.at("HOME")

    def test_stop_mid_move_ends_the_session(self):
        s = self.lab(step_s=0.05)
        out = {}
        t = threading.Thread(target=lambda: out.update(s.move("B2")))
        t.start()
        time.sleep(0.4)
        s.stop("SPACE pressed")
        t.join(10)
        self.assertFalse(out["ok"], out)
        self.assertIn("ERR VIEW stopped", out["reply"])
        self.assertFalse(VT.near([math.degrees(v) for v in self.robot.joints()], POSES["B2"], 1.0))
        self.assertIn("session has ended", s.move("HOME")["error"])

    def test_a_lost_heartbeat_stops_the_move_and_ends_the_session(self):
        s = self.lab(step_s=0.15)
        out = {}
        t = threading.Thread(target=lambda: out.update(s.move("C")))
        t.start()
        time.sleep(0.6)
        self.stop_ch.hb_every = 999.0
        t.join(20)
        self.assertFalse(out["ok"], out)
        self.assertIn("ERR VIEW stopped", out["reply"])
        self.assertFalse(VT.near([math.degrees(v) for v in self.robot.joints()], POSES["C"], 1.0))
        self.assertTrue(s.locked)


class Refusals(Lab):
    def test_a_wrong_start_pose_is_refused_by_the_pc_and_by_the_robot(self):
        s = self.lab()
        q = [math.radians(v) for v in POSES["HOME"]]
        q[0] += math.radians(3.0)
        with self.robot._klock:
            self.robot.q, self.robot.tcp = q, self.robot.get_forward_kin(q)
            self.robot._q_for = list(self.robot.tcp)
        self.assertIn("not at HOME or a view pose", s.move("A")["error"])
        ok, reply = self.raw("VIEW#1#")
        self.assertEqual((ok, reply.split(" hb")[0]), (False, "ERR VIEW not_at_home_or_a_view_pose"))
        self.assertEqual(self.robot.joint_moves, [])

    def test_a_wrong_wrist_turn_is_not_the_same_pose(self):
        self.lab()
        q = [math.radians(v) for v in POSES["HOME"]]
        q[5] -= 2 * math.pi
        with self.robot._klock:
            self.robot.q, self.robot.tcp = q, self.robot.get_forward_kin(q)
            self.robot._q_for = list(self.robot.tcp)
        self.assertIn("not_at_home_or_a_view_pose", self.raw("VIEW#1#")[1])

    def test_unknown_numbers_are_refused_on_both_sides(self):
        for cmd in ("VIEW#1#", "VIEW#2#", "VIEW#3#"):
            self.assertTrue(is_allowed(cmd, allow_motion=True), cmd)
        for cmd in ("VIEW#0#", "VIEW#4#", "VIEW#11#", "VIEW#", "VIEW#1", "VIEW#1#2#", "VIEW#-1#", "view#1#", "VIEW#[0,0,0,0,0,0]#"):
            self.assertFalse(is_allowed(cmd, allow_motion=True), cmd)
        for n in ("4", "0", "", "1#2"):
            r = Rig(["VIEW#%s#" % n], version="v10")
            r.run()
            self.assertTrue(r.says()[0].startswith("ERR VIEW unknown_view"), (n, r.says()))
            self.assertEqual(r.moves, [])
        s = self.lab()
        self.assertIn("unknown pose", s.move("D")["error"])

    def test_refused_while_the_gripper_holds_something(self):
        s = self.lab()
        self.robot.gripper.pre, self.robot.gripper.obj, self.robot.gripper.pos = 255, 2, 180
        res = s.move("A")
        self.assertFalse(res["ok"])
        self.assertIn("holding_object", res["reply"])
        self.assertEqual(self.robot.joint_moves, [])
        self.assertIn("session has ended", s.move("A")["error"])                  # any ERR ends it

    def test_the_path_check_the_joint_limit_and_the_tcp_check(self):
        for edit, why in ((set_const("DZ_VIEW", "global DZ_VIEW    = 0.200", "global DZ_VIEW    = 0.600"), "joint_path_too_low"),
                          (set_const("J_LIM", "global J_LIM     = 6.10", "global J_LIM     = 4.00"), "joint_limit"),
                          (set_const("TCP_OFF", "global TCP_OFF  = [0.025, 0.0, 0.2]", "global TCP_OFF  = [0.0, 0.0, 0.174]"), "active_tcp")):
            s = self.lab(edit=edit)
            res = s.move("A")
            self.assertFalse(res["ok"])
            self.assertIn(why, res["reply"])
            self.assertEqual(self.robot.joint_moves, [], why)

    def test_an_unexpected_joint_value_between_moves_ends_the_session(self):
        s = self.lab()
        self.assertTrue(s.move("A")["ok"])
        self.robot.q = [v + math.radians(2.0) for v in self.robot.q]
        self.robot.tcp = self.robot.get_forward_kin(self.robot.q)
        self.robot._q_for = list(self.robot.tcp)
        self.assertIn("unexpected joint value", s.move("HOME")["error"])
        self.assertTrue(s.locked)


class FirstHomeFromU1(Lab):
    def put(self, deg):
        q = [math.radians(v) for v in deg]
        with self.robot._klock:
            self.robot.q, self.robot.tcp = q, self.robot.get_forward_kin(q)
            self.robot._q_for = list(self.robot.tcp)

    def test_the_first_move_may_be_home_from_u1(self):
        s = self.lab()
        self.put([v + 0.5 for v in VT.FIRST_HOME_FROM])
        res = s.move("HOME")
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["command"], "HOME")
        self.at("HOME")
        self.assertTrue(s.move("A")["ok"])

    def test_view_from_u1_stays_refused_by_the_pc_and_by_the_robot(self):
        s = self.lab()
        self.put(VT.FIRST_HOME_FROM)
        for name in ("A", "B2", "C"):
            self.assertIn("not at HOME or a view pose", s.move(name)["error"])
        self.assertIn("not_at_home_or_a_view_pose", self.raw("VIEW#1#")[1])
        self.assertEqual(self.robot.joint_moves, [])

    def test_more_than_1_deg_from_u1_is_refused(self):
        s = self.lab()
        for j in range(6):
            q = list(VT.FIRST_HOME_FROM)
            q[j] += 1.5
            self.put(q)
            self.assertIn("not at HOME or a view pose", s.move("HOME")["error"], j)
        self.assertEqual(self.robot.joint_moves, [])

    def test_only_the_first_move_of_the_session(self):
        s = self.lab()
        self.assertTrue(s.move("A")["ok"])
        self.put(VT.FIRST_HOME_FROM)                              # the arm is at U1 again later in the session
        self.assertIn("unexpected joint value", s.move("HOME")["error"])
        self.assertTrue(s.locked)

    def test_the_predicted_clearance_from_u1_is_over_40_mm(self):
        import json
        from or_dashboard import paths, viewpose as V
        he = os.path.join(paths.CALIB_DIR, "hand_eye.json")
        if not os.path.exists(he):
            self.skipTest("data/ is only on the lab PC")
        with open(he, encoding="utf-8") as f:
            doc = json.load(f)
        got = VT.clearance(VT.FIRST_HOME_FROM, POSES["HOME"], V.flange_cam(doc), float(doc["table_z_mm"]))
        for name in ("tool-forearm", "tool-upper arm", "tool-base", "tool over rim"):
            self.assertGreater(got[name], 40, (name, got))


class OldScript(Lab):
    version = "v9"

    def test_the_v9_robot_is_never_sent_view(self):
        s = self.lab()
        self.assertIn("needs v10", s.move("A")["error"])
        self.assertEqual(self.link.motion("VIEW#1#")[0], False)
        self.assertEqual(self.robot.joint_moves, [])


class Batch(Lab):
    def test_a_batch_goes_through_home_takes_pictures_and_has_at_most_12_moves(self):
        s = self.lab(step_s=0.0)
        said = []
        self.assertIn("1 to 12", s.batch(["A", "HOME"] * 7, said.append)["error"])
        self.assertIn("HOME", s.batch(["A", "B2", "HOME"], said.append)["error"])
        self.assertIn("ends at HOME", s.batch(["A", "HOME", "B2"], said.append)["error"])
        self.assertEqual(self.robot.joint_moves, [])
        self.assertTrue(s.batch(["A", "HOME", "B2", "HOME", "C", "HOME", "A", "HOME"], said.append)["ok"], said[-1:])
        self.assertEqual(sorted(os.listdir(s.out)), ["A_1", "A_2", "B2_1", "C_1"])
        self.assertEqual(len(os.listdir(os.path.join(s.out, "A_1"))), 21)
        self.at("HOME")


class Unchanged(unittest.TestCase):
    def test_v10_only_adds_to_v9(self):
        for name in ("setup", "wait_cmd", "collect", "report"):
            old, new = (open(os.path.join(REPO, "robot", "versions", v, name + ".script"), encoding="utf-8").read().splitlines()
                        for v in ("v9", "v10"))
            removed = [l for l in difflib.ndiff(old, new) if l.startswith("- ")]
            self.assertEqual(removed, ['- global VERSION = "v4-monitor-robotiq-move-pick-put-rot-dz1"'] if name == "setup" else [], name)


if __name__ == "__main__":
    unittest.main()
