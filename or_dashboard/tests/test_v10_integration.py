"""All three features together, end to end on the fake lab (fake_stack.py): the wrist camera from any pose (eye-in-hand), the tool's axis
and the gripper's turn, the ring tools' grasp point, PICK, the turned PLACEAT, HOME, STOP - through the real RobotLink, STOP channel, RTDE
client, still gate and ArmMove, into the REAL v9 URScript on a fake arm with the UR3e's nominal kinematics. Only 127.0.0.1."""
import json
import math
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import grasp as G                              # noqa: E402
from or_dashboard import grasp_orientation as O                  # noqa: E402
from or_dashboard import tray as TR                              # noqa: E402
from or_dashboard import grasp_height as GH                      # noqa: E402
from or_dashboard import plain as PL                             # noqa: E402
from or_dashboard import viewpose as V                           # noqa: E402
from or_dashboard.camera.rtde_pose import RtdePose               # noqa: E402
from or_dashboard.camera.still_gate import StillGate             # noqa: E402
from or_dashboard.robot_link import RobotLink                    # noqa: E402
from or_dashboard.tests import fake_stack as F                   # noqa: E402
from or_dashboard.tests.helpers import free_port                 # noqa: E402
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, TABLE_Z, T_CAP, TCP_AT_CAPTURE, TCP_OFFSET, hand_eye_doc, wait_until   # noqa: E402
from or_dashboard.tests.test_calib import INTR                   # noqa: E402
from robot.tcp_offset import rotvec_to_matrix                    # noqa: E402
from robot.tests.test_motion_v9 import CAP_Q                     # noqa: E402

REF = [2.1774, 2.2573, -0.0857]
R_REF = rotvec_to_matrix(REF)
SCISSORS_AT, TWEEZERS_AT, EMPTY = (-300.0, 170.0), (-260.0, 80.0), (-340.0, 90.0)


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])


def turn_of(tcp):
    """How far a TCP pose is turned from REF about the table normal (deg)."""
    R = rotvec_to_matrix(list(tcp[3:6])) @ R_REF.T
    return math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))


def line_diff(a, b):
    d = abs((a - b) % 180.0)
    return min(d, 180.0 - d)


def scissors(deg=132.0, at=SCISSORS_AT):
    return F.Tool("scissors_small", at[0], at[1], deg)


def tweezers(deg=60.0, at=TWEEZERS_AT):
    return F.Tool("tweezers", at[0], at[1], deg)


class Lab(unittest.TestCase):
    """One fake lab per test. rotate_pc / rotate_robot: the two switches; tcp_err_m: a fingertip error the hand-eye calibration absorbed."""

    def setUp(self):
        per_tool = mock.patch.dict(GH.CLASS_MM, clear=True)      # flow tests: every tool gets the 3 mm default here
        per_tool.start()
        self.addCleanup(per_tool.stop)
        no_err = mock.patch.object(AM, "tcp_error_m", lambda *a: (0.0, 0.0))     # the fake robot has no TCP error unless a test sets one
        no_err.start()
        self.addCleanup(no_err.stop)

    def lab(self, tools, rotate_pc=False, rotate_robot=False, tcp_err_m=(0.0, 0.0), step_s=0.004, dry_run=False, jaw_axis=None, pc_tcp_err=None,
            fixed=False, destinations=None, world=False, version="v10", back=False, tray=None):
        """fixed: the default capture-pose mode (still gate at CAP_Q, cycles ending at HOME). world: the gripper moves the tools."""
        tmp = tempfile.mkdtemp()
        b = np.array([tcp_err_m[0] * 1000.0, tcp_err_m[1] * 1000.0, 0.0])
        T_cal = T_CAP.copy()
        T_cal[:3, 3] = T_CAP[:3, 3] - b                         # hand-eye by fingertip touch: the camera comes out shifted by -b
        doc = dict(hand_eye_doc(), T_base_cam=T_cal.tolist())
        path = os.path.join(tmp, "hand_eye.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f)
        if rotate_pc:
            with open(os.path.join(tmp, "orientation.json"), "w", encoding="utf-8") as f:
                json.dump({"rotate": True}, f)
        if jaw_axis or rotate_pc:
            with open(os.path.join(tmp, "grasp.json"), "w", encoding="utf-8") as f:      # "verified": the fake fingers close along this axis
                json.dump({"jaw_axis": jaw_axis or "y", "jaw_axis_verified": bool(rotate_pc)}, f)
        pc_port, stop_port = free_port(), free_port()
        link = RobotLink("127.0.0.1", port=pc_port, dash_port=free_port(), bind="127.0.0.1", poll_every=60, ping_every=600).start()
        stop = AM.StopChannel("127.0.0.1", port=stop_port, bind="127.0.0.1", log=lambda s: None).start()
        edit = F.ON if rotate_robot else None
        if tcp_err_m != (0.0, 0.0):
            edit = F.tcp_error_edit(tcp_err_m, edit)
        robot = F.KinematicRobot(pc_port, stop_port, step_s=step_s, edit=edit, at_capture_joints=fixed, version=version, back=back)
        capture = CAPTURE_FULL
        if fixed:                       # the capture TCP pose is where the fake arm really stands at CAP_Q (no nominal-model mismatch)
            capture = dict(CAPTURE_FULL, tcp_pose=[float(v) for v in robot.tcp])
            doc["capture_pose"] = capture
            with open(path, "w", encoding="utf-8") as f:
                json.dump(doc, f)
        if destinations is not None:
            with open(os.path.join(tmp, "destinations.json"), "w", encoding="utf-8") as f:
                json.dump(destinations, f)
        if tray is not None:                                     # the tray's place (tray_position.json)
            with open(os.path.join(tmp, "tray_position.json"), "w", encoding="utf-8") as f:
                json.dump(tray, f)
        robot.start()
        rtde = F.FakeRtde(robot)
        rtde.start()
        pose = RtdePose("127.0.0.1", port=rtde.port, log=lambda s: None).start()
        true_fc = np.linalg.inv(V.flange_matrix(capture["tcp_pose"], TCP_OFFSET)) @ T_CAP        # where the camera REALLY is on the flange
        cam = F.SceneCamera(robot, true_fc, INTR, TABLE_Z, list(tools))
        if world:
            robot.gripper.camera, robot.gripper.table_z, robot.gripper.tip_err_m = cam, TABLE_Z, tcp_err_m
        gate = StillGate(cam, pose, capture_q_deg=capture["joints_deg"] if fixed else None, **({} if tray is None else {"also_q_deg": [TR.joints_deg()]})).start()

        def fresh():                                           # like the dashboard: a detection of a still picture from HOME
            st = gate.status()
            f = gate.newest()
            if not st["still"] or not st["at_pose"] or f is None or gate.moved_since(f) or time.time() - f.t > 0.3:
                return None
            return cam.detections()
        log = []
        arm = AM.ArmMove(gate, capture, path, robot=link, stop_channel=stop, log=log.append, log_path=os.path.join(tmp, "arm.jsonl"),
                         countdown_s=0.05, tools=cam.detections, dry_run=dry_run, tcp_err=tcp_err_m if pc_tcp_err is None else pc_tcp_err,
                         sequences=fixed, fresh_tools=fresh, classes=("scissors_small", "scissors_large", "tweezers", "stick", "scissors"))
        self.addCleanup(lambda: (gate.close(), pose.close(), rtde.close(), robot.stop(), stop.close(), link.close()))
        self.assertTrue(wait_until(lambda: link.version and stop.connected() and gate.newest() is not None, 10.0), log)
        self.arm, self.robot, self.cam, self.gate, self.link, self.tmp, self.capture = arm, robot, cam, gate, link, tmp, capture
        self.wait_still()
        return arm

    # ---- what a person does
    def wait_still(self):
        """The pose stream has caught up with where the fake arm IS, it says "still", and the newest picture is from there."""
        def ok():
            f, s = self.gate.newest(), self.gate.current_sample()
            return (s is not None and np.allclose(s["tcp"], self.robot.tcp, atol=1e-6) and self.gate.status()["still"] and f is not None
                    and self.gate.status().get("at_pose", True) and f.flange is not None
                    and np.allclose(f.flange, V.flange_matrix(self.robot.tcp, TCP_OFFSET), atol=1e-3)
                    and time.time() - f.t < 0.3)
        self.assertTrue(wait_until(ok, 10.0), "the camera never settled")

    def pixel(self, xy, z=TABLE_Z):
        """The pixel a person would click for the base point xy (mm): through the REAL camera."""
        u, v = G.pixel_of([xy[0], xy[1], z], self.cam.T(), INTR)
        self.assertTrue(0 <= u < 640 and 0 <= v < 480, "not in the picture: %s -> %.0f, %.0f" % (xy, u, v))
        return float(u), float(v)

    def click_tool(self, tool, along_mm=None):
        L = F.SCISSORS.get(tool.cls, {}).get("L") or F.BARS[tool.cls][0]
        xy = tool.base(L * 0.45 if along_mm is None else along_mm)
        return self.arm.plan(*self.pixel(xy, TABLE_Z + tool.thick))

    def click_spot(self, xy):
        return self.arm.plan(*self.pixel(xy))

    def run_plan(self, p):
        self.assertTrue(p["allowed"], (p["refused"], self.arm.status()))
        time.sleep(self.arm.countdown_s + 0.02)
        n = len(self.robot.moves)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None, 60.0), "the move never ended")
        self.wait_still()
        return [m for m in self.robot.moves[n:] if m[0] == "movel"]

    def status(self):
        s = self.arm.status()["text"]
        self.assertTrue(PL.clean(s), s)
        return s


class AnyPose(Lab):
    def test_the_same_tools_give_the_same_targets_and_turns_from_different_camera_poses(self):
        tools = [scissors(), tweezers()]
        self.lab(tools, rotate_pc=True, dry_run=True)
        seen = {}
        for shift in ([0, 0, 0], [-60, 30, -100], [30, -20, -60]):
            tcp = list(TCP_AT_CAPTURE)
            for i in range(3):
                tcp[i] += shift[i] / 1000.0
            self.robot.teleport(tcp)                              # the arm is moved by hand; the camera goes with it
            self.wait_still()
            for t in tools:
                p = self.click_tool(t)
                self.assertTrue(p["allowed"], (shift, t.cls, p["refused"]))
                o = p["orient"]
                self.assertTrue(o["reliable"], (shift, t.cls, o))
                seen.setdefault(t.cls, []).append((p["x_mm"], p["y_mm"], o["tool_deg"], o["rot_deg"], p["command"], p["draw"]["pads"]))
        for cls, rows in seen.items():
            xs, ys, angles, rots = ([r[i] for r in rows] for i in range(4))
            tol = 6 if cls.startswith("scissors") else 3         # the ring rule picks along the shank: a few mm with the picture's scale
            self.assertLessEqual(max(xs) - min(xs), tol, (cls, rows))
            self.assertLessEqual(max(ys) - min(ys), tol, (cls, rows))
            self.assertLessEqual(max(line_diff(a, angles[0]) for a in angles), 2.0, (cls, angles))
            self.assertLessEqual(max(rots) - min(rots), 2, (cls, rots))
            self.assertTrue(all(len(r[5]) == 2 for r in rows), cls)        # two fingertips drawn each time
        self.assertEqual(self.robot.moves, [])                      # dry run: the fake robot got nothing

    def test_a_pick_starts_from_wherever_the_arm_is_without_going_home(self):
        self.lab([tweezers()])
        tcp = list(TCP_AT_CAPTURE)
        tcp[0] -= 0.05
        tcp[2] -= 0.08
        self.robot.teleport(tcp)
        self.wait_still()
        p = self.click_tool(self.cam.tools[0])
        legs = self.run_plan(p)
        self.assertEqual(self.status(), "Holding tweezers - click an empty spot to put it down")
        self.assertTrue(np.allclose(legs[0][2][:2], tcp[:2], atol=1e-3), "first straight up / down where the arm was")
        self.assertFalse(any(m[0] == "movej" for m in self.robot.moves), "no HOME in between")


class FullCycle(Lab):
    def test_pick_turned_put_down_from_the_turned_view_next_pick_and_home(self):
        a, b = scissors(), tweezers(at=(-220.0, 80.0))                                        # (at x -260 the scissors would be laid 0.2 mm beside them: refused)
        self.lab([a, b], rotate_pc=True, rotate_robot=True, jaw_axis="x")
        p = self.click_tool(a)
        rot = p["orient"]["rot_deg"]
        self.assertTrue(p["allowed"] and abs(rot) > 10, (p["refused"], p["orient"]))
        self.assertTrue(p["command"].endswith("#%d#" % rot), p["command"])
        self.assertEqual(p["grasp_rule"], "grasp_point.select")
        self.assertEqual(p["draw"]["turn"], "turn %+d deg" % rot)
        legs = self.run_plan(p)                                                              # ---- PICK
        grasp = min(legs, key=lambda m: m[2][2])[2]
        self.assertTrue(np.allclose(grasp[:2], [p["x_mm"] / 1000.0, p["y_mm"] / 1000.0], atol=1e-6))
        self.assertAlmostEqual(grasp[2], (TABLE_Z + 3) / 1000.0, places=6)
        self.assertAlmostEqual(turn_of(grasp), rot, delta=0.5)
        self.assertEqual((self.arm.state()["held_turn"], self.arm.holding()), (rot, True))
        self.assertAlmostEqual(turn_of(self.robot.tcp), rot, delta=0.5)                       # it stays turned while holding
        self.cam.tools = [b]                                                                  # the scissors are in the gripper now
        self.wait_still()

        q = self.click_spot(EMPTY)                                                            # ---- PUT DOWN, seen by the TURNED wrist
        put = q["turn_deg"]                                                                   # put down STRAIGHT, not as picked:
        lim, _err = self.arm.limits()                                                         # across the jaws = up-down in HOME's picture
        off = O.jaw_angle_deg(lim["ref_rotvec"], "x", put) + 90.0 - TR.up_deg(lim["T"], self.cam.newest().intr, lim["table_z_mm"])
        self.assertLess(abs((off + 90.0) % 180.0 - 90.0), 1.0, (put, off))
        self.assertEqual((q["kind"], q["draw"]["turn"]), ("place", "turn %+d deg" % put))
        self.assertTrue(abs(q["x_mm"] - EMPTY[0]) <= 2 and abs(q["y_mm"] - EMPTY[1]) <= 2, (q["x_mm"], q["y_mm"]))
        self.assertEqual(len(q["draw"]["pads"]), 2)
        self.assertIsNotNone(q["draw"]["axis"])                                               # how the scissors will lie
        legs = self.run_plan(q)
        down = min(legs, key=lambda m: m[2][2])[2]
        self.assertTrue(np.allclose(down[:2], [q["x_mm"] / 1000.0, q["y_mm"] / 1000.0], atol=1e-6))
        self.assertAlmostEqual(turn_of(down), put, delta=0.5)                                 # put down straight
        self.assertAlmostEqual(turn_of(self.robot.tcp), 0.0, delta=0.5)                       # ... then back to REF, above the spot
        self.assertAlmostEqual(self.robot.tcp[2], (TABLE_Z + 100) / 1000.0, delta=0.002)
        self.assertEqual((self.status(), self.arm.holding(), self.arm.state()["held_turn"]), ("Placed", False, 0))
        self.cam.tools = [b, F.Tool(a.cls, EMPTY[0], EMPTY[1], a.deg)]
        self.wait_still()

        self.arm.home()                                                                       # ---- HOME: the wide view again
        self.assertTrue(wait_until(lambda: self.arm.moving is None, 60.0))
        self.wait_still()
        r = self.click_tool(b)                                                                # ---- the next PICK
        legs = self.run_plan(r)
        self.assertEqual((r["kind"], self.arm.holding()), ("pick", True), self.status())
        self.cam.tools = []
        self.arm.home()                                                                       # ---- HOME with the tool
        self.assertTrue(wait_until(lambda: self.arm.moving is None, 60.0))
        self.assertTrue(np.allclose(self.robot.joints(), CAP_Q, atol=math.radians(0.02)), self.robot.joints())
        self.assertEqual(self.status(), "At home")
        self.wait_still()
        s = self.click_spot(EMPTY)                                                            # ---- from HOME: straight again
        put = s["turn_deg"]
        legs = self.run_plan(s)
        self.assertAlmostEqual(turn_of(min(legs, key=lambda m: m[2][2])[2]), put, delta=0.5)
        self.assertEqual(self.status(), "Placed")

    def test_the_shipped_switches_turn_nothing_and_dry_run_sends_nothing(self):
        arm = self.lab([scissors(deg=92.0)], dry_run=True)                                    # across the default jaw line
        p = self.click_tool(self.cam.tools[0])
        self.assertTrue(p["allowed"], p["refused"])
        self.assertNotRegex(p["command"], r"#3#-?\d+#$")
        self.assertIn("(rotation off)", p["draw"]["turn"]) if p["orient"]["theta0_deg"] else self.assertEqual(p["draw"]["turn"], "")
        time.sleep(0.1)
        arm.go(p["token"])
        arm.gripper("RELEASE")
        arm.home()
        self.assertEqual((self.robot.moves, self.robot.gripper.sets), ([], []))
        self.assertTrue(self.status().startswith("Dry run - "))
        self.assertTrue(AM.ArmMove(self.gate, CAPTURE_FULL, os.path.join(self.tmp, "hand_eye.json"), log=lambda s: None).dry_run)

    def test_rotation_on_the_pc_only_is_refused_by_the_robot_before_anything_moves(self):
        self.lab([scissors()], rotate_pc=True, rotate_robot=False, jaw_axis="x")
        p = self.click_tool(self.cam.tools[0])
        self.assertTrue(p["allowed"] and p["rot_deg"], p["refused"])
        legs = self.run_plan(p)
        self.assertEqual((legs, self.robot.gripper.sets), ([], []))
        self.assertEqual(self.status(), "Gripper rotation is off on the robot")
        self.assertFalse(self.arm.holding())

    def test_stop_while_the_gripper_turns_above_the_table(self):
        self.lab([scissors()], rotate_pc=True, rotate_robot=True, jaw_axis="x", step_s=0.04)
        p = self.click_tool(self.cam.tools[0])
        self.assertTrue(abs(p["rot_deg"]) > 20, p["orient"])
        time.sleep(0.1)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: abs(turn_of(self.robot.tcp)) > 5.0, 30.0), "it never started to turn")
        self.arm.stop()
        self.assertTrue(wait_until(lambda: self.arm.moving is None, 30.0))
        where = list(self.robot.tcp)
        time.sleep(0.5)
        self.assertTrue(np.allclose(self.robot.tcp, where), "still moving after STOP")
        self.assertGreater(where[2], (TABLE_Z + 70) / 1000.0, "STOP came during the turn, above the table")
        self.assertEqual((self.status(), self.arm.holding()), ("Stopped", False))
        self.wait_still()
        with self.assertRaisesRegex(AM.ArmError, "orientation"):                              # turned, empty: plain words, press Home
            self.click_spot(EMPTY)
        self.assertEqual(self.status(), "The gripper is turned or tilted - press Home")


class TcpError(Lab):
    """The fingertips are really 5 mm off the TCP the robot believes in. The hand-eye calibration (touching points at REF) already contains that,
    so nothing is added at REF; a turned wrist moves the fingertips (robot: TCP_ERR) and the camera's built-in error (PC). Once each."""

    B = (0.004, -0.003)

    def jaw(self, tcp):
        """Where the REAL fingertips are (mm, x y): TCP + the error, turned with the wrist."""
        return np.array(tcp[:2]) * 1000.0 + (rz(turn_of(tcp))[:2, :2] @ np.array(self.B)) * 1000.0

    def test_pick_and_turned_put_down_land_the_real_fingertips_on_the_real_spots(self):
        t = tweezers(deg=140.0, at=(-300.0, 150.0))
        self.lab([t], rotate_pc=True, rotate_robot=True, tcp_err_m=self.B)
        p = self.click_tool(t)
        rot = p["rot_deg"]
        self.assertTrue(p["allowed"] and abs(rot) > 30, (p["refused"], p["orient"]))
        true_point = G.table_points(p["pixel"][0], p["pixel"][1], self.cam.T(), INTR, TABLE_Z + t.thick)[0][:2]
        legs = self.run_plan(p)
        grasp = min(legs, key=lambda m: m[2][2])[2]
        self.assertLess(float(np.linalg.norm(self.jaw(grasp) - true_point)), 2.0, (self.jaw(grasp), true_point))
        self.cam.tools = []
        self.wait_still()
        spot = np.array([-290.0, 110.0])
        u, v = self.pixel(spot)                                                               # clicked in the TURNED view
        q = self.arm.plan(u, v)
        legs = self.run_plan(q)
        down = min(legs, key=lambda m: m[2][2])[2]
        self.assertLess(float(np.linalg.norm(self.jaw(down) - spot)), 2.0, (self.jaw(down), spot))

    def test_without_the_view_correction_the_put_down_would_miss_by_the_rotated_error(self):
        t = tweezers(deg=140.0, at=(-300.0, 150.0))
        self.lab([t], rotate_pc=True, rotate_robot=True, tcp_err_m=self.B)
        p = self.click_tool(t)
        rot = p["rot_deg"]
        self.run_plan(p)
        self.cam.tools = []
        self.wait_still()
        u, v = self.pixel((-290.0, 110.0))
        right = self.arm.plan(u, v)
        self.arm.tcp_err_mm = (0.0, 0.0)                                                      # the PC forgets the built-in error
        wrong = self.arm.plan(u, v)
        off = math.hypot(right["x_mm"] - wrong["x_mm"], right["y_mm"] - wrong["y_mm"])
        self.assertAlmostEqual(off, 2.0 * 5.0 * abs(math.sin(math.radians(rot) / 2.0)), delta=1.5)
        self.assertGreater(off, 2.0)


if __name__ == "__main__":
    unittest.main()
