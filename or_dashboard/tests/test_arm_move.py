"""Click-to-move on the main page (arm_move.py): pixel -> base math from the wrist camera's pose, the limits, the countdown, --dry-run,
STOP, the plain status line, the robot link's motion() and the stop channel, all on fakes. NOTHING here touches a robot, a camera or a
real socket to one."""
import http.client
import json
import os
import socket
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import control as CT                           # noqa: E402
from or_dashboard import grasp_height as GH                      # noqa: E402
from or_dashboard import plain as P                              # noqa: E402
from or_dashboard import viewpose as V                           # noqa: E402
from or_dashboard.robot_link import RobotLink                    # noqa: E402
from or_dashboard.server import serve                            # noqa: E402
from or_dashboard.tests.helpers import free_port                 # noqa: E402
from or_dashboard.tests.test_calib import CAPTURE, INTR, TRUE_R, TRUE_T, depth_image   # noqa: E402
from robot.robot_guard import SafetyViolation                    # noqa: E402

TCP_AT_CAPTURE = [-0.19949, 0.17132, 0.26575, 2.1774, 2.2573, -0.0857]
TCP_OFFSET = [0.025, 0.0, 0.2, 0.0, 0.0, 0.0]
CAPTURE_FULL = dict(CAPTURE, joints_rad=[-1.26676, -1.617394, 0.726052, -0.650314, -1.518608, 4.981518], tcp_pose=TCP_AT_CAPTURE)
GOOD_SCRIPT = "v4-monitor-robotiq-move"
TABLE_Z = -14.14
T_CAP = np.eye(4)
T_CAP[:3, :3], T_CAP[:3, 3] = TRUE_R, TRUE_T


def hand_eye_doc(capture=CAPTURE_FULL):
    xy = [on_table(u, v) for u, v in ((110, 90), (540, 100), (110, 400), (530, 410), (320, 240), (210, 160), (430, 330), (320, 120))]
    return {"saved": "2026-12-21T14:09:13", "T_base_cam": T_CAP.tolist(), "n_points": len(xy), "max_mm": 2.5, "table_z_mm": TABLE_Z,
            "tcp_offset_mm": [25.0, 0.0, 200.0], "intrinsics": INTR, "capture_pose": capture,
            "reference_orientation": {"point": 1, "rotvec": [2.1774, 2.2573, -0.0857]},
            "points": [{"id": i, "robot_mm": [round(float(x), 2) for x in p]} for i, p in enumerate(xy, 1)]}


def on_table(u, v, T=T_CAP, z=TABLE_Z):
    """Where the camera ray through pixel (u, v) meets base z (the straightforward way, to check the code against)."""
    d = T[:3, :3] @ np.array([(u - INTR["ppx"]) / INTR["fx"], (v - INTR["ppy"]) / INTR["fy"], 1.0])
    return T[:3, 3] + d * ((z - T[2, 3]) / d[2])


class StillCam:
    """The still-gated camera as ArmMove sees it: pictures with the robot's flange pose of that moment. `shift_mm` moves the arm (and so
    the camera) sideways / up; `moving` and `jumped` stand for a moving arm and an arm that left the picture's pose."""

    def __init__(self):
        self.seq, self.waits = 5, 0
        self.depth = depth_image()
        self.age, self.streaming = 0.0, True
        self.moving, self.jumped, self.pose_known = False, False, True
        self.shift_mm = [0.0, 0.0, 0.0]
        self.tcp_offset = list(TCP_OFFSET)
        self.tcp = list(TCP_AT_CAPTURE)
        self.q = list(CAPTURE_FULL["joints_rad"])        # the joints the path checks start from
        self.color = None                                # a picture to show (None: black)

    def flange(self):
        tcp = list(self.tcp)
        for i in range(3):
            tcp[i] += self.shift_mm[i] / 1000.0
        return V.flange_matrix(tcp, self.tcp_offset)

    def status(self):
        return {"still": not self.moving, "have_pose": self.pose_known, "reason": "moving" if self.moving else ""}

    def moved_since(self, f):
        return self.jumped

    def alive(self):
        return self.streaming

    def newest(self):
        return types.SimpleNamespace(seq=self.seq, t=time.time() - self.age, depth_mm=self.depth, q=list(self.q),
                                     color=np.zeros((480, 640, 3), np.uint8) if self.color is None else self.color,
                                     intr=dict(INTR), flange=self.flange() if self.pose_known else None, tcp_offset=list(self.tcp_offset))

    def wait_new(self, after_seq, timeout=3.0):
        if self.moving:
            return None
        self.waits += 1
        self.seq = max(self.seq, after_seq) + 1
        f = self.newest()
        f.t = time.time()
        return f


class FakeLink:
    """RobotLink stand-in: records what motion() was asked to send; can hold a move open to test STOP / busy."""

    def __init__(self, script=GOOD_SCRIPT, linked=True, playing=True):
        self.script, self.linked, self.playing = script, linked, playing
        self.sent, self.hold, self.release, self.reply, self.silent = [], False, threading.Event(), None, False

    def state(self):
        return {"linked": self.linked, "playing": self.playing, "script": self.script}

    step_line = "STEP Arm -> test ch=1 hb_age=0"

    def motion(self, cmd, timeout=90.0, on_line=None, first_reply_timeout=None):
        self.sent.append(cmd)
        if on_line is not None and self.step_line and not self.silent:
            on_line(self.step_line)
        if self.hold:
            self.release.wait(10)
        if self.reply is not None:
            return self.reply
        word = cmd.split("#")[0]
        return True, "OK " + word + (" x=0 y=0" if word == "MOVEABOVE" else "")


class FakeStop:
    def __init__(self, connected=True):
        self.ok, self.sent, self.error = connected, [], ""

    def mark(self):
        return {"hb_sent": 0, "time": time.time()}

    def since(self, mark):
        return {"connected": self.ok, "hb_sent": 7, "seconds": 1.0, "longest_gap_s": 0.26, "last_hb_age_s": 0.1}

    def connected(self):
        return self.ok

    def send(self, word, quiet=False):
        if not self.ok:
            return False
        self.sent.append(word)
        return True


def wait_until(fn, secs=3.0):
    end = time.time() + secs
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.01)
    return fn()


class Base(unittest.TestCase):
    def setUp(self):
        per_tool = mock.patch.dict(GH.CLASS_MM, clear=True)      # these tests are about the flow: every tool gets the 3 mm default here
        per_tool.start()
        self.addCleanup(per_tool.stop)
        no_err = mock.patch.object(AM, "tcp_error_m", lambda *a: (0.0, 0.0))     # the fake robot has no TCP error unless a test sets one
        no_err.start()
        self.addCleanup(no_err.stop)
        self.tmp = tempfile.mkdtemp()
        self.path = os.path.join(self.tmp, "hand_eye.json")
        self.write(hand_eye_doc())
        self.cam, self.link, self.stop = StillCam(), FakeLink(), FakeStop()
        self.arm = self.make_arm()

    def make_arm(self, **kw):
        args = dict(robot=self.link, stop_channel=self.stop, log=lambda s: None, log_path=os.path.join(self.tmp, "arm.jsonl"), countdown_s=0.15,
                    dry_run=False)                       # these tests are about the live flow; dry run is the default and tested on its own
        args.update(kw)
        return AM.ArmMove(self.cam, CAPTURE_FULL, self.path, **args)

    def write(self, doc):
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(doc, f)

    def plan_and_wait(self, u=320, v=240):
        p = self.arm.plan(u, v)
        time.sleep(self.arm.countdown_s + 0.05)
        return p

    def go_and_wait(self, p):
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))

    def status(self):
        s = self.arm.state()["status"]
        self.assertTrue(P.clean(s["text"]), "protocol text on the page: %r" % s["text"])
        return s["text"]


class Math(Base):
    def test_a_spot_is_where_the_camera_ray_meets_the_table_from_any_arm_pose(self):
        for u, v in ((320, 240), (210, 160), (530, 410), (40, 240)):             # also in the left no-depth strip: no depth needed
            p = self.arm.plan(u, v)
            want = on_table(u, v)
            self.assertEqual((p["x_mm"], p["y_mm"]), (int(round(want[0])), int(round(want[1]))), (u, v))
            self.assertEqual(p["depth"], {"from": "table"})
        first = on_table(320, 240)
        self.cam.shift_mm = [-60.0, 40.0, -100.0]                                # the arm stands somewhere else: the camera went with it
        p = self.arm.plan(320, 240)
        T = T_CAP.copy()
        T[:3, 3] += self.cam.shift_mm
        want = on_table(320, 240, T=T)
        self.assertEqual((p["x_mm"], p["y_mm"]), (int(round(want[0])), int(round(want[1]))))
        self.assertNotAlmostEqual(float(want[0]), float(first[0]), places=0)

    def test_the_box_is_the_bbox_of_the_points_plus_30_mm_and_the_check_is_inclusive(self):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        xs = [p["robot_mm"][0] for p in hand_eye_doc()["points"]]
        ys = [p["robot_mm"][1] for p in hand_eye_doc()["points"]]
        b = lim["box_mm"]
        self.assertAlmostEqual(b["x_lo"], min(xs) - 30, delta=0.15)
        self.assertAlmostEqual(b["x_hi"], max(xs) + 30, delta=0.15)
        self.assertAlmostEqual(b["y_lo"], min(ys) - 30, delta=0.15)
        self.assertAlmostEqual(b["y_hi"], max(ys) + 30, delta=0.15)
        inside = (int(b["x_lo"] + 1), int(b["y_lo"] + 1))
        self.assertEqual(AM.check_xy(*inside, lim), "")
        for x, y in ((b["x_lo"] - 1, 0), (b["x_hi"] + 1, 0), (0, b["y_lo"] - 1), (0, b["y_hi"] + 1)):
            self.assertIn("outside the allowed area", AM.check_xy(int(x), int(y), lim))
        self.assertEqual(AM.command_xy(-210.4, 239.6), "MOVEABOVE#-210#239#")
        self.assertEqual(AM.command_xy(-210, 239, "PLACEAT"), "PLACEAT#-210#239#")

    def test_only_a_complete_hand_eye_json_made_at_this_capture_pose_is_used(self):
        for bad in ({}, dict(hand_eye_doc(), table_z_mm=None), dict(hand_eye_doc(), reference_orientation={}),
                    dict(hand_eye_doc(), capture_pose=dict(CAPTURE_FULL, joints_deg=[-70.0, -92.67, 41.6, -37.26, -87.01, 285.42])),
                    dict(hand_eye_doc(), capture_pose={"joints_deg": CAPTURE_FULL["joints_deg"]})):   # no TCP pose: no camera-to-flange
            self.write(bad)
            with self.assertRaises(AM.ArmError):
                AM.load_limits(self.path, CAPTURE_FULL)
        os.remove(self.path)
        with self.assertRaises(AM.ArmError):
            AM.load_limits(self.path, CAPTURE_FULL)
        self.assertFalse(self.arm.state()["enabled"])
        self.assertEqual(self.status(), "Not calibrated - see the log")


class Plan(Base):
    def test_plan_shows_the_target_and_sends_nothing(self):
        p = self.arm.plan(320, 240)
        self.assertEqual((p["kind"], p["command"]), ("move", "MOVEABOVE#%d#%d#" % (p["x_mm"], p["y_mm"])))
        self.assertTrue(p["allowed"])
        self.assertEqual(len(p["jaw_px"]), 2)
        self.assertEqual(self.link.sent, [])
        self.assertEqual(self.arm.state()["plan"]["x_mm"], p["x_mm"])
        self.assertNotIn("flange", self.arm.state()["plan"])                        # a matrix is not for the page
        self.assertEqual(self.status(), "Moving there")

    def test_a_picture_counts_only_while_the_arm_is_still_and_fresh(self):
        self.cam.moving = True
        with self.assertRaisesRegex(AM.ArmError, "moving"):
            self.arm.plan(320, 240)
        self.assertEqual(self.status(), "The arm is moving - wait")
        self.cam.moving = False
        self.cam.jumped = True                                                     # still, but not where the picture was taken
        with self.assertRaisesRegex(AM.ArmError, "not where"):
            self.arm.plan(320, 240)
        self.cam.jumped = False
        self.cam.age = 0.8
        self.assertTrue(self.arm.plan(320, 240)["allowed"])
        self.cam.age = 2.6
        with self.assertRaisesRegex(AM.ArmError, "no still picture for"):
            self.arm.plan(320, 240)
        self.cam.age = 0.2
        self.cam.streaming = False
        with self.assertRaisesRegex(AM.ArmError, "not streaming"):
            self.arm.plan(320, 240)
        self.cam.streaming = True
        self.cam.pose_known = False
        with self.assertRaisesRegex(AM.ArmError, "no robot pose"):
            self.arm.plan(320, 240)
        self.cam.pose_known = True
        self.assertTrue(self.arm.plan(320, 240)["allowed"])

    def test_a_tilted_gripper_or_another_tcp_is_refused_in_plain_words_before_anything_moves(self):
        self.cam.tcp = TCP_AT_CAPTURE[:3] + [2.45, 2.0, -0.0857]                    # freedrive: the gripper no longer points down
        with self.assertRaisesRegex(AM.ArmError, "orientation"):
            self.arm.plan(320, 240)
        self.assertEqual(self.status(), "The gripper is turned or tilted - press Home")
        self.cam.tcp = list(TCP_AT_CAPTURE)
        self.cam.tcp_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                        # another TCP chosen on the tablet
        with self.assertRaisesRegex(AM.ArmError, "active TCP"):
            self.arm.plan(320, 240)
        self.assertEqual(self.status(), "Wrong TCP on the robot - choose grip_cam_pen on the tablet")
        self.assertEqual(self.link.sent, [])

    def test_a_target_outside_the_box_is_refused_and_cannot_be_sent(self):
        doc = hand_eye_doc()
        doc["points"] = [{"id": 1, "robot_mm": [-250.0, 150.0, -14.0]}] * 6          # a tiny box around one spot
        self.write(doc)
        p = self.arm.plan(540, 100)
        self.assertFalse(p["allowed"])
        self.assertIn("outside the allowed area", p["refused"])
        self.assertIsNone(self.arm.state()["plan"])
        self.assertEqual(self.status(), "Outside the work area")
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        self.assertEqual(self.link.sent, [])

    def test_a_click_while_the_robot_is_not_ready_is_refused_before_any_countdown(self):
        for tweak, text in ((lambda: setattr(self.link, "linked", False), "Robot not connected - press Play on the tablet"),
                            (lambda: setattr(self.link, "playing", False), "Robot program stopped - press Play on the tablet"),
                            (lambda: setattr(self.link, "script", "v4-monitor-robotiq"), "The robot needs the new script - redeploy"),
                            (lambda: setattr(self.stop, "ok", False), "Stop channel not connected - press Stop and then Play on the tablet")):
            self.setUp()
            tweak()
            with self.assertRaisesRegex(AM.ArmError, "cannot send"):
                self.arm.plan(320, 240)
            self.assertEqual(self.status(), text)
            self.assertIsNone(self.arm.state()["plan"])
            with self.assertRaises(AM.ArmError):
                self.arm.home()
            self.assertEqual(self.link.sent, [])
        self.setUp()
        self.arm = self.make_arm(robot=None, stop_channel=None)
        with self.assertRaisesRegex(AM.ArmError, "no-robot"):
            self.arm.plan(320, 240)
        self.assertEqual(self.status(), "Camera only (started with --no-robot)")


class Go(Base):
    def test_dry_run_is_the_default_and_sends_nothing(self):
        self.assertTrue(AM.ArmMove(self.cam, CAPTURE_FULL, self.path, log=lambda s: None).dry_run)          # live only when asked for
        self.assertEqual(self.status(), "Ready")
        self.arm = self.make_arm(dry_run=True, robot=None, stop_channel=None)
        self.assertEqual(self.status(), "Dry run - Ready")
        p = self.plan_and_wait()
        r = self.arm.go(p["token"])
        self.assertEqual((r["sent"], r["dry_run"]), (False, True))
        self.assertIn("DRY RUN", self.arm.state()["last"]["reply"])
        self.arm.home()
        self.arm.gripper("GRIP")
        self.assertEqual(self.link.sent, [])
        self.assertFalse(hasattr(self.arm, "set_dry_run"))                          # only the start flag

    def test_the_countdown_cannot_be_skipped_a_token_is_needed_and_plans_expire(self):
        self.assertEqual(AM.COUNTDOWN_S, 2.0)
        self.arm.countdown_s = 5.0
        p = self.arm.plan(320, 240)
        with self.assertRaisesRegex(AM.ArmError, "countdown is not over"):
            self.arm.go(p["token"])
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go("0" * 16)
        self.assertTrue(self.arm.cancel())
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        self.arm.countdown_s = 0.05
        p1 = self.arm.plan(320, 240)
        p2 = self.arm.plan(210, 160)
        time.sleep(0.1)
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p1["token"])                                              # replaced by the newer click
        self.arm.plan_["expires"] = time.time() - 1
        with self.assertRaisesRegex(AM.ArmError, "expired"):
            self.arm.go(p2["token"])

    def test_stop_cancels_the_countdown(self):
        p = self.plan_and_wait()
        self.arm.stop()
        self.assertIsNone(self.arm.state()["plan"])
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        self.assertEqual((self.link.sent, self.stop.sent), ([], ["STOP"]))
        self.assertEqual(self.status(), "Stopped")

    def test_go_rechecks_that_the_arm_is_still_where_the_target_was_picked(self):
        p = self.plan_and_wait()
        self.cam.moving = True                                                     # somebody moved the arm during the countdown
        with self.assertRaisesRegex(AM.ArmError, "moving"):
            self.arm.go(p["token"])
        self.assertIsNone(self.arm.state()["plan"])
        self.cam.moving = False
        p = self.plan_and_wait()
        self.cam.shift_mm = [0.0, 0.0, 20.0]                                        # ... or it now stands somewhere else
        with self.assertRaisesRegex(AM.ArmError, "moved between"):
            self.arm.go(p["token"])
        self.assertEqual(self.status(), "The arm moved - click again")
        p = self.plan_and_wait()
        self.cam.age = 3.0
        with self.assertRaisesRegex(AM.ArmError, "no still picture"):
            self.arm.go(p["token"])
        self.assertEqual(self.link.sent, [])

    def test_live_sends_exactly_one_command_and_never_goes_home_by_itself(self):
        p = self.plan_and_wait()
        r = self.arm.go(p["token"])
        self.assertEqual((r["sent"], r["command"]), (True, p["command"]))
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        time.sleep(0.2)
        self.assertEqual(self.link.sent, [p["command"]])
        self.assertRegex(self.link.sent[0], r"^MOVEABOVE#-?\d{1,4}#-?\d{1,4}#$")      # no z, no orientation: the robot decides both
        self.assertEqual(self.status(), "Ready")
        self.arm.home()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertEqual(self.link.sent[1:], ["HOME"])
        self.assertEqual(self.status(), "At home")

    def test_everything_else_is_refused_during_a_move_and_stop_still_works(self):
        self.link.hold = True
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is not None))
        self.assertEqual(self.status(), "Moving there...")
        with self.assertRaisesRegex(AM.ArmError, "moving"):
            self.arm.plan(320, 240)
        with self.assertRaisesRegex(AM.ArmError, "moving"):
            self.arm.home()
        r = self.arm.stop()
        self.assertTrue(r["sent"])
        self.assertEqual(self.stop.sent, ["STOP"])
        self.link.release.set()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))

    def test_stop_without_the_channel_says_so_loudly(self):
        self.stop.ok = False
        r = self.arm.stop()
        self.assertFalse(r["sent"])
        self.assertIn("E-STOP", r["error"])
        self.assertEqual(self.status(), "STOP not sent - use the e-stop on the tablet")

    def test_a_move_that_gets_no_answer_sends_stop(self):
        self.link.reply = (False, "no answer within 90 s")
        self.go_and_wait(self.plan_and_wait())
        self.assertEqual(self.stop.sent, ["STOP"])

    def test_every_command_is_logged_with_the_robots_own_words(self):
        self.link.reply = (False, "ERR MOVEABOVE unreachable (tried z=65.86 ... 85.86 mm) leg=2")
        self.go_and_wait(self.plan_and_wait())
        with open(os.path.join(self.tmp, "arm.jsonl"), encoding="utf-8") as fh:
            events = [json.loads(line) for line in fh]
        self.assertEqual([e["event"] for e in events if e["event"] in ("plan", "send", "reply")], ["plan", "send", "reply"])
        self.assertIn("ERR MOVEABOVE unreachable", [e for e in events if e["event"] == "reply"][0]["reply"])
        self.assertEqual(self.status(), "Out of reach")                             # ... and only plain words on the page


class Display(Base):
    def test_moving_is_shown_only_after_the_robot_says_it_started(self):
        self.link.hold, self.link.silent = True, True                                # sent, but the robot has not said a word yet
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is not None))
        self.assertFalse(self.arm.state()["moving"]["started"])
        self.arm._on_line("STEP Arm -> above target z=85.86 ch=1 hb_age=0")        # now the robot says STEP
        self.assertTrue(self.arm.state()["moving"]["started"])
        self.link.release.set()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))

    def test_every_robot_answer_becomes_a_plain_sentence(self):
        for cmd, reply, text in (
                ("PICK", "OK PICK pos=150 z=-9.14 dz=5 held=1 hb_max=0", "Holding tweezers - click an empty spot to put it down"),
                ("PICK", "MISS pos=228 z=-9.14 dz=5 held=0 hb_max=0", "Missed - nothing in the gripper"),
                ("PLACEAT", "OK PLACEAT x=-250 y=150 z=-9.14 held=0 hb_max=0", "Placed"),
                ("HOME", "OK HOME q=1,2,3,4,5,6 err_deg=0 hb_max=0", "At home"),
                ("MOVEABOVE", "ERR MOVEABOVE unreachable (tried z=65.86 ... 85.86 mm)", "Out of reach"),
                ("PICK", "ERR PICK contact held=0 hb_max=0", "Touched something - stopped and lifted"),
                ("PICK", "ERR PICK already_holding held=1", "Hand is full"),
                ("HOME", "ERR HOME stopped q=1,2,3,4,5,6 hb_max=0", "Stopped"),
                ("PICK", "ERR PICK active_tcp_is_not_the_calibrated_one", "Wrong TCP on the robot - choose grip_cam_pen on the tablet"),
                ("PLACEAT", "ERR unknown_command", "The robot needs the new script - redeploy"),
                ("PICK", "ERR PICK something_new", "Something went wrong - see the log")):
            got = P.reply(cmd, reply, "tweezers")[0]
            self.assertEqual(got, text, reply)
            self.assertTrue(P.clean(got), got)

    def test_no_reply_at_all_goes_back_to_idle_and_stops_the_arm(self):
        self.link.reply = (False, "no reply from the robot within 5 s")
        self.go_and_wait(self.plan_and_wait())
        self.assertTrue(self.arm.state()["last"]["no_reply"])
        self.assertEqual(self.stop.sent, ["STOP"])
        self.assertEqual(self.status(), "The robot did not answer - STOP sent")

    def test_the_log_has_what_the_robot_and_the_pc_saw_for_one_moveabove(self):
        self.link.step_line = "STEP Arm -> above target z=85.86 ch=1 hb_age=0"
        self.link.reply = (True, "OK MOVEABOVE x=-300 y=100 z=85.86 hb_max=2")
        lines = []
        self.arm.log = lines.append
        self.go_and_wait(self.plan_and_wait())
        with open(os.path.join(self.tmp, "arm.jsonl"), encoding="utf-8") as fh:
            ev = [json.loads(line) for line in fh if '"reply"' in line][-1]
        self.assertEqual((ev["robot_side"]["ch"], ev["robot_side"]["hb_age_at_start"], ev["robot_side"]["hb_max"]), ("1", "0", "2"))
        self.assertEqual((ev["pc_side"]["hb_sent"], ev["pc_side"]["longest_gap_s"], ev["pc_side"]["connected"]), (7, 0.26, True))
        self.assertTrue(any("robot saw: stop channel open=1, heartbeat silence at start=0, worst during the move=2" in ln and "PC sent 7 heartbeats" in ln for ln in lines), lines)
        self.assertEqual(self.arm.state()["last"]["z_mm"], 85.86)


class Reach(Base):
    def make_map(self, code):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        b = lim["box_mm"]
        nx, ny = int((b["x_hi"] - b["x_lo"]) // 10) + 1, int((b["y_hi"] - b["y_lo"]) // 10) + 1
        m = {"saved": "t", "step_mm": 10.0, "x0_mm": round(b["x_lo"], 1), "y0_mm": round(b["y_lo"], 1), "nx": nx, "ny": ny,
             "code": [[code(i, j) for j in range(ny)] for i in range(nx)]}
        with open(os.path.join(self.tmp, "reach_map.json"), "w", encoding="utf-8") as f:
            json.dump(m, f)
        return m, lim

    def test_a_click_out_of_reach_is_refused_before_anything_moves(self):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        p0 = self.arm.plan(320, 240)
        self.assertIsNone(p0["reach"])                                               # no map: nothing to say, nothing blocked
        i = int(round((p0["x_mm"] - lim["box_mm"]["x_lo"]) / 10.0))
        j = int(round((p0["y_mm"] - lim["box_mm"]["y_lo"]) / 10.0))
        self.make_map(lambda a, b: 0 if (a, b) == (i, j) else 2)
        p = self.arm.plan(320, 240)
        self.assertEqual((p["reach"], p["allowed"]), ("no", False))
        self.assertIsNone(self.arm.state()["plan"])
        self.assertEqual(self.status(), "Out of reach")
        self.assertEqual(self.link.sent, [])
        self.make_map(lambda a, b: 1 if (a, b) == (i, j) else 2)                      # only lower: the robot handles it
        self.assertTrue(self.arm.plan(320, 240)["allowed"])

    def covered(self, shapes, u, v):
        return any(x0 <= u < x1 and y0 <= v < y1 for x0, y0, x1, y1 in shapes)

    def test_the_shading_is_what_the_arm_cannot_reach_drawn_into_the_current_view(self):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        self.make_map(lambda i, j: 0 if i < 6 else 2)                                 # the 6 columns at small x cannot be reached
        for shift in ([0.0, 0.0, 0.0], [-70.0, 30.0, -150.0]):
            self.cam.shift_mm = shift
            sh = self.arm.shading()
            self.assertTrue(sh["available"])
            self.assertEqual(sh["key"], self.arm.state()["reach_key"])
            self.assertEqual(sh["no_depth"], [0, 0, 95, 480])
            T = self.cam.flange() @ lim["T_fc"]
            for u in range(36, 640, 80):
                for v in range(36, 480, 80):
                    x, y = on_table(u, v, T=T)[:2]
                    b = lim["box_mm"]
                    out = not (b["x_lo"] <= x <= b["x_hi"] and b["y_lo"] <= y <= b["y_hi"])
                    col = int(round((x - round(b["x_lo"], 1)) / 10.0))
                    if not out and col == 6 or min(abs(x - b["x_lo"]), abs(x - b["x_hi"]), abs(y - b["y_lo"]), abs(y - b["y_hi"])) < 6:
                        continue                                                      # right at an edge
                    self.assertEqual(self.covered(sh["red"], u, v), out or col < 6, (shift, u, v, x, y))
        self.cam.moving = True
        self.assertEqual((self.arm.shading()["available"], self.arm.state()["reach_key"]), (False, None))


class HomeJoints(Base):
    """After "OK HOME" the gate said J4 0.69 deg off: the reply carries the final joints and the PC compares them with capture_pose.json."""

    def home(self, reply):
        self.link.reply = reply
        lines = []
        self.arm.log = lines.append
        self.arm.home()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        return self.arm.state()["last"], lines

    def joints(self, **off):
        q = list(CAPTURE_FULL["joints_deg"])
        for k, v in off.items():
            q[int(k[1]) - 1] += v
        return ",".join("%.6g" % v for v in q)

    def test_final_joints_are_parsed_compared_and_logged(self):
        last, lines = self.home((True, "OK HOME q=%s err_deg=6.3e-15 hb_max=0" % self.joints()))
        self.assertEqual((last["ok"], last["off_capture_deg"]), (True, 0.0))
        self.assertEqual(len(last["final_q_deg"]), 6)
        self.assertTrue(any("HOME ended at q = -72.580, -92.670, 41.600" in ln and "/calib allows 0.1" in ln for ln in lines), lines)

    def test_the_worst_joint_is_named_and_a_full_turn_does_not_count(self):
        last, _ = self.home((False, "ERR HOME not_at_capture_pose err_deg=0.69 q=%s hb_max=0" % self.joints(j4=0.69, j6=-360.0)))
        self.assertEqual((last["off_capture_deg"], last["off_joint"], last["ok"]), (0.69, "J4", False))
        self.assertEqual(self.status(), "Home did not arrive - press Home again")

    def test_a_reply_without_joints_is_fine_too(self):
        last, _ = self.home((True, "OK HOME hb_max=0"))                              # the older script
        self.assertNotIn("final_q_deg", last)


class Http(Base):
    def setUp(self):
        super().setUp()
        self.app = CT.ControlApp(self.cam, None, None)
        self.app.arm_move = self.arm
        self.port = free_port()
        self.httpd = serve(self.app, "127.0.0.1", self.port)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    def req(self, method, path, body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        c.request(method, path, body=None if body is None else json.dumps(body), headers={"Content-Type": "application/json"})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, json.loads(data) if data and data[:1] in b"{[" else data

    def test_state_plan_go_and_stop_over_http_with_the_status_line_in_every_answer(self):
        st, s = self.req("GET", "/api/arm/state")
        self.assertTrue(s["present"] and s["enabled"] and not s["dry_run"])
        self.assertEqual(s["status"], {"text": "Ready", "kind": "ok"})
        st, r = self.req("POST", "/api/arm/plan", {"u": 320, "v": 240, "source": "mask_centroid"})
        self.assertTrue(r["ok"], r)
        self.assertEqual((r["plan"]["source"], r["status"]["text"]), ("mask_centroid", "Moving there"))
        time.sleep(0.25)
        st, r2 = self.req("POST", "/api/arm/go", {"token": r["plan"]["token"]})
        self.assertTrue(r2["ok"] and r2["sent"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        st, r = self.req("POST", "/api/arm/stop", {})
        self.assertTrue(r["ok"])
        self.assertEqual((self.stop.sent, r["status"]["text"]), (["STOP"], "Stopped"))
        self.assertEqual(self.req("POST", "/api/arm/plan", {"u": "x"})[0], 400)
        for gone in ("nothing", "dry_run", "lower", "place"):
            self.assertEqual(self.req("POST", "/api/arm/" + gone, {})[0], 404, gone)
        st, sh = self.req("GET", "/api/arm/reach")
        self.assertTrue(sh["available"])

    def test_the_page_has_only_the_clean_controls(self):
        self.app.arm_move = None
        self.assertEqual(self.req("GET", "/api/arm/state")[1]["enabled"], False)
        self.assertFalse(self.req("POST", "/api/arm/plan", {"u": 1, "v": 1})[1]["ok"])
        html = self.req("GET", "/manual")[1].decode()
        js = self.req("GET", "/static/control.js")[1].decode()
        for needle in ('id="arm-stop"', 'id="arm-grip"', 'id="arm-grip-state"', 'id="arm-home"', 'id="arm-dz"', 'placeholder="auto"', 'id="arm-status"',
                       'id="moving"', 'id="viewwarn"'):
            self.assertIn(needle, html)
        for gone in ("arm-dry", "arm-lower", "arm-place", "arm-cancel", "arm-warn", "arm-legend", "arm-how", "arm-open", "arm-close",
                     "arm-result", "arm-last", 'id="paused"', 'id="cap"', "Dry-run", "Allowed area", "MOVES THE ARM"):
            self.assertNotIn(gone, html, gone)
        for gone in (".reply", "not_ready", "MOVEABOVE", "/api/arm/dry_run", "/api/arm/lower", "/api/arm/place"):
            self.assertNotIn(gone, js, gone)                                          # no robot protocol text can reach the screen
        self.assertIn('e.code === "Space"', js)
        self.assertIn("/api/arm/stop", js)


class SlowMove(unittest.TestCase):
    """At a low speed slider a move takes minutes: the PC must not give up (and send STOP) while the robot answers its keep-alive."""

    def setUp(self):
        port = free_port()
        self.link = RobotLink("127.0.0.1", port=port, dash_port=free_port(), bind="127.0.0.1", poll_every=60, ping_every=600).start()
        self.robot = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.robot.sendall(("HELLO test.urp ready %s\n" % GOOD_SCRIPT).encode())
        self.assertTrue(wait_until(lambda: self.link.conn is not None and self.link.version))
        self.robot.settimeout(0.05)

    def tearDown(self):
        self.robot.close()
        self.link.close()

    def play(self, lines_before, answer_pings_for, then=None, **kw):
        """send HOME; the fake robot sends lines_before, answers PINGs for answer_pings_for seconds, then sends `then`."""
        res = {}
        t = threading.Thread(target=lambda: res.update(r=self.link.motion("HOME", **kw)))
        t.start()
        self.assertTrue(wait_until(lambda: self.recv_some() is not None))
        for ln in lines_before:
            self.robot.sendall((ln + "\n").encode())
        pings, end = 0, time.time() + answer_pings_for
        while time.time() < end and t.is_alive():
            got = self.recv_some()
            if got and b"<PING>" in got:
                pings += got.count(b"<PING>")
                self.robot.sendall(b"OK PING %s\n" % GOOD_SCRIPT.encode())
        if then:
            self.robot.sendall((then + "\n").encode())
        t.join(5)
        return res.get("r"), pings

    def recv_some(self):
        try:
            return self.robot.recv(200) or None
        except socket.timeout:
            return None

    def test_a_move_longer_than_the_silence_limit_is_kept_alive(self):
        r, pings = self.play(["STEP Arm -> capture pose"], 1.6, then="OK HOME q=1,2,3,4,5,6 hb_max=0", timeout=0.6, keepalive=0.2)
        self.assertEqual(r, (True, "OK HOME q=1,2,3,4,5,6 hb_max=0"))             # 1.6 s of moving with a 0.6 s silence limit
        self.assertGreaterEqual(pings, 3)

    def test_a_silent_robot_is_still_given_up_on(self):
        r, _ = self.play(["STEP Arm -> capture pose"], 0.0, timeout=0.5, keepalive=0.2)
        self.assertFalse(r[0])
        self.assertIn("no answer: the robot was silent", r[1])

    def test_a_late_ping_answer_from_the_last_command_does_not_count_as_a_first_reply(self):
        r, pings = self.play(["OK PING %s" % GOOD_SCRIPT], 0.0, timeout=30, first_reply_timeout=0.5, keepalive=0.2)
        self.assertEqual(r[0], False)
        self.assertIn("no reply from the robot", r[1])
        self.assertEqual(pings, 0)                                                   # no keep-alive before the robot has answered

    def test_the_whole_wait_is_still_capped(self):
        r, _ = self.play(["STEP Arm -> capture pose"], 2.0, timeout=0.6, keepalive=0.2, max_total=0.8)
        self.assertEqual(r, (False, "no answer within 0 s"))


class Wire(unittest.TestCase):
    def test_robot_link_motion_sends_only_the_three_words_and_returns_the_robots_answer(self):
        port = free_port()
        link = RobotLink("127.0.0.1", port=port, dash_port=free_port(), bind="127.0.0.1", poll_every=60, ping_every=600).start()
        try:
            robot = socket.create_connection(("127.0.0.1", port), timeout=5)
            robot.sendall(("HELLO test.urp ready %s\n" % GOOD_SCRIPT).encode())
            self.assertTrue(wait_until(lambda: link.conn is not None and link.version))
            res = {}
            t = threading.Thread(target=lambda: res.update(r=link.motion("MOVEABOVE#-300#100#", timeout=5)))
            t.start()
            robot.settimeout(5)
            self.assertEqual(robot.recv(100), b"<MOVEABOVE#-300#100#>\n")
            robot.sendall(b"STEP Arm -> above target\nOK MOVEABOVE x=-300 y=100\n")
            t.join(5)
            self.assertEqual(res["r"], (True, "OK MOVEABOVE x=-300 y=100"))
            t = threading.Thread(target=lambda: res.update(r=link.motion("LOWER", timeout=5)))
            t.start()
            self.assertEqual(robot.recv(100), b"<LOWER>\n")
            robot.sendall(b"ERR LOWER not_at_an_above_point (MOVEABOVE first)\n")
            t.join(5)
            self.assertEqual(res["r"], (False, "ERR LOWER not_at_an_above_point (MOVEABOVE first)"))
            for bad in ("MOVEABOVE#1.5#2#", "MOVEABOVE#1#2#3#"):
                with self.assertRaises(SafetyViolation):
                    link.motion(bad)
            for bad in ("GRIP", "STOP", "NUDGE#x#5#"):
                with self.assertRaises(ValueError):
                    link.motion(bad)
            robot.settimeout(0.3)
            with self.assertRaises(socket.timeout):
                robot.recv(100)                                                    # nothing else ever reached the robot
            robot.close()
        finally:
            link.close()

    def test_the_stop_channel_sends_heartbeats_and_stop_and_hears_stopped(self):
        port = free_port()
        ch = AM.StopChannel("127.0.0.1", port=port, bind="127.0.0.1", log=lambda s: None, hb_every=0.03).start()
        try:
            robot = socket.create_connection(("127.0.0.1", port), timeout=5)
            self.assertTrue(wait_until(ch.connected))
            robot.settimeout(2)
            got = b""
            end = time.time() + 2
            while got.count(b"<HB>\n") < 3 and time.time() < end:
                got += robot.recv(100)
            self.assertGreaterEqual(got.count(b"<HB>\n"), 3)
            self.assertTrue(ch.send("STOP"))
            got = b""
            end = time.time() + 2
            while b"<STOP>\n" not in got and time.time() < end:
                got += robot.recv(100)
            self.assertIn(b"<STOP>\n", got)
            robot.sendall(b"STOPPED\n")
            self.assertTrue(wait_until(lambda: ch.last_stopped > 0))
            with self.assertRaises(SafetyViolation):
                ch.send("LOWER")
            robot.close()
            self.assertTrue(wait_until(lambda: not ch.connected()))
            self.assertFalse(ch.send("STOP"))                                      # nobody listening: reported, not hidden
        finally:
            ch.close()


if __name__ == "__main__":
    unittest.main()
