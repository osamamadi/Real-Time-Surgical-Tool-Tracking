"""Click-to-move on the main page (arm_move.py): pixel -> base math with hand_eye.json, the limits, the countdown, dry-run, STOP, the
robot link's motion() and the stop channel, all on fakes. NOTHING here touches a robot, a camera or a real socket to one."""
import http.client
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import calib as C                              # noqa: E402
from or_dashboard import control as CT                           # noqa: E402
from or_dashboard.robot_link import RobotLink                    # noqa: E402
from or_dashboard.server import serve                            # noqa: E402
from or_dashboard.tests.helpers import free_port                 # noqa: E402
from or_dashboard.tests.test_calib import CAPTURE, INTR, TRUE_R, TRUE_T, FakeGateCam, truth_robot   # noqa: E402
from robot.robot_guard import SafetyViolation                    # noqa: E402

CAPTURE_FULL = dict(CAPTURE, joints_rad=[-1.26676, -1.617394, 0.726052, -0.650314, -1.518608, 4.981518])
GOOD_SCRIPT = "v4-monitor-robotiq-move"


def hand_eye_doc(capture=CAPTURE_FULL):
    cam_pts = [C.camera_point(np.full((480, 640), 450, np.uint16), INTR, u, v)[0] for u, v in
               ((110, 90), (540, 100), (110, 400), (530, 410), (320, 240), (210, 160), (430, 330), (320, 120))]
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = TRUE_R, TRUE_T
    return {"saved": "2026-12-21T14:09:13", "T_base_cam": T.tolist(), "n_points": len(cam_pts), "max_mm": 2.5, "table_z_mm": -14.14, "tcp_offset_mm": [25.0, 0.0, 200.0], "intrinsics": INTR,
            "reference_orientation": {"point": 1, "rotvec": [2.1774, 2.2573, -0.0857]}, "capture_pose": capture,
            "points": [{"id": i, "robot_mm": [round(float(x), 2) for x in truth_robot(p)]} for i, p in enumerate(cam_pts, 1)]}


class AgedCam(FakeGateCam):
    def __init__(self):
        super().__init__()
        self.age = 0.0
        self.streaming = True

    def alive(self):
        return self.streaming

    def newest(self):
        f = super().newest()
        f.t = time.time() - self.age
        return f

    def wait_new(self, after_seq, timeout=3.0):
        f = super().wait_new(after_seq, timeout)
        if f is not None:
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
        self.tmp = tempfile.mkdtemp()
        self.path = os.path.join(self.tmp, "hand_eye.json")
        self.write(hand_eye_doc())
        self.cam, self.link, self.stop = AgedCam(), FakeLink(), FakeStop()
        self.arm = AM.ArmMove(self.cam, CAPTURE_FULL, self.path, robot=self.link, stop_channel=self.stop, log=lambda s: None,
                              log_path=os.path.join(self.tmp, "arm.jsonl"), countdown_s=0.15)

    def write(self, doc):
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(doc, f)

    def plan_and_wait(self, u=320, v=240):
        p = self.arm.plan(u, v)
        time.sleep(self.arm.countdown_s + 0.05)
        return p

    def go_live(self):
        self.arm.set_dry_run(False)
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        return p


class Math(Base):
    def test_pixel_to_base_with_hand_eye_json(self):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        d = np.full((480, 640), 450, np.uint16)
        for u, v in ((320, 240), (210, 160), (530, 410)):
            base, cam_xyz, facts = AM.base_xy([d] * 10, INTR, u, v, lim["T"])
            want = truth_robot(C.camera_point(d, INTR, u, v)[0])
            self.assertTrue(np.allclose(base, want, atol=1e-6), (u, v))
            self.assertEqual(facts["frames"], 10)
        self.assertAlmostEqual(lim["table_z_mm"], -14.14)
        with self.assertRaisesRegex(C.CalibError, "left 95 px"):
            AM.base_xy([d] * 10, INTR, 60, 240, lim["T"])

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

    def test_only_a_complete_hand_eye_json_made_at_this_capture_pose_is_used(self):
        for bad in ({}, dict(hand_eye_doc(), table_z_mm=None), dict(hand_eye_doc(), reference_orientation={}),
                    dict(hand_eye_doc(), capture_pose=dict(CAPTURE_FULL, joints_deg=[-70.0, -92.67, 41.6, -37.26, -87.01, 285.42]))):
            self.write(bad)
            with self.assertRaises(AM.ArmError):
                AM.load_limits(self.path, CAPTURE_FULL)
        os.remove(self.path)
        with self.assertRaises(AM.ArmError):
            AM.load_limits(self.path, CAPTURE_FULL)
        self.assertFalse(self.arm.state()["enabled"])


class Plan(Base):
    def test_plan_shows_the_target_and_sends_nothing(self):
        p = self.arm.plan(320, 240)
        want = truth_robot(C.camera_point(self.cam.depth, INTR, 320, 240)[0])
        self.assertEqual((p["x_mm"], p["y_mm"]), (int(round(want[0])), int(round(want[1]))))
        self.assertEqual(p["command"], "MOVEABOVE#%d#%d#" % (p["x_mm"], p["y_mm"]))
        self.assertTrue(p["allowed"])
        self.assertEqual(p["above_z_mm"], round(-14.14 + 100.0, 1))
        self.assertEqual(self.cam.waits, 10)                                      # the /calib depth rule: 10 fresh pictures
        self.assertEqual(self.link.sent, [])
        self.assertEqual(self.arm.state()["plan"]["x_mm"], p["x_mm"])

    def test_clicks_in_the_no_depth_strip_are_refused_before_any_picture_is_taken(self):
        with self.assertRaisesRegex(AM.ArmError, "left 95 px"):
            self.arm.plan(60, 240)
        self.assertEqual(self.cam.waits, 0)
        self.assertIsNone(self.arm.state()["plan"])

    def test_only_at_the_capture_pose_and_with_a_fresh_picture(self):
        self.cam.open = False
        with self.assertRaisesRegex(AM.ArmError, "not at the capture pose"):
            self.arm.plan(320, 240)
        self.cam.open = True
        self.cam.age = 0.8                                                          # 21 Dec lab: "picture is 0.7 s old" refused clicks. The table is static: fine now
        self.assertTrue(self.arm.plan(320, 240)["allowed"])
        self.cam.age = 2.6
        with self.assertRaisesRegex(AM.ArmError, "no picture for"):
            self.arm.plan(320, 240)
        self.cam.age = 0.2
        self.cam.streaming = False
        with self.assertRaisesRegex(AM.ArmError, "not streaming"):
            self.arm.plan(320, 240)
        self.cam.streaming = True
        self.assertTrue(self.arm.plan(320, 240)["allowed"])

    def test_a_target_outside_the_box_is_shown_but_refused_and_cannot_be_sent(self):
        doc = hand_eye_doc()
        doc["points"] = [{"id": 1, "robot_mm": [-250.0, 150.0, -14.0]}] * 6          # a tiny box around one spot
        self.write(doc)
        p = self.arm.plan(540, 100)
        self.assertFalse(p["allowed"])
        self.assertIn("outside the allowed area", p["refused"])
        self.assertIsNone(self.arm.state()["plan"])
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        self.assertEqual(self.link.sent, [])

    def test_a_depth_hole_under_the_click_is_refused(self):
        self.cam.depth[230:250, 310:330] = 0
        with self.assertRaisesRegex(AM.ArmError, "depth reading"):
            self.arm.plan(320, 240)


class Go(Base):
    def test_dry_run_is_on_at_start_and_sends_nothing_even_after_the_countdown(self):
        self.assertTrue(self.arm.dry_run)
        self.assertTrue(self.arm.state()["dry_run"])
        p = self.plan_and_wait()
        r = self.arm.go(p["token"])
        self.assertEqual((r["sent"], r["dry_run"]), (False, True))
        self.assertEqual(self.link.sent, [])
        self.assertIn("DRY RUN", self.arm.state()["last"]["reply"])
        self.arm.lower()                                                          # the whole flow can be rehearsed in dry-run
        self.arm.home()
        self.assertEqual(self.link.sent, [])

    def test_the_countdown_cannot_be_skipped_a_token_is_needed_and_plans_expire(self):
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

    def test_go_rechecks_the_pose_and_the_picture_after_the_countdown(self):
        p = self.plan_and_wait()
        self.cam.open = False                                                      # somebody moved the arm during the countdown
        with self.assertRaisesRegex(AM.ArmError, "not at the capture pose"):
            self.arm.go(p["token"])
        self.assertIsNone(self.arm.state()["plan"])
        self.cam.open = True
        p = self.plan_and_wait()
        self.cam.age = 0.9                                                          # a slow model is no reason to refuse: only the pose and a living camera count
        self.assertTrue(self.arm.go(p["token"])["dry_run"])
        p = self.plan_and_wait()
        self.cam.age = 3.0
        with self.assertRaisesRegex(AM.ArmError, "no picture for"):
            self.arm.go(p["token"])
        self.assertEqual(self.link.sent, [])

    def test_live_sends_exactly_one_moveabove_with_xy_only_then_lower_then_home(self):
        self.arm.set_dry_run(False)
        p = self.plan_and_wait()
        r = self.arm.go(p["token"])
        self.assertEqual((r["sent"], r["command"]), (True, p["command"]))
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertEqual(self.link.sent, [p["command"]])
        self.assertRegex(self.link.sent[0], r"^MOVEABOVE#-?\d{1,4}#-?\d{1,4}#$")      # no z, no orientation: the robot decides both
        self.assertTrue(self.arm.state()["can_lower"])
        self.arm.lower()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertFalse(self.arm.state()["can_lower"])
        self.arm.home()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertEqual(self.link.sent[1:], ["LOWER", "HOME"])
        with self.assertRaisesRegex(AM.ArmError, "after the robot answered OK MOVEABOVE"):
            self.arm.lower()

    def test_lower_is_only_after_ok_moveabove_and_not_after_a_refusal(self):
        self.arm.set_dry_run(False)
        with self.assertRaisesRegex(AM.ArmError, "OK MOVEABOVE"):
            self.arm.lower()
        self.link.reply = (False, "ERR MOVEABOVE outside_box")
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertFalse(self.arm.state()["can_lower"])
        self.assertFalse(self.arm.state()["last"]["ok"])
        with self.assertRaisesRegex(AM.ArmError, "OK MOVEABOVE"):
            self.arm.lower()
        self.assertEqual(self.link.sent, [p["command"]])

    def test_everything_else_is_refused_during_a_move_and_stop_still_works(self):
        self.arm.set_dry_run(False)
        self.link.hold = True
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is not None))
        st = self.arm.state()
        self.assertEqual(st["moving"]["cmd"], "MOVEABOVE")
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

    def test_leaving_dry_run_needs_a_ready_robot_link_stop_channel_and_script_v9(self):
        for tweak, word in ((lambda: setattr(self.link, "linked", False), "not connected"),
                            (lambda: setattr(self.link, "playing", False), "not playing"),
                            (lambda: setattr(self.link, "script", "v4-monitor-robotiq"), "script v9"),
                            (lambda: setattr(self.stop, "ok", False), "STOP channel")):
            self.setUp()
            tweak()
            with self.assertRaisesRegex(AM.ArmError, word):
                self.arm.set_dry_run(False)
            self.assertTrue(self.arm.dry_run)
        self.setUp()
        arm = AM.ArmMove(self.cam, CAPTURE_FULL, self.path, robot=None, stop_channel=None, log=lambda s: None)
        with self.assertRaisesRegex(AM.ArmError, "no-robot"):
            arm.set_dry_run(False)
        self.assertEqual(arm.plan(320, 240)["command"][:10], "MOVEABOVE#")           # dry-run still works without a robot

    def test_a_move_that_gets_no_answer_sends_stop(self):
        self.arm.set_dry_run(False)
        self.link.reply = (False, "no answer within 90 s")
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertEqual(self.stop.sent, ["STOP"])

    def test_every_command_is_logged(self):
        self.go_live()
        with open(os.path.join(self.tmp, "arm.jsonl"), encoding="utf-8") as fh:
            events = [json.loads(line) for line in fh]
        self.assertEqual([e["event"] for e in events if e["event"] in ("plan", "send", "reply", "dry_run_off")], ["dry_run_off", "plan", "send", "reply"])
        self.assertTrue(all("time" in e for e in events))


class Display(Base):
    """21 Dec lab: the page kept saying "The arm is moving: STOP ..." after the robot had answered ERR."""

    def test_moving_is_shown_only_after_the_robot_says_it_started(self):
        self.arm.set_dry_run(False)
        self.link.hold, self.link.silent = True, True                                # sent, but the robot has not said a word yet
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is not None))
        self.assertFalse(self.arm.state()["moving"]["started"])
        self.arm._on_line("STEP Arm -> above target z=85.86 ch=1 hb_age=0")        # now the robot says STEP
        self.assertTrue(self.arm.state()["moving"]["started"])
        self.link.release.set()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))

    def test_an_err_ends_the_move_and_stays_visible_with_the_robots_text(self):
        self.arm.set_dry_run(False)
        self.link.step_line = ""
        self.link.reply = (False, "ERR MOVEABOVE unreachable (tried z=65.86 ... 85.86 mm) leg=2 sample=4 x=-345 y=245 z=85.86 loose_ik=0")
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        st = self.arm.state()
        self.assertIsNone(st["moving"])
        self.assertFalse(st["last"]["ok"])
        self.assertIn("unreachable", st["last"]["reply"])
        self.assertFalse(st["can_lower"])
        self.assertEqual(self.stop.sent, [])                                         # a refusal is not an emergency: no STOP

    def test_no_reply_at_all_goes_back_to_idle_and_stops_the_arm(self):
        self.arm.set_dry_run(False)
        self.link.reply = (False, "no reply from the robot within 5 s")
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertTrue(self.arm.state()["last"]["no_reply"])
        self.assertEqual(self.stop.sent, ["STOP"])

    def test_the_log_has_what_the_robot_and_the_pc_saw_for_one_moveabove(self):
        self.arm.set_dry_run(False)
        self.link.step_line = "STEP Arm -> above target z=85.86 ch=1 hb_age=0"
        self.link.reply = (True, "OK MOVEABOVE x=-300 y=100 z=85.86 hb_max=2")
        lines = []
        self.arm.log = lines.append
        p = self.plan_and_wait()
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        with open(os.path.join(self.tmp, "arm.jsonl"), encoding="utf-8") as fh:
            ev = [json.loads(line) for line in fh if '"reply"' in line][-1]
        self.assertEqual((ev["robot_side"]["ch"], ev["robot_side"]["hb_age_at_start"], ev["robot_side"]["hb_max"]), ("1", "0", "2"))
        self.assertEqual((ev["pc_side"]["hb_sent"], ev["pc_side"]["longest_gap_s"], ev["pc_side"]["connected"]), (7, 0.26, True))
        self.assertTrue(any("robot saw: stop channel open=1, heartbeat silence at start=0, worst during the move=2" in ln and "PC sent 7 heartbeats" in ln for ln in lines), lines)
        self.assertEqual(self.arm.state()["last"]["z_mm"], 85.86)


class ReachMap(Base):
    def make_map(self, code, whole_box=True):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        b = lim["box_mm"]
        nx, ny = (int((b["x_hi"] - b["x_lo"]) // 10) + 1, int((b["y_hi"] - b["y_lo"]) // 10) + 1) if whole_box else (5, 4)
        m = {"saved": "t", "step_mm": 10.0, "x0_mm": round(b["x_lo"], 1), "y0_mm": round(b["y_lo"], 1), "nx": nx, "ny": ny,
             "code": [[code(i, j) for j in range(ny)] for i in range(nx)]}
        with open(os.path.join(self.tmp, "reach_map.json"), "w", encoding="utf-8") as f:
            json.dump(m, f)
        return m, lim

    def test_lookup_and_the_picture_shapes_follow_the_calibration(self):
        from or_dashboard import reach as R
        m, lim = self.make_map(lambda i, j: 0 if i == 0 else (1 if i == 1 else 2), whole_box=False)
        rm = R.load_map(os.path.join(self.tmp, "reach_map.json"))
        self.assertEqual(R.lookup(rm, lim["box_mm"]["x_lo"], lim["box_mm"]["y_lo"]), 0)
        self.assertEqual(R.lookup(rm, lim["box_mm"]["x_lo"] + 10, lim["box_mm"]["y_lo"]), 1)
        self.assertEqual(R.lookup(rm, lim["box_mm"]["x_lo"] + 40, lim["box_mm"]["y_lo"] + 30), 2)
        self.assertIsNone(R.lookup(rm, lim["box_mm"]["x_lo"] - 100, 0))
        self.assertIsNone(R.lookup(None, 0, 0))
        shapes = R.picture_shapes(rm, lim, INTR)
        self.assertEqual((len(shapes["red"]), len(shapes["orange"])), (4, 4))        # column 0 and column 1 of 4 rows
        # the pixel of a base point at table height must be the camera model's pixel for it
        x, y = lim["box_mm"]["x_lo"], lim["box_mm"]["y_lo"]
        cam = lim["T"][:3, :3].T @ (np.array([x, y, lim["table_z_mm"]]) - lim["T"][:3, 3])
        want = [round(float(cam[0] / cam[2] * INTR["fx"] + INTR["ppx"]), 1), round(float(cam[1] / cam[2] * INTR["fy"] + INTR["ppy"]), 1)]
        self.assertEqual(shapes["box"][0], want)

    def test_a_click_in_a_shaded_cell_is_warned_about_and_the_endpoint_serves_the_shapes(self):
        lim = AM.load_limits(self.path, CAPTURE_FULL)
        p0 = self.arm.plan(320, 240)
        self.assertIsNone(p0["reach"])                                               # no map: nothing to say, nothing blocked
        i = int(round((p0["x_mm"] - lim["box_mm"]["x_lo"]) / 10.0))
        j = int(round((p0["y_mm"] - lim["box_mm"]["y_lo"]) / 10.0))
        self.make_map(lambda a, b: 0 if (a, b) == (i, j) else 2)
        p = self.arm.plan(320, 240)
        self.assertEqual(p["reach"], "no")
        self.assertIn("OUT OF REACH", p["reach_warning"])
        self.assertTrue(p["allowed"])                                                # only a warning: the robot decides
        self.make_map(lambda a, b: 1 if (a, b) == (i, j) else 2)
        self.assertIn("BELOW +100", self.arm.plan(320, 240)["reach_warning"])
        sh = self.arm.reach_data()[1]
        self.assertEqual(len(sh["orange"]), 1)

    def test_the_reach_map_is_read_when_it_changes(self):
        self.assertFalse(self.arm.state()["reach_available"])
        self.make_map(lambda i, j: 2)
        self.assertTrue(self.arm.state()["reach_available"])


class HomeJoints(Base):
    """After "OK HOME" the gate said J4 0.69 deg off: the reply now carries the final joints and the PC compares them with capture_pose.json."""

    def home(self, reply):
        self.arm.set_dry_run(False)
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
        self.assertTrue(any("HOME ended at q = -72.580, -92.670, 41.600" in ln and "pose gate allows 0.1" in ln for ln in lines), lines)

    def test_the_worst_joint_is_named_and_a_full_turn_does_not_count(self):
        last, _ = self.home((False, "ERR HOME not_at_capture_pose err_deg=0.69 q=%s hb_max=0" % self.joints(j4=0.69, j6=-360.0)))
        self.assertEqual((last["off_capture_deg"], last["off_joint"], last["ok"]), (0.69, "J4", False))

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

    def test_state_plan_go_stop_and_the_dry_run_switch_over_http(self):
        st, s = self.req("GET", "/api/arm/state")
        self.assertTrue(s["enabled"] and s["dry_run"])
        st, r = self.req("POST", "/api/arm/plan", {"u": 320, "v": 240, "source": "mask_centroid"})
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["plan"]["source"], "mask_centroid")
        time.sleep(0.25)
        st, r2 = self.req("POST", "/api/arm/go", {"token": r["plan"]["token"]})
        self.assertTrue(r2["ok"] and r2["dry_run"] and not r2["sent"])
        self.assertEqual(self.link.sent, [])
        st, r = self.req("POST", "/api/arm/dry_run", {"on": False})
        self.assertFalse(r["ok"])                                                   # needs the confirm
        self.assertTrue(self.arm.dry_run)
        st, r = self.req("POST", "/api/arm/dry_run", {"on": False, "confirm": True})
        self.assertTrue(r["ok"] and r["dry_run"] is False)
        st, r = self.req("POST", "/api/arm/stop", {})
        self.assertTrue(r["ok"])
        self.assertEqual(self.stop.sent, ["STOP"])
        self.assertEqual(self.req("POST", "/api/arm/plan", {"u": "x"})[0], 400)
        self.assertEqual(self.req("POST", "/api/arm/nothing", {})[0], 404)
        st, s = self.req("GET", "/api/arm/state")
        self.assertFalse(s["dry_run"])

    def test_the_main_page_state_carries_the_arm_block_and_the_page_has_stop_and_space(self):
        self.app.arm_move = None
        self.assertEqual(self.req("GET", "/api/arm/state")[1]["enabled"], False)
        self.assertFalse(self.req("POST", "/api/arm/plan", {"u": 1, "v": 1})[1]["ok"])
        html = self.req("GET", "/")[1].decode()
        js = self.req("GET", "/static/control.js")[1].decode()
        for needle in ('id="arm-stop"', 'id="arm-dry" checked', 'id="arm-cancel"', 'id="arm-lower"', 'id="arm-home"'):
            self.assertIn(needle, html)
        self.assertNotIn("Nothing on this page moves the arm", html + js)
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
