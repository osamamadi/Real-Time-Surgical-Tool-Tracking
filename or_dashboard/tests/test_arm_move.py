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
    return {"saved": "2026-12-21T14:09:13", "T_base_cam": T.tolist(), "n_points": len(cam_pts), "max_mm": 2.5, "table_z_mm": -14.14, "tcp_offset_mm": [25.0, 0.0, 200.0],
            "reference_orientation": {"point": 1, "rotvec": [2.1774, 2.2573, -0.0857]}, "capture_pose": capture,
            "points": [{"id": i, "robot_mm": [round(float(x), 2) for x in truth_robot(p)]} for i, p in enumerate(cam_pts, 1)]}


class AgedCam(FakeGateCam):
    def __init__(self):
        super().__init__()
        self.age = 0.0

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
        self.sent, self.hold, self.release, self.reply = [], False, threading.Event(), None

    def state(self):
        return {"linked": self.linked, "playing": self.playing, "script": self.script}

    def motion(self, cmd, timeout=90.0):
        self.sent.append(cmd)
        if self.hold:
            self.release.wait(10)
        if self.reply is not None:
            return self.reply
        word = cmd.split("#")[0]
        return True, "OK " + word + (" x=0 y=0" if word == "MOVEABOVE" else "")


class FakeStop:
    def __init__(self, connected=True):
        self.ok, self.sent, self.error = connected, [], ""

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
        self.cam.age = 0.8
        with self.assertRaisesRegex(AM.ArmError, "old"):
            self.arm.plan(320, 240)
        self.cam.age = 0.2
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
        self.cam.age = 0.9
        with self.assertRaisesRegex(AM.ArmError, "old"):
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
