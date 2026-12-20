"""The camera -> robot calibration (calib.py + the /calib routes): depth point, Kabsch fit, the whole flow with a fake pose-gated
camera, a fake arm that reports the TCP the test sets, and a fake robot link. Nothing moves, no robot, no camera."""
import http.client
import json
import math
import os
import sys
import tempfile
import time
import types
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard import calib as C                              # noqa: E402
from or_dashboard import control as CT                           # noqa: E402
from or_dashboard.server import serve                            # noqa: E402
from or_dashboard.tests.helpers import free_port                 # noqa: E402

INTR = {"width": 640, "height": 480, "fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0}
CAPTURE = {"joints_deg": [-72.58, -92.67, 41.6, -37.26, -87.01, 285.42], "saved": "t"}
# the truth the fake world uses: a camera looking down from 450 mm, rotated a little, somewhere in the robot's base frame
TRUE_R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]) @ \
    np.array([[math.cos(0.05), -math.sin(0.05), 0], [math.sin(0.05), math.cos(0.05), 0], [0, 0, 1]])
TRUE_T = np.array([-220.0, 170.0, 480.0])
DOWN = [-2.2, -2.2, 0.0]                                          # a tool orientation (rotation vector), only its constancy matters
PIXELS = [(100, 90), (540, 100), (110, 400), (530, 410), (320, 240), (210, 160), (430, 330), (320, 120)]


def depth_image(extra=None):
    d = np.full((480, 640), 450, np.uint16)
    d[225:255, 305:335] = 410                                     # a raised block (40 mm) in the middle
    return d


class FakeGateCam:
    def __init__(self):
        self.open = True
        self.depth = depth_image()
        self.seq = 5

    def pose_status(self):
        return {"enabled": True, "at_pose": self.open, "reason": "" if self.open else "J5 is 3.49 deg off the capture pose",
                "max_diff_deg": 0.0 if self.open else 3.49}

    def newest(self):
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((480, 640, 3), np.uint8), depth_mm=self.depth, intr=dict(INTR))


class FakeArm:
    ip = "127.0.0.1"

    def __init__(self):
        self.xyz_mm, self.rv, self.jitter_mm = np.zeros(3), list(DOWN), 0.0

    def _row(self, t, i):
        p = self.xyz_mm + np.array([self.jitter_mm * (i % 2), 0, 0])
        return (t, list(p / 1000.0) + list(self.rv))

    def tcp_since(self, t):
        return [self._row(time.time(), i) for i in range(40)]

    def latest_tcp(self):
        t, p = self._row(time.time(), 0)
        return p, t

    def since(self, t):
        return [(time.time(), list(CAPTURE["joints_deg"])) for _ in range(40)]


class FakeRobot:
    def __init__(self, linked=True):
        self.linked, self.sent = linked, []

    def state(self):
        return {"linked": self.linked}

    def gripper(self, word):
        self.sent.append(word)
        return (True, "OK %s pos=228 object=no" % word) if self.linked else (False, "the robot is not connected")


def truth_robot(cam_mm):
    return TRUE_R @ np.array(cam_mm) + TRUE_T


def make(tmp, robot=None, offset=None):
    cam, arm = FakeGateCam(), FakeArm()
    app = C.CalibApp(cam, arm, CAPTURE, tmp, robot=robot, log=lambda s: None, sample_s=0.02,
                     offset_reader=lambda: dict(offset or {"offset_mm": [25.0, 0.0, 200.0], "rotvec": [0, 0, 0], "source": "rtde", "exact": True}))
    return cam, arm, app


def click_all(app, pixels=PIXELS):
    for u, v in pixels:
        app.click(u, v)


def record_all(app, arm, bad=None):
    for p in app.s["points"]:
        xyz = truth_robot(p["cam_mm"])
        if bad and p["id"] in bad:
            xyz = xyz + np.array(bad[p["id"]])
        arm.xyz_mm = xyz
        app.record(p["id"], "grip_cam_pen")


class MathTest(unittest.TestCase):
    def test_camera_point_deprojects_the_median_depth(self):
        d = np.full((480, 640), 450, np.uint16)
        xyz, facts = C.camera_point(d, INTR, 420, 240)
        self.assertAlmostEqual(xyz[0], 100 / 600 * 450, places=3)
        self.assertAlmostEqual(xyz[1], 0.0, places=3)
        self.assertEqual(xyz[2], 450.0)
        self.assertEqual(facts["valid"], 25)

    def test_invalid_depth_and_edges_are_refused(self):
        d = np.full((480, 640), 450, np.uint16)
        d[200:280, 300:340] = 0
        with self.assertRaisesRegex(C.CalibError, "no depth"):
            C.camera_point(d, INTR, 320, 240)
        d = np.full((480, 640), 450, np.uint16)
        d[:, 320:] = 400                                           # a step of 50 mm right through the patch
        with self.assertRaisesRegex(C.CalibError, "jumps"):
            C.camera_point(d, INTR, 321, 240)
        with self.assertRaisesRegex(C.CalibError, "edge"):
            C.camera_point(np.full((480, 640), 450, np.uint16), INTR, 1, 1)
        with self.assertRaisesRegex(C.CalibError, "no depth"):
            C.camera_point(None, INTR, 320, 240)

    def test_kabsch_recovers_a_rigid_transform_without_mirroring(self):
        rng = np.random.default_rng(1)
        P = rng.uniform(-200, 200, (9, 3))
        Q = P @ TRUE_R.T + TRUE_T
        rep = C.fit_report(P, Q)
        self.assertLess(rep["max"], 1e-6)
        self.assertTrue(np.allclose(rep["R"], TRUE_R, atol=1e-9))
        self.assertAlmostEqual(np.linalg.det(rep["R"]), 1.0)
        flat = P.copy()
        flat[:, 2] = 0                                             # all points in one plane must still give a proper rotation
        self.assertAlmostEqual(np.linalg.det(C.kabsch(flat, flat @ TRUE_R.T + TRUE_T)[0]), 1.0)

    def test_an_outlier_is_the_worst_point(self):
        rng = np.random.default_rng(2)
        P = rng.uniform(-200, 200, (8, 3))
        Q = P @ TRUE_R.T + TRUE_T
        Q[3] += np.array([12.0, 0, 0])
        rep = C.fit_report(P, Q)
        self.assertEqual(int(np.argmax(rep["errors"])), 3)
        self.assertGreater(rep["loo"][3], 11.0)                    # without it the others agree, so it stands out at ~12 mm

    def test_orientation_angle(self):
        self.assertAlmostEqual(C.angle_deg(DOWN, DOWN), 0.0, places=6)
        rv = np.array(DOWN)
        rv2 = rv * (np.linalg.norm(rv) + math.radians(5)) / np.linalg.norm(rv)      # 5 deg more rotation about the same axis
        self.assertAlmostEqual(C.angle_deg(DOWN, list(rv2)), 5.0, places=3)


class FlowTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def test_the_whole_flow_saves_a_good_calibration_and_the_test_mode_predicts(self):
        cam, arm, app = make(self.tmp)
        click_all(app)
        self.assertEqual(len(app.s["points"]), 8)
        app.lock_points()
        self.assertTrue(app.s["locked"])
        cam.open = False                                           # the arm leaves the capture pose to touch the stickers
        record_all(app, arm)
        res = app.fit()
        self.assertTrue(res["saved"], res)
        self.assertLess(res["max_mm"], 0.1)
        with open(os.path.join(self.tmp, "camera_to_robot_usb.json"), encoding="utf-8") as fh:
            doc = json.load(fh)
        self.assertTrue(np.allclose(np.array(doc["T_base_cam"])[:3, :3], TRUE_R, atol=1e-4))
        self.assertEqual(doc["tcp_name"], "grip_cam_pen")
        self.assertEqual(doc["tcp_offset_mm"], [25.0, 0.0, 200.0])
        self.assertEqual(doc["capture_pose"]["joints_deg"], CAPTURE["joints_deg"])
        self.assertEqual(len(doc["points"]), 8)
        self.assertTrue(CT.load_calibration(os.path.join(self.tmp, "camera_to_robot_usb.json"))[0])    # the main page can read it
        # test mode: the fingertip is at the truth position of some pixel; the prediction must match
        u, v = 250, 300
        cam_xyz, _ = C.camera_point(cam.depth, INTR, u, v)
        arm.xyz_mm = truth_robot(cam_xyz) + np.array([2.0, -1.0, 0.5])               # the finger is 2 / -1 / 0.5 mm off
        t = app.test(u, v)
        self.assertAlmostEqual(t["diff_mm"][0], 2.0, delta=0.15)
        self.assertAlmostEqual(t["diff_mm"][1], -1.0, delta=0.15)
        self.assertAlmostEqual(t["diff_mm"][2], 0.5, delta=0.15)
        self.assertAlmostEqual(t["xy_mm"], math.hypot(2.0, 1.0), delta=0.2)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, "calib_tests.jsonl")))

    def test_camera_points_only_while_the_gate_is_open(self):
        cam, arm, app = make(self.tmp)
        cam.open = False
        with self.assertRaisesRegex(C.CalibError, "not at the capture pose"):
            app.click(100, 100)
        cam.open = True
        click_all(app)
        cam.open = False
        with self.assertRaisesRegex(C.CalibError, "not at the capture pose"):
            app.lock_points()

    def test_lock_needs_six_points_and_locks_the_list(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:5])
        with self.assertRaisesRegex(C.CalibError, "at least 6"):
            app.lock_points()
        app.click(*PIXELS[5])
        app.lock_points()
        with self.assertRaisesRegex(C.CalibError, "locked"):
            app.click(50, 50)
        with self.assertRaisesRegex(C.CalibError, "Unlock"):
            app.delete(1)
        app.click(60, 60, replace=2)                               # Redo on a point is still possible (gate open)
        self.assertEqual(app.s["points"][1]["u"], 60.0)
        self.assertEqual(len(app.s["points"]), 6)

    def test_delete_renumbers(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:4])
        app.delete(2)
        self.assertEqual([p["id"] for p in app.s["points"]], [1, 2, 3])
        self.assertEqual(app.s["points"][1]["u"], float(PIXELS[2][0]))

    def test_invalid_depth_under_the_click_is_refused(self):
        cam, arm, app = make(self.tmp)
        cam.depth[100:140, 100:140] = 0
        with self.assertRaisesRegex(C.CalibError, "no depth"):
            app.click(120, 120)
        self.assertEqual(app.s["points"], [])

    def test_a_bad_point_blocks_the_save_and_redoing_it_fixes_it(self):
        cam, arm, app = make(self.tmp)
        click_all(app)
        app.lock_points()
        record_all(app, arm, bad={4: [14.0, -6.0, 3.0]})
        res = app.fit()
        self.assertFalse(res["saved"])
        self.assertIn(4, res["bad"])
        self.assertEqual(res["worst"], 4)
        self.assertGreater(res["max_mm"], 5.0)
        self.assertFalse(os.path.exists(os.path.join(self.tmp, "camera_to_robot_usb.json")))
        arm.xyz_mm = truth_robot(app.s["points"][3]["cam_mm"])         # redo point 4 properly
        app.record(4)
        res = app.fit()
        self.assertTrue(res["saved"])
        self.assertTrue(os.path.exists(os.path.join(self.tmp, "camera_to_robot_usb.json")))

    def test_orientation_warning_after_three_degrees(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        self.assertFalse(app.record(1)["warn"])
        rv = np.array(DOWN)
        arm.rv = list(rv * (np.linalg.norm(rv) + math.radians(5)) / np.linalg.norm(rv))
        arm.xyz_mm = truth_robot(app.s["points"][1]["cam_mm"])
        r = app.record(2)
        self.assertTrue(r["warn"])
        self.assertAlmostEqual(r["orient_diff_deg"], 5.0, delta=0.05)

    def test_a_moving_arm_and_a_changed_tcp_are_refused(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        with self.assertRaisesRegex(C.CalibError, "lock the camera points"):
            app.record(1)
        app.lock_points()
        arm.jitter_mm = 3.0
        with self.assertRaisesRegex(C.CalibError, "moving"):
            app.record(1)
        arm.jitter_mm = 0.0
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        app.record(1)
        app.offset_reader = lambda: {"offset_mm": [0.0, 0.0, 174.0], "rotvec": [0, 0, 0], "source": "rtde", "exact": True}
        with self.assertRaisesRegex(C.CalibError, "TCP changed"):
            app.record(2)

    def test_the_session_survives_a_restart_but_not_another_capture_pose(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        _c, _a, again = make(self.tmp)
        self.assertEqual(len(again.s["points"]), 6)
        self.assertTrue(again.s["locked"])
        other = dict(CAPTURE, joints_deg=[-72.73, -92.2, 41.73, -37.45, -83.52, 284.11])
        fresh = C.CalibApp(FakeGateCam(), FakeArm(), other, self.tmp, log=lambda s: None)
        self.assertEqual(fresh.s["points"], [])

    def test_test_mode_needs_a_saved_calibration_made_at_this_pose(self):
        cam, arm, app = make(self.tmp)
        with self.assertRaisesRegex(C.CalibError, "no saved calibration"):
            app.test(300, 200)

    def test_gripper_goes_through_the_robot_link(self):
        robot = FakeRobot()
        _c, _a, app = make(self.tmp, robot=robot)
        self.assertIn("pos=228", app.gripper("GRIP")["reply"])
        with self.assertRaises(C.CalibError):
            app.gripper("NUDGE#z#10#")
        self.assertEqual(robot.sent, ["GRIP"])
        _c, _a, off = make(self.tmp, robot=None)
        with self.assertRaisesRegex(C.CalibError, "no robot link"):
            off.gripper("GRIP")


class HttpTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.robot = FakeRobot()
        self.cam, self.arm, self.calib = make(self.tmp, robot=self.robot)
        self.app = CT.ControlApp(self.cam, None, None)
        self.app.calib = self.calib
        self.port = free_port()
        self.httpd = serve(self.app, "127.0.0.1", self.port)
        import threading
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
        return r.status, data

    def test_page_state_and_clicks(self):
        st, data = self.req("GET", "/calib")
        self.assertEqual(st, 200)
        self.assertIn(b"Camera points", data)
        for name in ("calib.js", "calib.css"):
            self.assertEqual(self.req("GET", "/static/" + name)[0], 200)
        st, data = self.req("GET", "/api/calib/state")
        s = json.loads(data)
        self.assertTrue(s["enabled"])
        self.assertTrue(s["gate"]["at_pose"])
        st, data = self.req("POST", "/api/calib/click", {"u": 320, "v": 240})
        self.assertTrue(json.loads(data)["ok"])
        self.assertEqual(len(json.loads(self.req("GET", "/api/calib/state")[1])["points"]), 1)
        self.assertEqual(self.req("POST", "/api/calib/click", {"u": "x"})[0], 400)
        self.assertEqual(self.req("POST", "/api/calib/nothing", {})[0], 404)

    def test_gripper_needs_the_confirm(self):
        st, data = self.req("POST", "/api/calib/gripper", {"word": "GRIP"})
        self.assertFalse(json.loads(data)["ok"])
        self.assertEqual(self.robot.sent, [])
        st, data = self.req("POST", "/api/calib/gripper", {"word": "GRIP", "confirm": True})
        self.assertTrue(json.loads(data)["ok"])
        st, data = self.req("POST", "/api/calib/gripper", {"word": "SET", "confirm": True})
        self.assertFalse(json.loads(data)["ok"])
        self.assertEqual(self.robot.sent, ["GRIP"])

    def test_without_the_gate_the_page_says_why(self):
        self.app.calib = None
        s = json.loads(self.req("GET", "/api/calib/state")[1])
        self.assertFalse(s["enabled"])
        self.assertIn("capture pose", s["reason"])
        self.assertFalse(json.loads(self.req("POST", "/api/calib/click", {"u": 1, "v": 1})[1])["ok"])


if __name__ == "__main__":
    unittest.main()
