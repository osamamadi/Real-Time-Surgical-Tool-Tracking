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
HAND_EYE = "hand_eye.json"


def slurp(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


def tilted(rv, deg):
    """The rotation vector rv turned by `deg` more about its own axis (a pure change of the tool's rotation)."""
    rv = np.array(rv)
    n = np.linalg.norm(rv)
    return list(rv * (n + math.radians(deg)) / n)


def depth_image(extra=None):
    d = np.full((480, 640), 450, np.uint16)
    d[225:255, 305:335] = 410                                     # a raised block (40 mm) in the middle
    return d


class FakeGateCam:
    def __init__(self):
        self.open = True
        self.depth = depth_image()
        self.seq = 5
        self.waits = 0

    def pose_status(self):
        return {"enabled": True, "at_pose": self.open, "reason": "" if self.open else "J5 is 3.49 deg off the capture pose",
                "max_diff_deg": 0.0 if self.open else 3.49}

    def newest(self):
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((480, 640, 3), np.uint8), depth_mm=self.depth, intr=dict(INTR))

    def wait_new(self, after_seq, timeout=3.0):                    # a NEW picture each call, only while the arm is at the pose
        if not self.open:
            return None
        self.waits += 1
        self.seq = max(self.seq, after_seq) + 1
        return self.newest()


class FakeArm:
    ip = "127.0.0.1"

    def __init__(self):
        self.xyz_mm, self.rv, self.jitter_mm = np.zeros(3), list(DOWN), 0.0
        self.live_rv = None

    def _row(self, t, i):
        p = self.xyz_mm + np.array([self.jitter_mm * (i % 2), 0, 0])
        return (t, list(p / 1000.0) + list(self.rv))

    def tcp_since(self, t):
        return [self._row(time.time(), i) for i in range(40)]

    def latest_tcp(self):
        t, p = self._row(time.time(), 0)
        if self.live_rv is not None:
            p = p[:3] + list(self.live_rv)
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
        xyz, facts = C.camera_point([d, d, d], INTR, 420, 240)                 # three pictures pooled
        self.assertEqual((facts["frames"], facts["valid"], facts["of"]), (3, 75, 75))
        self.assertEqual(facts["valid_share"], 1.0)

    def test_the_median_is_taken_over_window_and_pictures(self):
        pics = []
        for k in range(10):
            d = np.full((480, 640), 450, np.uint16)
            d[238:243, 318:323] += k                                      # 450 .. 459 mm, a different value in each picture
            pics.append(d)
        xyz, facts = C.camera_point(pics, INTR, 320, 240)
        self.assertEqual(xyz[2], 454.5)
        self.assertEqual(facts["frames"], 10)
        self.assertGreater(facts["sd_mm"], 2.0)

    def test_the_no_depth_strip_and_the_80_percent_rule(self):
        d = np.full((480, 640), 450, np.uint16)
        with self.assertRaisesRegex(C.CalibError, "no depth in the left 95 px"):
            C.camera_point(d, INTR, 94, 240)
        C.camera_point(d, INTR, 95, 240)                                   # the first column that is allowed
        d = np.full((480, 640), 450, np.uint16)
        d[238:243, 318] = 0                                                # 5 of 25 missing = exactly 80 % valid: allowed
        C.camera_point(d, INTR, 320, 240)
        d[238, 319] = 0                                                    # 6 of 25 missing = 76 % valid
        with self.assertRaisesRegex(C.CalibError, "76%"):
            C.camera_point(d, INTR, 320, 240)
        pics = [np.full((480, 640), 450, np.uint16) for _ in range(10)]
        for x in pics[:2]:
            x[238:243, 318:323] = 0                                        # 2 of 10 pictures empty there = 80 % over all pictures
        C.camera_point(pics, INTR, 320, 240)
        pics[2][238:243, 318:323] = 0                                      # 3 of 10 empty = 70 %
        with self.assertRaisesRegex(C.CalibError, "70%"):
            C.camera_point(pics, INTR, 320, 240)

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

    def test_tilt_is_the_angle_between_tool_z_and_base_minus_z(self):
        self.assertAlmostEqual(C.tilt_deg([0, 0, 0]), 180.0, places=6)            # identity: tool Z = base +Z = straight UP
        self.assertAlmostEqual(C.tilt_deg([math.pi, 0, 0]), 0.0, places=5)        # turned 180 deg about X: tool Z = base -Z
        self.assertAlmostEqual(C.tilt_deg([math.pi - math.radians(10), 0, 0]), 10.0, places=4)
        self.assertAlmostEqual(C.tilt_deg([math.pi / 2, 0, 0]), 90.0, places=5)

    def test_flange_pose_is_the_tcp_pose_moved_back_by_the_offset(self):
        pose = [-0.2, 0.17, 0.27, math.pi, 0.0, 0.0]                              # the tool points down; a 200 mm tool
        fl = C.flange_from_tcp(pose, [0.0, 0.0, 200.0], [0.0, 0.0, 0.0])
        self.assertTrue(np.allclose(fl[:3], [-0.2, 0.17, 0.27 + 0.2], atol=1e-9))   # the flange is 200 mm higher (tool Z is down)
        self.assertTrue(np.allclose(C.flange_from_tcp(pose, [0, 0, 0], [0, 0, 0]), pose, atol=1e-9))

    def test_leave_one_out_shows_the_bad_point(self):
        rng = np.random.default_rng(3)
        P = rng.uniform(-200, 200, (8, 3))
        Q = P @ TRUE_R.T + TRUE_T
        Q[5] += np.array([0.0, 0.0, 9.0])
        rep = C.fit_report(P, Q)
        self.assertEqual(int(np.argmin(rep["loo_max"])), 5)                       # without point 5 the rest agree again
        self.assertLess(min(rep["loo_max"]), 1e-6)
        self.assertGreater(min(x for i, x in enumerate(rep["loo_max"]) if i != 5), 3.0)
        self.assertEqual(rep["resid"].shape, (8, 3))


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
        with open(os.path.join(self.tmp, HAND_EYE), encoding="utf-8") as fh:
            doc = json.load(fh)
        self.assertTrue(np.allclose(np.array(doc["T_base_cam"])[:3, :3], TRUE_R, atol=1e-4))
        self.assertEqual(doc["tcp_name"], "grip_cam_pen")
        self.assertEqual(doc["tcp_offset_mm"], [25.0, 0.0, 200.0])
        self.assertEqual(doc["capture_pose"]["joints_deg"], CAPTURE["joints_deg"])
        self.assertEqual(len(doc["points"]), 8)
        self.assertTrue(CT.load_calibration(os.path.join(self.tmp, HAND_EYE))[0])    # the main page can read it
        # test mode: click a pixel at the capture pose -> predicted x, y, z; touch the spot -> Compare
        u, v = 250, 300
        cam_xyz, _ = C.camera_point(cam.depth, INTR, u, v)
        cam.open = True
        pend = app.predict(u, v)
        self.assertTrue(np.allclose(pend["predicted_mm"], truth_robot(cam_xyz), atol=0.1))
        self.assertEqual(app.state()["pending"]["n"], pend["n"])
        with self.assertRaisesRegex(C.CalibError, "still at the capture pose"):
            app.compare()                                                           # nothing was touched yet
        cam.open = False
        arm.xyz_mm = truth_robot(cam_xyz) + np.array([2.0, -1.0, 0.5])               # the finger is 2 / -1 / 0.5 mm off
        t = app.compare()
        self.assertAlmostEqual(t["diff_mm"][0], 2.0, delta=0.15)
        self.assertAlmostEqual(t["diff_mm"][1], -1.0, delta=0.15)
        self.assertAlmostEqual(t["diff_mm"][2], 0.5, delta=0.15)
        self.assertAlmostEqual(t["xy_mm"], math.hypot(2.0, 1.0), delta=0.2)
        self.assertAlmostEqual(t["z_mm"], 0.5, delta=0.15)
        self.assertIsNone(app.state()["pending"])                                   # one Compare per prediction
        with self.assertRaisesRegex(C.CalibError, "click a pixel first"):
            app.compare()
        self.assertEqual(len(app.state()["tests"]), 1)
        self.assertTrue(os.path.exists(os.path.join(self.tmp, "calib_tests.jsonl")))
        # the saved file carries what the hand-eye users need
        self.assertEqual(doc["reference_orientation"]["rotvec"], [round(x, 4) for x in DOWN])
        self.assertEqual(doc["reference_orientation"]["point"], 1)
        self.assertEqual(doc["tcp_offset_mm"], [25.0, 0.0, 200.0])
        self.assertAlmostEqual(doc["table_z_mm"], np.mean([p["robot_mm"][2] for p in doc["points"]]), places=1)
        self.assertGreater(doc["points"][0]["flange_pose"][2], doc["points"][0]["tcp_pose"][2])
        self.assertTrue(doc["saved"] and doc["capture_pose"] and doc["intrinsics"])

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
            app.click(150, 50)
        with self.assertRaisesRegex(C.CalibError, "Unlock"):
            app.delete(1)
        app.click(150, 60, replace=2)                              # Redo on a point is still possible (gate open)
        self.assertEqual(app.s["points"][1]["u"], 150.0)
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
        with self.assertRaisesRegex(C.CalibError, "depth reading"):
            app.click(120, 120)
        self.assertEqual(app.s["points"], [])

    def test_a_click_takes_ten_pictures_and_refuses_the_no_depth_strip(self):
        cam, arm, app = make(self.tmp)
        app.click(320, 240)
        self.assertEqual(cam.waits, 10)
        self.assertEqual(app.s["points"][0]["depth"]["frames"], 10)
        before = cam.waits
        with self.assertRaisesRegex(C.CalibError, "left 95 px"):
            app.click(60, 240)
        self.assertEqual(cam.waits, before)                         # refused at once, no pictures taken
        self.assertEqual(len(app.s["points"]), 1)

    def test_the_arm_leaving_the_pose_during_the_pictures_refuses_the_point(self):
        cam, arm, app = make(self.tmp)
        orig = cam.wait_new
        def leave(after, timeout=3.0):
            f = orig(after, timeout)
            if cam.waits == 4:
                cam.open = False
            return f
        cam.wait_new = leave
        with self.assertRaisesRegex(C.CalibError, "capture pose"):
            app.click(320, 240)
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
        self.assertFalse(os.path.exists(os.path.join(self.tmp, HAND_EYE)))
        arm.xyz_mm = truth_robot(app.s["points"][3]["cam_mm"])         # redo point 4 properly
        app.record(4)
        res = app.fit()
        self.assertTrue(res["saved"])
        self.assertTrue(os.path.exists(os.path.join(self.tmp, HAND_EYE)))

    def test_every_robot_point_keeps_the_full_pose_flange_offset_and_time(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        r = app.record(1, "grip_cam_pen")
        self.assertEqual(r["tcp_pose"][:3], [round(v / 1000.0, 6) for v in arm.xyz_mm])
        self.assertEqual(r["tcp_pose"][3:], [round(v, 6) for v in DOWN])
        self.assertEqual(r["tcp_offset_mm"], [25.0, 0.0, 200.0])
        self.assertEqual(r["tcp_offset_rotvec"], [0, 0, 0])
        exp = C.flange_from_tcp(r["tcp_pose"], r["tcp_offset_mm"], r["tcp_offset_rotvec"])
        self.assertTrue(np.allclose(r["flange_pose"], exp, atol=1e-5))
        self.assertGreater(np.linalg.norm(np.array(r["flange_pose"][:3]) - np.array(r["tcp_pose"][:3])), 0.19)
        self.assertIsInstance(r["time"], float)
        self.assertRegex(r["time_iso"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d")
        self.assertAlmostEqual(r["tilt_deg"], C.tilt_deg(DOWN), places=2)
        self.assertEqual(r["tcp_name"], "grip_cam_pen")
        with open(app.session_path, encoding="utf-8") as fh:                        # and it is on disk
            self.assertIn("flange_pose", json.load(fh)["robot"]["1"])

    def test_a_tool_rotation_of_more_than_one_degree_from_point_1_blocks_record_until_you_say_anyway(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        with self.assertRaisesRegex(C.CalibError, "point 1 first"):
            app.record(2)                                                           # point 1 is the reference
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        self.assertFalse(app.record(1)["warn"])
        arm.xyz_mm = truth_robot(app.s["points"][1]["cam_mm"])
        arm.rv = tilted(DOWN, 0.9)
        r = app.record(2)                                                           # 0.9 deg: fine
        self.assertFalse(r["warn"])
        self.assertAlmostEqual(r["orient_diff_deg"], 0.9, delta=0.02)
        arm.xyz_mm = truth_robot(app.s["points"][2]["cam_mm"])
        arm.rv = tilted(DOWN, 1.2)
        with self.assertRaises(C.TiltBlocked) as cm:
            app.record(3)
        self.assertIn("1.2", str(cm.exception))
        self.assertNotIn("3", app.s["robot"])                                       # nothing was stored
        r = app.record(3, anyway=True)
        self.assertTrue(r["override"] and r["warn"])
        self.assertAlmostEqual(r["orient_diff_deg"], 1.2, delta=0.02)
        self.assertTrue(app.state()["robot"]["3"]["warn"])

    def test_the_live_value_shows_both_tilt_numbers_before_record(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        live = app.state()["live_tcp"]
        self.assertIsNone(live["orient_diff_deg"])                                   # no point 1 yet
        self.assertAlmostEqual(live["tilt_deg"], C.tilt_deg(DOWN), places=2)
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        app.record(1)
        arm.live_rv = tilted(DOWN, 2.0)
        live = app.state()["live_tcp"]
        self.assertAlmostEqual(live["orient_diff_deg"], 2.0, delta=0.02)
        self.assertEqual(app.state()["limits"]["tilt_limit_deg"], 1.0)

    def test_clear_robot_points_keeps_the_camera_points_locked(self):
        cam, arm, app = make(self.tmp)
        click_all(app, PIXELS[:6])
        app.lock_points()
        arm.xyz_mm = truth_robot(app.s["points"][0]["cam_mm"])
        app.record(1)
        self.assertEqual(app.clear_robot(), 1)
        self.assertEqual(app.s["robot"], {})
        self.assertTrue(app.s["locked"])
        self.assertEqual(len(app.s["points"]), 6)
        _c, _a, again = make(self.tmp)                                               # also on disk
        self.assertTrue(again.s["locked"] and again.s["robot"] == {})
        app.unlock()                                                                 # the camera points are cleared separately
        self.assertIsNone(app.s["locked"])

    def test_the_fit_shows_xy_and_z_residuals_and_leave_one_out(self):
        cam, arm, app = make(self.tmp)
        click_all(app)
        app.lock_points()
        record_all(app, arm, bad={4: [3.0, 4.0, 2.0]})
        res = app.fit()
        row = [r for r in res["rows"] if r["id"] == 4][0]
        self.assertGreater(row["xy_mm"], row["z_mm"])
        self.assertGreater(row["z_mm"], 0.3)
        self.assertEqual(res["best_drop"], 4)                                        # dropping point 4 makes the others agree
        self.assertLess(row["loo_max_mm"], 0.1)
        self.assertGreater(res["max_xy_mm"], 2.0)
        self.assertTrue(res["saved"])                                                # 5.4 mm of error spread over a fit: still <= 5

    def test_nothing_is_saved_over_5_mm_or_with_fewer_than_6_points_and_the_old_file_is_backed_up(self):
        cam, arm, app = make(self.tmp)
        click_all(app)
        app.lock_points()
        record_all(app, arm)
        res = app.fit()
        self.assertTrue(res["saved"])
        self.assertIsNone(res["backup"])                                             # there was no old file
        first = slurp(os.path.join(self.tmp, HAND_EYE))
        res = app.fit()
        self.assertTrue(res["saved"])
        backups = [n for n in os.listdir(self.tmp) if n.startswith("hand_eye_backup_")]
        self.assertEqual(len(backups), 1)
        self.assertEqual(slurp(os.path.join(self.tmp, backups[0])), first)
        self.assertEqual(res["backup"], os.path.join(self.tmp, backups[0]))
        res = app.fit()                                                              # a third save in the same second: a second backup
        self.assertEqual(len([n for n in os.listdir(self.tmp) if n.startswith("hand_eye_backup_")]), 2)
        app.clear_robot()
        record_all(app, arm, bad={2: [30.0, 0, 0]})
        before = slurp(os.path.join(self.tmp, HAND_EYE))
        res = app.fit()
        self.assertFalse(res["saved"])                                               # 30 mm off: refused, file untouched
        self.assertEqual(slurp(os.path.join(self.tmp, HAND_EYE)), before)
        app.clear_robot()
        record_all(app, arm)
        for pid in (5, 6, 7, 8):
            app.s["robot"].pop(str(pid))
        with self.assertRaisesRegex(C.CalibError, "at least 6"):
            app.fit()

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
            app.predict(300, 200)
        with self.assertRaisesRegex(C.CalibError, "no saved calibration"):
            app.compare()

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

    def test_clear_robot_needs_the_confirm_and_a_tilt_block_is_marked(self):
        for u, v in PIXELS[:6]:
            self.req("POST", "/api/calib/click", {"u": u, "v": v})
        self.assertTrue(json.loads(self.req("POST", "/api/calib/lock", {})[1])["ok"])
        self.arm.xyz_mm = truth_robot(self.calib.s["points"][0]["cam_mm"])
        self.assertTrue(json.loads(self.req("POST", "/api/calib/record", {"id": 1})[1])["ok"])
        self.arm.rv = tilted(DOWN, 3.0)
        r = json.loads(self.req("POST", "/api/calib/record", {"id": 2})[1])
        self.assertFalse(r["ok"])
        self.assertTrue(r["tilt_blocked"])
        r = json.loads(self.req("POST", "/api/calib/record", {"id": 2, "anyway": True})[1])
        self.assertTrue(r["ok"])
        self.assertTrue(r["point"]["override"])
        self.assertFalse(json.loads(self.req("POST", "/api/calib/clear_robot", {})[1])["ok"])
        self.assertEqual(len(self.calib.s["robot"]), 2)
        r = json.loads(self.req("POST", "/api/calib/clear_robot", {"confirm": True})[1])
        self.assertTrue(r["ok"] and r["cleared"] == 2)
        self.assertTrue(json.loads(self.req("GET", "/api/calib/state")[1])["locked"])

    def test_without_the_gate_the_page_says_why(self):
        self.app.calib = None
        s = json.loads(self.req("GET", "/api/calib/state")[1])
        self.assertFalse(s["enabled"])
        self.assertIn("capture pose", s["reason"])
        self.assertFalse(json.loads(self.req("POST", "/api/calib/click", {"u": 1, "v": 1})[1])["ok"])


if __name__ == "__main__":
    unittest.main()
