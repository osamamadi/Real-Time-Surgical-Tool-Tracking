"""The wrist camera from any arm pose: the still gate, the read-only RTDE pose stream, the camera-to-flange math, what the view warns about,
where the training crop applies, and the page state while the arm moves. All fakes: no robot, no camera (the RTDE server is a local fake)."""
import json
import math
import os
import socket
import struct
import sys
import tempfile
import threading
import time
import types
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import control as CT                           # noqa: E402
from or_dashboard import viewpose as V                           # noqa: E402
from or_dashboard.camera import rtde_pose as RP                  # noqa: E402
from or_dashboard.camera import still_gate as SG                 # noqa: E402
from or_dashboard.detector import Detected, DetectionLoop        # noqa: E402
from or_dashboard.tests.test_arm_move import (CAPTURE_FULL, TABLE_Z, T_CAP, TCP_AT_CAPTURE, TCP_OFFSET, hand_eye_doc,  # noqa: E402
                                              wait_until)
from or_dashboard.tests.test_calib import INTR                   # noqa: E402

Q = [-1.26676, -1.617394, 0.726052, -0.650314, -1.518608, 4.981518]


def sample(t, q=Q, qd=(0.0,) * 6, tcp=TCP_AT_CAPTURE, offset=TCP_OFFSET):
    return {"t": t, "q": list(q), "qd": list(qd), "tcp": list(tcp), "offset": list(offset)}


def still_window(t_end, **kw):
    return [sample(t_end - 0.3 + 0.008 * i, **kw) for i in range(38)]


class FakePose:
    """RtdePose stand-in: 125 Hz of readings up to NOW. `moving` turns the joint speeds on; `lost` stops the stream."""
    error = ""

    def __init__(self):
        self.tcp, self.moving, self.lost, self.never = list(TCP_AT_CAPTURE), False, None, False
        self.q = list(Q)

    def samples(self, t0, t1=None):
        if self.never:
            return []
        t1 = time.time() if t1 is None else t1
        t1 = min(t1, self.lost or t1)
        out, t = [], t0
        while t <= t1:
            out.append(sample(t, q=self.q, qd=(0.2 if self.moving else 0.0,) * 6, tcp=self.tcp))
            t += 0.008
        return out

    def latest_sample(self):
        if self.never:
            return None
        return sample(self.lost or time.time(), q=self.q, tcp=self.tcp)


class FakeCam:
    fps, error = 30.0, ""

    def __init__(self):
        self.seq = 0

    def frame(self, t=None):
        self.seq += 1
        return types.SimpleNamespace(seq=self.seq, t=time.time() if t is None else t, color=np.zeros((480, 640, 3), np.uint8),
                                     depth_mm=None, intr=dict(INTR))

    def wait_new(self, after_seq, timeout=3.0):
        time.sleep(0.02)
        return self.frame()

    def newest(self):
        return self.frame()

    def alive(self):
        return True

    def describe(self):
        return {"camera": "fake", "usb": "2.1", "has_depth": True}


class Stillness(unittest.TestCase):
    def test_all_joint_speeds_zero_for_300_ms_and_the_pose_unchanged(self):
        t = 1000.0
        self.assertEqual(SG.stillness(still_window(t), t), (True, ""))
        w = still_window(t)
        w[5]["qd"][3] = 0.02                                                    # one reading with a speed inside the window
        self.assertEqual(SG.stillness(w, t), (False, "moving"))
        w = still_window(t)
        for s in w[20:]:
            s["tcp"][2] += 0.001                                                # speeds say 0, but the pose changed
        self.assertEqual(SG.stillness(w, t), (False, "moving"))
        self.assertFalse(SG.stillness([], t)[0])
        self.assertFalse(SG.stillness(still_window(t)[25:], t)[0])                # only 0.1 s of readings: not enough
        self.assertFalse(SG.stillness(still_window(t - 0.5), t)[0])               # readings stopped before the picture

    def test_the_gate_passes_only_still_pictures_each_with_the_flange_pose(self):
        cam, pose = FakeCam(), FakePose()
        gate = SG.StillGate(cam, pose)
        self.assertTrue(gate.feed(cam.frame()))
        f = gate.newest()
        self.assertTrue(np.allclose(f.flange, V.flange_matrix(TCP_AT_CAPTURE, TCP_OFFSET)))
        self.assertEqual((f.seq, f.tcp_offset, gate.still_since_seq), (1, TCP_OFFSET, 1))
        self.assertEqual(gate.status(), {"still": True, "have_pose": True, "at_pose": True, "reason": ""})
        pose.moving = True
        self.assertFalse(gate.feed(cam.frame()))
        self.assertEqual(gate.newest().seq, 1)                                   # nothing new reaches the detector
        self.assertEqual(gate.status(), {"still": False, "have_pose": True, "at_pose": True, "reason": "moving"})
        pose.moving = False
        pose.tcp = TCP_AT_CAPTURE[:2] + [0.2] + TCP_AT_CAPTURE[3:]
        self.assertTrue(gate.moved_since(f))                                     # still again, but somewhere else than that picture
        self.assertTrue(gate.feed(cam.frame()))
        self.assertEqual(gate.still_since_seq, 3)                                # older detections are another view
        self.assertFalse(gate.moved_since(gate.newest()))

    def test_without_a_robot_position_it_is_a_plain_camera_and_nothing_has_a_pose(self):
        cam, pose = FakeCam(), FakePose()
        pose.never = True
        for p in (None, pose):
            gate = SG.StillGate(cam, p)
            self.assertTrue(gate.feed(cam.frame()))
            self.assertIsNone(gate.newest().flange)
            self.assertEqual((gate.status()["still"], gate.status()["have_pose"]), (True, False))
        pose.never = False
        gate = SG.StillGate(cam, pose)
        pose.lost = time.time() - 0.5                                             # a short gap: we cannot know the arm is still
        self.assertFalse(gate.feed(cam.frame()))
        self.assertFalse(gate.status()["still"])
        pose.lost = time.time() - 5.0                                             # the robot is off: pictures flow again, without a pose
        self.assertTrue(gate.feed(cam.frame()))
        self.assertIsNone(gate.newest().flange)
        self.assertFalse(gate.status()["have_pose"])

    def test_the_thread_and_the_camera_interface(self):
        gate = SG.StillGate(FakeCam(), FakePose()).start()
        try:
            f = gate.wait_new(0, 3.0)
            self.assertIsNotNone(f)
            self.assertIsNotNone(gate.wait_new(f.seq, 3.0))
            self.assertEqual((gate.fps, gate.alive(), gate.describe()["camera"]), (30.0, True, "fake"))
        finally:
            gate.close()


class FakeRtde(threading.Thread):
    """A local stand-in for the robot's port 30004: records every packet type it receives."""

    def __init__(self):
        super().__init__(daemon=True)
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.types, self.recipe = [], ""
        self.start()

    @staticmethod
    def pack(ptype, payload):
        return struct.pack(">HB", 3 + len(payload), ptype) + payload

    def run(self):
        conn, _ = self.srv.accept()
        with conn:
            conn.settimeout(5)
            try:
                while True:
                    head = RP_exact(conn, 3)
                    size, ptype = struct.unpack(">HB", head)
                    body = RP_exact(conn, size - 3)
                    self.types.append(ptype)
                    if ptype == 86:
                        conn.sendall(self.pack(86, b"\x01"))
                    elif ptype == 79:
                        self.recipe = body[8:].decode()
                        conn.sendall(self.pack(79, b"\x01DOUBLE,VECTOR6D,VECTOR6D,VECTOR6D,VECTOR6D"))
                    elif ptype == 83:
                        conn.sendall(self.pack(83, b"\x01"))
                        for i in range(20):
                            data = b"\x01" + struct.pack(">d", 5.0 + i) + b"".join(struct.pack(">6d", *v) for v in (Q, [0] * 6, TCP_AT_CAPTURE, TCP_OFFSET))
                            conn.sendall(self.pack(85, data))
                            time.sleep(0.008)
            except (OSError, ConnectionError):
                pass


def RP_exact(conn, n):
    from robot.tcp_offset import _exactly
    return _exactly(conn, n)


class Rtde(unittest.TestCase):
    def test_outputs_only_are_set_up_and_read(self):
        robot = FakeRtde()
        pose = RP.RtdePose("127.0.0.1", port=robot.port, log=lambda s: None).start()
        try:
            self.assertTrue(wait_until(lambda: len(pose.samples(0)) >= 20, 5.0))
            s = pose.latest_sample()
            self.assertEqual((s["robot_t"], s["offset"]), (24.0, TCP_OFFSET))
            self.assertTrue(np.allclose(s["q"], Q) and np.allclose(s["tcp"], TCP_AT_CAPTURE))
            self.assertEqual(robot.recipe, "timestamp,actual_q,actual_qd,actual_TCP_pose,tcp_offset")
        finally:
            pose.close()
        self.assertEqual(robot.types[:3], [86, 79, 83])
        self.assertLessEqual(set(robot.types), {86, 79, 83, 80})                  # no input recipe, no data INTO the robot

    def test_a_wrong_package_is_an_error_and_an_unreachable_robot_says_so(self):
        with self.assertRaises(ValueError):
            RP.parse_data(b"\x01" + b"\x00" * 10)
        pose = RP.RtdePose("127.0.0.1", port=1, log=lambda s: None).start()
        try:
            self.assertTrue(wait_until(lambda: "no robot pose" in pose.error, 5.0))
            self.assertIsNone(pose.latest_sample())
        finally:
            pose.close()


class ViewMath(unittest.TestCase):
    def test_camera_to_flange_is_computed_once_and_reproduces_the_calibration_at_the_capture_pose(self):
        doc = hand_eye_doc()
        fc = V.flange_cam_from(doc)
        flange = V.flange_matrix(TCP_AT_CAPTURE, TCP_OFFSET)
        self.assertTrue(np.allclose(flange @ fc, T_CAP, atol=1e-6))
        up = V.flange_matrix(TCP_AT_CAPTURE[:2] + [TCP_AT_CAPTURE[2] + 0.1] + TCP_AT_CAPTURE[3:], TCP_OFFSET)
        self.assertTrue(np.allclose((up @ fc)[:3, 3] - T_CAP[:3, 3], [0, 0, 100], atol=1e-6))       # eye-in-hand: moves with the arm
        d = tempfile.mkdtemp()
        path = os.path.join(d, "hand_eye.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f)
        self.assertTrue(V.store_flange_cam(path, log=lambda s: None))
        with open(path, encoding="utf-8") as f:
            stored = json.load(f)
        self.assertTrue(np.allclose(stored["T_flange_cam"], fc, atol=1e-5))
        self.assertEqual(stored["T_base_cam"], doc["T_base_cam"])
        self.assertEqual(len([n for n in os.listdir(d) if "backup" in n]), 1)           # the old file is kept
        self.assertFalse(V.store_flange_cam(path, log=lambda s: None))                  # once
        with self.assertRaises(V.ViewError):
            V.flange_cam_from(dict(doc, capture_pose={}))

    def view(self, dz_mm=0.0, tilt_deg=0.0, dx_mm=0.0):
        T = T_CAP.copy()
        a = math.radians(tilt_deg)
        T[:3, :3] = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]) @ T_CAP[:3, :3]
        T[:3, 3] += [dx_mm, 0, dz_mm]
        return T

    def test_one_short_warning_too_close_beats_a_different_view(self):
        w = lambda **kw: V.view_warning(self.view(**kw), TABLE_Z, T_CAP)
        self.assertEqual(w(), "")
        self.assertEqual(w(dz_mm=-60.0, dx_mm=80.0, tilt_deg=8.0), "")
        self.assertEqual(w(dz_mm=-150.0), "view differs from training - detection may be weaker")
        self.assertEqual(w(dz_mm=150.0), "view differs from training - detection may be weaker")
        self.assertEqual(w(tilt_deg=25.0), "view differs from training - detection may be weaker")
        self.assertEqual(w(dz_mm=-220.0), "too close - no depth")                     # about 274 mm above the table

    def test_the_training_crop_applies_only_to_the_capture_view(self):
        self.assertTrue(V.is_capture_view(self.view(), T_CAP))
        self.assertTrue(V.is_capture_view(self.view(dz_mm=5.0, tilt_deg=1.0), T_CAP))
        for kw in ({"dz_mm": -100.0}, {"dx_mm": 30.0}, {"tilt_deg": 4.0}):
            self.assertFalse(V.is_capture_view(self.view(**kw), T_CAP), kw)


class CropDetector:
    crop = (39, 31, 604, 387)
    conf = 0.35

    def __init__(self):
        self.calls = []

    def detect(self, bgr, full=False):
        self.calls.append(full)
        return []

    def info(self):
        return {"name": "fake", "loaded": True, "classes": [], "known": [], "warning": "", "error": "", "crop": list(self.crop)}


class OneFrame:
    def __init__(self):
        self.seq = 0

    def wait_new(self, after_seq, timeout=3.0):
        time.sleep(0.02)
        self.seq = after_seq + 1
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((480, 640, 3), np.uint8))


class Crop(unittest.TestCase):
    def test_the_loop_asks_for_the_whole_picture_when_the_view_is_not_the_capture_view(self):
        det, away = CropDetector(), [False]
        loop = DetectionLoop(OneFrame(), det, min_gap=0.01, full_frame=lambda f: away[0]).start()
        try:
            self.assertTrue(wait_until(lambda: len(det.calls) >= 2))
            self.assertEqual(det.calls[-1], False)
            self.assertEqual(loop.result()["crop"], det.crop)
            away[0] = True
            self.assertTrue(wait_until(lambda: det.calls[-1] is True and loop.result()["crop"] is None))
        finally:
            loop.close()


class MovingCam:
    fps, error = 30.0, ""

    def __init__(self):
        self.moving, self.still_since_seq, self.seq = False, 0, 7

    def status(self):
        return {"still": not self.moving, "have_pose": True, "reason": "moving" if self.moving else ""}

    def newest(self):
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((480, 640, 3), np.uint8), depth_mm=None, intr={})

    def alive(self):
        return True

    def describe(self):
        return {"camera": "fake", "usb": "2.1", "has_depth": True}


class FixedLoop:
    """A detection loop that found one tool in frame 5."""

    def __init__(self):
        m = np.zeros((480, 640), bool)
        m[100:120, 100:200] = True
        self.d = Detected(1, "scissors", 0.9, [100, 100, 200, 120], [[100, 100], [200, 100], [200, 120]], m)

    def result(self):
        return {"seq": 5, "t": time.time(), "detections": [self.d.to_json()], "ms": 1.0, "width": 640, "height": 480, "error": "", "crop": None,
                "counts": []}

    def detections(self):
        return [self.d], 5


class WhileMoving(unittest.TestCase):
    def test_boxes_and_click_targets_pause_while_moving_and_old_ones_never_come_back(self):
        cam = MovingCam()
        app = CT.ControlApp(cam, FixedLoop(), CropDetector())
        s = app.state()
        self.assertEqual((s["view"]["moving"], s["overlay"]["cleared"], len(app.shown_tools())), (False, False, 1))
        self.assertEqual(s["total"], 1)
        cam.moving = True
        s = app.state()
        self.assertEqual((s["view"]["moving"], s["overlay"]["cleared"], app.shown_tools()), (True, True, []))
        self.assertEqual(s["total"], 1)                                          # the count stays ("updating")
        cam.moving, cam.still_since_seq = False, 6                                # still again, detection 5 is from before the move
        s = app.state()
        self.assertEqual((s["overlay"]["cleared"], app.shown_tools()), (True, []))


class CaptureGate(unittest.TestCase):
    """Fixed mode (the default): only pictures taken still AT the capture pose count; a lost robot position lets nothing through."""

    def test_only_still_pictures_at_the_capture_pose(self):
        cam, pose = FakeCam(), FakePose()
        gate = SG.StillGate(cam, pose, capture_q_deg=CAPTURE_FULL["joints_deg"])
        self.assertTrue(gate.feed(cam.frame()))
        self.assertEqual(gate.status(), {"still": True, "have_pose": True, "at_pose": True, "reason": ""})
        pose.q = [Q[0], Q[1], Q[2], Q[3] + math.radians(0.69), Q[4], Q[5]]               # the 21 Dec "J4 0.69 deg off"
        self.assertFalse(gate.feed(cam.frame()))
        st = gate.status()
        self.assertEqual((st["still"], st["at_pose"]), (True, False))
        self.assertIn("J4 is 0.69 deg", st["reason"])
        pose.q = Q[:5] + [Q[5] - 2 * math.pi]                                            # a full wrist turn: the same pose
        self.assertTrue(gate.feed(cam.frame()))
        pose.never = True
        self.assertFalse(gate.feed(cam.frame()))
        self.assertEqual((gate.status()["have_pose"], gate.status()["at_pose"]), (False, False))


class StaleAfterReturn(unittest.TestCase):
    def test_old_detections_stay_hidden_until_a_picture_from_the_new_pose_is_in(self):
        cam, pose = FakeCam(), FakePose()
        gate = SG.StillGate(cam, pose, capture_q_deg=CAPTURE_FULL["joints_deg"])
        for _ in range(5):
            gate.feed(cam.frame())
        app = CT.ControlApp(gate, FixedLoop(), CropDetector(), live=cam)
        app.thresholds.set({"scissors": 0.95})
        self.assertEqual(app.shown_tools(), [])
        self.assertEqual(len(app.current_tools()), 1)          # the checks see it although the slider hides it
        pose.moving = True
        gate.feed(cam.frame())
        pose.moving = False                                    # back and still, but no frame from here yet
        self.assertTrue(gate.status()["still"])
        self.assertIsNone(app.current_tools())


class Wiring(unittest.TestCase):
    """The start-up path with a LIVE camera (what runs in the lab; the other start-up test uses the replay camera)."""

    def build(self, *extra):
        import io
        from or_dashboard import __main__ as M
        from or_dashboard.tests.helpers import FakeUsbCam, free_port

        class Cam(FakeUsbCam):
            def close(self):
                pass

        d = tempfile.mkdtemp()
        with open(os.path.join(d, "hand_eye.json"), "w", encoding="utf-8") as f:
            json.dump(hand_eye_doc(), f)
        capture = os.path.join(d, "capture_pose.json")
        with open(capture, "w", encoding="utf-8") as f:
            json.dump(CAPTURE_FULL, f)
        old_open, old_out = M.open_camera, sys.stdout
        M.open_camera, sys.stdout = (lambda a: Cam()), io.StringIO()
        try:
            a, app, httpd, cam, log = M.build(["--no-robot", "--no-model", "--robot-ip", "127.0.0.1", "--port", str(free_port()),
                                               "--rtde-port", str(free_port()), "--data", d, "--calib-dir", d, "--capture-pose", capture,
                                               "--usb-root", os.path.join(d, "raw")] + list(extra))
            out = "\n".join(M.banner(a, app))
        finally:
            M.open_camera, sys.stdout = old_open, old_out
        self.addCleanup(lambda: (httpd.server_close(), app.collector.shutdown(), app.shutdown(), log.close()))
        return app, cam, d, out

    def test_the_default_is_fixed_pose_dry_run_with_the_cycle(self):
        app, cam, d, out = self.build()
        self.assertIsInstance(app.cam, SG.StillGate)
        self.assertEqual(app.cam.capture_q_deg, CAPTURE_FULL["joints_deg"])
        self.assertIs(app.live, cam)                                   # the page: the live camera
        self.assertIsNotNone(app.calib)
        self.assertIsNot(app.calib.cam, app.cam)                       # /calib keeps its own capture-pose gate
        self.assertTrue(app.arm_move.dry_run and app.arm_move.sequences)
        self.assertEqual(app.loop.full_frame, app.arm_move.full_frame)
        self.assertIn("DRY RUN (default): nothing is sent", out)          # no --live: nothing can move
        with open(os.path.join(d, "hand_eye.json"), encoding="utf-8") as f:
            self.assertIn("T_flange_cam", json.load(f))                # stored at start-up
        time.sleep(0.3)
        st = app.state()
        self.assertIsNone(app.cam.newest())                            # no robot position: nothing to detect or plan on
        self.assertEqual((st["view"]["have_pose"], st["view"]["warning"]), (False, "no robot position"))
        self.assertEqual(st["arm_move"]["status"]["text"], "Dry run - No robot position")

    def test_any_pose_is_the_experimental_option(self):
        app, _cam, _d, _out = self.build("--any-pose")
        self.assertIsNone(app.cam.capture_q_deg)
        self.assertFalse(app.arm_move.sequences)
        self.assertTrue(wait_until(lambda: app.cam.newest() is not None, 3.0))       # no robot: still a working camera


if __name__ == "__main__":
    unittest.main()
