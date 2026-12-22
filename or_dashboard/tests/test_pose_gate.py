"""The wrist camera's pose gate: a frame counts only when every joint is within 0.1 deg of the saved capture pose and the arm
has been standing there. Fake arm + fake camera: no robot, no camera."""
import json
import os
import sys
import tempfile
import threading
import time
import types
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard.camera import pose_gate as G                   # noqa: E402

CAPTURE = [-72.7303, -92.1994, 41.7251, -37.4539, -83.5192, 284.1133]


class FakeArm:
    """Joint readings as if the real-time port streamed them: the joints are `q` since `changed` (before that `prev`)."""
    error = ""

    def __init__(self, q=None):
        self.q, self.prev, self.changed, self.silent = list(q or CAPTURE), list(q or CAPTURE), 0.0, False

    def move_to(self, q):
        self.prev, self.q, self.changed = self.q, list(q), time.time()

    def latest(self):
        return (None, 0.0) if self.silent else (list(self.q), time.time())

    def since(self, t):
        rows = [(t, list(self.prev))] if self.changed > t else []
        return rows + [(max(t, self.changed), list(self.q)), (time.time(), list(self.q))]


class FakeCamera:
    fps = 30.0
    error = ""
    replay = False

    def __init__(self):
        self.seq = 0
        self.lock = threading.Condition()

    def alive(self):
        return True

    def _frame(self):
        return types.SimpleNamespace(seq=self.seq, t=time.time(), color=np.zeros((480, 640, 3), np.uint8), depth_mm=None, intr={})

    def wait_new(self, after_seq, timeout=3.0):
        time.sleep(0.02)
        self.seq = max(self.seq, after_seq) + 1
        return self._frame()

    def newest(self):
        return self._frame()

    def describe(self):
        return {"camera": "fake"}


def off(by, joint=4):
    q = list(CAPTURE)
    q[joint] += by
    return q


class CheckTest(unittest.TestCase):
    def test_at_pose_and_standing(self):
        r = G.check(FakeArm(), CAPTURE, still=0.05, now=time.time() + 0.1)
        self.assertTrue(r["at_pose"], r)
        self.assertEqual(r["max_diff_deg"], 0.0)

    def test_limit_is_a_tenth_of_a_degree_per_joint(self):
        self.assertTrue(G.check(FakeArm(off(0.09)), CAPTURE, still=0.05, now=time.time() + 0.1)["at_pose"])
        r = G.check(FakeArm(off(0.11, joint=5)), CAPTURE, still=0.05, now=time.time() + 0.1)
        self.assertFalse(r["at_pose"])
        self.assertEqual(r["worst"], "J6")
        self.assertIn("J6", r["reason"])

    def test_a_joint_one_full_turn_away_is_the_same_pose(self):
        # HOME takes the turn of wrist 3 nearest to where the arm is: 284.11 and -75.89 are the same pose, not 360 deg apart
        r = G.check(FakeArm(off(-360.0, joint=5)), CAPTURE, still=0.05, now=time.time() + 0.1)
        self.assertTrue(r["at_pose"], r)
        self.assertEqual(r["max_diff_deg"], 0.0)
        r = G.check(FakeArm(off(360.5, joint=5)), CAPTURE, still=0.05, now=time.time() + 0.1)
        self.assertFalse(r["at_pose"])
        self.assertAlmostEqual(r["max_diff_deg"], 0.5, places=2)
        self.assertAlmostEqual(G.joint_diff(179.9, -179.9), -0.2, places=6)

    def test_the_old_capture_pose_3_5_degrees_away_is_refused(self):
        r = G.check(FakeArm(off(3.49)), CAPTURE, now=time.time() + 0.1)
        self.assertFalse(r["at_pose"])
        self.assertAlmostEqual(r["max_diff_deg"], 3.49, places=2)

    def test_just_arrived_is_not_enough(self):
        arm = FakeArm(off(2.0))
        arm.move_to(CAPTURE)                                     # inside the limit only for a moment
        r = G.check(arm, CAPTURE, still=0.3)
        self.assertFalse(r["at_pose"])
        self.assertIn("moving", r["reason"])

    def test_unknown_position_closes_the_gate(self):
        arm = FakeArm()
        arm.silent = True
        arm.error = "cannot read the robot"
        r = G.check(arm, CAPTURE)
        self.assertFalse(r["at_pose"])
        self.assertIn("unknown", r["reason"])


class GateTest(unittest.TestCase):
    def test_frames_pass_only_at_the_pose_and_the_last_good_one_stays(self):
        arm, cam = FakeArm(), FakeCamera()
        gate = G.PoseGate(cam, arm, {"joints_deg": CAPTURE, "saved": "t"}, still=0.05).start()
        try:
            f = gate.wait_new(0, 3.0)
            self.assertIsNotNone(f)
            self.assertTrue(gate.pose_status()["at_pose"])
            arm.move_to(off(1.0))                                 # the arm leaves the pose
            time.sleep(0.2)
            last = gate.newest().seq
            time.sleep(0.3)
            self.assertEqual(gate.newest().seq, last)             # frozen: the last good picture stays
            self.assertIsNone(gate.wait_new(last, 0.2))           # nothing new reaches the detector / 3D
            st = gate.pose_status()
            self.assertFalse(st["at_pose"])
            self.assertTrue(st["enabled"])
            self.assertGreater(gate.dropped, 0)
            arm.move_to(CAPTURE)                                  # back: frames flow again
            self.assertIsNotNone(gate.wait_new(last, 3.0))
        finally:
            gate.close()

    def test_no_frame_before_the_arm_ever_arrives(self):
        gate = G.PoseGate(FakeCamera(), FakeArm(off(5.0)), {"joints_deg": CAPTURE}, still=0.05).start()
        try:
            self.assertIsNone(gate.wait_new(0, 0.3))
            self.assertIsNone(gate.newest())
        finally:
            gate.close()

    def test_other_camera_attributes_pass_through(self):
        gate = G.PoseGate(FakeCamera(), FakeArm(), {"joints_deg": CAPTURE})
        self.assertEqual(gate.fps, 30.0)
        self.assertEqual(gate.describe()["camera"], "fake")
        self.assertTrue(gate.alive())


class FileTest(unittest.TestCase):
    def test_load_capture(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "capture_pose.json")
            self.assertIsNone(G.load_capture(p))                              # missing
            with open(p, "w") as fh:
                fh.write("{not json")
            self.assertIsNone(G.load_capture(p))                              # broken
            with open(p, "w") as fh:
                json.dump({"joints_deg": [1, 2, 3]}, fh)
            self.assertIsNone(G.load_capture(p))                              # not 6 joints
            with open(p, "w") as fh:
                json.dump({"joints_deg": CAPTURE, "saved": "x"}, fh)
            self.assertEqual(G.load_capture(p)["joints_deg"], CAPTURE)


if __name__ == "__main__":
    unittest.main()
