"""A short gap in the robot's position readings is not a movement: the detection that is being worked out still counts (18 s at TRAY, 30 Dec 2026)."""
import unittest
from types import SimpleNamespace

from or_dashboard.camera.still_gate import StillGate

Q = [0.1, -1.0, 0.5, -0.6, -1.5, -2.1]


class Pose:
    error = ""

    def __init__(self):
        self.rows = []

    def add(self, t0, t1, q=Q, qd=0.0):
        n = int(round((t1 - t0) / 0.02))
        self.rows += [{"t": t0 + 0.02 * i, "q": list(q), "qd": [qd] * 6, "tcp": [0.1, 0.2, 0.3, 0.0, 3.1, 0.0], "offset": [0.0, 0.0, 0.2]} for i in range(n)]

    def samples(self, a, b):
        return [r for r in self.rows if r["t"] >= a and (b is None or r["t"] <= b)]

    def latest_sample(self):
        return self.rows[-1]


class Gap(unittest.TestCase):
    def setUp(self):
        self.pose, self.now = Pose(), 0.0
        self.gate = StillGate(None, self.pose, clock=lambda: self.now)
        self.seq = 0

    def frame(self, t):
        self.now, self.seq = t, self.seq + 1
        return self.gate.feed(SimpleNamespace(t=t, seq=self.seq))

    def test_a_gap_keeps_the_detections(self):
        self.pose.add(0.0, 1.0)
        self.assertTrue(self.frame(0.9))
        self.assertFalse(self.frame(1.3), "no readings: this frame does not count")
        self.pose.add(1.4, 2.2)
        self.assertTrue(self.frame(2.0))
        self.assertEqual(self.gate.still_since_seq, 1)

    def test_a_movement_does_not(self):
        self.pose.add(0.0, 1.0)
        self.frame(0.9)
        self.frame(1.3)
        self.pose.add(1.4, 1.6, qd=0.2)
        self.pose.add(1.6, 2.4)
        self.assertTrue(self.frame(2.2))
        self.assertEqual(self.gate.still_since_seq, 3)

    def test_standing_somewhere_else_or_a_long_gap_does_not(self):
        for other, back in (([v + 0.01 for v in Q], 1.4), (Q, 3.6)):
            self.setUp()
            self.pose.add(0.0, 1.0)
            self.frame(0.9)
            self.frame(1.3)
            self.pose.add(back, back + 1.0, q=other)
            self.assertTrue(self.frame(back + 0.8))
            self.assertEqual(self.gate.still_since_seq, 3)


if __name__ == "__main__":
    unittest.main()
