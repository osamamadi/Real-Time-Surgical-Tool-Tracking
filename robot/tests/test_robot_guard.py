"""robot_guard: the gripper may only be asked GET <known word> - never SET / GTO / anything that moves it."""
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))


class GuardTest(unittest.TestCase):
    def test_gripper_guard_sends_only_get_of_known_words(self):
        from robot.robot_guard import SafetyViolation, guarded_gripper_get

        class Conn:
            sent = []

            def sendall(self, b):
                self.sent.append(b)
        c = Conn()
        guarded_gripper_get(c, "POS")
        self.assertEqual(c.sent, [b"GET POS\n"])
        for bad in ("SET", "SET POS 255", "GTO", "pos", "POS 1", ""):
            with self.assertRaises(SafetyViolation):
                guarded_gripper_get(c, bad)
        self.assertEqual(len(c.sent), 1)


if __name__ == "__main__":
    unittest.main()
