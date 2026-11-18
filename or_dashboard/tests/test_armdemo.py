"""/arm Robot demo, stage A, against the fake v4 robot: HOVER + HOME only, the monitor is locked out."""
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard.armdemo import ArmDemo                     # noqa: E402
from or_dashboard.monitor import Monitor                     # noqa: E402
from or_dashboard.sources import LookLog, RobotSource        # noqa: E402
from or_dashboard.store import Store                         # noqa: E402
from or_dashboard.tests.test_armguide import FakeRobotV3, lab_sim   # noqa: E402
from or_dashboard.tests.test_robot import FakeDashboard, free_port, wait_for   # noqa: E402

KIT = [{"name": "scissors", "type": 1, "count": 1}, {"name": "stick", "type": 2, "count": 1},
       {"name": "round box", "type": 3, "count": 1}]


class Demo(unittest.TestCase):
    def setUp(self):
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(os.path.join(tempfile.mkdtemp(), "looks.txt"))
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        self.robot = FakeRobotV3(self.robot_port, lab_sim(), version="v4-monitor", move_time=0.05)
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["ready"] and self.src.version == "v4-monitor"))
        store = Store(":memory:")
        store.save_kit(KIT)
        self.mon = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        self.arm = ArmDemo(self.src, self.mon, countdown=0.0, hold=0.1)
        self.mon.arm = self.arm

    def tearDown(self):
        self.src.close()
        self.dash.close()
        self.log.close()

    def idle(self):
        return wait_for(lambda: not self.arm.busy and self.arm.press is None, 10)

    def look(self):
        self.assertTrue(self.arm.look()[0])
        self.assertTrue(self.idle())

    def test_opening_the_demo_stops_watching_and_locks_the_monitor(self):
        self.mon.start()
        self.mon.step()
        self.assertEqual(self.mon.phase, "watching")
        self.arm.enter()
        self.assertEqual(self.mon.phase, "stopped")
        ok, err = self.mon.start()
        self.assertFalse(ok)
        self.assertIn("Robot demo is open", err)

    def test_look_choose_pick_goes_above_and_back_with_hover_and_home_only(self):
        self.arm.enter()
        self.look()
        self.assertTrue(any(t["ok"] for t in self.arm.tools), self.arm.tools)
        t = next(t for t in self.arm.tools if t["ok"])
        self.assertTrue(self.arm.choose(t["type"])[0])
        n = len(self.robot.got)
        ok, err = self.arm.pick()
        self.assertTrue(ok, err)
        self.assertTrue(self.idle())
        self.assertEqual(self.robot.got[n:], ["HOVER#%d#L%d#" % (t["k"], self.robot.look_id), "HOME"])
        self.assertFalse(self.arm.away)
        self.assertTrue(set(self.robot.got) <= {"LOCATE", "HOVER#%d#L%d#" % (t["k"], self.robot.look_id), "HOME"})
        self.assertTrue(self.arm.back()[0])               # already at the camera pose: no motion, demo closed
        self.assertFalse(self.arm.active)
        self.assertEqual(self.robot.got[-1], "HOME")
        self.assertTrue(self.mon.start()[0], "monitor can start again")

    def test_out_of_reach_and_unclear_tools_send_nothing(self):
        self.arm.enter()
        self.look()
        t = next(t for t in self.arm.tools if t["ok"])
        self.arm.choose(t["type"])
        t["x"] = -430.0                                    # beyond 400 mm
        n = len(self.robot.got)
        ok, err = self.arm.pick()
        self.assertFalse(ok)
        self.assertIn("Out of reach", err)
        t["ok"] = False
        self.assertFalse(self.arm.choose(t["type"])[0], "not seen clearly: cannot be chosen")
        self.assertEqual(len(self.robot.got), n)

    def test_stop_during_the_hold_leaves_the_arm_above_and_locks_watching(self):
        self.arm.hold = 1.0
        self.arm.enter()
        self.look()
        t = next(t for t in self.arm.tools if t["ok"])
        self.arm.choose(t["type"])
        self.assertTrue(self.arm.pick()[0])
        self.assertTrue(wait_for(lambda: self.robot.hovered, 5))
        self.arm.stop()
        self.assertTrue(self.idle())
        self.assertNotEqual(self.robot.got[-1], "HOME", "STOP: no further move")
        self.assertTrue(self.arm.away)
        self.assertFalse(self.arm.look()[0], "Look refused while the arm is away")
        self.assertFalse(self.mon.start()[0])
        self.assertTrue(self.arm.back()[0])                # Back to camera: HOME
        self.assertTrue(self.idle())
        self.assertEqual(self.robot.got[-1], "HOME")
        self.assertFalse(self.arm.away)


if __name__ == "__main__":
    unittest.main()
