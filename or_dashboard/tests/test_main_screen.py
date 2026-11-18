"""The merged main screen: watch + the brain's plan + Grab, against the fake v4 robot over a real socket."""
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from brain import Brain, Detection                           # noqa: E402
from sim.benchmark import or_kit_specs                       # noqa: E402

from or_dashboard.monitor import Monitor                     # noqa: E402
from or_dashboard.sources import LookLog, RobotSource        # noqa: E402
from or_dashboard.store import Store                         # noqa: E402
from or_dashboard.tests.test_armguide import FakeRobotV3     # noqa: E402
from or_dashboard.tests.test_robot import FakeDashboard, free_port, wait_for   # noqa: E402

KIT = [{"name": "scissors", "type": 1, "count": 1}, {"name": "stick", "type": 2, "count": 1},
       {"name": "round box", "type": 3, "count": 1}]


def tray():
    """Three tools apart, all 200-400 mm from the base (or_kit shapes: 1 scissors, 2 stick, 3 round box)."""
    return {1: Detection(1, -340.0, -120.0, 8.0, 0.0), 2: Detection(2, -300.0, 90.0, 8.0, 90.0),
            3: Detection(3, -230.0, -10.0, 27.0, 0.0)}


class Camera:
    """What the fake robot's Eyes sees: the tools in `tools` (a dict the test changes)."""

    def __init__(self):
        self.tools = tray()

    def observe(self):
        return [Detection(d.type, d.x, d.y, d.z, d.yaw) for d in self.tools.values()]


def brain():
    b = Brain(mode="human")
    b.lib.specs.update(or_kit_specs())
    return b


class MainScreen(unittest.TestCase):
    def setUp(self):
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(os.path.join(tempfile.mkdtemp(), "looks.txt"))
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        self.cam = Camera()
        self.robot = FakeRobotV3(self.robot_port, self.cam, version="v4-monitor", move_time=0.02)
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["ready"] and self.src.version == "v4-monitor"))
        store = Store(":memory:")
        store.save_kit(KIT)
        self.m = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[], make_brain=brain,
                         hold=0.05)
        self.m.lib.specs.update(or_kit_specs())

    def tearDown(self):
        self.src.close()
        self.dash.close()
        self.log.close()

    def run_looks(self, n):
        for _ in range(n):
            self.m.step()

    def state(self, name):
        return next(t for t in self.m.snapshot()["tools"] if t["name"] == name)["state"]

    def test_the_plan_is_the_brains_and_drops_a_tool_that_left(self):
        self.m.start()
        self.run_looks(3)
        s = self.m.snapshot()
        self.assertEqual(len(s["plan"]), 3)
        self.assertEqual([r["n"] for r in s["plan"]], [1, 2, 3])
        first = s["plan"][0]["name"]
        typ = next(it["type"] for it in KIT if it["name"] == first)
        del self.cam.tools[typ]                         # taken WITHOUT a Grab
        self.run_looks(3)
        s = self.m.snapshot()
        self.assertNotIn(first, [r["name"] for r in s["plan"]])
        self.assertEqual([r["n"] for r in s["plan"]], [1, 2])
        self.assertEqual(self.state(first), "missing")
        self.assertEqual([x["name"] for x in s["missing"]], [first])
        self.assertEqual(s["out"], [])

    def test_grab_hovers_comes_back_watching_resumes_and_the_tool_is_out_not_missing(self):
        self.m.start()
        self.run_looks(3)
        s = self.m.snapshot()
        self.assertTrue(s["grab"]["enabled"], s["grab"])
        name = s["grab"]["name"]
        n = len(self.robot.got)
        self.assertTrue(self.m.grab()[0])
        self.m.step()                                   # countdown 0: the Grab sequence runs
        sent = self.robot.got[n:]
        self.assertTrue(sent[0].startswith("HOVER#") and sent[1] == "HOME", sent)
        self.assertEqual(self.m.phase, "watching")
        typ = next(it["type"] for it in KIT if it["name"] == name)
        del self.cam.tools[typ]                         # the person takes it after the arm is back
        self.run_looks(3)
        self.assertEqual(self.state(name), "out")
        s = self.m.snapshot()
        self.assertEqual(s["out"], [name])
        self.assertEqual(s["missing"], [])
        self.assertFalse([e for e in self.m.events if e["kind"] == "missing"])
        self.assertEqual(s["count"]["on"], 2)

    def test_automatic_looks_never_move_the_arm(self):
        self.m.start()
        self.run_looks(12)
        self.assertEqual(self.robot.got[0], "LOCATE")
        self.assertTrue(set(self.robot.got[1:]) <= {"WATCH"}, self.robot.got)

    def test_grab_is_greyed_with_a_reason(self):
        self.cam.tools = {2: Detection(2, -300.0, 90.0, 8.0, 90.0)}        # only the stick: it is plan step 1
        self.m.start()
        self.run_looks(3)
        self.assertEqual(self.m.snapshot()["plan"][0]["name"], "stick")
        self.assertTrue(self.m.snapshot()["grab"]["enabled"])
        d = self.cam.tools[2]
        d.x -= 10.0                                     # it moved 10 mm since the last look
        self.run_looks(1)
        self.assertEqual(self.m.snapshot()["grab"]["why"], "not steady")
        d.x, d.y = -430.0, 20.0                         # 430 mm from the base
        self.run_looks(2)
        self.assertEqual(self.m.snapshot()["plan"][0]["name"], "stick")
        self.assertEqual(self.m.snapshot()["grab"]["why"], "out of reach")
        d.x, d.y = -300.0, 90.0
        self.run_looks(2)
        self.src.version = "v3-armguide-old"
        self.assertEqual(self.m.snapshot()["grab"]["why"], "no arm script")

    def test_check_by_eye_greys_grab(self):
        self.cam.tools = {1: Detection(1, -320.0, 0.0, 8.0, 0.0), 2: Detection(2, -320.0, 0.0, 8.0, 90.0)}
        self.m.start()                                  # scissors and stick crossing, same height: order unclear
        self.run_looks(3)
        s = self.m.snapshot()
        self.assertTrue(s["plan"][0]["unsure"], s["plan"])
        self.assertEqual(s["plan"][0]["reason"], "check by eye")
        self.assertEqual((s["grab"]["enabled"], s["grab"]["why"]), (False, "check by eye"))

    def test_cancel_on_the_countdown_sends_nothing_and_keeps_watching(self):
        self.m.countdown = 5.0
        self.m.start()
        self.m.due = 0.0
        self.run_looks(3)
        n = len(self.robot.got)
        self.assertTrue(self.m.grab()[0])
        self.assertEqual(self.m.snapshot()["press"]["kind"], "grab")
        self.assertTrue(self.m.cancel()[0])
        self.m.step()
        self.assertEqual(self.m.phase, "watching")
        self.assertFalse([c for c in self.robot.got[n:] if c != "WATCH"])

    def test_stop_while_above_leaves_the_arm_away_and_start_sends_home_first(self):
        self.m.hold = 2.0
        self.m.start()
        self.run_looks(3)
        self.assertTrue(self.m.grab()[0])
        import threading
        th = threading.Thread(target=self.m.step)
        th.start()
        self.assertTrue(wait_for(lambda: self.robot.hovered, 5))
        self.m.stop()                                   # STOP during the 2 s above the tool
        th.join(5)
        self.assertEqual(self.robot.got[-1][:6], "HOVER#", "STOP: no further move")
        s = self.m.snapshot()
        self.assertEqual((self.m.phase, s["chip"]["state"]), ("stopped", "away"))
        self.assertEqual(s["chip"]["word"], "Arm away - press Start")
        n = len(self.robot.got)
        self.assertTrue(self.m.start()[0])
        self.m.step()                                   # countdown 0: HOME first, then the first look
        self.assertEqual(self.robot.got[n:n + 2], ["HOME", "LOCATE"])
        self.assertEqual(self.m.phase, "watching")


if __name__ == "__main__":
    unittest.main()
