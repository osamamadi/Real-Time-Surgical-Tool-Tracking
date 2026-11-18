"""Monitor mode: counting without flicker, the phantom guard, the robot only WATCHes (never travels), replay."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from brain import Detection                                  # noqa: E402
from robot_guard import SafetyViolation, guarded_send        # noqa: E402

from or_dashboard.monitor import Monitor                     # noqa: E402
from or_dashboard.sources import LookLog, ReplaySource, RobotSource, SimSource   # noqa: E402
from or_dashboard.store import Store                         # noqa: E402
from or_dashboard.tests.test_armguide import FakeRobotV3, lab_sim   # noqa: E402
from or_dashboard.tests.test_robot import FakeDashboard, free_port, wait_for   # noqa: E402

KIT = [{"name": "stick", "type": 1, "count": 1}, {"name": "scissors", "type": 2, "count": 1},
       {"name": "round box", "type": 3, "count": 1}]
STICK = Detection(1, -290.0, 44.0, 7.5, 233.0)
SCISSORS = Detection(2, -381.0, 70.0, 8.9, 66.0)
BOX = Detection(3, -392.0, -6.0, 28.6, 93.0)


class Camera:
    """A scripted camera: one shot per look, showing what the test puts in `tray`."""
    kind = "script"
    fixed_looks = True

    def __init__(self):
        self.tray = [STICK, SCISSORS, BOX]
        self.log = LookLog()
        self.ready = True

    def state(self):
        return {"word": "Working", "ready": self.ready, "linked": True}

    def shots(self, k, look_no, first=0):
        return [list(self.tray)]

    def specs(self):
        return None


def monitor(cam=None, **kw):
    store = Store(":memory:")
    store.save_kit(KIT)
    m = Monitor(cam or Camera(), store, countdown=0.0, every=0.0, **kw)
    return m


def run(m, n):
    for _ in range(n):
        m.step()


def states(m):
    return {t["name"]: t["state"] for t in m.snapshot()["tools"]}


class Debounce(unittest.TestCase):
    def test_all_on_tray_after_two_looks(self):
        m = monitor()
        self.assertTrue(m.start()[0])
        run(m, 1)
        self.assertEqual(states(m)["stick"], "unsure", "one look is not enough")
        run(m, 1)
        self.assertEqual(set(states(m).values()), {"on"})
        self.assertEqual(m.snapshot()["count"], {"on": 3, "kit": 3, "ok": True})

    def test_missing_only_after_three_absent_looks_in_a_row(self):
        m = monitor()
        m.start()
        run(m, 2)
        m.source.tray = [SCISSORS, BOX]                       # the stick is taken
        run(m, 2)
        s = m.snapshot()
        self.assertEqual(states(m)["stick"], "unsure")
        self.assertEqual(s["count"]["on"], 3, "not sure yet: still counted")
        run(m, 1)
        tools = {t["name"]: t for t in m.snapshot()["tools"]}
        self.assertEqual(tools["stick"]["state"], "missing")
        self.assertRegex(tools["stick"]["since"], r"^\d\d:\d\d:\d\d$")
        self.assertEqual(m.snapshot()["count"], {"on": 2, "kit": 3, "ok": False})
        self.assertEqual([e["kind"] for e in m.events if e["tool"] == "stick"], ["missing"])

    def test_flicker_never_counts_missing(self):
        m = monitor()
        m.start()
        run(m, 2)
        for _ in range(6):                                   # the camera misses the box every other look
            m.source.tray = [STICK, SCISSORS]
            run(m, 1)
            m.source.tray = [STICK, SCISSORS, BOX]
            run(m, 1)
        self.assertNotEqual(states(m)["round box"], "missing")
        self.assertFalse([e for e in m.events if e["kind"] == "missing"])

    def test_back_after_two_looks_seen(self):
        m = monitor()
        m.start()
        run(m, 2)
        m.source.tray = [SCISSORS, BOX]
        run(m, 3)
        m.source.tray = [STICK, SCISSORS, BOX]
        run(m, 1)
        self.assertEqual(states(m)["stick"], "unsure", "one look back: no longer MISSING, not yet back")
        run(m, 1)
        self.assertEqual(states(m)["stick"], "back")
        self.assertEqual(m.snapshot()["count"]["on"], 3)
        run(m, 4)
        self.assertEqual(states(m)["stick"], "on")
        self.assertEqual([e["kind"] for e in m.events if e["tool"] == "stick"], ["missing", "back"])


class PhantomGuard(unittest.TestCase):
    def test_wrong_type_height_or_place_never_counts(self):
        m = monitor()
        self.assertIn("not in the kit", m.guard(Detection(7, -300.0, 40.0, 8.0, 0.0)))
        self.assertIn("height", m.guard(Detection(1, -300.0, 40.0, 27.0, 0.0)))      # a 27 mm "stick"
        self.assertIn("height", m.guard(Detection(3, -300.0, 40.0, 8.0, 0.0)))       # a flat "round box"
        self.assertIn("outside", m.guard(Detection(1, -100.0, 40.0, 8.0, 0.0)))
        self.assertEqual(m.guard(STICK), "")
        m.start()
        m.source.tray = [STICK, SCISSORS, BOX, Detection(1, -300.0, 150.0, 30.0, 0.0)]   # a second, too-tall stick
        run(m, 2)
        self.assertEqual(m.snapshot()["count"]["on"], 3)
        self.assertEqual(len(m.ignored), 1)
        self.assertIn("Phantom guard: not sure about", m.engineer()["report"])


class RoundBoxBug18Nov(unittest.TestCase):
    """The round box was in every ITEM list but read 18-24 mm high: it must never be MISSING for that."""

    def test_todays_real_log_never_shows_the_box_missing_while_it_is_listed(self):
        path = os.path.join(os.path.dirname(__file__), "data", "monitor_20261118_round_box.txt")
        store = Store(":memory:")
        store.save_kit(KIT)
        m = Monitor(ReplaySource(path), store, countdown=0.0, every=0.0, auto_start=True)
        missing_looks = []
        for _ in range(200):
            if not m.step() and m.phase == "stopped" and m.look_no > 5:
                break
            box = next(t for t in m.tools.values() if t["name"] == "round box")
            if box["state"] == "missing":
                listed = any(d.type == 3 for d in m.last_dets) or any(d.type == 3 for d, _ in m.ignored)
                self.assertFalse(listed, "look %d: box listed by the camera but shown MISSING" % m.look_no)
                missing_looks.append(m.look_no)
        self.assertGreater(m.look_no, 100)
        self.assertFalse([n for n in missing_looks if n > 7], missing_looks)

    def test_a_filtered_tool_is_not_sure_never_missing(self):
        m = monitor()
        m.start()
        run(m, 2)
        m.source.tray = [STICK, SCISSORS, Detection(3, -392.0, -6.0, 40.0, 93.0)]   # box reads 40 mm: guard says no
        for _ in range(6):
            run(m, 1)
            self.assertEqual(states(m)["round box"], "unsure")
        self.assertFalse([e for e in m.events if e["kind"] == "missing"])

    def test_one_passing_look_takes_a_tool_out_of_missing(self):
        m = monitor()
        m.start()
        run(m, 2)
        m.source.tray = [STICK, SCISSORS]
        run(m, 3)
        self.assertEqual(states(m)["round box"], "missing")
        m.source.tray = [STICK, SCISSORS, BOX]
        run(m, 1)
        self.assertEqual(states(m)["round box"], "unsure")
        run(m, 1)
        self.assertEqual(states(m)["round box"], "back")

    def test_the_count_and_the_picture_name_their_look(self):
        m = monitor()
        m.start()
        run(m, 3)
        s = m.snapshot()
        self.assertEqual(s["look"], 3)
        self.assertIn("Look 3", m.engineer()["report"])


class Guard(unittest.TestCase):
    def test_monitor_mode_sends_only_ping_locate_watch_quit(self):
        class Conn:
            sent = []

            def sendall(self, b):
                self.sent.append(b)
        c = Conn()
        for cmd in ("HOVER#1#L2#", "HOME", "PLACE#1#", "MOVE", "WATCH ", "watch"):
            with self.assertRaises(SafetyViolation):
                guarded_send(c, cmd, allow_watch=True)
        with self.assertRaises(SafetyViolation):
            guarded_send(c, "WATCH")                         # not in Hand only / live_priority
        with self.assertRaises(SafetyViolation):
            guarded_send(c, "WATCH", allow_arm=True)         # not in Arm guide either
        with self.assertRaises(SafetyViolation):
            guarded_send(c, "HOME", allow_arm=True, allow_watch=True)
        guarded_send(c, "WATCH", allow_watch=True)
        self.assertEqual(c.sent, [b"<WATCH>\n"])


class OnTheRobot(unittest.TestCase):
    def setUp(self):
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(os.path.join(tempfile.mkdtemp(), "looks.txt"))
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        self.robot = FakeRobotV3(self.robot_port, lab_sim(), version="v4-monitor")
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["ready"] and self.src.version == "v4-monitor"))

    def tearDown(self):
        self.src.close()
        self.dash.close()
        self.log.close()

    def test_first_look_locate_then_only_watch_and_stop_if_the_arm_moved(self):
        store = Store(":memory:")
        store.save_kit(KIT)
        m = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        self.assertTrue(m.start()[0])
        run(m, 4)
        self.assertEqual(self.robot.got[:1], ["LOCATE"])
        self.assertEqual(self.robot.got[1:4], ["WATCH", "WATCH", "WATCH"])
        self.assertEqual(m.phase, "watching")
        self.robot.at_pose = False                           # someone moved the arm
        run(m, 1)
        self.assertEqual(m.phase, "stopped")
        self.assertEqual(m.snapshot()["chip"], {"state": "moved", "word": "Arm moved - press Start"})
        n = len(self.robot.got)
        run(m, 3)
        self.assertEqual(len(self.robot.got), n, "stopped: nothing more is sent")
        self.assertTrue(set(self.robot.got) <= {"LOCATE", "WATCH"}, self.robot.got)

    def test_a_stop_on_the_tablet_stops_watching(self):
        store = Store(":memory:")
        store.save_kit(KIT)
        m = Monitor(self.src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        m.start()
        run(m, 2)
        self.dash.state["programState"] = "STOPPED test.urp"
        self.assertTrue(wait_for(lambda: not self.src.state()["ready"]))
        run(m, 1)
        self.assertEqual(m.phase, "stopped")
        self.assertFalse(m.start()[0], "Start needs the robot ready")


class Replay(unittest.TestCase):
    def test_a_monitor_log_replays_to_the_same_events(self):
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "looks.txt")
        src = SimSource(seed=4, log=LookLog(path), take_every=3)
        store = Store(":memory:")
        store.save_kit([{"name": "scissors", "type": 1, "count": 1}, {"name": "stick", "type": 2, "count": 1},
                        {"name": "round box", "type": 3, "count": 1}])
        m = Monitor(src, store, countdown=0.0, every=0.0, z_band={}, workspace=[])
        m.start()
        src.running_looks = 0
        run(m, 30)
        src.log.close()
        first = [(e["tool"], e["kind"]) for e in m.events if e["kind"] in ("missing", "back")]
        self.assertTrue(first, "the simulated nurse took tools: something went missing")
        rep = ReplaySource(path)
        m2 = Monitor(rep, store, countdown=0.0, every=0.0, z_band={}, workspace=[], auto_start=True)
        run(m2, 40)
        self.assertEqual([(e["tool"], e["kind"]) for e in m2.events if e["kind"] in ("missing", "back")], first)


if __name__ == "__main__":
    unittest.main()
