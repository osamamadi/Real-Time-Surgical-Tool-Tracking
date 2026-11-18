"""AUTO on the main screen, against the fake v4 robot over a real socket.
The handshake: the arm never starts the next tool before the previous one is seen gone."""
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from brain import Detection                                  # noqa: E402

from or_dashboard.tests import test_main_screen as T          # noqa: E402
from or_dashboard.tests.test_robot import wait_for           # noqa: E402


KIT = T.KIT


class Auto(T.MainScreen):
    test_the_plan_is_the_brains_and_drops_a_tool_that_left = None     # (run in test_main_screen)
    test_grab_hovers_comes_back_watching_resumes_and_the_tool_is_out_not_missing = None
    test_automatic_looks_never_move_the_arm = None
    test_grab_is_greyed_with_a_reason = None
    test_check_by_eye_greys_grab = None
    test_cancel_on_the_countdown_sends_nothing_and_keeps_watching = None
    test_stop_while_above_leaves_the_arm_away_and_start_sends_home_first = None

    def hovers(self):
        return [c for c in self.robot.got if c.startswith("HOVER#")]

    def watching_with_auto(self, looks=3):
        self.assertTrue(self.m.start()[0])
        self.run_looks(looks)
        ok, err = self.m.auto_on()
        self.assertTrue(ok, err)

    def grabbed_type(self):
        return next(t["type"] for t in self.m.tools.values() if t["grabbed"] and t["state"] != "out")

    def test_full_auto_run_to_all_out_and_the_handshake_holds(self):
        self.watching_with_auto()
        removed, outs_at_hover = [], []
        for _ in range(200):
            n_hover = len(self.hovers())
            self.m.step()
            if len(self.hovers()) > n_hover:            # a new HOVER: every earlier grabbed tool must be Out already
                outs_at_hover.append(sum(1 for t in self.m.tools.values() if t["state"] == "out"))
            take = self.m.snapshot()["take"]
            if take and self.m.phase == "watching" and take["name"] not in removed:
                removed.append(take["name"])            # the person takes the tool after the arm is back
                del self.cam.tools[self.grabbed_type()]
            if self.m.snapshot()["allout"]:
                break
        s = self.m.snapshot()
        self.assertEqual(len(self.hovers()), 3, self.robot.got)
        self.assertEqual(outs_at_hover, [0, 1, 2])
        self.assertEqual(s["allout"]["n"], 3)
        self.assertEqual(sorted(x["name"] for x in s["allout"]["list"]), sorted(it["name"] for it in KIT))
        self.assertTrue(all(x["time"] for x in s["allout"]["list"]))
        self.assertEqual((s["auto"]["on"], s["auto"]["off"]), (False, "all out"))
        self.assertEqual(s["missing"], [])
        self.assertEqual(self.robot.got.count("HOME"), 3)
        log = "\n".join(self.log.lines) if hasattr(self.log, "lines") else open(self.log.path).read()
        self.assertIn("MOTION reason=auto step 1", log)
        self.assertIn("MOTION reason=auto step 3", log)

    def test_the_next_hover_waits_until_the_tool_is_seen_gone(self):
        self.watching_with_auto()
        self.assertTrue(wait_for(lambda: (self.m.step(), len(self.hovers()) == 1)[1], 5))
        self.run_looks(1)                               # HOME, back watching
        self.assertEqual(self.m.snapshot()["take"]["gone"], 0)
        self.run_looks(10)                              # the tool stays on the tray: no next cycle
        self.assertEqual(len(self.hovers()), 1)
        del self.cam.tools[self.grabbed_type()]
        self.run_looks(1)
        self.assertEqual(self.m.snapshot()["take"]["gone"], 1)
        self.assertEqual(len(self.hovers()), 1, "not after 1 look unseen")
        self.run_looks(6)
        self.assertEqual(len(self.hovers()), 2, "after 2 looks unseen: Out, next tool")

    def test_tool_not_removed_in_time_turns_auto_off_orange(self):
        self.m.take_wait = 0.3
        self.watching_with_auto()
        self.assertTrue(wait_for(lambda: (self.m.step(), len(self.hovers()) == 1)[1], 5))
        time.sleep(0.4)
        self.run_looks(3)
        s = self.m.snapshot()
        self.assertFalse(s["auto"]["on"])
        self.assertIn("still on the tray", s["auto"]["off"])
        self.assertTrue(s["take"]["late"])
        self.run_looks(5)
        self.assertEqual(len(self.hovers()), 1)

    def test_missing_during_auto_turns_it_off(self):
        self.watching_with_auto()
        self.assertTrue(wait_for(lambda: (self.m.step(), len(self.hovers()) == 1)[1], 5))
        grabbed = self.grabbed_type()
        other = next(k for k in self.cam.tools if k != grabbed)
        del self.cam.tools[other]                       # taken WITHOUT its grab (the grabbed one stays)
        self.run_looks(5)
        s = self.m.snapshot()
        self.assertFalse(s["auto"]["on"])
        self.assertTrue(s["auto"]["off"].startswith("MISSING: "), s["auto"]["off"])
        self.assertEqual(len(s["missing"]), 1)
        self.assertEqual(len(self.hovers()), 1)

    def test_check_by_eye_pauses_auto(self):
        self.cam.tools = {1: Detection(1, -320.0, 0.0, 8.0, 0.0), 2: Detection(2, -320.0, 0.0, 8.0, 90.0)}
        self.watching_with_auto()
        self.run_looks(2)
        self.assertEqual(self.m.snapshot()["auto"], {"on": False, "off": "check by eye", "can": True})
        self.assertEqual(self.hovers(), [])

    def test_out_of_reach_pauses_auto(self):
        self.cam.tools = {2: Detection(2, -430.0, 20.0, 8.0, 90.0)}
        self.watching_with_auto()
        self.run_looks(2)
        self.assertEqual(self.m.snapshot()["auto"]["off"], "out of reach")
        self.assertEqual(self.hovers(), [])

    def test_not_steady_too_long_pauses_auto(self):
        self.m.unsteady_wait = 0.3
        self.cam.tools = {2: Detection(2, -300.0, 90.0, 8.0, 90.0)}
        self.assertTrue(self.m.start()[0])
        self.run_looks(4)                               # (the two tools not on this tray are MISSING before AUTO)
        self.assertTrue(self.m.auto_on()[0])
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0 and self.m.auto:
            self.cam.tools[2].x += 8.0 if int((time.monotonic() - t0) * 20) % 2 else -8.0   # it keeps moving
            self.run_looks(1)
            time.sleep(0.05)
        self.assertEqual(self.m.snapshot()["auto"]["off"], "stick not steady")
        self.assertEqual(self.hovers(), [])

    def test_refused_by_the_robot_pauses_auto(self):
        self.m.countdown = 5.0
        self.assertTrue(self.m.start()[0])
        self.m.due = 0.0
        self.run_looks(3)
        self.assertTrue(self.m.auto_on()[0])
        self.run_looks(1)                               # the AUTO countdown starts
        self.assertEqual(self.m.snapshot()["press"]["kind"], "auto")
        self.robot.look_id += 5                         # the robot will answer ERR HOVER stale
        self.m.press["due"] = 0.0
        self.m.step()
        s = self.m.snapshot()
        self.assertFalse(s["auto"]["on"])
        self.assertTrue(s["auto"]["off"])
        self.assertEqual(self.robot.moves, [])
        self.assertEqual(self.m.phase, "watching")

    def test_stop_mid_cycle(self):
        self.m.hold = 2.0
        self.watching_with_auto()
        th = threading.Thread(target=lambda: [self.m.step() for _ in range(3)])
        th.start()
        self.assertTrue(wait_for(lambda: self.robot.hovered, 5))
        self.m.stop()
        th.join(10)
        s = self.m.snapshot()
        self.assertEqual((s["auto"]["on"], s["auto"]["off"]), (False, "STOP"))
        self.assertEqual(s["chip"]["state"], "away")
        self.assertNotIn("HOME", self.robot.got)
        self.assertFalse(self.m.auto_on()[0], "AUTO needs watching: Start first")

    def test_cancel_turns_auto_off_and_manual_grab_is_refused_while_on(self):
        self.m.countdown = 5.0
        self.assertTrue(self.m.start()[0])
        self.m.due = 0.0
        self.run_looks(3)
        self.assertTrue(self.m.auto_on()[0])
        self.assertEqual(self.m.grab(), (False, "AUTO is on"))
        self.run_looks(1)
        self.assertEqual(self.m.snapshot()["press"]["kind"], "auto")
        self.assertTrue(self.m.cancel()[0])
        s = self.m.snapshot()
        self.assertEqual((s["auto"]["on"], s["auto"]["off"], s["press"]), (False, "Cancel", None))
        self.run_looks(3)
        self.assertEqual(self.hovers(), [])

    def test_auto_needs_watching(self):
        self.assertFalse(self.m.auto_on()[0])


if __name__ == "__main__":
    unittest.main()
