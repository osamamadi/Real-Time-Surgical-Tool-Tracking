"""The fixed capture-pose workflow on the fake lab (default mode): one click = pick -> HOME -> check the tool left the table -> put it down
at its destination -> HOME -> check it arrived. Grasp verification, a destination full, a miss, STOP, a manual destination, and the job
planner for later autonomous sorting. The fake table's tools really move when the fake gripper takes them. Only 127.0.0.1."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import cycle as CY                             # noqa: E402
from or_dashboard.tests.helpers import wait_for                  # noqa: E402
from or_dashboard.tests.test_v10_integration import Lab, line_diff, scissors, tweezers   # noqa: E402
from robot.tests.test_motion_v9 import CAP_Q                     # noqa: E402

DEST = {"scissors_small": [{"x_mm": -340.0, "y_mm": 90.0, "axis_deg": 90.0}], "tweezers": [{"x_mm": -230.0, "y_mm": 215.0, "axis_deg": 90.0}]}


def heading_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


class Cycles(Lab):
    def fixed(self, tools, **kw):
        args = dict(rotate_pc=True, rotate_robot=True, jaw_axis="x", fixed=True, destinations=DEST, world=True)
        args.update(kw)
        return self.lab(tools, **args)

    def cycle(self, plan, secs=90.0):
        """Countdown, send, wait for the whole cycle; -> the commands the robot got."""
        self.assertTrue(plan["allowed"], (plan["refused"], self.arm.status()))
        time.sleep(self.arm.countdown_s + 0.02)
        n = len([x for x in self.robot.log if x.startswith("-> ")])
        r = self.arm.go(plan["token"])
        self.assertIn("cycle", r)
        self.assertTrue(wait_for(lambda: not self.arm.cycle.running(), secs), "the cycle never ended")
        self.wait_still() if self.arm.cycle.result and self.arm.cycle.result["ok"] else None
        return [x[3:] for x in self.robot.log if x.startswith("-> ") and not x.startswith("-> PING")][n:]

    def at(self, cls):
        return [t for t in self.cam.tools if t.cls == cls]

    def test_one_click_sorts_a_tool_and_ends_at_home_with_the_orientation_set(self):
        a, b = scissors(), tweezers()
        self.fixed([a, b])
        p = self.click_tool(a)
        self.assertEqual(p["place"]["command"][:8], "PLACEAT#")
        self.assertEqual(len(p["draw"]["dest"]), 2)
        self.assertIsNotNone(p["draw"]["dest_axis"])
        self.assertEqual(self.status(), "Picking small scissors")
        sent = self.cycle(p)
        self.assertEqual([c.split("#")[0] for c in sent], ["PICK", "HOME", "PLACEAT", "HOME"], sent)
        self.assertEqual(self.arm.cycle.result, {"ok": True, "text": "Sorted small scissors", "name": "scissors_small"})
        self.assertEqual(self.status(), "Sorted small scissors")
        moved = self.at("scissors_small")[0]
        grasp_at = np.array([p["place"]["x_mm"], p["place"]["y_mm"]])
        self.assertLess(float(np.linalg.norm(np.array(moved.xy) - grasp_at)), 75.0)                  # near the slot (the grasp point is off-centre)
        self.assertLess(heading_diff(moved.deg, 90.0), 3.0, "ring end -> tip must point the same way every time")
        self.assertTrue(np.allclose(self.robot.joints(), CAP_Q, atol=math.radians(0.02)))            # back at HOME, wrist 3 included
        self.assertFalse(self.arm.holding())

        sent = self.cycle(self.click_tool(self.at("tweezers")[0]))                                    # the next one, detected again from HOME
        self.assertEqual(self.arm.cycle.result["text"], "Sorted tweezers", sent)
        self.assertLess(line_diff(self.at("tweezers")[0].deg, 90.0), 3.0)

    def test_the_put_down_orientation_is_the_same_whichever_way_the_tool_lay(self):
        done, refused = [], []
        for start in (20.0, 132.0, 250.0, 310.0):
            a = scissors(deg=start)
            self.fixed([a])
            p = self.click_tool(a)
            if not p["allowed"]:                                  # a wrist limit can refuse some angles: then with its reason, nothing moves
                self.assertIn(self.status(), ("Can't turn the gripper there - move the tool", "Can't reach the destination turned like that"))
                refused.append((start, p["refused"]))
                continue
            self.cycle(p)
            self.assertEqual(self.arm.cycle.result["text"], "Sorted small scissors", (start, self.arm.cycle.result))
            self.assertLess(heading_diff(self.at("scissors_small")[0].deg, 90.0), 3.0, (start, self.at("scissors_small")[0].deg))
            done.append(start)
        print("sorted from", done, "refused", refused)
        self.assertGreaterEqual(len(done), 3, refused)

    def test_a_grasp_that_leaves_the_tool_behind_is_caught_by_looking_again_and_nothing_is_placed(self):
        self.fixed([tweezers()])
        self.robot.gripper.slippery = True                         # the jaws report a grip, the tool stays on the table
        sent = self.cycle(self.click_tool(self.cam.tools[0]))
        self.assertEqual([c.split("#")[0] for c in sent], ["PICK", "HOME"], sent)
        self.assertEqual(self.status(), "Grasp not confirmed - the tweezers is still on the table")
        self.assertEqual(len(self.at("tweezers")), 1)

    def test_a_miss_goes_home_and_stops_there(self):
        self.fixed([tweezers()])
        p = self.click_tool(self.cam.tools[0])
        self.cam.tools = []                                        # taken away during the countdown: the jaws close on nothing
        sent = self.cycle(p)
        self.assertEqual([c.split("#")[0] for c in sent], ["PICK", "HOME"], sent)
        self.assertEqual((self.status(), self.arm.holding()), ("Missed - nothing in the gripper", False))

    def test_a_full_destination_refuses_the_pick_before_anything_moves(self):
        self.fixed([tweezers(), tweezers(at=(-230.0, 215.0), deg=10.0)])
        p = self.click_tool(self.cam.tools[0])
        self.assertFalse(p["allowed"])
        self.assertEqual(self.status(), "The destination for the tweezers is full")
        self.assertEqual(self.robot.moves, [])

    def test_without_a_destination_pick_and_home_then_the_clicked_spot(self):
        self.fixed([tweezers()], destinations={})
        sent = self.cycle(self.click_tool(self.cam.tools[0]))
        self.assertEqual([c.split("#")[0] for c in sent], ["PICK", "HOME"], sent)
        self.assertEqual((self.status(), self.arm.holding()), ("Holding tweezers - click an empty spot to put it down", True))
        sent = self.cycle(self.click_spot((-300.0, 90.0)))
        self.assertEqual([c.split("#")[0] for c in sent], ["PLACEAT", "HOME"], sent)
        self.assertEqual((self.status(), self.arm.holding()), ("Placed tweezers", False))

    def test_stop_ends_the_cycle_and_nothing_else_is_sent(self):
        self.fixed([tweezers()], step_s=0.03)
        p = self.click_tool(self.cam.tools[0])
        time.sleep(0.1)
        n = len(self.robot.log)
        self.arm.go(p["token"])
        self.assertTrue(wait_for(lambda: self.arm.cycle.step == "home" and self.arm.moving is not None and self.arm.moving["started"], 60.0))
        self.arm.stop()
        self.assertTrue(wait_for(lambda: not self.arm.cycle.running() and self.arm.moving is None, 30.0))
        sent = [x[3:].split("#")[0] for x in self.robot.log[n:] if x.startswith("-> ") and "PING" not in x]
        self.assertEqual(sent, ["PICK", "HOME"])
        self.assertEqual(self.status(), "Stopped")

    def test_stop_between_two_steps_sends_no_further_command(self):
        self.fixed([tweezers()])
        real = self.arm.cycle._verify_pick

        def stop_then_pass(job):
            out = real(job)
            self.arm.stop()                                        # STOP after the check, before the put-down is sent
            return out
        self.arm.cycle._verify_pick = stop_then_pass
        sent = self.cycle(self.click_tool(self.cam.tools[0]))
        self.assertEqual([c.split("#")[0] for c in sent], ["PICK", "HOME"], sent)
        self.assertEqual(self.status(), "Stopped")

    def test_away_from_home_nothing_can_be_clicked(self):
        self.fixed([tweezers()])
        tcp = list(self.robot.tcp)
        tcp[2] -= 0.05
        self.robot.teleport(tcp)                                   # freedrive
        self.assertTrue(wait_for(lambda: not self.gate.status()["at_pose"], 5.0))
        with self.assertRaisesRegex(AM.ArmError, "capture pose"):
            self.arm.plan(320, 240)
        self.assertEqual(self.status(), "Not at HOME - press Home")

    def test_dry_run_walks_the_whole_cycle_and_sends_nothing(self):
        self.fixed([scissors()], dry_run=True)
        p = self.click_tool(self.cam.tools[0])
        self.assertTrue(p["place"])
        time.sleep(0.1)
        r = self.arm.go(p["token"])
        self.assertEqual(r["cycle"], ["pick", "home", "verify_pick", "place", "home", "verify_place"])
        self.assertEqual(self.status(), "Dry run - would sort the small scissors")
        self.assertEqual((self.robot.moves, self.robot.gripper.sets), ([], []))


class Sorting(Lab):
    """For the future autonomous mode (not on the page): the same cycle, tool after tool, re-detecting from HOME in between."""

    def test_sorts_every_tool_that_has_a_destination_once(self):
        self.lab([scissors(), tweezers()], rotate_pc=True, rotate_robot=True, jaw_axis="x", fixed=True, destinations=DEST, world=True)
        done = CY.AutoSorter(self.arm).run()
        self.assertEqual(sorted(done), [("scissors_small", "Sorted small scissors"), ("tweezers", "Sorted tweezers")], done)
        for t in self.cam.tools:
            self.assertLess(line_diff(t.deg, 90.0), 3.0)
        self.assertEqual(CY.AutoSorter(self.arm).run(), [])         # everything is where it belongs: nothing to do


if __name__ == "__main__":
    unittest.main()
