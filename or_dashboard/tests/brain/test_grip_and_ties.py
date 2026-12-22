"""Round tools may be gripped at any angle; equal-cost first moves are broken by contacts, reach, id."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))

from or_dashboard.brain import Brain, Detection                          # noqa: E402
from or_dashboard.brain.geometry import caps_gap                          # noqa: E402
from or_dashboard.brain.planner import Problem, solve                     # noqa: E402
from or_dashboard.brain.tools import ToolSpec, world_shape                # noqa: E402

BOX = {"name": "round box", "kind": "round", "diameter": 50, "calibrated": True}
STICK = {"name": "stick", "kind": "straight", "length": 150, "width": 6, "symmetry": 180, "calibrated": True}


def look(box_yaw, sticks):
    """One look: a round box at (-350, 0) and sticks (x, y, angle). Returns (blocked stick ids, grip angle)."""
    b = Brain(mode="human")
    b.lib.specs[3], b.lib.specs[2] = ToolSpec(3, BOX), ToolSpec(2, STICK)
    dets = [Detection(3, -350, 0, 8, box_yaw, index=0)] + \
           [Detection(2, x, y, 6, a, index=k + 1) for k, (x, y, a) in enumerate(sticks)]
    rel = b.observe([list(dets) for _ in range(3)]).rel
    i = [k for k, t in enumerate(rel.ids) if b.world.tracks[t].type == 3][0]
    return [rel.ids[j] for j in range(rel.n) if rel.fb[i][j]], rel.grip_deg[i]


class RoundGrip(unittest.TestCase):
    def test_a_neighbour_at_the_reported_angle_does_not_block_a_round_box(self):
        stick = (-350, 38, 0)                                  # 10 mm beside the box, where a finger at 0 deg goes
        pads0 = world_shape(ToolSpec(3, BOX), -350, 0, 0).pads
        self.assertLess(caps_gap(pads0, world_shape(ToolSpec(2, STICK), *stick).caps)[0], 0.0)   # old check: blocked
        for yaw in (0, 30, 60, 90, 137, 300):                  # the camera's angle for a circle is noise
            blocked, grip = look(yaw, [stick])
            self.assertEqual(blocked, [], "reported angle %d: a free grip exists, must not be blocked" % yaw)
            self.assertGreater(abs(((grip - 0) + 90) % 180 - 90), 20)   # it turned away from the stick

    def test_blocked_only_when_every_angle_is_blocked(self):
        ring = [(-350 + 38 * math.cos(math.radians(a)), 38 * math.sin(math.radians(a)), a + 90)
                for a in range(0, 360, 45)]                    # 8 sticks all around the box
        blocked, _ = look(0, ring)
        self.assertTrue(blocked)

    def test_a_long_tool_keeps_its_one_grip(self):
        b = Brain(mode="human")
        b.lib.specs[2] = ToolSpec(2, STICK)
        dets = [Detection(2, -350, 0, 6, 0, index=0), Detection(2, -350, 15, 6, 0, index=1)]
        rel = b.observe([list(dets) for _ in range(3)]).rel
        self.assertEqual(rel.grip_deg[0], 0.0)


def free_problem(n):
    pr = Problem(n)
    pr.reach_margin = [100.0] * n
    return pr


class Ties(unittest.TestCase):
    def test_fewest_contacts_wins_a_tie(self):
        pr = free_problem(3)
        pr.overlap[0][1] = pr.overlap[1][0] = True             # 0 lies on 1 (almost surely): costs nearly equal
        pr.pab[0][1], pr.pab[1][0] = 0.998, 0.002
        pr.reach_margin = [300.0, 300.0, 10.0]                 # reach favours 0, but contacts come first
        plan = solve(pr)
        self.assertEqual(plan.steps[0].i, 2)
        self.assertEqual(plan.tie, ([2, 0], "fewest contacts"))

    def test_best_reach_then_id(self):
        pr = free_problem(2)
        pr.reach_margin = [50.0, 150.0]
        plan = solve(pr)
        self.assertEqual((plan.steps[0].i, plan.tie), (1, ([1, 0], "best reach")))
        pr.reach_margin = [150.0, 150.0]
        plan = solve(pr)
        self.assertEqual((plan.steps[0].i, plan.tie), (0, ([0, 1], "id")))

    def test_no_tie_when_costs_differ(self):
        pr = free_problem(2)                                   # 0 probably lies on 1: taking 0 first is cheaper
        pr.overlap[0][1] = pr.overlap[1][0] = True
        pr.pab[0][1], pr.pab[1][0] = 0.9, 0.1
        plan = solve(pr)
        self.assertEqual(plan.steps[0].i, 0)
        self.assertIsNone(plan.tie)

    def test_tie_is_printed(self):
        b = Brain(mode="human")
        b.lib.specs[2] = ToolSpec(2, STICK)
        dets = [Detection(2, -300, 0, 6, 0, index=0), Detection(2, -300, 120, 6, 0, index=1)]
        text = b.observe([list(dets) for _ in range(3)]).text()
        self.assertIn("TIE between #1 stick, #2 stick -> broken by best reach", text)


if __name__ == "__main__":
    unittest.main()
