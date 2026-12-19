"""Run with:  python -m unittest discover -s tests -v"""
import itertools
import math
import os
import random
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))

from or_dashboard.brain import Brain, Detection, Action, rotvec_to_yaw_deg          # noqa: E402
from or_dashboard.brain.geometry import seg_seg, threads, pair_gap                    # noqa: E402
from or_dashboard.brain.memory import Memory                                         # noqa: E402
from or_dashboard.brain.planner import Params, Problem, solve                        # noqa: E402
from or_dashboard.brain.tools import ToolSpec, world_shape                           # noqa: E402
from or_dashboard.brain.world import hungarian, merge_shots, Cfg                     # noqa: E402

SCISSORS = {"name": "scissors", "kind": "ring_handle", "length": 145, "width": 9, "ring_d": 27, "calibrated": True}
STICK = {"name": "stick", "kind": "straight", "length": 150, "width": 6, "symmetry": 180, "calibrated": True}
FORCEPS = {"name": "forceps", "kind": "straight", "length": 140, "width": 10, "calibrated": True}


def make_brain(**kw):
    b = Brain(**kw)
    b.lib.specs.update({1: ToolSpec(1, SCISSORS), 2: ToolSpec(2, STICK), 3: ToolSpec(3, FORCEPS)})
    return b


def shot(*rows):
    """rows: (type, x, y, z, yaw). The list order is the camera's order."""
    return [Detection(t, x, y, z, yaw, index=k) for k, (t, x, y, z, yaw) in enumerate(rows)]


class Geometry(unittest.TestCase):
    def test_yaw_from_a_real_robot_reading(self):
        # pose printed by the robot on 16 Nov: p[-0.385964, 0.102492, 0.013114, -1.936629, -2.481474, -0.020249]
        self.assertAlmostEqual(rotvec_to_yaw_deg(-1.936629, -2.481474, -0.020249), 104.06, delta=0.05)
        self.assertAlmostEqual(rotvec_to_yaw_deg(math.pi, 0.0, 0.0), 0.0, delta=1e-6)       # tool down, no turn
        self.assertAlmostEqual(rotvec_to_yaw_deg(0.0, math.pi, 0.0), 180.0, delta=1e-6)

    def test_segments(self):
        self.assertEqual(seg_seg(0, 0, 10, 0, 5, -5, 5, 5)[0], 0.0)               # crossing
        self.assertAlmostEqual(seg_seg(0, 0, 10, 0, 0, 3, 10, 3)[0], 3.0)         # parallel
        self.assertAlmostEqual(seg_seg(0, 0, 10, 0, 13, 4, 20, 4)[0], 5.0)        # end to end

    def test_stick_through_a_ring_is_seen_as_threading(self):
        sc = world_shape(ToolSpec(1, SCISSORS), 0, 0, 0)          # rings near x = -59, y = +-14.5
        through = world_shape(ToolSpec(2, STICK), -59, 0, 90)     # stick along y, through both rings
        beside = world_shape(ToolSpec(2, STICK), 20, 0, 90)       # stick across the blade: touching, not threaded
        self.assertTrue(threads(through, sc))
        self.assertFalse(threads(beside, sc))
        self.assertLess(pair_gap(beside, sc)[0], 0.0)
        self.assertFalse(threads(sc, through))                    # rings never thread a stick


class Matching(unittest.TestCase):
    def test_hungarian_is_optimal(self):
        rng = random.Random(1)
        for _ in range(200):
            n = rng.randint(1, 6)
            m = [[rng.uniform(0, 10) for _ in range(n)] for _ in range(n)]
            col = hungarian(m)
            got = sum(m[i][col[i]] for i in range(n))
            best = min(sum(m[i][p[i]] for i in range(n)) for p in itertools.permutations(range(n)))
            self.assertAlmostEqual(got, best, places=9)

    def test_merge_counts_how_many_shots_saw_each_tool(self):
        b = make_brain()
        s1 = shot((1, -350, 0, 13, 10), (2, -300, 60, 9, 40))
        s2 = shot((1, -350.6, 0.4, 13.4, 11))                                 # the stick blinked
        s3 = shot((2, -300.5, 59.5, 9.2, 221), (1, -349.7, -0.2, 12.8, 9))    # stick reported turned by 180
        m = merge_shots([s1, s2, s3], b.lib, Cfg())
        self.assertEqual(sorted((d.type, d.hits) for d in m), [(1, 3), (2, 2)])
        stick = [d for d in m if d.type == 2][0]
        self.assertEqual(stick.index, 0)                                      # its place in the LAST shot
        self.assertLess(min(abs(stick.yaw - 40.5), abs(stick.yaw - 220.5)), 2.0)


class Planning(unittest.TestCase):
    def brute(self, pr, P):
        """Expected steps of the best fixed order, straight picks only, by trying every order."""
        best = math.inf
        for order in itertools.permutations(range(pr.n)):
            left, total = set(range(pr.n)), 0.0
            for i in order:
                p = pr.p0[i]
                for j in left:
                    if j != i and pr.overlap[i][j]:
                        p *= 1.0 - pr.pab[j][i] * P.q_over
                total += 1.0 / max(p, P.min_p)
                left.discard(i)
            best = min(best, total)
        return best

    def test_dp_matches_trying_every_order(self):
        rng = random.Random(7)
        P = Params()
        P.human_cost = 1e9          # compare robot-only plans
        for _ in range(60):
            n = rng.randint(1, 6)
            pr = Problem(n)
            for i in range(n):
                for j in range(i + 1, n):
                    if rng.random() < 0.5:
                        pr.overlap[i][j] = pr.overlap[j][i] = True
                        p = rng.random()
                        pr.pab[i][j], pr.pab[j][i] = p, 1.0 - p
            plan = solve(pr, P, ("pick",))
            self.assertAlmostEqual(plan.expected, self.brute(pr, P), places=6)

    def test_a_pile_is_taken_from_the_top(self):
        pr = Problem(3)                      # 2 lies on 1 lies on 0
        for top, bottom in ((2, 1), (1, 0), (2, 0)):
            pr.overlap[top][bottom] = pr.overlap[bottom][top] = True
            pr.pab[top][bottom], pr.pab[bottom][top] = 0.95, 0.05
        plan = solve(pr, Params(), ("pick",))
        self.assertEqual([s.i for s in plan.steps], [2, 1, 0])
        self.assertEqual(plan.minimum, 3)
        self.assertLess(plan.expected, 3.8)

    def test_interlocked_tool_is_slid_out_when_the_robot_can(self):
        pr = Problem(2)
        pr.overlap[0][1] = pr.overlap[1][0] = True
        pr.plock[0][1] = pr.plock[1][0] = 0.9
        pr.pin[0][1] = (0.0, 60.0, True)     # tool 0 is threaded through tool 1 and its way out is free
        plan = solve(pr, Params(), ("pick", "extract"))
        self.assertEqual((plan.first.kind, plan.first.i), ("extract", 0))
        plan = solve(pr, Params(), ("pick",))
        self.assertEqual(plan.first.kind, "pick")            # no person is asked before a real failure...
        pr.tried = [2, 2]
        plan = solve(pr, Params(), ("pick",))
        self.assertEqual(plan.first.kind, "human")           # ...but after two, asking is cheaper

    def test_unseen_tools_wait_and_out_of_reach_tools_go_to_a_person(self):
        pr = Problem(2)
        pr.targetable = [False, True]
        self.assertEqual(solve(pr, Params(), ("pick",)).first.i, 1)
        pr.targetable = [False, False]
        self.assertEqual(solve(pr, Params(), ("pick",)).status, "look")
        pr.reachable = [False, False]
        self.assertEqual(solve(pr, Params(), ("pick",)).first.kind, "human")


class Tracking(unittest.TestCase):
    def test_follows_tools_and_judges_the_last_action(self):
        b = make_brain()
        a = (1, -350, 0, 13, 10)
        s = (2, -300, 80, 9, 40)
        f = (3, -400, -70, 7, 200)
        r = b.observe([shot(a, s, f)] * 3)
        self.assertEqual(len(r.tracks), 3)
        act = r.action
        self.assertEqual(act.kind, "pick")
        b.commit(act)
        # nothing changed on the tray: the pick failed
        r = b.observe([shot(a, s, f)] * 3)
        self.assertEqual(r.diff.outcome, "fail_unchanged")
        target = act.track_id
        b.commit(Action("pick", target, 0))
        rows = [x for x in (a, s, f) if x[0] != b.world.tracks[target].type]
        # now the target is gone; the stick is reported turned by 180 degrees and 2 mm off: same tool, unchanged
        rows = [(t, x + 2, y, z, (yaw + 180) % 360) if t == 2 else (t, x, y, z, yaw) for (t, x, y, z, yaw) in rows]
        r = b.observe([shot(*rows)] * 3)
        self.assertEqual(r.diff.outcome, "success")
        self.assertEqual(r.diff.removed, [target])
        self.assertEqual(len(r.diff.moved), 0)
        self.assertEqual(len(r.tracks), 2)

    def test_a_blink_does_not_remove_a_tool_and_a_knock_is_reported(self):
        b = make_brain()
        a, s = (1, -350, 0, 13, 10), (2, -300, 80, 9, 40)
        b.observe([shot(a, s)] * 3)
        r = b.observe([shot(a)] * 3)                       # the stick is not seen at all this look
        self.assertEqual(len(r.diff.unseen), 1)
        self.assertEqual(len(r.tracks), 2)                 # still believed to be there
        r = b.observe([shot(a, (2, -270, 95, 9, 70))] * 3)  # it is back, 34 mm away and turned
        self.assertEqual(len(r.tracks), 2)
        self.assertEqual(len(r.diff.moved), 1)
        self.assertEqual(r.diff.appeared, [])

    def test_wrong_success_is_corrected(self):
        b = make_brain()
        a, s = (1, -350, 0, 13, 10), (2, -300, 80, 9, 40)
        r = b.observe([shot(a, s)] * 3)
        b.commit(Action("pick", r.tracks[0].id, 0))
        r = b.observe([shot(s)] * 3)                       # camera missed the scissors three times
        self.assertEqual(r.diff.outcome, "success")
        r = b.observe([shot(a, s)] * 3)                    # ...but they are still exactly there
        self.assertEqual(len(r.diff.back), 1)
        self.assertEqual(sum(b.removed.values()), 0)

    def test_a_blinking_tool_is_not_called_picked_until_it_is_sure(self):
        b = make_brain()
        a, s = (1, -350, 0, 13, 10), (2, -300, 80, 9, 40)
        b.observe([shot(a, s), shot(a), shot(a)])          # the stick is seen in 1 shot of 3
        r = b.observe([shot(a, s), shot(a), shot(a)])      # again: it is real, but the camera blinks on it
        stick = [t for t in r.tracks if t.type == 2][0]
        b.commit(Action("pick", stick.id, 1))
        r = b.observe([shot(a)] * 3)                       # not seen after the pick - but that proves little
        self.assertEqual(r.diff.outcome, "unsure")
        self.assertEqual(sum(b.removed.values()), 0)
        b.observe([shot(a)] * 3)
        r = b.observe([shot(a)] * 3)                       # still nothing there after 9 more shots: it did leave
        self.assertEqual(r.diff.late, [stick.id])
        self.assertEqual(b.removed[2], 1)

    def test_a_tool_under_another_is_not_declared_lost(self):
        b = make_brain()
        under = (3, -350, 0, 7, 0)                         # forceps along x
        top = (3, -350, 2, 11, 0)                          # an identical one lying right on it
        b.observe([shot(top, under)] * 3)
        for _ in range(6):
            r = b.observe([shot(top)] * 3)                 # the lower one is covered: not seen for many looks
        self.assertEqual(len(r.tracks), 2)
        self.assertEqual(r.diff.lost, [])
        self.assertEqual(b.unaccounted, [])

    def test_the_gripper_signal_settles_what_the_camera_cannot(self):
        b = make_brain()
        top = (3, -350, 0, 11, 0)
        r = b.observe([shot(top)] * 3)
        act = Action("pick", r.tracks[0].id, 0)
        act.held = True                                    # the gripper reports it closed on a tool
        b.commit(act)
        r = b.observe([shot((3, -352, 1, 7, 3))] * 3)      # an identical tool was hidden right underneath
        self.assertEqual(r.diff.outcome, "success")
        self.assertEqual(b.removed[3], 1)
        self.assertEqual(len(r.diff.appeared), 1)          # and the one now visible is a new tool
        act = Action("pick", r.tracks[0].id, 0)
        act.held = False                                   # closed on nothing
        b.commit(act)
        r = b.observe([[]] * 3)                            # camera sees nothing either: still not a success
        self.assertNotEqual(r.diff.outcome, "success")
        self.assertEqual(b.removed[3], 1)

    def test_a_picked_tool_cannot_turn_into_another_kind(self):
        b = make_brain()
        a, f = (1, -350, 0, 13, 10), (3, -300, 90, 7, 200)
        r = b.observe([shot(a, f)] * 3)
        sc = [t for t in r.tracks if t.type == 1][0]
        b.commit(Action("pick", sc.id, 0))
        r = b.observe([shot((2, -345, 5, 9, 60), f)] * 3)  # scissors gone, a stick shows up where they were
        self.assertEqual(r.diff.outcome, "success")
        self.assertEqual(b.removed[1], 1)
        self.assertEqual(len(r.diff.appeared), 1)

    def test_person_mode_accepts_any_tool_being_taken(self):
        b = make_brain(mode="human")
        a, s, f = (1, -350, 0, 13, 10), (2, -300, 80, 9, 40), (3, -400, -70, 7, 200)
        r = b.observe([shot(a, s, f)] * 3)
        b.commit(r.action)
        other = [x for x in (a, s, f) if x[0] != b.world.tracks[r.action.track_id].type]
        r = b.observe([shot(a, s, f)[0:0] + shot(*[x for x in (a, s, f) if x != other[0]])] * 3)
        self.assertEqual(len(r.diff.removed), 1)
        self.assertEqual(len(r.diff.removed_other), 1)     # not the suggested one, still understood


    def test_person_mode_two_tools_taken_at_once(self):
        b = make_brain(mode="human")
        a, s, f = (1, -350, 0, 13, 10), (2, -300, 80, 9, 40), (3, -400, -70, 7, 200)
        r = b.observe([shot(a, s, f)] * 3)
        b.commit(r.action)
        r = b.observe([shot(f)] * 3)                       # scissors and stick both gone
        self.assertEqual(len(r.diff.removed), 2)
        self.assertEqual(sum(b.removed.values()), 2)
        self.assertEqual(len(r.tracks), 1)
        r = b.observe([[]] * 3)
        r = b.observe([[]] * 3)
        self.assertEqual(r.action.kind, "done")
        self.assertEqual(sum(b.removed.values()), 3)
        self.assertEqual(b.unaccounted, [])


class Learning(unittest.TestCase):
    def test_memory_survives_a_restart(self):
        path = os.path.join(tempfile.mkdtemp(), "m.json")
        m = Memory(path)
        for _ in range(10):
            m.record("pick", False, 3)
        m.see_z(3, 7.5)
        m.save()
        m2 = Memory(path)
        self.assertLess(m2.rate("pick", 3), 0.5)
        self.assertAlmostEqual(m2.rate("pick", 1), 0.9)
        self.assertEqual(m2.nominal_z(3), 7.5)

    def test_a_clue_that_is_never_right_gets_switched_off(self):
        m = Memory()
        self.assertGreater(m.cue_factor("z"), 0.9)
        self.assertEqual(m.cue_factor("rank"), 0.0)        # unknown at the start
        for _ in range(20):
            m.record("cue:z", False)
            m.record("cue:rank", True)
        self.assertEqual(m.cue_factor("z"), 0.0)
        self.assertGreater(m.cue_factor("rank"), 1.0)


class EndToEnd(unittest.TestCase):
    def test_clears_simulated_trays(self):
        from or_dashboard.brain.sim.benchmark import episode
        from or_dashboard.brain.memory import Memory as M
        mem = M()
        for seed in range(25):
            r = episode("brain", seed, n=5, tray=(260.0, 190.0), caps=("pick", "extract"), mem=mem)
            self.assertEqual(r["left"], 0, "seed %d left tools on the tray" % seed)
            self.assertLessEqual(r["robot"] + r["human"], 6 * 5 + 10)


if __name__ == "__main__":
    unittest.main()
