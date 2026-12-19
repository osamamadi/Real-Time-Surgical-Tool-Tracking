"""The "round" tool kind: one circle, given its diameter (a small box, a cup)."""
import builtins
import io
import json
import os
import random
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))

from or_dashboard.brain import advisor                                              # noqa: E402
from or_dashboard.brain import Brain, Detection                          # noqa: E402
from or_dashboard.brain.geometry import pair_gap                         # noqa: E402
from or_dashboard.brain.tools import ToolSpec, ToolLibrary, world_shape  # noqa: E402
from or_dashboard.brain.sim.benchmark import or_kit_specs                      # noqa: E402
from or_dashboard.brain.sim.simulator import TraySim, Truth                    # noqa: E402
from or_dashboard.tests.brain.test_advisor import FakeRobot                    # noqa: E402

BOX = {"name": "round box", "kind": "round", "diameter": 50, "calibrated": True}
STICK = {"name": "stick", "kind": "straight", "length": 150, "width": 6, "symmetry": 180, "calibrated": True}


class RoundShape(unittest.TestCase):
    def test_one_circle_of_the_given_diameter(self):
        spec = ToolSpec(3, BOX)
        self.assertEqual((spec.length, spec.width), (50.0, 50.0))
        shape = spec.local_shape()
        self.assertEqual(len(shape.caps), 1)
        self.assertEqual(shape.holes, [])
        c = shape.caps[0]
        self.assertAlmostEqual(c[4], 25.0)                 # radius
        self.assertFalse(c[5])                             # too wide to pass through a ring

    def test_turning_it_does_not_change_its_footprint(self):
        spec = ToolSpec(3, BOX)
        a, b = world_shape(spec, -350, 0, 0), world_shape(spec, -350, 0, 137)
        self.assertAlmostEqual(a.caps[0][0], b.caps[0][0])
        self.assertAlmostEqual(a.caps[0][1], b.caps[0][1])

    def test_touching_is_found_from_the_diameter(self):
        box, stick = ToolSpec(3, BOX), ToolSpec(2, STICK)
        s = world_shape(stick, -350, 0, 0)                 # along x, 6 mm wide
        self.assertLess(pair_gap(world_shape(box, -350, 26, 0), s, 30)[0], 0.0)    # 25 + 3 > 26: touching
        self.assertGreater(pair_gap(world_shape(box, -350, 40, 0), s, 30)[0], 5.0)  # 12 mm apart

    def test_saved_and_loaded_from_tools_json(self):
        tmp = os.path.join(tempfile.mkdtemp(), "tools.json")
        lib = ToolLibrary(tmp)
        lib.specs[3] = ToolSpec(3, BOX)
        lib.save()
        with open(tmp) as f:
            self.assertEqual(json.load(f)["tools"]["3"]["diameter"], 50.0)
        again = ToolLibrary(tmp).get(3)
        self.assertEqual((again.kind, again.diameter, again.length), ("round", 50.0, 50.0))

    def test_a_round_box_reported_at_random_angles_is_not_moving(self):
        b = Brain(mode="human")
        b.lib.specs[3] = ToolSpec(3, BOX)
        rng = random.Random(1)
        for look in range(4):
            shots = [[Detection(3, -350 + rng.gauss(0, 1), rng.gauss(0, 1), 8, rng.uniform(0, 360), index=0)]
                     for _ in range(3)]
            r = b.observe(shots)
            b.commit(r.action)
            if look:
                self.assertEqual(r.diff.moved, {}, "look %d: a turn of a circle was taken as a move" % look)
        self.assertEqual(len(r.tracks), 1)

    def test_the_simulated_lab_kit_is_cleared(self):
        b = Brain()
        b.lib.specs.update(or_kit_specs())
        T = Truth()
        T.phantom = 0.0
        sim = TraySim(random.Random(2), or_kit_specs(), [1, 2, 3], tray=(300.0, 220.0), truth=T)
        for _ in range(25):
            r = b.observe([sim.observe() for _ in range(3)])
            if r.action.kind == "done":
                break
            if r.action.kind != "look":
                sim.execute(r.action)
            b.commit(r.action)
        self.assertEqual(r.action.kind, "done")
        self.assertEqual(dict(b.removed), {1: 1, 2: 1, 3: 1})


class TeachRound(unittest.TestCase):
    def test_teaching_a_round_box_needs_no_slide(self):
        T = Truth()
        T.phantom = 0.0
        sim = TraySim(random.Random(8), or_kit_specs(), [3], tray=(300.0, 220.0), truth=T)
        port = 50919
        robot = FakeRobot(port, sim)
        answers = {"shape": "3", "name": "round box", "diameter": "48"}
        prompts = []

        def fake_input(prompt=""):
            prompts.append(prompt)
            if "o A B" in prompt:
                fake_input.n += 1
                return "t" if fake_input.n == 1 else "q"
            for key, val in answers.items():
                if key in prompt:
                    return val
            return ""

        fake_input.n = 0
        tmp = tempfile.mkdtemp()
        old = (advisor.HERE, advisor.robot_ready, builtins.input, sys.argv, sys.stdout)
        advisor.HERE = tmp
        advisor.robot_ready = lambda ip: True
        builtins.input = fake_input
        sys.argv = ["advisor.py", "--port", str(port), "--robot-ip", "127.0.0.1"]
        buf = io.StringIO()
        sys.stdout = buf
        try:
            robot.start()
            advisor.main()
        finally:
            advisor.HERE, advisor.robot_ready, builtins.input, sys.argv, sys.stdout = old
            if advisor.LOG:
                advisor.LOG.close()
                advisor.LOG = None
        self.assertIn("saved 'round box' (type 3): round, diameter 48 mm", buf.getvalue())
        self.assertFalse(any("when done" in p for p in prompts), "a round tool must not be asked to slide")
        with open(os.path.join(tmp, "tools.json")) as f:
            saved = json.load(f)["tools"]["3"]
        self.assertEqual((saved["kind"], saved["diameter"], saved["calibrated"]), ("round", 48.0, True))
        with open(os.path.join(tmp, "brain_memory.json")) as f:
            self.assertEqual(len(json.load(f)["z"]["3"]), 1)


if __name__ == "__main__":
    unittest.main()
