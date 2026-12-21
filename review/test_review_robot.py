"""Reviewer's independent regression tests for the robot script (v9 + orientation). Written to FAIL on a bad integration, not to pass on mine.
Run from the repo root of the tree under review:  .venv python -m unittest review.test_review_robot -v
Physical rotation stays disabled everywhere: nothing here talks to a robot; the fake arm only runs the script text."""
import os
import re
import sys
import unittest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "robot"))

from robot.tests.test_motion_v9 import CAP_Q, Rig                    # noqa: E402
from urscript_check import strip_comment                            # noqa: E402

SCRIPTS = [os.path.join(REPO, "robot", "versions", "v9", n + ".script") for n in ("setup", "wait_cmd", "collect", "report")]


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


# ------------------------------------------------------------------------------------------------ call arity
def definitions(text):
    out = {}
    for raw in text.splitlines():
        m = re.match(r"\s*(?:def|thread)\s+(\w+)\((.*)\):\s*$", strip_comment(raw))
        if m:
            out[m.group(1)] = len([a for a in m.group(2).split(",") if a.strip()])
    return out


def call_args(line, name):
    """The argument counts of every call `name(...)` on a line (balanced parentheses / brackets)."""
    res = []
    for m in re.finditer(r"(?<![\w.])%s\(" % re.escape(name), line):
        depth, n, i, seen = 1, 0, m.end(), False
        while i < len(line) and depth:
            c = line[i]
            if c in "([":
                depth += 1
            elif c in ")]":
                depth -= 1
            elif c == "," and depth == 1:
                n += 1
            elif not c.isspace():
                seen = True
            i += 1
        res.append(n + 1 if seen else 0)
    return res


def arity_problems(texts):
    defs = {}
    for t in texts:
        defs.update(definitions(t))
    bad = []
    for t in texts:
        for n, raw in enumerate(t.splitlines(), 1):
            line = strip_comment(raw)
            if re.match(r"\s*(def|thread)\s", line):
                continue
            for name, want in defs.items():
                for got in call_args(line, name):
                    if got != want:
                        bad.append("line %d: %s() called with %d argument(s), defined with %d: %s" % (n, name, got, want, line.strip()[:90]))
    return bad


class Arity(unittest.TestCase):
    def test_every_call_of_our_own_functions_has_the_defined_number_of_arguments(self):
        """A merge can be textually clean and still call plan_above / find_above with the OLD number of arguments (PLACEAT came from another branch)."""
        self.assertEqual(arity_problems([read(p) for p in SCRIPTS if os.path.exists(p)]), [])

    def test_the_checker_itself_finds_a_wrong_call(self):
        text = "def find_above(a, b, c, d):\n  return 1\nend\ndef do_x():\n  x = find_above(1, 2, 3)\n  y = find_above(1, p[1, 2, 3, 4, 5, 6], 3, 4)\nend\n"
        bad = arity_problems([text])
        self.assertEqual(len(bad), 1)
        self.assertIn("find_above() called with 3", bad[0])


# ------------------------------------------------------------------------------------------------ HOME after a rotated pick
class HomeAfterTurn(unittest.TestCase):
    def home_target_q6(self, q6_now):
        r = Rig(["HOME"])
        r.joint_bias[5] += q6_now - r.joints()[5]                       # the arm stands where it stands, wrist 3 at q6_now (rad)
        r.run()
        self.assertTrue(r.says() and r.says()[0].startswith("OK HOME"), r.says())
        return r.joint_moves[0][5]

    def test_home_returns_wrist_3_to_the_capture_turn_not_the_other_side_of_the_circle(self):
        """capture_pose.json holds wrist 3 = 285.42 deg. A turned PICK can leave wrist 3 anywhere in ~100 ... 350 deg; HOME must end at 285.42, never at
        -74.58 (the same pose one turn away: 180 deg of wrist the other way, wrong cable side, and 360 deg off the capture joints the pose gate compares)."""
        for deg in (350, 300, 285.4, 200, 120, 106, 105, 100, 60):
            q6 = self.home_target_q6(deg * 3.141592653589793 / 180.0)
            self.assertAlmostEqual(q6, CAP_Q[5], places=5, msg="wrist 3 now %s deg -> HOME target %.2f deg" % (deg, q6 * 57.29578))


if __name__ == "__main__":
    unittest.main()
