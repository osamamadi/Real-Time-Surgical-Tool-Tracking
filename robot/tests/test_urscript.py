"""The URScript static check that deploy.py runs before every upload."""
import glob
import os
import sys
import unittest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "robot"))
from urscript_check import check_files, check_text      # noqa: E402


class URScriptCheck(unittest.TestCase):
    def test_our_robot_scripts_pass(self):
        for folder in ("robot/versions/v3", "robot/versions/v4", "robot/versions/v7", "robot/versions/v8", "robot/versions/v9", "robot/versions/v10", "robot/versions/v11",
                       "robot/versions/v12", "robot/versions/v13", "robot/versions/v14"):
            self.assertEqual(check_files(sorted(glob.glob(os.path.join(REPO, folder, "*.script")))), [], folder)

    def test_the_18_nov_bug_is_caught(self):
        broken = "def f(q):\n  if q > 1:\n    return False\n  return True\nend\n"     # the missing 'end'
        probs = check_text("setup.script", broken)
        self.assertTrue(any("never closed" in p for p in probs), probs)

    def test_other_mistakes(self):
        self.assertTrue(check_text("x", "if a\n  b = 1\nend\n"))                  # missing colon
        self.assertTrue(check_text("x", "else:\n  b = 1\nend\n"))                 # else without if
        self.assertTrue(check_text("x", "end\n"))                                 # end with nothing open
        self.assertTrue(check_text("x", "movej2(q)\n"))                           # unknown function
        self.assertEqual(check_text("x", 'say("ERR HOVER no_fresh_look (run LOCATE first)")\n'), [])

    def test_a_call_with_the_wrong_number_of_arguments_is_found(self):
        """A textually clean merge can still call a function with its old signature (find_above gained two arguments)."""
        text = "def f(a, b, c):\n  return 1\nend\nthread t():\n  sync()\nend\ndef g():\n  x = f(1, p[1, 2, 3, 4, 5, 6], f(2, 3, 4))\n  y = f(1, 2)\n  h = run t()\nend\n"
        probs = check_text("x", text)
        self.assertEqual(len(probs), 1, probs)
        self.assertIn("f() called with 2 argument(s), it takes 3", probs[0])


if __name__ == "__main__":
    unittest.main()
