"""The desktop app never puts scripts on the robot without a typed yes. Everything outside the program is replaced."""
import builtins
import os
import sys
import unittest
from unittest import mock

ROBOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROBOT_DIR)
import tracker_app as A                                                    # noqa: E402

OLD = "v4-monitor-robotiq-move-pick-put-rot-dz1"
NEW = OLD + "-view-safestop"


class Replace(unittest.TestCase):
    def run_app(self, differ, typed, state="STOPPED test.urp"):
        log, st = [], {"linked": False}

        def ask(command):
            if command == "is in remote control":
                st["linked"] = True                                        # the person pressed Play
                return "false"
            return (state() if callable(state) else state) if command == "programState" else "Robotmode: RUNNING"

        def typed_answer(prompt=""):
            log.append("asked")
            return typed
        with mock.patch.multiple(A, page_state=lambda: {"chips": [{"key": "robot", "ok": st["linked"]}]}, connect_robot=lambda: (ask, lambda: None),
                                 open_dashboard=lambda: None, compare_scripts=lambda: differ, copy_scripts=lambda: log.append("copied") or True), \
                mock.patch.object(A.time, "sleep", lambda s: None), mock.patch.object(A.webbrowser, "open", lambda url: None), \
                mock.patch.object(A.start_robot, "pc_program_listening", lambda *a: False), mock.patch.object(builtins, "input", typed_answer), \
                mock.patch.object(builtins, "print", lambda *a, **k: log.append(" ".join(str(x) for x in a))):
            A.run()
        return log

    def test_nothing_is_asked_or_copied_when_the_scripts_are_the_same(self):
        log = self.run_app(None, "yes")
        self.assertNotIn("asked", log)
        self.assertNotIn("copied", log)

    def test_enter_or_anything_but_yes_keeps_the_robots_scripts(self):
        for typed in ("", "y", "no", "ok"):
            log = self.run_app((NEW, OLD, ""), typed)
            self.assertIn("asked", log, typed)
            self.assertNotIn("copied", log, typed)
            self.assertTrue(any("looks NEWER" in line for line in log))

    def test_only_a_typed_yes_copies(self):
        log = self.run_app((OLD, NEW, ""), "yes")
        self.assertIn("copied", log)
        self.assertFalse(any("looks NEWER" in line for line in log))

    def test_keeping_a_script_with_another_home_says_the_arm_stays_blocked(self):
        log = self.run_app((NEW, NEW + "-homeB9758", ""), "")
        self.assertNotIn("copied", log)
        self.assertTrue(any("STAYS BLOCKED" in line for line in log), log)
        self.assertFalse(any("looks NEWER" in line for line in log))
        self.assertFalse(any("STAYS BLOCKED" in line for line in self.run_app((OLD, NEW, ""), "")))

    def test_the_current_script_is_offered_and_copied_after_yes(self):
        self.assertEqual(os.path.basename(A.SCRIPTS_DIR), "v14")
        self.assertIn("copied", self.run_app((NEW, NEW + "-homeB9758", ""), "yes"))

    def test_one_of_our_own_scripts_is_replaced_without_a_question(self):
        log = self.run_app((NEW, NEW + "-homeB9758", "v12"), "")
        self.assertNotIn("asked", log)
        self.assertEqual(log.count("copied"), 1)
        self.assertEqual(sum("Copied script v14 to the robot (it had v12)" in line for line in log), 1, log)

    def test_ours_means_every_file_byte_for_byte(self):
        def sha(v, name):
            with open(os.path.join(ROBOT_DIR, "versions", v, name), "rb") as f:
                return A.deploy.sha256(f.read().replace(b"\r\n", b"\n"))
        v12 = {n: sha("v12", n) for n in A.config.SCRIPTS}
        self.assertEqual(A.our_folder(v12), "v12")
        self.assertEqual(A.our_folder({n: sha("v13", n) for n in A.config.SCRIPTS}), "v13")
        for name in A.config.SCRIPTS:
            for wrong in ("0" * 64, ""):
                self.assertEqual(A.our_folder(dict(v12, **{name: wrong})), "", name)
        self.assertEqual(A.our_folder({}), "")

    def test_nothing_is_copied_while_the_program_plays(self):
        states = ["PLAYING test.urp", "PLAYING test.urp", "STOPPED test.urp"]
        log = self.run_app((NEW, NEW + "-homeB9758", "v12"), "", state=lambda: states.pop(0) if len(states) > 1 else states[0])
        self.assertTrue(any("Press Stop on the tablet" in line for line in log))
        self.assertLess([i for i, line in enumerate(log) if "Press Stop" in line][0], log.index("copied"))

    def test_which_version_looks_newer(self):
        self.assertTrue(A.looks_newer(NEW, OLD))
        self.assertFalse(A.looks_newer(OLD, NEW))
        self.assertFalse(A.looks_newer(OLD, OLD))                          # same name, other content: asked all the same
        self.assertEqual(A.version_of('x\nglobal VERSION = "%s"\n' % NEW), NEW)


if __name__ == "__main__":
    unittest.main()
