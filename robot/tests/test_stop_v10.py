"""STOP, lost heartbeat and force contact against a fake that keeps the controller's rule: ONE thread commands the arm.

On 28 Dec 2026 the real robot stopped a move with "Runtime error: Another thread is already controlling the robot" (v9's arm_halt called
stopl while the motion thread was moving) and the program died. Run the old script against these tests with
    STOP_TEST_VERSION=v9 python -m unittest robot.tests.test_stop_v10
"""
import os
import re
import time
import unittest

from .test_motion_v9 import TABLE_Z, Rig
from .urscript_fake import REPO

VERSION = os.environ.get("STOP_TEST_VERSION", "v11")
CRASH = "Another thread is already controlling the robot"
AWAY = "MOVEABOVE#-300#100#"                  # linear legs away from the capture pose; HOME from there is linear legs + one joint move


def answers(r):
    return [s.split(" q=")[0].split(" hb_max")[0] for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


class Stopped(unittest.TestCase):
    def rig(self, commands, step_s=0.02, **kw):
        return Rig(commands, step_s=step_s, version=VERSION, **kw)

    def during(self, r, kind, send, nth=1, after=0.05):
        """When the nth `kind` motion starts, run `send` a little later from the PC's side."""
        import threading
        seen, orig = [], getattr(r, kind)

        def wrapped(*a, **k):
            seen.append(1)
            if len(seen) == nth:
                threading.Timer(after, send).start()
            return orig(*a, **k)
        setattr(r, kind, wrapped)
        return r

    def stop(self, r):
        return lambda: r.stop_in.put("STOP")

    def check(self, r, expect_stopls):
        self.assertEqual(r.runtime_error, "", "the program crashed")
        self.assertEqual(len(r.stopls), expect_stopls)


class Stop(Stopped):
    def test_stop_during_a_linear_move_then_home_without_pressing_play(self):
        r = self.rig([AWAY, later_ping(), "HOME"])
        self.during(r, "movel", self.stop(r)).run()
        self.check(r, 1)
        self.assertEqual(answers(r)[0], "ERR MOVEABOVE stopped")
        self.assertTrue(answers(r)[-1].startswith("OK HOME"), answers(r))

    def test_stop_during_the_joint_move_of_home_then_home_again(self):
        r = self.rig([AWAY, later("HOME"), later_ping(), "HOME"])
        self.during(r, "movej", self.stop(r)).run()
        self.check(r, 1)
        self.assertEqual(answers(r)[1], "ERR HOME stopped")
        self.assertTrue(answers(r)[-1].startswith("OK HOME"), answers(r))

    def test_stop_twice_stops_the_arm_once(self):
        r = self.rig([AWAY, later_ping(), "PING"])

        def twice():
            r.stop_in.put("STOP")
            r.stop_in.put("STOP")
        self.during(r, "movel", twice).run()
        self.check(r, 1)

    def test_stop_when_nothing_moves_commands_no_stop_at_all(self):
        r = self.rig([lambda robot: robot.stop_in.put("STOP"), lambda robot: time.sleep(0.1), "PING", AWAY])
        r.run()
        self.check(r, 0)
        self.assertEqual(answers(r)[-1].split(" x=")[0], "OK MOVEABOVE")          # the next command starts afresh

    def test_stop_exactly_when_the_move_finishes(self):
        """Not by a timer (it fired late and stopped the NEXT move, 28 Dec): the STOP is raised from inside the move itself."""
        import threading
        for when in ("before the last step", "after the last step, before the move is marked done"):
            r = self.rig([AWAY, later("HOME"), later_ping(), "HOME"], step_s=0.005)
            orig_movej, orig_travel, state = r.movej, r._travel, {"first": True, "armed": False}

            def stop_now(r=r):
                r.stop_in.put("STOP")
                time.sleep(0.1)                                # the stop thread has acted when this returns

            def travel(to, r=r, orig=orig_travel, state=state, stop_now=stop_now):
                if not state["armed"] or threading.current_thread() is r._main:
                    return orig(to)
                state["armed"] = False
                stop_now()                                     # the arm is all but there
                r._check_killed()                              # the motion thread was ended: it goes no further
                r.tcp = to

            def movej(q, a, v, orig=orig_movej, state=state, when=when, stop_now=stop_now):
                first, state["first"] = state["first"], False
                state["armed"] = first and when == "before the last step"
                orig(q, a, v)
                if first and when.startswith("after"):
                    stop_now()
            r.movej, r._travel = movej, travel
            r.run()
            self.assertEqual(r.runtime_error, "", when)
            self.assertEqual(len(r.stopls), 1 if when == "before the last step" else len(r.stopls), when)
            self.assertLessEqual(len(r.stopls), 1, when)
            self.assertEqual(answers(r)[1], "ERR HOME stopped", (when, answers(r)))
            self.assertTrue(answers(r)[-1].startswith("OK HOME"), (when, answers(r)))


class LostHeartbeat(Stopped):
    def test_a_lost_heartbeat_stops_the_arm_and_the_program_keeps_running(self):
        r = self.rig([AWAY, later_ping(), "HOME"], step_s=0.1)
        self.during(r, "movel", r.silence)
        r.commands.insert(2, lambda robot: (robot._quiet.clear(), time.sleep(0.2)))     # the PC is back
        r.run()
        self.check(r, 1)
        self.assertEqual(answers(r)[0], "ERR MOVEABOVE stopped")
        self.assertTrue(answers(r)[-1].startswith("OK HOME"), answers(r))


class Contact(Stopped):
    PICK = "PICK#-300#100#10#"

    def touching(self, r):
        """The force sensor feels the table 40 mm above it, on the way down."""
        r.force_fn = lambda robot: 40.0 if robot.tcp[2] < TABLE_Z + 0.040 else 0.0
        return r

    def test_a_contact_stops_once_retreats_and_the_program_goes_on(self):
        r = self.touching(self.rig([self.PICK, later_ping(), "HOME"], step_s=0.02))
        r.run()
        self.check(r, 1)
        self.assertTrue(answers(r)[0].startswith("ERR PICK contact"), answers(r))
        self.assertTrue(answers(r)[-1].startswith("OK HOME"), answers(r))

    def test_stop_and_contact_at_the_same_moment_stop_once_and_do_not_retreat(self):
        r = self.rig([self.PICK, later_ping(), "PING"], step_s=0.02)
        said = []

        def force(robot):
            if robot.tcp[2] < TABLE_Z + 0.040:
                if not said:
                    said.append(1)
                    robot.stop_in.put("STOP")
                return 40.0
            return 0.0
        r.force_fn = force
        r.run()
        self.check(r, 1)
        self.assertIn("stopped", answers(r)[0])
        self.assertLess(r.tcp[2], TABLE_Z + 0.045)                                # it stayed where it stopped

    def test_stop_just_after_a_contact_cancels_the_retreat(self):
        r = self.touching(self.rig([self.PICK, later_ping(), "PING"], step_s=0.02))
        orig = r.stopl

        def stopl(a):
            orig(a)
            r.stop_in.put("STOP")
            time.sleep(0.1)
        r.stopl = stopl
        r.run()
        self.check(r, 1)
        self.assertIn("stopped", answers(r)[0])
        self.assertLess(r.tcp[2], TABLE_Z + 0.045)


class Script(unittest.TestCase):
    def read(self, name):
        with open(os.path.join(REPO, "robot", "versions", VERSION, name + ".script"), encoding="utf-8") as f:
            return [l.split("#")[0].rstrip() for l in f.read().splitlines()]

    def test_every_motion_command_is_in_the_motion_thread_and_the_only_stopl_in_the_main_program(self):
        found = []
        for name in ("setup", "wait_cmd"):
            inside = ""
            for line in self.read(name):
                m = re.match(r"^(def|thread) (\w+)", line)
                inside = m.group(2) if m else inside
                for cmd in re.findall(r"^\s*(movel|movej|movec|movep|servoj|speedl|speedj|stopl|stopj)\(", line):
                    found.append((name, inside if name == "setup" else "main", cmd))
        # the stop is made by arm_run, which the MAIN program runs; no side thread commands a stop
        self.assertEqual(sorted(found), [("setup", "arm_run", "stopl"), ("setup", "motion_thread", "movej"), ("setup", "motion_thread", "movel")])

    def test_the_commands_that_moved_outside_the_motion_thread_are_disabled(self):
        for cmd in ("LOCATE", "WATCH", "HOVER#1#L1#", "PLACE#1#", "NUDGE#z#5#"):
            r = Rig([cmd, "PING"], version=VERSION)
            r.run()
            self.assertEqual(answers(r)[0], "ERR %s disabled_in_v10" % cmd)
            self.assertEqual(r.moves, [], cmd)
            self.assertTrue(answers(r)[-1].startswith("OK PING"), cmd)


class TheRule(unittest.TestCase):
    def test_a_stop_commanded_by_a_side_thread_kills_the_program(self):
        """What both lab failures showed. A script that calls stopl from its stop thread must not pass these tests again."""
        def side_thread_stop(file, text):
            if file == "setup":
                assert '  textmsg("STOP: ", why)' in text
                text = text.replace('  textmsg("STOP: ", why)', '  stopl(A_STOP)\n  textmsg("STOP: ", why)')
            return text
        r = Rig([AWAY, "PING"], step_s=0.02, version=VERSION, edit=side_thread_stop)
        Stopped().during(r, "movel", lambda: r.stop_in.put("STOP")).run()
        self.assertEqual(r.runtime_error, CRASH)


class MainProgramStops(Stopped):
    def test_a_side_thread_ending_the_motion_thread_before_the_main_stop_kills_the_program(self):
        def side_thread_kill(file, text):
            if file == "setup":
                assert '  textmsg("STOP: ", why)' in text
                text = text.replace('  textmsg("STOP: ", why)', '  if st[S_RUN] == 1:\n    kill mv_hd\n  end\n  textmsg("STOP: ", why)')
            return text
        r = Rig([AWAY, "PING"], step_s=0.02, version=VERSION, edit=side_thread_kill)
        self.during(r, "movel", lambda: r.stop_in.put("STOP")).run()
        self.assertEqual(r.runtime_error, CRASH)

    def test_stopped_is_answered_only_after_the_arm_has_stopped(self):
        r = self.rig([AWAY, later_ping(), "PING"])
        said = []
        send = r.socket_send_line

        def spy(text, name):
            if name == "stop" and text == "STOPPED":
                said.append((len(r.stopls), r.g["st"][r.g["S_RUN"]]))
            return send(text, name)
        r.socket_send_line = spy
        self.during(r, "movel", self.stop(r)).run()
        self.assertEqual(said, [(1, 0)])                                   # one stopl made, nothing running

    def test_the_side_threads_only_set_flags(self):
        with open(os.path.join(REPO, "robot", "versions", VERSION, "setup.script"), encoding="utf-8") as f:
            text = f.read()
        body = text[text.index("def arm_halt(why):"):text.index("thread stop_thread():")]
        body = "\n".join(l.split("#")[0] for l in body.splitlines())
        for word in ("kill", "stopl", "stopj", "movel", "movej"):
            self.assertNotIn(word, body, word)
        main = text[text.index("def arm_run(n, joint):"):text.index("# ------------------------------------------------------------------ gripper")]
        self.assertRegex(main, r"kill mv_hd[^\n]*\n\s*stopl\(A_STOP\)")          # as PolyScope writes it: nothing in between


class TheOldScript(unittest.TestCase):
    def test_v9_crashes_on_stop_exactly_as_the_real_robot_did(self):
        r = Rig([AWAY, "PING"], step_s=0.02, version="v9")
        Stopped().during(r, "movel", lambda: r.stop_in.put("STOP")).run()
        self.assertEqual(r.runtime_error, CRASH)


def later(cmd):
    from .urscript_fake import Later
    return Later(cmd)


def later_ping():
    from .urscript_fake import Later
    return Later("PING")


if __name__ == "__main__":
    unittest.main()
