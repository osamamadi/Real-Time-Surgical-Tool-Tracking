"""Arm guide (stage 1: HOVER + HOME) against a fake robot that speaks the v3 script's protocol over a real socket:
exact commands only, look numbers, stale refusals, slow moves that can be interrupted."""
import os
import random
import socket
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from sim.benchmark import or_kit_specs                       # noqa: E402
from sim.simulator import TraySim, Truth                     # noqa: E402

from or_dashboard.engine import Engine                       # noqa: E402
from or_dashboard.sources import LookLog, RobotSource, item_line   # noqa: E402
from or_dashboard.store import Store                         # noqa: E402
from or_dashboard.tests.test_robot import FakeDashboard, brain_for, free_port, wait_for   # noqa: E402

V3 = "v3-armguide"


class FakeRobotV3(threading.Thread):
    """Like robot/versions/v3/wait_cmd.script: frames <WORD>, exact match, look_id, HOVER#k#L<n>#, HOME."""

    def __init__(self, port, sim, version=V3, move_time=0.05):
        super().__init__(daemon=True)
        self.port, self.sim, self.version, self.move_time = port, sim, version, move_time
        self.got, self.moves = [], []
        self.look_id, self.n_items, self.fresh, self.hovered = 0, 0, False, False
        self.on_move = None                  # called at the start of a move (tests use it to cause a stop)
        self.at_pose = False                 # the arm is at the camera pose (WATCH checks it, like the v4 script)

    def run(self):
        for _ in range(200):
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=2)
                break
            except OSError:
                time.sleep(0.02)
        s.settimeout(None)                   # the real robot program waits for the next command as long as it takes
        f = s.makefile("rw", encoding="utf-8", newline="\n")

        def say(line):
            f.write(line + "\n")
            f.flush()

        say("HELLO test.urp ready " + self.version if self.version else "HELLO test.urp ready")
        for raw in f:
            raw = raw.strip()
            cmd = raw[1:-1] if raw.startswith("<") and raw.endswith(">") else raw
            self.got.append(cmd)
            if cmd == "PING":
                say("OK PING " + self.version)
            elif cmd == "SNAP" and self.version == "v5-snap":
                if self.hovered:
                    say("ERR SNAP arm_not_home (send HOME first)")
                elif not self.at_pose:
                    say("ERR SNAP not_at_camera_pose")
                else:
                    say("STEP Eyes Locate clean")
                    say("OK SNAP")
            elif cmd in ("LOCATE", "WATCH") and (cmd == "LOCATE" or self.version in ("v4-monitor", "v5-snap")):
                if self.hovered:
                    say("ERR %s arm_not_home (send HOME first)" % cmd)
                    continue
                if cmd == "WATCH" and not self.at_pose:
                    say("ERR WATCH not_at_camera_pose")
                    continue
                self.look_id += 1
                if cmd == "LOCATE":
                    self.at_pose = True              # Eyes Locate takes the arm to the camera pose
                say("STEP Eyes Locate")
                dets = self.sim.observe()
                for d in dets:
                    say(item_line(d))
                self.n_items, self.fresh = len(dets), True
                say("OK %s items=%d look=%d" % (cmd, len(dets), self.look_id) if dets
                    else "ERR %s no_object look=%d" % (cmd, self.look_id))
            elif cmd == "HOME":
                self.moves.append("HOME")
                say("STEP Arm -> camera pose")
                self._move()
                self.hovered = False
                say("OK HOME")
            elif cmd.startswith("HOVER#"):
                parts = cmd.split("#")
                ok = len(parts) == 4 and parts[3] == "" and parts[1].isdigit() and parts[2].startswith("L")
                if not ok:
                    say("ERR unknown_command " + cmd)
                elif parts[2] != "L%d" % self.look_id:
                    say("ERR HOVER stale (latest look is %d)" % self.look_id)
                elif not self.fresh:
                    say("ERR HOVER no_fresh_look (run LOCATE first)")
                elif int(parts[1]) > self.n_items:
                    say("ERR HOVER bad_item_number")
                else:
                    self.fresh = False
                    self.moves.append(cmd)
                    say("STEP Arm -> above item " + parts[1])
                    self._move()
                    self.hovered = True
                    say("OK HOVER item=" + parts[1])
            elif cmd == "QUIT":
                say("OK QUIT")
                break
            else:
                say("ERR unknown_command " + cmd)
        s.close()

    def _move(self):
        if self.on_move:
            self.on_move()
        time.sleep(self.move_time)


def lab_sim():
    T = Truth()
    T.phantom = 0.0
    T.type_conf = 0.0
    sim = TraySim(random.Random(3), or_kit_specs(), [1, 2, 3], tray=(200.0, 180.0), centre=(-290.0, 20.0), truth=T)   # all within 200-400 mm
    return sim


class ArmGuide(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(os.path.join(self.tmp, "looks.txt"))
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        self.sim = lab_sim()
        self.e = Engine(self.src, Store(":memory:"), brain_for(self.sim), countdown=0.0)

    def tearDown(self):
        self.src.close()
        self.dash.close()
        self.log.close()

    def connect(self, **kw):
        self.robot = FakeRobotV3(self.robot_port, self.sim, **kw)
        self.robot.start()
        self.assertTrue(wait_for(lambda: self.src.state()["linked"]))
        self.assertTrue(wait_for(lambda: self.src.version is not None or kw.get("version") is not None))
        self.assertTrue(wait_for(lambda: self.src.state()["ready"]))

    def press(self, kind, tid=None):
        ok, err = self.e.press(kind, tid)
        if not ok:
            return False, err
        return self.e._do_press(self.e.press_state), self.e.message

    def test_arm_guide_needs_the_v3_script_and_an_explicit_choice(self):
        self.connect(version="")
        self.assertFalse(self.e.set_mode("arm")[0], "old script: Arm guide must stay off")
        self.assertEqual(self.e.mode, "hand", "Hand only is the default")
        self.assertFalse(self.e.press("hover")[0])

    def test_hover_take_home_and_check(self):
        self.connect()
        self.assertTrue(self.press("look")[0])
        self.assertEqual(self.e.phase, "running")
        self.assertTrue(self.e.set_mode("arm")[0])
        nxt = self.e.rep.action.track_id
        t = self.e.brain.world.tracks[nxt]
        ok, _ = self.press("hover")
        self.assertTrue(ok, self.e.message)
        k = t.index + 1
        self.assertEqual(self.robot.moves, ["HOVER#%d#L%d#" % (k, self.robot.look_id)])
        s = self.e.snapshot()
        self.assertEqual((s["arm"]["step"], s["picture"]["state"]), ("above", "pose"))
        self.assertFalse(self.e.press("look")[0], "the arm stands above a tool: no Look, no other move")
        self.assertFalse(self.e.press("hover")[0])
        # the person takes the tool from under the arm, presses Picked: HOME, then one look checks it
        xy = (t.x, t.y)
        i = self.sim._nearest(xy)
        self.sim._remove(i)
        self.sim._cache = None
        ok, _ = self.press("picked")
        self.assertTrue(ok, self.e.message)
        self.assertEqual(self.robot.moves[-1], "HOME")
        self.assertIsNone(self.e.arm)
        self.assertEqual(self.e.answer_notes[0]["level"], "ok", self.e.answer_notes)
        allowed = {"PING", "LOCATE", "QUIT", "HOME"}
        self.assertTrue(all(c in allowed or c.startswith("HOVER#") for c in self.robot.got), self.robot.got)

    def test_unreachable_or_mismatched_target_sends_nothing(self):
        self.connect()
        self.assertTrue(self.press("look")[0])
        self.assertTrue(self.e.set_mode("arm")[0])
        t = self.e.brain.world.tracks[self.e.rep.action.track_id]
        far = self.src.last_items[t.index]
        old = (far.x, far.y, t.x, t.y)
        far.x, t.x = -430.0, -430.0                       # 430+ mm from the base: beyond the 400 mm limit
        ok, err = self.e.press("hover")
        self.assertFalse(ok)
        self.assertIn("from the robot base (limit 400)", err)
        far.x, far.y, t.x, t.y = old
        far.x += 40.0                                     # the robot's item k is somewhere else: not the NEXT tool
        ok, err = self.e.press("hover")
        self.assertFalse(ok)
        self.assertIn("is not the", err)
        far.x -= 40.0
        self.assertEqual(self.robot.moves, [])

    def test_hover_only_above_a_tool_seen_in_every_shot(self):
        self.connect()
        self.assertTrue(self.press("look")[0])
        self.assertTrue(self.e.set_mode("arm")[0])
        t = self.e.brain.world.tracks[self.e.rep.action.track_id]
        t.hits, t.shots = 2, 3                            # seen in 2 of 3 shots: could be a phantom
        ok, err = self.e.press("hover")
        self.assertFalse(ok)
        self.assertIn("not seen in every shot", err)
        self.assertEqual(self.robot.moves, [])

    def test_a_stale_look_is_refused_by_the_robot(self):
        self.connect()
        self.assertTrue(self.press("look")[0])
        self.assertTrue(self.e.set_mode("arm")[0])
        ok, err = self.e.press("hover")
        self.assertTrue(ok, err)
        p = self.e.press_state
        p["cmd"] = "HOVER#1#L%d#" % (self.robot.look_id - 1)          # as if planned on an older look
        ok = self.e._do_press(p)
        self.assertFalse(ok)
        self.assertIn("stale", self.e.message)
        self.assertEqual(self.robot.moves, [])

    def test_a_protective_stop_during_the_move_locks_until_look(self):
        self.connect(move_time=1.5)
        self.assertTrue(self.press("look")[0])
        self.assertTrue(self.e.set_mode("arm")[0])
        self.robot.on_move = lambda: self.dash.state.update(safetystatus="Safetystatus: PROTECTIVE_STOP")
        ok, _ = self.press("hover")
        self.assertFalse(ok)
        s = self.e.snapshot()
        self.assertEqual(s["arm"]["step"], "interrupted")
        self.assertIn("Interrupted", self.e.message)
        self.robot.on_move = None
        self.dash.state["safetystatus"] = "Safetystatus: NORMAL"
        self.assertTrue(wait_for(lambda: self.src.state()["ready"]))
        time.sleep(1.7)                                   # the fake robot finishes its old move ("OK HOVER", late)
        self.assertFalse(self.e.press("hover")[0], "locked: only Look")
        self.assertFalse(self.e.press("picked")[0])
        self.robot.hovered = False                        # (the real script: LOCATE lifts the arm and looks)
        ok, _ = self.press("look")
        self.assertTrue(ok, self.e.message)
        self.assertIsNone(self.e.arm, "a clean look clears the lock")
        self.assertTrue(any("(late, ignored) OK HOVER" in x for x in self.log.tail()))

    def test_cancel_during_the_countdown_sends_nothing(self):
        self.connect()
        self.assertTrue(self.press("look")[0])
        self.assertTrue(self.e.set_mode("arm")[0])
        self.e.countdown = 5.0
        self.assertTrue(self.e.press("hover")[0])
        self.assertTrue(self.e.snapshot()["press"]["where"].startswith("Arm -> above "))
        self.assertTrue(self.e.cancel()[0])
        self.assertIsNone(self.e._press_due())
        self.assertEqual(self.robot.moves, [])


if __name__ == "__main__":
    unittest.main()
