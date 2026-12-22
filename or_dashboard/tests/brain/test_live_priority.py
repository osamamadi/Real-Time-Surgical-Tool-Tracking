"""live_priority.py: the safety guard, a full hand-removal session against a fake robot, and its replay."""
import builtins
import io
import math
import os
import random
import re
import socket
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))

from or_dashboard.brain import advisor                                              # noqa: E402
from or_dashboard.brain import live_priority as LP                                  # noqa: E402
from robot.robot_guard import ALLOWED_COMMANDS, SafetyViolation, guarded_send   # noqa: E402
from or_dashboard.brain.sim.benchmark import or_kit_specs                      # noqa: E402
from or_dashboard.brain.sim.simulator import TraySim, Truth                    # noqa: E402
from or_dashboard.tests.brain.test_advisor import item_line                    # noqa: E402


class RecordingConn:
    def __init__(self):
        self.sent = []

    def sendall(self, data):
        self.sent.append(data)


class Guard(unittest.TestCase):
    def test_only_ping_locate_quit_leave_the_pc(self):
        bad = ["MOVE", "POINT#1#", "LOCATE MOVE", "REMOVE", "locate", " LOCATE", "LOCATE\n", "LOCATE\nMOVE",
               "PING;MOVE", "", "QUIT ", b"LOCATE", None, "MOVEJ", "POINT"]
        c = RecordingConn()
        for cmd in bad:
            with self.assertRaises(SafetyViolation, msg=repr(cmd)):
                guarded_send(c, cmd)
        self.assertEqual(c.sent, [], "a refused command must not send a single byte")
        for cmd in ("PING", "LOCATE", "QUIT"):
            guarded_send(c, cmd)
        self.assertEqual(c.sent, [b"<PING>\n", b"<LOCATE>\n", b"<QUIT>\n"])
        self.assertEqual(ALLOWED_COMMANDS, frozenset({"PING", "LOCATE", "QUIT"}))

    def test_arm_commands_only_when_allowed_and_only_exact(self):
        c = RecordingConn()
        for cmd in ("HOME", "HOVER#1#L3#", "PLACE#1#"):           # live_priority / advisor never allow the arm
            with self.assertRaises(SafetyViolation):
                guarded_send(c, cmd)
        bad = ["MOVE", "POINT#1#", "HOVER#1#", "HOVER#0#L3#", "HOVER#11#L3#", "HOVER#1#L0#", "HOVER#1#L3", "hover#1#L3#",
               " HOME", "HOME\n", "HOMEX", "PLACE#9#", "PLACE#0#", "PLACE#1#L2#", "HOVER#1#L3#MOVE", "REMOVE"]
        for cmd in bad:
            with self.assertRaises(SafetyViolation, msg=repr(cmd)):
                guarded_send(c, cmd, allow_arm=True)
        self.assertEqual(c.sent, [])
        for cmd in ("HOME", "HOVER#10#L123#", "PLACE#8#", "LOCATE"):
            guarded_send(c, cmd, allow_arm=True)
        self.assertEqual(c.sent, [b"<HOME>\n", b"<HOVER#10#L123#>\n", b"<PLACE#8#>\n", b"<LOCATE>\n"])

    def test_no_other_socket_writes_in_the_pc_programs(self):
        here = os.path.join(os.path.dirname(__file__), "..", "..", "brain")
        for fn in ("live_priority.py", "advisor.py"):
            with open(os.path.join(here, fn), encoding="utf-8") as f:
                src = f.read()
            self.assertEqual(re.findall(r"\.send(all)?\(", src), [], fn + " writes to a socket outside the guard")
            sent = set(re.findall(r"command\(\s*\"([^\"]*)\"", src))
            self.assertTrue(sent <= ALLOWED_COMMANDS, "%s sends %s" % (fn, sent - ALLOWED_COMMANDS))
            self.assertNotIn("POINT#%d#", src)


class FakeRobot(threading.Thread):
    """Speaks the deployed protocol (LOCATE / MOVE / PING / QUIT) and records every command it receives."""

    def __init__(self, port, sim):
        super().__init__(daemon=True)
        self.port, self.sim = port, sim
        self.received = []

    def run(self):
        for _ in range(200):
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=1)
                break
            except OSError:
                time.sleep(0.05)
        f = s.makefile("rw", encoding="utf-8", newline="\n")

        def say(line):
            f.write(line + "\n")
            f.flush()

        say("HELLO test.urp ready")
        for line in f:
            cmd = line.strip()
            if cmd.startswith("<") and cmd.endswith(">"):     # the PC frames commands as <WORD>
                cmd = cmd[1:-1]
            self.received.append(cmd)
            if "PING" in cmd:
                say("OK PING")
            elif "LOCATE" in cmd:
                say("STEP Eyes Locate")
                dets = self.sim.observe()
                for d in dets:
                    say(item_line(d))
                say("OK LOCATE items=%d target=1 type=%d" % (len(dets), dets[0].type) if dets else "ERR LOCATE no_object")
            elif "MOVE" in cmd:
                say("OK MOVE toward_base new_pose=p[0,0,0,0,0,0]")      # would be motion on the real robot
            elif "QUIT" in cmd:
                say("OK QUIT")
                break
            else:
                say("ERR unknown_command " + cmd)
        s.close()


def overlapping_kit(seed=7):
    T = Truth()
    T.phantom = 0.0
    sim = TraySim(random.Random(seed), or_kit_specs(), [1, 2, 3], tray=(300.0, 220.0), truth=T)
    for k, (x, y, yaw, layer) in {1: (-350, 0, 0, 1), 2: (-340, 0, 70, 2), 3: (-310, 75, 0, 3)}.items():
        sim.tools[k].update(x=x, y=y, yaw=yaw, layer=layer, locked=set())
    sim.top, sim._cache = 3, None
    return sim


class LiveSession(unittest.TestCase):
    def run_main(self, argv, fake_input):
        old = (LP.HERE, advisor.robot_ready, builtins.input, sys.argv, sys.stdout)
        LP.HERE = self.tmp
        advisor.robot_ready = lambda ip: True
        builtins.input = fake_input
        sys.argv = ["live_priority.py"] + argv
        buf = io.StringIO()
        sys.stdout = buf
        try:
            LP.main()
        finally:
            LP.HERE, advisor.robot_ready, builtins.input, sys.argv, sys.stdout = old
        return buf.getvalue()

    def test_hand_removal_session_then_replay(self):
        self.tmp = tempfile.mkdtemp()
        sim = overlapping_kit()
        robot = FakeRobot(50920, sim)
        names = {1: "scissors", 2: "stick", 3: "round box"}
        prompts = []

        def fake_input(prompt=""):
            prompts.append(prompt)
            m = re.search(r"NEW camera type (\d+)", prompt)
            if m:
                return names[int(m.group(1))]
            if "Which tool did you remove" in prompt:
                s = LP.LAST["suggestion"]          # the person takes the recommended tool off the real tray
                if s is not None and s.xy:
                    i = sim._nearest(s.xy)
                    if i is not None:
                        sim._remove(i)
                        sim._cache = None
                return ""                           # Enter = the default (the recommended one)
            fake_input.keys += 1
            if fake_input.keys == 2:
                return "p"                          # must be refused locally, nothing sent
            return "q" if fake_input.keys > 30 else ""

        fake_input.keys = 0
        robot.start()
        text = self.run_main(["--port", "50920", "--robot-ip", "127.0.0.1"], fake_input)
        robot.join(3)

        self.assertTrue(set(robot.received) <= {"PING", "LOCATE", "QUIT"}, robot.received)
        self.assertIn("LOCATE", robot.received)
        self.assertEqual(robot.received[-1], "QUIT")
        self.assertIn("disabled: gripper/pointing not allowed now", text)
        self.assertIn(LP.REMINDER, text)
        self.assertIn("LOOK 1 - shot 1/3", text)
        self.assertIn("RAW look=1 shot=0 ITEM type=", text)                 # raw lines printed as received
        self.assertIn("NEXT: remove #", text)
        self.assertIn("CHECK OK: camera agrees", text)
        self.assertIn("NEXT: tray is empty - DONE", text)
        self.assertIn("COUNT  left the tray: 3  (1 x scissors, 1 x stick, 1 x round box)", text)
        self.assertNotIn("DISAGREE", text)
        self.assertEqual(len(sim.tools), 0)
        self.assertEqual(sum(1 for p in prompts if "NEW camera type" in p), 3)  # each type named once only

        log = [f for f in os.listdir(self.tmp) if f.startswith("brain_log_")][0]
        replay = self.run_main(["--replay", os.path.join(self.tmp, log)], lambda p="": "")
        nxt = lambda t: re.findall(r"^  NEXT: .*$", t, re.M)
        self.assertEqual(nxt(text), nxt(replay))
        self.assertGreater(len(nxt(text)), 2)
        self.assertIn("NEXT: tray is empty - DONE", replay)


if __name__ == "__main__":
    unittest.main()
