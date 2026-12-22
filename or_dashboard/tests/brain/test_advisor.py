"""End-to-end check of advisor.py against a fake robot speaking the real line protocol over a real socket."""
import builtins
import io
import math
import os
import random
import socket
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))

from or_dashboard.brain import advisor                                              # noqa: E402
from or_dashboard.brain.sim.benchmark import true_specs                        # noqa: E402
from or_dashboard.brain.sim.simulator import TraySim, Truth                    # noqa: E402


def item_line(d):
    """What collect.script sends: metres, and the tool-down orientation as a rotation vector."""
    half = math.radians(d.yaw) / 2.0
    return "ITEM type=%d reach=ok pose=p[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]" % (
        d.type, d.x / 1000.0, d.y / 1000.0, d.z / 1000.0, math.pi * math.cos(half), math.pi * math.sin(half), 0.0)


class FakeRobot(threading.Thread):
    """Connects like test.urp does and answers LOCATE / POINT#k# / QUIT."""

    def __init__(self, port, sim):
        super().__init__(daemon=True)
        self.port, self.sim = port, sim
        self.locates = 0
        self.pointed = []
        self.fresh = False

    def person_takes_one(self):
        """What a person does between looks: take away a tool that nothing lies on."""
        if self.sim.tools:
            R = self.sim._rel()
            free = [i for i in self.sim.tools if not R["above"][i]] or list(self.sim.tools)
            self.sim._remove(free[0])
            self.sim._cache = None

    def run(self):
        for _ in range(100):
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
            if "LOCATE" in cmd:
                self.locates += 1
                say("STEP Eyes Locate")
                dets = self.sim.observe()
                for d in dets:
                    say(item_line(d))
                self.fresh = True
                say("OK LOCATE items=%d target=1 type=%d" % (len(dets), dets[0].type) if dets else "ERR LOCATE no_object")
            elif "POINT" in cmd:
                k = int(cmd.split("#")[1])
                if not self.fresh:
                    say("ERR POINT no_fresh_look (run LOCATE first)")
                else:
                    self.fresh = False
                    self.pointed.append(k)
                    say("STEP pointing at item %d" % k)
                    say("OK POINT item=%d" % k)
            elif "QUIT" in cmd:
                say("OK QUIT")
                break
            else:
                say("ERR unknown_command " + cmd)
        s.close()


class AdvisorLive(unittest.TestCase):
    def test_full_session_over_the_socket(self):
        rng = random.Random(5)
        T = Truth()
        T.phantom = 0.0
        sim = TraySim(rng, true_specs(), [1, 2, 3, 1], tray=(300.0, 220.0), truth=T)
        port = 50917
        robot = FakeRobot(port, sim)
        keys = iter(["", "p", "m", "", "", "", "", "", "", "", "q"])  # look, p (disabled), memory, looks..., quit

        def fake_input(prompt=""):
            key = next(keys)
            if key == "" and robot.locates:                         # before every look but the first,
                robot.person_takes_one()                            # the person takes one tool by hand
            return key

        tmp = tempfile.mkdtemp()
        old = (advisor.HERE, advisor.robot_ready, builtins.input, sys.argv, sys.stdout)
        advisor.HERE = tmp
        advisor.robot_ready = lambda ip: True                       # no dashboard on this machine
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
        text = buf.getvalue()
        robot.join(2)
        self.assertIn("HELLO test.urp ready", text)
        self.assertIn("LOOK 1 | ", text)
        self.assertIn("PLAN", text)
        self.assertIn("disabled: gripper/pointing not allowed now", text)   # safety rule: p sends nothing
        self.assertEqual(robot.pointed, [])
        self.assertIn("removed:", text)                            # it noticed tools being taken
        self.assertIn("DONE", text)                                # and that the tray ended up empty
        self.assertEqual(len(sim.tools), 0)
        self.assertIn("COUNT  left the tray: 4  (2 x type1, 1 x type2, 1 x type3)", text)   # the count is right
        # the log can be replayed without the robot and tells the same story
        log = [f for f in os.listdir(tmp) if f.startswith("brain_log_")][0]
        old = (sys.argv, sys.stdout, advisor.HERE)
        sys.argv = ["advisor.py", "--replay", os.path.join(tmp, log)]
        buf2 = io.StringIO()
        sys.stdout = buf2
        advisor.HERE = tmp
        try:
            advisor.main()
        finally:
            sys.argv, sys.stdout, advisor.HERE = old
        self.assertIn("DONE", buf2.getvalue())
        self.assertEqual(text.count("LOOK "), buf2.getvalue().count("LOOK "))

    def test_teaching_a_tool_finds_its_axis(self):
        import json
        import math as m
        rng = random.Random(8)
        T = Truth()
        T.phantom = 0.0
        specs = true_specs()                      # type 1 (scissors): the camera's angle is 37 deg off the tool axis
        sim = TraySim(rng, specs, [1], tray=(300.0, 220.0), truth=T)
        tool = sim.tools[1]
        port = 50918
        robot = FakeRobot(port, sim)
        answers = {"name": "my scissors", "shape": "2", "length": "145", "width": "9", "outer": "27"}

        def fake_input(prompt=""):
            if "o A B" in prompt:
                fake_input.n += 1
                return "t" if fake_input.n == 1 else "q"
            if "when done" in prompt:             # the person slides the tool 5 cm toward its tip
                axis = m.radians(tool["yaw"] + specs[1].axis_deg)
                tool["x"] += 50.0 * m.cos(axis)
                tool["y"] += 50.0 * m.sin(axis)
                sim._cache = None
                return ""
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
        self.assertIn("saved 'my scissors'", buf.getvalue())
        with open(os.path.join(tmp, "tools.json")) as f:
            saved = json.load(f)["tools"]["1"]
        self.assertTrue(saved["calibrated"])
        self.assertEqual(saved["kind"], "ring_handle")
        err = abs((saved["axis_deg"] - specs[1].axis_deg + 180.0) % 360.0 - 180.0)
        self.assertLess(err, 4.0, "taught axis is off by %.1f deg" % err)
        with open(os.path.join(tmp, "brain_memory.json")) as f:
            self.assertEqual(len(json.load(f)["z"]["1"]), 2)          # resting height recorded from both looks

    def test_item_line_parsing_matches_the_robot_format(self):
        d = advisor.parse_item("ITEM type=1 reach=out_of_reach pose=p[-0.425941, -0.033231, 0.007127, 1.110572, -2.949552, -0.010344]", 0)
        self.assertEqual((d.type, d.reach), (1, "out_of_reach"))
        self.assertAlmostEqual(d.x, -425.941, places=3)
        self.assertAlmostEqual(d.z, 7.127, places=3)
        self.assertAlmostEqual(d.yaw, 221.3, delta=0.2)             # the angle pc_controller printed for this line
        self.assertIsNone(advisor.parse_item("ITEM garbage", 0))


if __name__ == "__main__":
    unittest.main()
