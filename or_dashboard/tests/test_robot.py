"""--source robot against a fake robot over real sockets: the robot connects to us on the line protocol
(like test.urp does on Play), and a fake status server answers robotmode / safetystatus / programState
(like the robot's port 29999). Same idea as tray_brain/tests/test_advisor.py."""
import math
import os
import random
import socket
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
import json

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from brain import Brain                                      # noqa: E402
from sim.benchmark import or_kit_specs                       # noqa: E402
from sim.simulator import TraySim, Truth                     # noqa: E402

from or_dashboard.engine import Engine                       # noqa: E402
from or_dashboard.server import serve                        # noqa: E402
from or_dashboard.sources import LookLog, ReplaySource, RobotSource, item_line, robot_word  # noqa: E402
from or_dashboard.store import Store                         # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class FakeDashboard(threading.Thread):
    """The robot's status server on port 29999: one connection per question round, like advisor.robot_ready()."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.state = {"robotmode": "Robotmode: RUNNING", "safetystatus": "Safetystatus: NORMAL",
                      "programState": "PLAYING test.urp"}
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(5)
        self.stop = False

    def run(self):
        self.srv.settimeout(0.2)
        while not self.stop:
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with c:
                f = c.makefile("rw", encoding="utf-8", newline="\n")
                f.write("Connected: Universal Robots Dashboard Server\n")
                f.flush()
                for line in f:
                    f.write(self.state.get(line.strip(), "could not understand: '%s'" % line.strip()) + "\n")
                    f.flush()

    def close(self):
        self.stop = True
        self.srv.close()


class FakeRobot(threading.Thread):
    """Connects like test.urp on Play and answers LOCATE / PING / QUIT with the real line format."""

    def __init__(self, port, sim):
        super().__init__(daemon=True)
        self.port, self.sim = port, sim
        self.locates = 0
        self.got = []
        self.fail_next = None            # a final line to send instead of a normal LOCATE answer

    def person_takes_one(self):
        if self.sim.tools:
            R = self.sim._rel()
            free = [i for i in self.sim.tools if not R["above"][i]] or list(self.sim.tools)
            self.sim._remove(free[0])
            self.sim._cache = None

    def run(self):
        for _ in range(200):
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=2)
                break
            except OSError:
                time.sleep(0.02)
        f = s.makefile("rw", encoding="utf-8", newline="\n")

        def say(line):
            f.write(line + "\n")
            f.flush()

        say("HELLO test.urp ready")
        for line in f:
            cmd = line.strip()
            if cmd.startswith("<") and cmd.endswith(">"):     # the PC frames commands as <WORD>
                cmd = cmd[1:-1]
            self.got.append(cmd)
            if "LOCATE" in cmd:
                self.locates += 1
                say("STEP Eyes Locate")
                if self.fail_next:
                    say(self.fail_next)
                    self.fail_next = None
                    continue
                dets = self.sim.observe()
                for d in dets:
                    say(item_line(d))
                say("OK LOCATE items=%d target=1 type=%d" % (len(dets), dets[0].type) if dets
                    else "ERR LOCATE no_object")
            elif "PING" in cmd:
                say("OK PING")
            elif "QUIT" in cmd:
                say("OK QUIT")
                break
            else:
                say("ERR unknown_command " + cmd)
        s.close()


def lab_sim(seed=3):
    T = Truth()
    T.phantom = 0.0
    T.type_conf = 0.0
    return TraySim(random.Random(seed), or_kit_specs(), [1, 2, 3], tray=(320.0, 240.0), truth=T)


def brain_for(sim):
    def make():
        b = Brain(mode="human")
        b.lib.specs.update(or_kit_specs())
        for typ, z in sim.nz.items():
            b.mem.see_z(typ, z)
        return b
    return make


class RobotLink(unittest.TestCase):
    """Real robot = manual: nothing moves the arm unless a person presses Look / Removed (after a countdown)."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.dash_port, self.robot_port = free_port(), free_port()
        self.dash = FakeDashboard(self.dash_port)
        self.dash.start()
        self.log = LookLog(os.path.join(self.tmp, "looks_robot.txt"))
        self.src = RobotSource("127.0.0.1", port=self.robot_port, dash_port=self.dash_port, log=self.log,
                               poll_every=0.1, bind="127.0.0.1")
        self.sim = lab_sim()
        self.store = Store(os.path.join(self.tmp, "db.sqlite3"))
        self.e = Engine(self.src, self.store, brain_for(self.sim), countdown=0.0)
        self.assertTrue(self.e.manual)

    def tearDown(self):
        self.src.close()
        self.dash.close()
        self.log.close()
        self.store.close()

    def press(self, kind="look", tid=None):
        """A button press with the countdown skipped (the countdown itself is tested below)."""
        ok, err = self.e.press(kind, tid)
        if not ok:
            self.e.message = err
            return False
        return self.e._do_press(self.e.press_state)

    def take_and_press(self, robot):
        """The person takes a free tool off the (simulated) tray and presses Removed for it."""
        R = self.sim._rel()
        free = [i for i in self.sim.tools if not R["above"][i]] or list(self.sim.tools)
        xy = (self.sim.tools[free[0]]["x"], self.sim.tools[free[0]]["y"])
        self.sim._remove(free[0])
        self.sim._cache = None
        return self.press("removed", self.e._nearest_track(xy))

    def test_full_run_over_the_socket(self):
        e, src = self.e, self.src
        self.assertTrue(wait_for(lambda: src.status is not None))
        self.assertEqual(e.snapshot()["robot"], {"status": "offline", "word": "No robot"})
        self.assertFalse(self.press())
        self.assertIn("not ready", e.message)
        self.assertFalse(e.look_once(), "no look outside a press")

        robot = FakeRobot(self.robot_port, self.sim)
        robot.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))
        self.assertEqual(e.snapshot()["robot"], {"status": "live", "word": "Live"})
        self.assertFalse(e._due(), "real robot: never looks by itself")
        self.assertFalse(e.look_once())
        self.assertEqual(robot.locates, 0)

        self.assertTrue(self.press())              # one press: the start count's looks back to back
        self.assertGreaterEqual(robot.locates, 6)
        self.assertEqual(e.phase, "running")
        self.assertEqual(e.start["text"], "3 of 3 found")
        for _ in range(8):
            self.take_and_press(robot)
            self.assertTrue(e.count_consistent())
            if e.phase == "end":
                break
        s = e.snapshot()
        self.assertEqual(s["phase"], "end")
        self.assertEqual((s["end"]["counted"], s["end"]["total"]), (3, 3))
        self.assertTrue(all(n["level"] != "disagree" for n in e.answer_notes))
        self.assertTrue(set(robot.got) <= {"PING", "LOCATE", "QUIT"}, robot.got)
        moved, run_id = e.moved(), e.run_id
        self.assertEqual(e.confirm("lab test", force=True), (True, ""))
        self.assertEqual(len(self.store.final_counts(run_id)), 3)
        self.assertEqual(e.phase, "waiting")

        # the robot log (live_priority format, with the "Removed" answers) replays to the same count
        self.log.close()
        rep = ReplaySource(self.log.path)
        e2 = Engine(rep, Store(":memory:"), brain_for(self.sim))
        while e2.phase != "end" and e2.look_once():
            pass
        self.assertEqual(e2.moved(), moved)

        src.close()
        self.assertTrue(wait_for(lambda: "QUIT" in robot.got))
        self.assertTrue(set(robot.got) <= {"PING", "LOCATE", "QUIT"}, robot.got)

    def test_safety_stop_and_camera_errors_send_or_count_nothing(self):
        e, src = self.e, self.src
        robot = FakeRobot(self.robot_port, self.sim)
        robot.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))

        self.dash.state["safetystatus"] = "Safetystatus: PROTECTIVE_STOP"
        self.assertTrue(wait_for(lambda: e.snapshot()["robot"]["word"] == "Safety stop"))
        self.assertFalse(self.press())
        self.assertEqual(robot.locates, 0, "nothing may be sent during a safety stop")

        self.dash.state["safetystatus"] = "Safetystatus: NORMAL"
        self.dash.state["programState"] = "STOPPED test.urp"
        self.assertTrue(wait_for(lambda: e.snapshot()["robot"]["word"] == "Stopped"))
        self.assertFalse(self.press())
        self.assertEqual(robot.locates, 0)

        self.dash.state["programState"] = "PLAYING test.urp"
        self.assertTrue(wait_for(lambda: e.snapshot()["robot"]["word"] == "Live"))
        robot.fail_next = "ERR LOCATE camera_timeout"
        self.assertFalse(self.press())
        self.assertEqual(robot.locates, 1)
        self.assertIsNone(e.rep, "a camera error must never be read as an empty tray")
        self.assertIn("Look cancelled", e.message)

        self.assertTrue(self.press())
        self.assertIsNotNone(e.rep)

    def test_play_pressed_again_replaces_the_old_connection(self):
        e, src = self.e, self.src
        first = FakeRobot(self.robot_port, self.sim)
        first.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))
        self.assertTrue(self.press())
        self.assertEqual(e.snapshot()["picture"]["state"], "ready")     # no camera in this test: one chip, Ready
        self.assertTrue(e.pose_ok)
        second = FakeRobot(self.robot_port, self.sim)          # Stop + Play on the tablet: a new connection
        second.start()
        self.assertTrue(wait_for(lambda: any("connected again" in x for x in self.log.tail())))
        e._watch_pose()
        self.assertFalse(e.pose_ok, "a new connection: the arm may have been moved")
        self.assertTrue(self.press(), "the first look after a new Play must work")
        self.assertGreaterEqual(second.locates, 3)

    def test_a_safety_stop_in_the_middle_of_a_look_stops_after_the_current_shot(self):
        e, src = self.e, self.src
        robot = FakeRobot(self.robot_port, self.sim)
        real_observe = self.sim.observe

        def observe_then_stop():
            self.dash.state["safetystatus"] = "Safetystatus: PROTECTIVE_STOP"   # while the first shot is taken
            return real_observe()
        self.sim.observe = observe_then_stop
        robot.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))
        self.assertFalse(self.press())
        self.assertEqual(robot.locates, 1, "no further LOCATE after the robot left its normal state")
        self.assertIsNone(e.rep, "a look cut short counts nothing")

    def test_never_looks_by_itself_only_after_press_and_countdown(self):
        e, src = self.e, self.src
        e.countdown = 0.4
        robot = FakeRobot(self.robot_port, self.sim)
        robot.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))
        e.look_every = 0.01
        e.run_forever()
        try:
            time.sleep(0.5)
            self.assertEqual(robot.locates, 0, "program playing, tools on the tray: still no look without a press")
            self.assertTrue(e.press("look")[0])
            s = e.snapshot()
            self.assertEqual((s["press"]["kind"], s["press"]["n"]), ("look", 1))
            self.assertTrue(e.cancel()[0])                    # Cancel during "Hands out of the tray"
            time.sleep(0.6)
            self.assertEqual(robot.locates, 0, "a cancelled press sends nothing")
            self.assertTrue(e.press("look")[0])
            self.assertFalse(e.press("look")[0], "one press at a time")
            self.assertTrue(wait_for(lambda: e.phase == "running"))
            n = robot.locates
            self.assertGreaterEqual(n, 6)
            time.sleep(0.5)
            self.assertEqual(robot.locates, n, "after the press: no more looks by themselves")
            self.dash.state["programState"] = "STOPPED test.urp"
            self.assertTrue(wait_for(lambda: e.snapshot()["robot"]["word"] == "Stopped"))
            self.assertFalse(e.press("look")[0])
        finally:
            e.shutdown()

    def test_only_what_the_person_confirms_is_committed(self):
        e, src = self.e, self.src
        robot = FakeRobot(self.robot_port, self.sim)
        robot.start()
        self.assertTrue(wait_for(lambda: src.state()["linked"]))
        self.assertTrue(self.press())
        commits = []
        real = e.brain.commit
        e.brain.commit = lambda a: (commits.append((a.kind, a.track_id)), real(a))
        suggestion = e.rep.action.track_id
        self.assertTrue(self.press("look"))                 # a plain look: nothing is committed
        self.assertEqual(commits, [])
        other = next(t.id for t in e.brain.world.live() if t.id != suggestion)
        self.assertTrue(self.press("removed", other))       # the person took ANOTHER tool than suggested
        self.assertEqual(commits[0], ("human", other))
        self.assertNotIn(("human", suggestion), commits)
        self.assertTrue(any("removed=#%d" % other in x for x in self.log.tail()))

    def test_the_camera_is_read_only_after_the_look_never_during_locate(self):
        from or_dashboard.camera import CameraFeed
        from or_dashboard.tests.test_lab import FakeEyes
        eyes = FakeEyes()
        times = []

        class SlowRobot(FakeRobot):
            def run(inner):
                real = inner.sim.observe

                def observe():
                    t0 = time.perf_counter()                  # (monotonic() ticks in 15 ms steps on Windows)
                    time.sleep(0.15)                          # Eyes Locate takes a while
                    out = real()
                    times.append((t0, time.perf_counter()))
                    return out
                inner.sim.observe = observe
                FakeRobot.run(inner)
        cam = CameraFeed(eyes.url)
        self.e.camera = cam
        try:
            robot = SlowRobot(self.robot_port, self.sim)
            robot.start()
            self.assertTrue(wait_for(lambda: self.src.state()["linked"]))
            self.assertEqual(self.e.snapshot()["picture"]["state"], "never")    # no look yet: no picture
            self.assertTrue(self.press())
            self.assertTrue(times and cam.fetches)
            for t0, t1 in times:
                self.assertFalse([f for f in cam.fetches if t0 <= f <= t1], "camera read while Eyes Locate ran")
            pic = self.e.snapshot()["picture"]
            self.assertEqual((pic["state"], pic["has"]), ("ready", True))
            self.assertRegex(pic["taken"], r"^\d\d:\d\d:\d\d$")
            self.dash.state["programState"] = "STOPPED test.urp"
            self.assertTrue(wait_for(lambda: self.e.snapshot()["picture"]["state"] == "stopped"))
        finally:
            eyes.close()


class RobotOnly(unittest.TestCase):
    def test_a_connection_from_another_address_is_refused(self):
        port = free_port()
        log = LookLog()
        src = RobotSource("10.255.255.1", port=port, dash_port=free_port(), log=log, poll_every=5, bind="127.0.0.1")
        try:
            c = socket.create_connection(("127.0.0.1", port), timeout=2)
            self.assertTrue(wait_for(lambda: any("refused" in line for line in log.tail())))
            c.close()
            self.assertFalse(src.state()["linked"])
        finally:
            src.close()

    def test_one_word_robot_state(self):
        ok = {"robotmode": "Robotmode: RUNNING", "safetystatus": "Safetystatus: NORMAL", "programState": "PLAYING test.urp"}
        self.assertEqual(robot_word(ok, True)[0], "Working")
        self.assertEqual(robot_word(ok, False)[0], "Not connected")
        self.assertEqual(robot_word(None, True)[0], "Not connected")
        self.assertEqual(robot_word(dict(ok, safetystatus="Safetystatus: PROTECTIVE_STOP"), True)[0], "Safety stop")
        self.assertEqual(robot_word(dict(ok, safetystatus="Safetystatus: ROBOT_EMERGENCY_STOP"), True)[0], "Safety stop")
        self.assertEqual(robot_word(dict(ok, safetystatus="Safetystatus: REDUCED"), True)[0], "Working")
        self.assertEqual(robot_word(dict(ok, programState="PAUSED test.urp"), True)[0], "Stopped")
        self.assertEqual(robot_word(dict(ok, robotmode="Robotmode: IDLE"), True)[0], "Stopped")

    def test_item_line_round_trip(self):
        import advisor
        from brain import Detection
        d = Detection(2, -412.5, 33.25, 7.5, 221.3, reach="out_of_reach")
        back = advisor.parse_item(item_line(d), 0)
        self.assertEqual((back.type, back.reach), (2, "out_of_reach"))
        self.assertAlmostEqual(back.x, d.x, places=2)
        self.assertAlmostEqual(back.yaw, d.yaw, delta=0.01)


class WebServer(unittest.TestCase):
    def test_pages_and_api(self):
        from or_dashboard.tests.test_engine import make
        e, src, _ = make()
        httpd = serve(e, "127.0.0.1", 0)
        port = httpd.server_address[1]
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        base = "http://127.0.0.1:%d" % port

        def get(path):
            with urllib.request.urlopen(base + path, timeout=5) as r:
                return r.status, r.read().decode("utf-8")

        def post(path, body):
            req = urllib.request.Request(base + path, data=json.dumps(body).encode(), method="POST",
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=5) as r:
                return json.loads(r.read())
        try:
            code, text = get("/")                                        # the control page (the old main screen is gone)
            self.assertEqual(code, 200)
            self.assertIn("<title>Control</title>", text)
            self.assertNotIn("http://", text.replace("http://www.w3.org", ""))   # nothing from the internet
            for gone in ("/kit", "/engineer", "/vision"):
                with self.assertRaises(urllib.error.HTTPError):
                    get(gone)
            for f in ("live.css", "control.css", "control.js"):
                self.assertEqual(get("/static/" + f)[0], 200)
            for f in ("or.css", "draw.js", "kit.js", "engineer.js", "live.js"):
                with self.assertRaises(urllib.error.HTTPError):
                    get("/static/" + f)
            with self.assertRaises(urllib.error.HTTPError):
                get("/static/../store.py")
            st = json.loads(get("/api/state")[1])
            self.assertEqual((st["phase"], st["robot"]["word"]), ("waiting", "Live"))
            self.assertEqual(post("/api/kit", {"kit": [{"name": "a", "type": 1, "count": 1},
                                                        {"name": "b", "type": 1, "count": 1}]})["ok"], False)
            for gone in ("/api/start", "/api/pause", "/api/autolook", "/api/label", "/api/newrun"):
                with self.assertRaises(urllib.error.HTTPError):
                    post(gone, {})
            self.assertTrue(post("/api/look", {})["ok"])
            e.look_once()
            self.assertFalse(post("/api/answer", {"id": "t99", "answer": "removed"})["ok"])
            self.assertFalse(post("/api/confirm", {"who": "RN"})["ok"])
            st = json.loads(get("/api/state")[1])
            self.assertEqual(st["phase"], "start")
            self.assertNotIn("label", st)
            eng = json.loads(get("/api/engineer")[1])
            self.assertEqual(len(eng["shots"]), 3)
            self.assertIn("plan", eng)
        finally:
            httpd.shutdown()
            httpd.server_close()


if __name__ == "__main__":
    unittest.main()
