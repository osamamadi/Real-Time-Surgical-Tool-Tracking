"""The removal-priority brain inside the dashboard: one guard, one port owner, one name file, one count,
only confirmed removals committed, the map / why data, calibration, and logs that both programs replay."""
import glob
import io
import json
import os
import re
import shutil
import socket
import sys
import tempfile
import unittest
from collections import Counter

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401  (puts tray_brain on the path)
from or_dashboard import HERE, TRAY_BRAIN                    # noqa: E402
from brain import Brain                                      # noqa: E402
from robot_guard import SafetyViolation                      # noqa: E402
from ports import PortBusy, exclusive_bind                   # noqa: E402

from or_dashboard import calib as CAL                        # noqa: E402
from or_dashboard.engine import Engine                       # noqa: E402
from or_dashboard.sources import LookLog, ReplaySource, RobotSource, SimSource   # noqa: E402
from or_dashboard.store import Store                         # noqa: E402
from or_dashboard.tests.test_engine import BOX, SCISSORS, STICK, ScriptSource, brain, looks, make   # noqa: E402

TODAY_LOG = os.path.join(TRAY_BRAIN, "brain_log_20261117.txt")


class OneGuard(unittest.TestCase):
    def test_no_socket_write_outside_the_guard_anywhere_in_or_dashboard(self):
        hits = []
        for path in glob.glob(os.path.join(HERE, "**", "*.py"), recursive=True):
            if os.sep + "tests" + os.sep in path:
                continue
            with open(path, encoding="utf-8") as f:
                for n, line in enumerate(f, 1):
                    if re.search(r"\.sendall\(|\bconn\.send\(|\bsock(et)?\.send\(", line):
                        hits.append("%s:%d %s" % (os.path.relpath(path, HERE), n, line.strip()))
        self.assertEqual(hits, [])
        with open(os.path.join(HERE, "sources.py"), encoding="utf-8") as f:
            self.assertIn("guarded_send(self.conn, cmd", f.read())

    def test_the_robot_source_refuses_move_and_point(self):
        class Conn:
            sent = []

            def sendall(self, b):
                self.sent.append(b)

            def settimeout(self, t):
                pass

            def close(self):
                pass
        src = RobotSource("127.0.0.1", port=0, dash_port=1, log=LookLog(), bind="127.0.0.1")
        try:
            src.conn = Conn()
            for bad in ("MOVE", "POINT#1#", "LOCATE MOVE", "REMOVE"):
                with self.assertRaises(SafetyViolation):
                    src.command(bad)
            self.assertEqual(Conn.sent, [])
        finally:
            src.conn = None
            src.close()


class OnePortOwner(unittest.TestCase):
    def test_busy_port_names_the_program_holding_it(self):
        holder = socket.socket()
        exclusive_bind(holder)
        holder.bind(("0.0.0.0", 0))
        holder.listen(1)
        port = holder.getsockname()[1]
        try:
            with self.assertRaises(PortBusy) as e:
                RobotSource("127.0.0.1", port=port, dash_port=1, log=LookLog())
            msg = str(e.exception)
            self.assertIn("Port %d busy - another program (PID" % port, msg)
            self.assertIn(str(os.getpid()), msg)                   # netstat found this test process
            self.assertIn("Close it.", msg)
        finally:
            holder.close()

    def test_live_priority_says_port_busy_not_link_lost(self):
        import builtins
        import advisor
        import live_priority as LP
        holder = socket.socket()
        exclusive_bind(holder)
        holder.bind(("0.0.0.0", 0))
        holder.listen(1)
        port = holder.getsockname()[1]
        tmp = tempfile.mkdtemp()
        old = (LP.HERE, sys.argv, sys.stdout, builtins.input)
        LP.HERE, sys.argv, sys.stdout = tmp, ["live_priority.py", "--port", str(port), "--robot-ip", "127.0.0.1"], io.StringIO()
        try:
            LP.main()
            text = sys.stdout.getvalue()
        finally:
            LP.HERE, sys.argv, sys.stdout, builtins.input = old
            holder.close()
            if advisor.LOG:
                advisor.LOG.close()
                advisor.LOG = None
        self.assertIn("Port %d busy - another program (PID %d" % (port, os.getpid()), text)
        self.assertNotIn("link lost", text)


class OneNameFile(unittest.TestCase):
    def test_names_come_from_tools_json_and_the_kit_editor_writes_there(self):
        tmp = os.path.join(tempfile.mkdtemp(), "tools.json")
        shutil.copy(os.path.join(TRAY_BRAIN, "tools.json"), tmp)
        e = Engine(ScriptSource([SCISSORS]), Store(":memory:"), brain, names_path=tmp)
        self.assertEqual((e.name_of(2), e.name_of(1), e.name_of(3)), ("scissors", "stick", "round box"))
        self.assertEqual({it["type"]: it["name"] for it in e.kit}, {2: "scissors", 1: "stick", 3: "round box"})
        self.assertTrue(e.set_kit([{"name": "forceps", "type": 4, "count": 1},
                                   {"name": "scissors", "type": 2, "count": 1}])[0])
        with open(tmp) as f:
            self.assertEqual(json.load(f)["tools"]["4"]["name"], "forceps")
        looks(e, 1)
        self.assertEqual(e.brain.lib.name(4), "forceps")          # the brain shows the same names

    def test_the_confirmed_lab_mapping_is_in_tools_json(self):
        with open(os.path.join(TRAY_BRAIN, "tools.json")) as f:
            tools = json.load(f)["tools"]
        self.assertEqual({k: v["name"] for k, v in tools.items()},
                         {"2": "scissors", "1": "stick", "3": "round box", "4": "scissors_large", "5": "scissors_small",
                          "6": "tweezers", "7": "gauze_ball", "8": "dressing_pack", "9": "sterile_wrap_blue"})
        for k in ("1", "2", "3"):                      # typical sizes, marked estimated: nothing to measure
            self.assertTrue(tools[k]["estimated"] and tools[k]["calibrated"])
        for k in ("4", "5", "6", "7", "8", "9"):       # the new tools: sizes estimated, axis not calibrated (drawn as circles)
            self.assertTrue(tools[k]["estimated"] and not tools[k]["calibrated"])
        self.assertEqual((tools["2"]["kind"], tools["1"]["kind"], tools["3"]["kind"]), ("ring_handle", "straight", "round"))

    def test_hidden_t_changes_a_size_only_between_runs(self):
        tmp = os.path.join(tempfile.mkdtemp(), "tools.json")
        shutil.copy(os.path.join(TRAY_BRAIN, "tools.json"), tmp)
        e = Engine(ScriptSource([SCISSORS]), Store(":memory:"), brain, names_path=tmp)
        self.assertEqual(e.engineer()["shapes"]["3"]["estimated"], True)
        self.assertTrue(e.set_shape(3, {"kind": "round", "diameter": "60"})[0])
        with open(tmp) as f:
            box = json.load(f)["tools"]["3"]
        self.assertEqual((box["diameter"], box.get("estimated", False), box["name"]), (60.0, False, "round box"))
        looks(e, 1)
        self.assertFalse(e.set_shape(3, {"diameter": "50"})[0])


class OnlyConfirmedRemovals(unittest.TestCase):
    def test_looks_never_commit_the_brains_own_suggestion(self):
        e, src, _ = make()
        looks(e, 1)
        commits = []
        real = e.brain.commit
        e.brain.commit = lambda a: (commits.append((a.kind, a.track_id)), real(a))
        looks(e, 4)
        self.assertEqual(commits, [], "a look alone must not tell the brain anything left")
        src.tray = [SCISSORS, BOX]                                    # the stick was taken by hand ...
        stick = next(t.id for t in e.brain.world.live() if t.type == 1)
        e._confirm_removed(stick)                                     # ... and the person said so
        self.assertEqual(commits, [("human", stick)])
        looks(e, 1)
        self.assertEqual(e.answer_notes[0]["level"], "ok")
        self.assertIn("CHECK OK", e.answer_notes[0]["text"])

    def test_a_wrong_answer_is_shown_as_disagreement(self):
        e, src, _ = make()
        looks(e, 2)
        stick = next(t.id for t in e.brain.world.live() if t.type == 1)
        e._confirm_removed(stick)                                     # says the stick ...
        src.tray = [SCISSORS, STICK]                                  # ... but took the box
        looks(e, 1)
        levels = [n["level"] for n in e.answer_notes]
        self.assertIn("disagree", levels)
        self.assertTrue(any("DISAGREE" in n["text"] for n in e.answer_notes))
        why = e.snapshot()["why"]
        self.assertEqual((why["reason"], why["unsure"]), ("Check by eye", True))   # the main screen: only that
        self.assertTrue(any("DISAGREE" in n["text"] for n in e.engineer()["priority"]["notes"]))   # details there


class OneCount(unittest.TestCase):
    def test_the_count_is_the_brains_and_the_ledger_agrees_on_every_look(self):
        tmp = tempfile.mkdtemp()
        src = SimSource(seed=2, log=LookLog(os.path.join(tmp, "looks.txt")))

        def mk():
            b = Brain(mode="human")
            b.lib.specs.update(src.specs())
            for typ, z in src.sim.nz.items():
                b.mem.see_z(typ, z)
            return b
        e = Engine(src, Store(":memory:"), mk)
        for _ in range(70):
            e.look_once()
            self.assertTrue(e.count_consistent(), "ledger %s vs brain %s" % (
                Counter(x["type"] for x in e.ledger), e.moved()))
            if e.phase == "end":
                break
        self.assertEqual(e.phase, "end")
        for c in e.open_checks():
            e.answer(c["id"], "nothing" if c["kind"] == "glimpse" else "removed")
            self.assertTrue(e.count_consistent())
        self.assertEqual(e.snapshot()["end"]["counted"], 3)
        src.log.close()


class Calibration(unittest.TestCase):
    def test_four_points_give_the_picture_position_and_are_saved_with_the_pose(self):
        H = [[1.8, 0.3, 900.0], [-0.2, -1.7, 300.0], [0.0004, 0.0001, 1.0]]
        pts = []
        for x, y in ((-450, -100), (-250, -100), (-250, 120), (-450, 120), (-350, 10)):
            u, v = CAL.project(H, x, y)
            pts.append({"x": x, "y": y, "u": u, "v": v})
        path = os.path.join(tempfile.mkdtemp(), "camera_calib.json")
        c = CAL.Calibration(path)
        for p in pts:
            c.add(p["x"], p["y"], p["u"], p["v"], [853, 480])
        self.assertLess(c.save("RUNNING | NORMAL | PLAYING test.urp"), 0.01)
        again = CAL.Calibration(path)
        self.assertTrue(again.valid)
        self.assertEqual(again.pose["name"], CAL.POSE_NAME)
        u, v = CAL.project(again.H, -300, 50)
        U, V = CAL.project(H, -300, 50)
        self.assertLess(abs(u - U) + abs(v - V), 0.01)
        with self.assertRaises(ValueError):
            CAL.fit(pts[:2])

    def test_no_overlay_unless_the_arm_is_at_the_camera_pose(self):
        e, src, _ = make()
        e.calib = CAL.Calibration()
        e.calib.H, e.calib.image = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [853, 480]
        looks(e, 2)
        self.assertIsNone(e.snapshot()["overlay"], "no camera picture, no pose: never an overlay")


class Replays(unittest.TestCase):
    def test_todays_real_log_replays_in_the_dashboard(self):
        src = ReplaySource(TODAY_LOG)
        self.assertGreaterEqual(src.total, 1)
        e = Engine(src, Store(":memory:"), lambda: Brain(mode="human"),
                   names_path=os.path.join(TRAY_BRAIN, "tools.json"))
        self.assertTrue(e.look_once())
        s = e.snapshot()
        self.assertEqual(s["phase"], "start")
        names = sorted(t["name"] for t in s["map"]["tools"])
        self.assertEqual(names, ["round box", "scissors", "stick"])
        self.assertEqual(sorted(t["order"] for t in s["map"]["tools"]), [1, 2, 3])
        self.assertEqual(s["why"]["next"]["kind"], "remove")

    def test_live_priority_replays_a_dashboard_log(self):
        import advisor
        import live_priority as LP
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "looks_sim.txt")
        src = SimSource(seed=3, log=LookLog(path))

        def mk():
            b = Brain(mode="human")
            b.lib.specs.update(src.specs())
            return b
        e = Engine(src, Store(":memory:"), mk)
        for _ in range(12):
            e.look_once()
        src.log.close()
        with open(path, encoding="utf-8") as f:
            text = f.read()
        self.assertIn("==== or_dashboard brain started", text)
        self.assertIn("EV look=0 tools=", text)
        self.assertRegex(text, r"EV look=\d+ removed=#\d+")
        old = (sys.argv, sys.stdout)
        sys.argv, sys.stdout = ["live_priority.py", "--replay", path, "--session", "0"], io.StringIO()
        try:
            LP.main()
            out = sys.stdout.getvalue()
        finally:
            sys.argv, sys.stdout = old
            advisor.LOG = None
        self.assertIn("Replaying session 1", out)
        self.assertIn("NEXT:", out)
        self.assertIn("-> committed: you removed #", out)          # the recorded "Removed" answers


class PlainReason(unittest.TestCase):
    """One short reason in plain words; "Check by eye" whenever anything is unsure. Never a number."""

    def reason(self, tray):
        e, src, _ = make(tray=tray)
        looks(e, 2)
        w = e.snapshot()["why"]
        self.assertNotRegex(w["reason"], r"\d")
        return e, w

    def test_free(self):
        _, w = self.reason((SCISSORS, STICK, BOX))              # far apart
        self.assertEqual((w["reason"], w["unsure"]), ("free, nothing on it", False))

    def test_lies_on(self):
        e, _ = self.reason(((2, -350.0, 0.0, 13.0, 0.0), (1, -350.0, 0.0, 13.0, 90.0)))   # stick across the scissors
        stick = next(t.id for t in e.brain.world.live() if t.type == 1)
        scis = next(t.id for t in e.brain.world.live() if t.type == 2)
        self.assertTrue(e.brain.tell_on_top(stick, scis))      # as if the camera were sure the stick is on top
        e.rep = e.brain.replan()
        w = e.snapshot()["why"]
        self.assertEqual(w["next"]["name"], "stick")
        self.assertEqual((w["reason"], w["unsure"]), ("lies on scissors", False))

    def test_order_unclear_is_check_by_eye(self):
        _, w = self.reason(((2, -350.0, 0.0, 13.0, 0.0), (1, -350.0, 0.0, 13.0, 90.0)))   # crossing, same height
        self.assertEqual((w["reason"], w["unsure"]), ("Check by eye", True))


class LiveScreen(unittest.TestCase):
    def test_map_order_numbers_states_and_why(self):
        e, src, _ = make()
        looks(e, 2)
        s = e.snapshot()
        tools = {t["id"]: t for t in s["map"]["tools"]}
        nxt = s["why"]["next"]["id"]
        self.assertEqual(tools[nxt]["state"], "next")
        self.assertEqual(tools[nxt]["order"], 1)
        self.assertEqual(sorted(t["order"] for t in tools.values()), [1, 2, 3])
        self.assertIn(s["why"]["reason"], ("free, nothing on it", "Check by eye") + tuple(
            "lies on " + n for n in ("scissors", "stick", "round box")))
        self.assertFalse(s["manual"], "a scripted camera is not the robot: no buttons")
        src.tray = [t for t in src.tray if t[0] != tools[nxt]["type"]]
        e._confirm_removed(nxt)
        looks(e, 1)
        self.assertEqual({t["id"]: t["state"] for t in e.snapshot()["map"]["tools"]}[nxt], "removed")

    def test_the_page_has_map_buttons_countdown_and_why(self):
        with open(os.path.join(HERE, "static", "or.html"), encoding="utf-8") as f:
            html = f.read()
        for needle in ('id="trayMap"', 'id="btnRemoved"', 'id="btnOther"', 'id="btnLook"', 'id="countdown"',
                       "Hands out of the tray", 'id="btnCancel"', 'id="whyLine"', 'id="status"', 'id="statusNote"',
                       'id="modeArm"', 'id="moving"', "/static/map.js", 'id="camImg"'):
            self.assertIn(needle, html)
        for gone in ('id="rank"', 'id="pairs"', "LOW CONFIDENCE", "teach"):     # numbers live on /engineer only
            self.assertNotIn(gone, html)


if __name__ == "__main__":
    unittest.main()
