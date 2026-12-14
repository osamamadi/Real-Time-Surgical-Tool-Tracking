"""A whole run through the engine with the real brain: a tray seen while waiting starts the run, start count,
tools leaving, unsure moments, staff answers, the end count, Confirm, back to waiting, and what lands in SQLite.
Shots are scripted so every case is exact. The engine is always live: it looks whenever the robot is ready."""
import os
import sys
import tempfile
import time
import unittest
from collections import Counter

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401  (puts tray_brain on the path)
from brain import Brain, Detection                           # noqa: E402
from sim.benchmark import or_kit_specs                       # noqa: E402

from or_dashboard.engine import STALE_AFTER, Engine, robot_status   # noqa: E402
from or_dashboard.sources import LookLog, NotReady, ReplaySource, SimSource   # noqa: E402
from or_dashboard.store import Store                         # noqa: E402

SCISSORS = (2, -430.0, 55.0, 13.0, 10.0)            # camera numbers = tools.json: stick 1, scissors 2, round box 3
STICK = (1, -300.0, 70.0, 9.0, 40.0)
BOX = (3, -350.0, -60.0, 8.0, 0.0)


class ScriptSource:
    """A camera that shows exactly what the test puts on `tray`. `pattern` makes a tool blink:
    {type: [True, False, True]} = seen in shots 1 and 3 of the next look only."""
    kind = "script"
    fixed_looks = True

    def __init__(self, tray):
        self.tray = list(tray)
        self.pattern = {}
        self.extra = []              # (shot number, tool) seen in that shot of the next look only
        self.log = LookLog()
        self.ready = True
        self.locates = 0

    def tray_outline(self):
        return None

    def state(self):
        return {"word": "Working" if self.ready else "Stopped", "detail": "", "ready": self.ready, "linked": True}

    def shots(self, k, look_no, first=0):
        if not self.ready:
            raise NotReady("robot is stopped")
        out = []
        for s in range(k):
            self.locates += 1
            rows = [t for t in self.tray if self.pattern.get(t[0], [True] * k)[s]]
            rows += [t for n, t in self.extra if n == s]
            out.append([Detection(*t, index=i) for i, t in enumerate(rows)])
        self.pattern, self.extra = {}, []
        return out

    def after_look(self, phase, rep, open_checks):
        pass

    def new_tray(self):
        pass

    def close(self):
        pass


def brain():
    b = Brain(mode="human")
    b.lib.specs.update(or_kit_specs())
    return b


def make(tray=(SCISSORS, STICK, BOX), kit=None):
    src = ScriptSource(tray)
    store = Store(":memory:")
    if kit is not None:
        store.save_kit(kit)
    e = Engine(src, store, brain)
    return e, src, store


def looks(e, n):
    for _ in range(n):
        e.want_look = True
        e.look_once()


def wait_until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class StartDuringEnd(unittest.TestCase):
    def test_full_run_counted_by_the_camera_and_confirmed(self):
        e, src, store = make()
        s = e.snapshot()
        self.assertEqual((s["phase"], s["count"], s["end"]), ("waiting", None, None))
        looks(e, 1)
        self.assertEqual(e.phase, "start")                 # tools seen: a run starts by itself ...
        self.assertEqual(e.snapshot()["count"]["state"], "counting")   # ... the start count needs another look
        looks(e, 1)
        s = e.snapshot()
        self.assertEqual(s["phase"], "running")
        self.assertEqual(e.start["text"], "3 of 3 found")
        self.assertEqual(s["count"], {"on_tray": 3, "out": 0, "kit": 3, "state": "ok"})
        self.assertIn(s["next"], ("scissors", "stick", "round box"))   # the tool name only
        self.assertEqual(s["checks"], [])
        self.assertEqual([k["status"] for k in s["kit"]].count("next"), 1)
        for tool in (STICK, SCISSORS, BOX):
            src.tray.remove(tool)
            looks(e, 1)
        s = e.snapshot()
        self.assertEqual((s["count"]["on_tray"], s["count"]["out"]), (0, 3))
        looks(e, 1)                                         # the brain wants a second empty look to be sure
        s = e.snapshot()
        self.assertEqual(s["phase"], "end")
        self.assertEqual((s["end"]["counted"], s["end"]["total"], s["end"]["ok"]), (3, 3, True))
        self.assertEqual({r["how"] for r in s["end"]["rows"]}, {"robot"})
        self.assertEqual({k["status"] for k in s["kit"]}, {"out"})
        run_id = e.run_id
        self.assertEqual(e.confirm(""), (False, "Initials, please."))
        self.assertEqual(e.confirm("RN Smith"), (True, ""))
        s = e.snapshot()
        self.assertEqual((s["phase"], s["count"], s["end"]), ("waiting", None, None))   # back to waiting
        self.assertEqual(s["saved"]["by"], "RN Smith")
        rows = store.final_counts(run_id)
        self.assertEqual([(r["tool_name"], r["counted"], r["confirmed_by"], r["ok"]) for r in rows],
                         [("scissors", 1, "RN Smith", 1), ("stick", 1, "RN Smith", 1), ("round box", 1, "RN Smith", 1)])
        run = store.runs()[0]
        self.assertEqual(run["status"], "confirmed")
        self.assertTrue(run["ended_at"])
        kinds = [ev["kind"] for ev in store.events(run_id)]
        for k in ("run_started", "start_count", "moved_out", "tray_empty", "confirmed"):
            self.assertIn(k, kinds)

    def test_missing_tool_at_start_must_be_confirmed_with_problems(self):
        e, src, store = make(tray=(SCISSORS, BOX))
        looks(e, 2)
        s = e.snapshot()
        self.assertEqual(e.start["text"], "2 of 3 found")
        self.assertEqual(e.start["detail"], "Missing: stick")
        self.assertEqual(s["count"]["state"], "missing")
        self.assertEqual(s["kit"][1]["status"], "missing")
        src.tray = []
        looks(e, 2)
        s = e.snapshot()
        self.assertEqual(s["phase"], "end")
        self.assertEqual((s["end"]["counted"], s["end"]["total"], s["end"]["ok"]), (2, 3, False))
        self.assertEqual(s["count"]["state"], "missing")
        run_id = e.run_id
        self.assertEqual(e.confirm("AB"), (False, "problems"))   # a person must accept the problems explicitly
        self.assertEqual(e.phase, "end")
        self.assertEqual(e.confirm("AB", force=True), (True, ""))
        self.assertEqual(store.runs()[0]["status"], "confirmed_with_problems")
        self.assertEqual([r["ok"] for r in store.final_counts(run_id)], [1, 0, 1])

    def test_extra_tool_on_the_tray(self):
        e, src, _ = make(tray=(SCISSORS, STICK, BOX, (7, -470.0, -70.0, 6.0, 90.0)))
        looks(e, 2)
        s = e.snapshot()
        self.assertFalse(e.start["ok"])
        self.assertIn("Not in the kit: unknown tool (camera number 7)", e.start["detail"])
        self.assertEqual(s["count"]["state"], "missing")
        self.assertEqual(s["kit"][-1]["status"], "check")

    def test_count_again_takes_new_looks(self):
        e, src, _ = make()
        looks(e, 2)
        src.tray = []
        looks(e, 2)
        self.assertEqual(e.phase, "end")
        self.assertEqual(e.recount(), (True, ""))
        self.assertEqual(e.phase, "running")
        looks(e, 1)
        self.assertEqual(e.phase, "running")         # one empty look is not enough: it confirms with a second
        looks(e, 1)
        self.assertEqual(e.phase, "end")             # empty again: back to the end count, nothing double counted
        self.assertEqual(e.end_count()["counted"], 3)


class UnsureMoments(unittest.TestCase):
    def test_something_seen_once_asks_and_nothing_was_there(self):
        e, src, store = make()
        looks(e, 2)
        src.extra = [(0, (1, -470.0, -80.0, 9.0, 120.0))]     # one shot shows a "stick" in an empty corner
        looks(e, 1)
        looks(e, 1)
        s = e.snapshot()
        self.assertEqual([c["kind"] for c in e.open_checks()], ["glimpse"])
        c = s["checks"][0]
        self.assertEqual((c["name"], c["question"]), ("stick", "Is it on the tray?"))
        self.assertLessEqual(len(c["question"].split()), 5)
        self.assertEqual([a["id"] for a in c["answers"]], ["present", "removed", "nothing"])
        self.assertEqual([a["label"] for a in c["answers"]], ["Still there", "Taken out", "Nothing there"])
        self.assertEqual(s["count"]["state"], "check")
        self.assertTrue(e.engineer()["marks"])                   # shown on the engineer drawing
        self.assertEqual(e.answer(c["id"], "nothing"), (True, ""))
        s = e.snapshot()
        self.assertEqual(s["checks"], [])
        self.assertEqual(s["count"]["out"], 0)
        self.assertEqual(e.answer(c["id"], "nothing")[0], False)       # cannot be answered twice
        self.assertIn("staff_answer", [ev["kind"] for ev in store.events(e.run_id)])

    def test_something_seen_once_that_staff_took_out_is_counted_as_staff(self):
        e, src, _ = make(tray=(SCISSORS, BOX))
        looks(e, 2)
        src.extra = [(0, STICK)]
        looks(e, 2)
        c = e.snapshot()["checks"][0]
        e.answer(c["id"], "removed")
        s = e.snapshot()
        self.assertEqual(s["count"]["out"], 1)
        src.tray = []
        looks(e, 2)
        end = e.snapshot()["end"]
        self.assertEqual((end["counted"], end["total"]), (3, 3))
        self.assertEqual([r["how"] for r in end["rows"]], ["robot", "staff", "robot"])

    def blinking_box_then_gone(self, e, src):
        """The box is hard to see (1 or 2 shots of 3), then someone takes it: the brain cannot be sure."""
        looks(e, 2)
        for pat in ([True, False, False], [False, True, False], [False, False, True], [True, False, False],
                    [False, True, False]):
            src.pattern = {3: pat}
            looks(e, 1)
        src.tray.remove(BOX)
        looks(e, 1)

    def test_tool_not_seen_asks_still_there_or_taken(self):
        e, src, _ = make()
        self.blinking_box_then_gone(e, src)
        s = e.snapshot()
        self.assertEqual([c["kind"] for c in e.open_checks()], ["unseen"])
        self.assertIn("round box", e.open_checks()[0]["question"])     # the long question stays on /engineer
        self.assertEqual((s["checks"][0]["name"], s["checks"][0]["question"]), ("round box", "Still on the tray?"))
        self.assertEqual([a["id"] for a in s["checks"][0]["answers"]], ["present", "removed"])
        self.assertEqual(s["kit"][2]["status"], "check")
        self.assertEqual([t["style"] for t in e.engineer()["tools"] if t["type"] == 3], ["check"])
        e.answer(s["checks"][0]["id"], "removed")
        s = e.snapshot()
        self.assertEqual(s["checks"], [])
        self.assertEqual(s["count"]["out"], 1)
        self.assertEqual(e.how(), {3: {"robot": 0, "staff": 1}})
        looks(e, 3)                                                 # nothing is counted twice afterwards
        self.assertEqual(e.moved()[3], 1)

    def test_still_there_is_not_later_counted_away_silently(self):
        e, src, _ = make()
        self.blinking_box_then_gone(e, src)
        c = e.snapshot()["checks"][0]
        e.answer(c["id"], "present")                                # staff: the box is still there
        self.assertEqual(e.snapshot()["checks"], [])
        for _ in range(5):                                          # the camera never sees it again
            looks(e, 1)
            if e.snapshot()["checks"]:
                break
        s = e.snapshot()
        self.assertEqual(e.moved()[3], 0, "the brain must not count it as gone against the person's word")
        self.assertEqual(len(s["checks"]), 1)
        self.assertIn("You said the round box", e.open_checks()[0]["question"])
        e.answer(s["checks"][0]["id"], "removed")
        self.assertEqual(e.how()[3], {"robot": 0, "staff": 1})

    def test_tool_seen_again_closes_the_check_by_itself(self):
        e, src, _ = make()
        self.blinking_box_then_gone(e, src)
        self.assertEqual(len(e.snapshot()["checks"]), 1)
        src.tray.append(BOX)                                        # it was there all along
        looks(e, 1)
        s = e.snapshot()
        self.assertEqual(s["checks"], [])
        self.assertEqual(e.moved()[3], 0)
        self.assertEqual(s["count"]["on_tray"], 3)

    def test_unanswered_check_is_a_problem_at_the_end(self):
        e, src, _ = make()
        looks(e, 2)
        src.extra = [(0, (1, -470.0, -80.0, 9.0, 120.0))]
        src.tray = []
        looks(e, 3)
        s = e.snapshot()
        self.assertEqual(s["phase"], "end")
        self.assertFalse(s["end"]["ok"])
        self.assertTrue(any(p.startswith("Please check:") for p in e.end_count()["problems"]))
        e.answer(s["checks"][0]["id"], "nothing")
        self.assertTrue(e.snapshot()["end"]["ok"])


class AlwaysLive(unittest.TestCase):
    def test_always_looking_when_ready_in_every_phase(self):
        e, src, _ = make()
        for phase in ("waiting", "start", "running", "end"):
            e.phase = phase
            e.last_look_end = time.monotonic() - e.look_every
            self.assertTrue(e._due(), phase)
            e.last_look_end = time.monotonic()
            self.assertFalse(e._due(), "not before look_every seconds have passed")

    def test_the_loop_looks_by_itself(self):
        e, src, _ = make()
        e.look_every = 0.01
        e.run_forever()
        try:
            self.assertTrue(wait_until(lambda: e.phase == "running"))
        finally:
            e.shutdown()
        self.assertGreater(src.locates, 0)

    def test_not_looking_when_not_ready(self):
        e, src, _ = make()
        src.ready = False                       # not connected, program not playing or safety stop
        e.look_every = 0.01
        e.run_forever()
        try:
            time.sleep(0.4)
            self.assertEqual(src.locates, 0, "nothing may be sent while the robot is not ready")
            self.assertEqual(e.snapshot()["robot"], {"status": "stopped", "word": "Stopped"})
            src.ready = True                    # Play pressed: looking starts again by itself
            self.assertTrue(wait_until(lambda: src.locates > 0))
        finally:
            e.shutdown()

    def test_robot_not_ready_sends_nothing(self):
        class Stopped(ScriptSource):
            def shots(self, k, look_no, first=0):
                raise NotReady("robot is stopped")
        e = Engine(Stopped([SCISSORS]), Store(":memory:"), brain)
        self.assertFalse(e.look_once())
        self.assertIn("robot is stopped", e.message)
        self.assertIsNone(e.rep)
        self.assertEqual(e.phase, "waiting")

    def test_robot_words(self):
        self.assertEqual(robot_status({"word": "Working", "ready": True}), "live")
        self.assertEqual(robot_status({"word": "Safety stop", "ready": False}), "safety")
        self.assertEqual(robot_status({"word": "Not connected", "ready": False}), "offline")
        self.assertEqual(robot_status({"word": "Stopped", "ready": False}), "stopped")
        e, src, _ = make()
        self.assertEqual(e.snapshot()["robot"], {"status": "live", "word": "Live"})

    def test_stale_data_is_marked_and_kept(self):
        e, src, _ = make()
        s = e.snapshot()
        self.assertEqual((s["age"], s["stale"], s["updated"]), (None, True, None))   # nothing seen yet
        looks(e, 2)
        s = e.snapshot()
        self.assertFalse(s["stale"])
        self.assertLess(s["age"], 2)
        wall, mono = e.last_data
        e.last_data = (wall, mono - STALE_AFTER - 1)          # no new camera data for over 10 s
        s = e.snapshot()
        self.assertTrue(s["stale"])
        self.assertGreater(s["age"], STALE_AFTER)
        self.assertRegex(s["updated"], r"^\d\d:\d\d:\d\d$")
        self.assertEqual(s["count"]["on_tray"], 3)            # the last values stay, marked as old

    def test_a_glimpse_while_waiting_does_not_start_a_run(self):
        e, src, _ = make(tray=())
        src.extra = [(0, STICK)]                              # one shot only: not sure
        looks(e, 1)
        self.assertEqual(e.phase, "waiting")
        looks(e, 2)
        self.assertEqual(e.phase, "waiting")
        self.assertIsNone(e.run_id)

    def test_start_count_waits_while_tools_are_still_put_down(self):
        e, src, _ = make(tray=(SCISSORS,))
        looks(e, 1)
        self.assertEqual(e.phase, "start")
        src.tray.append(STICK)
        looks(e, 1)
        src.tray.append(BOX)
        looks(e, 1)
        self.assertEqual(e.phase, "start", "the tray changed: the start count waits")
        looks(e, 1)
        self.assertEqual(e.phase, "running")
        self.assertEqual(e.start["text"], "3 of 3 found")

    def test_end_then_confirm_then_waiting_then_a_new_tray_by_itself(self):
        e, src, store = make()
        looks(e, 2)
        first = e.run_id
        tray = list(src.tray)
        src.tray = []
        looks(e, 2)
        self.assertEqual(e.phase, "end")
        looks(e, 2)
        self.assertEqual(e.phase, "end", "an empty tray keeps the end screen while it waits for Confirm")
        self.assertEqual(e.confirm("RN"), (True, ""))
        self.assertEqual(e.phase, "waiting")
        looks(e, 2)                                           # empty tray: still waiting, no new run
        self.assertEqual((e.phase, e.run_id), ("waiting", None))
        src.tray = tray                                       # the next tray is put down
        looks(e, 1)
        self.assertEqual(e.phase, "start")
        self.assertNotEqual(e.run_id, first)
        self.assertEqual([r["status"] for r in store.runs()], ["counting", "confirmed"])

    def test_a_tool_seen_again_at_the_end_goes_back_to_counting(self):
        e, src, _ = make()
        looks(e, 2)
        src.tray = []
        looks(e, 2)
        self.assertEqual(e.phase, "end")
        src.tray = [BOX]                                      # it was put back (or only hidden)
        looks(e, 1)
        self.assertEqual(e.phase, "running")
        self.assertIsNone(e.snapshot()["end"])
        self.assertEqual(e.confirm("RN")[0], False)

    def test_kit_can_change_only_while_waiting(self):
        e, src, store = make()
        self.assertTrue(e.set_kit([{"name": "x", "type": 1, "count": 1}])[0])
        looks(e, 1)
        self.assertFalse(e.set_kit([{"name": "y", "type": 1, "count": 1}])[0])

    def test_the_screen_has_no_sentences_label_or_pause(self):
        e, src, _ = make()
        looks(e, 2)
        s = e.snapshot()
        for gone in ("label", "paused", "auto_look", "message", "events", "sentence", "tools", "elapsed"):
            self.assertNotIn(gone, s)
        for gone in ("set_pause", "set_label", "set_auto_look", "start_run", "new_run_screen"):
            self.assertFalse(hasattr(e, gone), gone)


class Simulation(unittest.TestCase):
    def test_a_simulated_run_plays_out_with_a_check_and_is_saved(self):
        tmp = tempfile.mkdtemp()
        log = LookLog(os.path.join(tmp, "looks.txt"))
        src = SimSource(seed=1, log=log)

        def mk():
            b = Brain(mode="human")
            b.lib.specs.update(src.specs())
            for typ, z in src.sim.nz.items():
                b.mem.see_z(typ, z)
            return b
        store = Store(os.path.join(tmp, "db.sqlite3"))
        e = Engine(src, store, mk)
        seen_checks = set()
        for _ in range(60):
            e.look_once()
            s = e.snapshot()
            seen_checks |= {c["kind"] for c in e.open_checks()}
            if s["phase"] == "end":
                break
        self.assertEqual(s["phase"], "end")
        self.assertEqual(e.start["text"], "3 of 3 found")
        self.assertTrue(seen_checks, "the simulated run should show at least one Please check")
        for c in e.open_checks():                   # the person answers what is still open
            e.answer(c["id"], "nothing" if c["kind"] == "glimpse" else "removed")
        s = e.snapshot()
        self.assertEqual((s["end"]["counted"], s["end"]["total"]), (3, 3))
        self.assertTrue(s["end"]["ok"], e.end_count()["problems"])
        run_id, ledger = e.run_id, list(e.ledger)
        self.assertEqual(e.confirm("test"), (True, ""))
        self.assertEqual(len(store.final_counts(run_id)), 3)
        self.assertEqual(e.phase, "waiting")
        for _ in range(10):                         # the simulator brings the next tray: a new run by itself
            e.look_once()
            if e.phase != "waiting":
                break
        self.assertEqual(e.phase, "start")
        self.assertNotEqual(e.run_id, run_id)
        log.close()

        # the look log of that run replays to the same count, without the simulator
        rep_src = ReplaySource(os.path.join(tmp, "looks.txt"))
        e2 = Engine(rep_src, Store(":memory:"), mk)
        while e2.phase != "end" and e2.look_once():
            pass
        self.assertEqual(e2.phase, "end")
        by_camera = Counter(x["type"] for x in ledger if x["how"] == "robot")
        self.assertEqual(e2.moved(), by_camera)          # same shots, same brain decisions


if __name__ == "__main__":
    unittest.main()
