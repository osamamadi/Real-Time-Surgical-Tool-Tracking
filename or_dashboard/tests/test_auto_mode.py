"""Auto's brain (auto_mode.py): the choice, the order, second tries, the rounds, Pause and STOP in every step, the slots, "Save this layout", both
directions. Most of it on a fake ArmMove with a small world of tools (no robot, no pictures); the last class runs the reverse direction on the fake
lab with the REAL calibration and the real script v12. A passing fake robot is not proof."""
import json
import math
import os
import shutil
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import auto_mode as A
from or_dashboard import finger_fit as FF
from or_dashboard import grasp as G
from or_dashboard import paths
from or_dashboard import tray as TR
from or_dashboard.detector import CLASSES, Detected
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests import test_v10_integration as V10
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_v12_integration import ERR_MM, WholeDay as _Day

SLOTS = os.path.join(paths.CALIB_DIR, "tray_slots.json")
SIZE = {"stick": (8, 150), "tweezers": (16, 120), "scissors": (26, 130), "scissors_small": (24, 125), "scissors_large": (36, 150), "round box": (50, 50)}
INTR = {"fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0, "width": 640, "height": 480}


def read(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def looking_down(x, y, right):
    """A camera 600 mm above (x, y), the picture's right = base direction `right` (deg)."""
    a = math.radians(right)
    r = np.array([math.cos(a), math.sin(a), 0.0])
    T = np.eye(4)
    T[:3, 0], T[:3, 2] = r, [0, 0, -1]
    T[:3, 1] = np.cross(T[:3, 2], r)
    T[:3, 3] = [x, y, 600.0 - 14.14]
    return T


VIEW = {"home": looking_down(-350.0, 130.0, 180.0), "tray": looking_down(-294.0, -94.0, 180.0)}


class World:
    """Tools as straight boxes (class, x, y, thickness), and a fake ArmMove that picks and places them. `script`: what the next picks answer."""

    def __init__(self, table=(), tray=()):
        self.table, self.tray = {c: tuple(xy) for c, xy in table}, {c: tuple(xy) for c, xy in tray}
        self.at, self.stops, self.dry_run, self.sequences = "home", 0, False, True
        self.held_name, self._holding, self.held_from = None, False, None
        self.owner, self.forced_direction, self.pending, self.msg, self.last = "manual", None, None, None, None
        self.clock, self.crop_of, self.sent, self.log, self.plans = time.time, None, True, [], []
        self.script, self.refuse, self.always, self.home_says, self.after_place = [], {}, {}, None, "ok"
        self.link, self.blind, self.hide, self.busy_s, self.hook = [], False, set(), 0.0, lambda what: None
        self.place_script, self.touches, self.stuck, self.commands = [], [], {}, []      # put-downs' answers; where they touched; {class: the one point the neighbours leave free}
        self._plan, self._busy, self.falls = None, False, {}      # falls: where a tool that slips out comes to lie: (x, y), "there" (where it was going), "gone"; else the same place
        self.cycle = SimpleNamespace(step="", result=None)
        self.cam = SimpleNamespace(status=lambda: {"still": not self._busy, "have_pose": True, "at_pose": True}, moved_since=lambda f: False,
                                   newest=lambda: SimpleNamespace(flange=VIEW[self.at], intr=dict(INTR), depth_mm=None, seq=0))

    # ---- facts
    tcp_err_mm, _reach_out = (0.0, 0.0), staticmethod(AM.ArmMove._reach_out)

    def grip_now(self):
        return None

    def limits(self):
        return {"T": VIEW["home"], "T_fc": np.eye(4), "table_z_mm": -14.14, "ref_rotvec": [2.1774, 2.2573, -0.0857],
                "box_mm": {"x_lo": -522.0, "x_hi": -174.0, "y_lo": -81.0, "y_hi": 270.0}}, ""

    def _true_view(self, lim, f, T):
        return T

    def _tray_file(self):
        return os.path.join(paths.CALIB_DIR, "tray_position.json")

    def tray_deg(self):
        return TR.joints_deg()

    def _tray_up(self, lim, q):
        return -87.98

    def joints_now(self):
        return TR.joints_deg()

    def home_turn(self):
        return 0.0

    def at_tray(self):
        return self.at == "tray"

    def busy(self):
        return self._busy

    def holding(self):
        return self._holding

    def _held(self):
        w, h = SIZE[self.held_name]
        return {"shape": [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]], "heading_deg": -87.98, "rot": 0}

    def _not_the_held_one(self, dets, *a):
        return dets

    def not_ready(self, *a):
        return list(self.link)

    def has_tray(self):
        return True

    can_carry = has_tray

    def destinations(self):
        return {}, ""

    # ---- pictures
    def here(self):
        return self.table if self.at == "home" else self.tray

    def dets(self):
        out, T = [], VIEW[self.at]
        z = -14.14 + (8.0 if self.at == "tray" else 0.0)
        u, v = np.meshgrid(np.arange(640), np.arange(480))
        for c, (x, y) in self.here().items():
            if c in self.hide:
                continue
            w, h = SIZE[c]
            p = np.array([G.pixel_of([x + sx * w / 2, y + sy * h / 2, z], T, INTR) for sx in (-1, 1) for sy in (-1, 1)])
            m = (u >= p[:, 0].min()) & (u <= p[:, 0].max()) & (v >= p[:, 1].min()) & (v <= p[:, 1].max())
            out.append(Detected(0, c, 0.9, [0, 0, 1, 1], [], m))
        return out

    def fresh_tools(self):
        return None if self._busy or self.blind else self.dets()

    def outline_of(self, d):
        x, y = self.here()[d.class_name]
        w, h = SIZE[d.class_name]
        return {"class": d.class_name, "xy_mm": [x, y], "outline_mm": [[x - w / 2, y - h / 2], [x + w / 2, y - h / 2], [x + w / 2, y + h / 2], [x - w / 2, y + h / 2]], "heading_deg": -87.98}

    # ---- moves
    def _do(self, what, act):
        self.log.append(what)
        self._busy = True

        def run():
            stops = self.stops
            self.hook(what)
            end = time.time() + self.busy_s
            while time.time() < end and self.stops == stops:
                time.sleep(0.005)
            act(self.stops != stops)
            self.cycle.step, self._busy = "", False
        threading.Thread(target=run, daemon=True).start()

    def home(self, token=None):
        if self.home_says == "warning":
            return {"sent": False, "warning": {"token": "x"}}
        check = self.home_says if self.home_says else None
        cycle = check is not None

        def act(stopped):
            self.at = self.at if stopped else "home"
            self.last = {"ok": not stopped}
            if cycle:
                self.cycle.result = {"ok": False, "code": check, "text": "Check the table"}
        self._do("HOME", act)
        return {"sent": True, "cycle": ["home", "check_table"]} if cycle else {"sent": True}

    def tray_(self):
        def act(stopped):
            self.at = self.at if stopped else "tray"
            self.last = {"ok": not stopped}
        self._do("TRAY", act)
        return {"sent": True}

    def cancel(self):
        self._plan = None

    def slot_pixel(self, xy):
        return tuple(float(v) for v in G.pixel_of([xy[0], xy[1], -6.14], VIEW["tray"], INTR))

    def slot_ok(self, cls, xy):
        return (True, "") if xy[0] > -437 else (False, "The arm can't turn that far there")

    def plan(self, u, v, source="click", avoid=None, shift_mm=0, **kw):
        self.hook("plan")
        det, self.careful = G.tool_at(self.dets(), u, v), bool(kw.get("careful"))
        z = -14.14 + (8.0 if self.at == "tray" else 0.0)
        xy = tuple(G.table_points(u, v, VIEW[self.at], INTR, z)[0][:2])
        p = {"token": "t%d" % len(self.plans), "allowed": True, "refused": "", "neighbour": None, "not_before": time.time(), "rot_deg": 180 if avoid else 0,
             "x_mm": xy[0], "y_mm": xy[1], "class": None if det is None else det.class_name, "kind": "place" if self._holding else "pick"}
        if det is not None and p["kind"] == "pick":                   # as finger_fit: the point asked for, or the only one the neighbours leave free
            x, y = self.here()[det.class_name]
            along = shift_mm + (kw["blade_at"] - 0.62) * SIZE[det.class_name][1] if kw.get("blade_at") else shift_mm
            p.update(x_mm=int(round(x)), y_mm=int(round(y - along)), moved_along_mm=0.0)
            free = self.stuck.get(det.class_name)
            if free is not None:
                p.update(moved_along_mm=abs(free + along), x_mm=int(round(x)), y_mm=int(round(y + free)))
        self.plans.append((p["kind"], p["class"] or self.held_name, shift_mm, avoid, kw.get("dz_mm")))
        p["dz_mm"] = kw.get("dz_mm")
        if p["kind"] == "pick":
            if det is None:
                raise AM.ArmError("no tool there")
            why = self.refuse.get(det.class_name)
            if why:
                why = why(self) if callable(why) else why
            if why:
                p.update(allowed=False, refused=why[0], neighbour=why[1])
        else:
            w, h = SIZE[self.held_name]
            for c, (x, y) in self.here().items():
                if abs(x - xy[0]) < (w + SIZE[c][0]) / 2 and abs(y - xy[1]) < (h + SIZE[c][1]) / 2:
                    p.update(allowed=False, refused="The tool would land on the %s" % c)
            for c, o in getattr(self, "known_in_tray", []) if self.at == "tray" else []:      # as ArmMove: put down there, seen or not
                o = np.asarray(o, float)
                if o[:, 0].min() - w / 2 < xy[0] < o[:, 0].max() + w / 2 and o[:, 1].min() - h / 2 < xy[1] < o[:, 1].max() + h / 2 and c not in self.here():
                    p.update(allowed=False, refused="The tool would land on the %s" % c)
        self.msg = (p["refused"], "warn", 0.0) if not p["allowed"] else None
        self._plan = p
        return p

    def go(self, token):
        p, self._plan = self._plan, None
        if p is None or p["token"] != token:
            raise AM.ArmError("no such plan")
        out = self.forced_direction == AM.TO_TABLE
        if p["kind"] == "pick":
            c = p["class"]
            self.commands.append((c, p["x_mm"], p["y_mm"], p["dz_mm"], p["rot_deg"]))
            code = self.always.get(c) or (self.script.pop(0) if self.script else "ok")
            code = code or "ok"

            def act(stopped):
                got = "stopped" if stopped else code
                if got == "slipped":
                    self.fall(c, out)
                if got in ("ok", "unclear_hold"):
                    self.here().pop(c)
                    self._holding, self.held_name, self.at = True, c, "home" if out else "tray"
                self.cycle.result = {"ok": got == "ok", "code": got, "text": "Said %s" % got, "name": c}
            self.cycle.step = "pick"
            self._do("PICK " + c, act)
        else:
            c, code = self.held_name, self.place_script.pop(0) if self.place_script else self.after_place

            def act(stopped):
                got = "stopped" if stopped else code
                if got == "slipped":                                  # noticed before it went down: back to where the next tool comes from
                    self._holding, self.at, self.after_place = False, "tray" if out else "home", "ok"
                    (self.trayed if out else self.table)[c] = SLOT_AT[c] if out else FAR[c]
                    self.fall(c, out)
                elif got == "place_contact":                          # still held, back where the put-down started
                    self.touches.append((p["x_mm"], p["y_mm"]))
                elif not stopped:
                    self.here()[c] = (p["x_mm"], p["y_mm"])
                    self._holding = False
                    if out and got == "ok":
                        self.at = "tray"
                self.cycle.result = {"ok": got == "ok", "code": got, "text": "Said %s" % got, "name": c}
            self.cycle.step = "place"
            self._do("PLACE " + c, act)
        return {"sent": True}

    def fall(self, c, out):
        where, src, dst = self.falls.get(c), *((self.trayed, self.table) if out else (self.table, self.trayed))
        if where is not None:
            src.pop(c)
            if where == "there":
                dst[c] = (-330.0, 100.0) if out else (-294.0, -100.0)
            elif where != "gone":
                src[c] = where

    def stop(self, why="button"):
        self._plan = None
        self.stops += 1
        self.log.append("STOP")
        return {"sent": self.sent, "error": "" if self.sent else "STOP could not be sent: the stop channel is not connected. USE THE E-STOP ON THE TABLET."}


FAR = {"stick": (-490.0, 150.0), "tweezers": (-460.0, 150.0), "scissors": (-410.0, 150.0), "scissors_small": (-350.0, 150.0), "scissors_large": (-280.0, 150.0), "round box": (-210.0, 200.0)}
SLOT_AT = {c: (k["x_mm"], k["y_mm"]) for c, k in read(SLOTS)["slots"].items()}


class Brain(unittest.TestCase):
    def make(self, table=None, tray=(), slots=SLOTS, **kw):
        self.arm = arm = World(((c, FAR[c]) for c in (table or FAR)) if not isinstance(table, dict) else table.items(), tray)
        arm.tray, arm.trayed = arm.tray_, arm.tray          # (the hook is called tray(), the world's tools in the tray are `trayed`)
        arm.here = lambda: arm.table if arm.at == "home" else arm.trayed
        tmp = tempfile.mkdtemp()
        self.path = os.path.join(tmp, "tray_slots.json")
        if slots:
            shutil.copy2(slots, self.path)
        self.said = []
        self.auto = A.AutoMode(arm, arm.dets, self.path, log=self.said.append, **kw)
        self.auto.countdown_s = 0.05
        self.addCleanup(self.auto.close)
        for name, value in (("NEW_FRAME_S", 0.2), ("NO_PICTURE_S", 0.3)):
            p = mock.patch.object(A, name, value)
            p.start()
            self.addCleanup(p.stop)
        return self.auto

    def finish(self, seconds=60.0):
        self.assertTrue(wait_until(lambda: not self.auto.running(), seconds), (self.auto.state(), self.arm.log))
        self.assertIsNone(self.arm.forced_direction)
        return self.auto.state()

    def run_it(self, **kw):
        r = self.auto.start()
        self.assertTrue(r["ok"], r)
        return self.finish(**kw)

    def picks(self):
        return [w[5:] for w in self.arm.log if w.startswith("PICK ")]

    def variants(self, cls):
        return [(k[2], bool(k[3])) + ((k[4] - 2,) if k[4] and k[4] != 2 else ()) for k in self.arm.plans if k[0] == "pick" and k[1] == cls and k[4]]


class BothWays:
    """The same test with the tools on the table and in the tray: the rules are the same."""
    def ways(self, tools, **kw):
        for d in (AM.TO_TRAY, AM.TO_TABLE):                          # (the state in the messages says which direction it was)
            if d == AM.TO_TRAY:
                self.make(list(tools), **kw)
            else:
                self.make({}, tray=[(c, SLOT_AT[c]) for c in tools], **kw)
                self.assertTrue(self.auto.set_direction(d)["ok"])
            self.src = self.arm.table if d == AM.TO_TRAY else self.arm.trayed
            self.dst = self.arm.trayed if d == AM.TO_TRAY else self.arm.table
            self.where = "in the tray" if d == AM.TO_TRAY else "on the table"
            yield d

    def no_try_twice(self):
        c = self.arm.commands
        for i, a in enumerate(c):
            for b in c[:i]:
                self.assertFalse(a[0] == b[0] and a[3:] == b[3:] and math.dist(a[1:3], b[1:3]) <= A.SAME_TRY_MM, "the same try twice: %s" % c)


class SameRules(BothWays, Brain):
    def test_30_dec_12_59(self):
        """Scissors and tweezers too close, the stick held only at one place between them: it was missed there at 2 mm, 2 mm, 2 mm (the other way round), 2 mm."""
        for _d in self.ways(["stick", "scissors", "tweezers"]):
            self.arm.stuck, self.arm.always = {"stick": 38.0}, {"stick": "miss"}
            near = lambda other: lambda w: None if w.careful else ("Too close - no room for the fingers", other)                      # noqa: E731
            self.arm.refuse = {"scissors": near("tweezers"), "tweezers": near("stick")}
            s = self.run_it()
            self.assertEqual((s["state"], len(s["done"]), s["missing"]), ("paused", 2, ["stick"]), s)
            self.no_try_twice()
            self.assertEqual(self.picks()[:4].count("stick"), 2, "two misses, then the careful tries on the others: %s" % self.picks())
            self.assertEqual({c for c in self.picks()[2:4]}, {"scissors", "tweezers"})
            self.assertEqual([c[3:] for c in self.arm.commands if c[0] == "stick"][:2], [(2, 0), (1, 180)])
            self.assertGreaterEqual(min(c[3] for c in self.arm.commands), 1)

    def test_12_59_the_real_command_counts_not_the_way_that_was_asked_for(self):
        for _d in self.ways(["stick"]):
            self.arm.stuck, self.arm.always = {"stick": 38.0}, {"stick": "miss"}
            self.arm.hook = lambda what: self.src.update(stick=(self.src["stick"][0] - 3.0, self.src["stick"][1] + 2.5)) if what == "PICK stick" and "stick" in self.src else None      # nudged, as it was
            self.assertEqual(self.run_it()["state"], "paused")
            self.no_try_twice()
            self.assertGreaterEqual(len(self.arm.commands), 3)

    def test_after_a_miss_or_a_slip_1_mm_lower_and_another_point(self):
        for code in ("miss", "slipped"):
            for _d in self.ways(["stick"]):
                self.arm.script = [code, code, code, "ok"]
                s = self.run_it()
                self.assertEqual(s["message"]["text"], "Done - 1 of 1 " + self.where, s)
                a, b, c, d = self.arm.commands
                self.assertEqual((a[3], b[3], c[3], d[3]), (2, 1, 1, 1))
                self.assertGreater(math.dist(a[1:3], b[1:3]), A.SAME_TRY_MM)
                self.assertEqual((b[4], c[4]), (0, 180), "at the lowest height: the other way round")
                self.no_try_twice()

    def test_after_caught_more_or_a_contact_higher_at_the_same_point(self):
        for code in ("caught_more", "contact"):
            for _d in self.ways(["stick"]):
                self.arm.script = [code, "ok"]
                s = self.run_it()
                self.assertEqual(s["message"]["text"], "Done - 1 of 1 " + self.where, s)
                a, b = self.arm.commands
                self.assertEqual((a[1:3], a[3], b[3]), (b[1:3], 2, 4))

    def test_blades_stay_at_their_lowest_height(self):
        for _d in self.ways(["scissors"]):
            self.arm.script = ["slipped", "miss", "ok"]
            self.assertEqual(self.run_it()["state"], "done")
            self.assertEqual({c[3] for c in self.arm.commands}, {1})
            self.no_try_twice()

    def test_a_tool_that_clearly_moved_begins_again(self):
        for _d in self.ways(["stick"]):
            x, y = self.src["stick"]
            self.arm.script, self.arm.falls = ["slipped", "ok"], {"stick": (x + 45.0, y)}
            self.assertEqual(self.run_it()["state"], "done")
            self.assertEqual([c[3:] for c in self.arm.commands], [(2, 0), (1, 0)], "it slipped: lower, wherever it lies now")

    def test_two_failures_then_another_tool(self):
        for _d in self.ways(["stick", "scissors", "tweezers"]):
            self.arm.always = {"scissors": "miss"}
            s = self.run_it()
            got = self.picks()
            self.assertEqual((s["state"], s["missing"]), ("paused", ["scissors"]), s)
            i = got.index("scissors")
            self.assertEqual(got[i:i + 2], ["scissors"] * 2)
            self.assertNotEqual(got[i + 2:i + 3], ["scissors"])
            self.no_try_twice()

    def test_never_ends_up_going_round_for_ever(self):
        """It lies somewhere else after every slip, and the neighbours seem to move all the time."""
        for _d in self.ways(["stick", "tweezers"]):
            x, y = self.src["stick"]
            self.arm.always, spots, n = {"stick": "slipped"}, [(x + 60.0, y), (x, y)], [0]
            self.arm.refuse = {"tweezers": lambda w: ("Too close - no room for the fingers", "stick")}
            self.arm.falls = {"stick": spots[0]}

            def hook(what):
                if what.startswith("PICK"):
                    n[0] += 1
                    self.arm.falls = {"stick": spots[n[0] % 2]}
            self.arm.hook = hook
            self.assertEqual(self.run_it()["state"], "paused")
            self.assertLessEqual(len(self.picks()), A.MAX_VISITS * A.VISIT_TRIES)

    def test_an_unseen_tool_that_was_put_down_is_done_and_keeps_its_place(self):
        for d in self.ways(["stick", "scissors"]):
            self.arm.after_place = "not_seen"
            self.arm.hook = lambda what: self.arm.hide.add(self.arm.held_name) if what.startswith("PLACE") else None
            s = self.run_it()
            self.assertEqual((s["message"]["text"], s["skipped"], s["missing"]), ("Done - 2 of 2 " + self.where, [], []))
            self.assertTrue(all("not confirmed by camera" in k["note"] for k in s["done"]))
            a, b = self.dst["stick"], self.dst["scissors"]
            self.assertTrue(abs(a[0] - b[0]) > 17.0 or abs(a[1] - b[1]) > 140.0, "on top of each other: %s %s" % (a, b))

    def test_the_gripper_that_did_not_open_stops(self):
        for _d in self.ways(["stick", "scissors"]):
            self.arm.grip_now = lambda: 210
            s = self.run_it()
            self.assertEqual((s["state"], len(self.picks())), ("stopped", 1))
            self.assertIn("did not open", s["message"]["text"])

    def test_lost_ones_are_looked_for_after_a_restart(self):
        for d in self.ways(["stick", "scissors"], memory_path=os.path.join(tempfile.mkdtemp(), "m.jsonl")):
            self.auto.memory.rows.clear()
            self.auto.memory.add(tool="tweezers", before=[-300.0, 100.0], way=[0.0, False, 0], result="slipped", after={"where": "not seen anywhere"}, **{"from": self.auto._src()})
            self.assertEqual([c for c, _xy in self.auto.memory.lost(self.auto._src())], ["tweezers"])
            self.assertEqual(self.auto.memory.lost(self.auto._dst()), [])
            self.assertEqual(self.run_it()["missing"], ["tweezers"])


class PutDownContact(BothWays, Brain):
    """30 Dec 2026, 12:57:48: the round box touched the table and Auto ended with it in the fingers."""

    def test_one_more_try_at_another_free_spot(self):
        for _d in self.ways(["round box", "stick"]):
            self.arm.place_script = ["place_contact"]
            s = self.run_it()
            self.assertEqual((s["message"]["text"], len(self.arm.touches)), ("Done - 2 of 2 " + self.where, 1), s)
            c = self.picks()[0]
            self.assertGreaterEqual(math.dist(self.arm.touches[0], self.dst[c]), A.AWAY_MM - 1.5)
            self.assertIn("touched something at the first one", s["done"][0]["note"])

    def test_the_second_contact_stops_and_the_tool_is_still_held(self):
        for _d in self.ways(["round box", "stick"]):
            self.arm.place_script = ["place_contact"] * 5
            s = self.run_it()
            self.assertEqual((s["state"], len(self.arm.touches), self.arm.holding(), s["can"]["handover"]), ("stopped", 2, True, True), s)
            self.assertIn("Touched something twice", s["message"]["text"])
            self.assertIn("press Continue by hand", s["message"]["text"])

    def test_no_other_free_spot_stops(self):
        for _d in self.ways(["round box"]):
            self.arm.place_script = ["place_contact"]
            with mock.patch.object(A, "AWAY_MM", 5000.0):
                s = self.run_it()
            self.assertEqual((s["state"], len(self.arm.touches), self.arm.holding()), ("stopped", 1, True), s)
            self.assertIn("no other free spot", s["message"]["text"])

    def test_lost_at_the_contact_is_a_slip_and_any_other_error_ends(self):
        for _d in self.ways(["stick"]):
            self.arm.place_script = ["place_contact", "slipped"]
            self.assertEqual(self.run_it()["state"], "done")
        for _d in self.ways(["stick"]):
            self.arm.place_script = ["robot_error"]
            self.assertEqual((self.run_it()["state"], len(self.picks())), ("stopped", 1))

    def test_stop_during_the_second_try(self):
        for _d in self.ways(["stick"]):
            self.arm.place_script, seen = ["place_contact"], []
            self.arm.hook = lambda what: (seen.append(what), len(seen) == 2 and self.auto.stop()) if what.startswith("PLACE") else None
            self.assertEqual(self.run_it()["state"], "stopped")
            self.assertEqual(self.arm.log[-1], "STOP")

    def test_no_room_after_all_goes_back_where_it_came_from(self):
        for d in self.ways(["stick"]):
            with mock.patch.object(A.AutoMode, "_places", lambda *a, **k: iter(())):
                s = self.run_it()
            self.assertEqual((s["state"], self.arm.holding(), list(self.src)), ("paused", False, ["stick"]), s)
            self.assertIn("No room %s for the stick" % self.where, s["message"]["text"])


class Rounds(Brain):
    def test_all_six_into_their_own_slots(self):
        self.make()
        s = self.run_it()
        self.assertEqual((s["state"], s["message"]["text"]), ("done", "Done - 6 of 6 in the tray"))
        self.assertEqual(s["progress"], {"done": 6, "total": 6, "where": "Tray"})
        slots = read(SLOTS)["slots"]
        for c, xy in self.arm.trayed.items():
            self.assertLess(math.hypot(xy[0] - slots[c]["x_mm"], xy[1] - slots[c]["y_mm"]), 1.0, c)
        self.assertEqual({d["note"] for d in s["done"]}, {"own slot"})
        self.assertEqual((s["skipped"], s["missing"]), ([], []))
        self.assertEqual(self.arm.owner, "auto")
        n = len(self.arm.log)
        self.assertEqual([w.split()[0] for w in self.arm.log], ["PICK", "PLACE", "HOME"] * 6)
        self.arm.table["stick"] = FAR["stick"]
        self.arm.trayed.pop("stick")
        s = self.run_it()                                            # after "done": a new, empty list
        self.assertEqual([d["class"] for d in s["done"]], ["stick"])
        self.assertGreater(len(self.arm.log), n)

    def test_starts_from_home_and_counts_what_lies_in_the_tray(self):
        self.make(["stick"], tray=[("tweezers", (-187.0, -105.0))])
        self.arm.at = "tray"
        s = self.run_it()
        self.assertEqual(self.arm.log[0], "HOME")
        self.assertEqual(s["message"]["text"], "Done - 2 of 2 in the tray")

    def test_the_free_one_first_then_the_touching_ones(self):
        self.make({"stick": (-460.0, 150.0), "tweezers": (-449.0, 150.0), "scissors": (-280.0, 150.0)})
        order = read(self.path)
        order["order"] = ["stick", "tweezers", "scissors"]           # the slots would say: the stick first
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(order, f)
        why = []
        self.arm.hook = lambda what: why.append((what, self.auto.why)) if what.startswith("PICK") else None
        self.run_it()
        self.assertEqual(self.picks()[0], "scissors")
        self.assertEqual(why[0][1], "Lies free, nothing on top of it")
        self.assertIn("Touches the", why[1][1])

    def test_the_one_on_top_before_the_one_below(self):
        a, b = A._Tool("stick", np.zeros(2)), A._Tool("tweezers", np.zeros(2))
        self.make([])
        m = np.zeros((480, 640), bool)
        m[100:120, 100:300] = True
        n = np.zeros((480, 640), bool)
        n[50:200, 180:200] = True
        a.det, b.det = SimpleNamespace(mask=m), SimpleNamespace(mask=n)
        self.auto._height = lambda mask: 12.0 if mask[60, 190] else 3.0
        self.assertEqual([self.auto._cover(b, [a])[0], self.auto._cover(a, [b])[0]], [1, 3])
        self.assertIn("on top of the stick", self.auto._cover(b, [a])[1])

    def test_a_new_look_before_every_pick(self):
        self.make(["stick", "scissors"])
        moved = []

        def hook(what):
            if what == "PLACE scissors":                            # somebody pushes the stick while the arm is away
                self.arm.table["stick"] = (-300.0, 120.0)
                moved.append(1)
        self.arm.hook = hook
        s = self.run_it()
        self.assertTrue(moved)
        self.assertEqual(s["message"]["text"], "Done - 2 of 2 in the tray")


class Slips(Brain):
    def rows(self):
        with open(self.memory, encoding="utf-8") as f:
            return [json.loads(line) for line in f]

    def with_memory(self, *a, **kw):
        self.memory = os.path.join(tempfile.mkdtemp(), "app", "auto_memory.jsonl")
        return self.make(*a, memory_path=self.memory, **kw)

    def test_slips_and_lies_at_the_same_place(self):
        self.with_memory(["stick"])
        self.arm.script = ["slipped", "ok"]
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
        self.assertEqual(self.variants("stick"), [(0, False), (-A.SHIFT_MM, False, -1)])      # 1 mm lower after a slip, and another point
        r = self.rows()
        self.assertEqual([(x.get("result"), (x.get("after") or {}).get("where")) for x in r[:2]], [("slipped", "same place"), ("ok", "in the tray")])
        self.assertEqual(r[-1]["end"], "done")

    def test_falls_and_the_new_place_is_used(self):
        self.with_memory(["stick"])
        self.arm.script, self.arm.falls = ["slipped", "ok"], {"stick": (-300.0, 180.0)}
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
        a, b = self.rows()[:2]
        self.assertEqual(a["after"]["where"], "moved")
        self.assertLess(math.hypot(b["before"][0] + 300.0, b["before"][1] - 180.0), 6.0)

    def test_falls_into_the_tray(self):
        self.with_memory(["stick", "tweezers"])
        self.arm.falls = {"stick": "there"}
        self.arm.always = {"stick": "slipped"}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"]), s["missing"]), ("done", 2, []), s)
        self.assertIn("not in its place", [d for d in s["done"] if d["class"] == "stick"][0]["note"])

    def test_a_tool_that_disappears_is_lost_and_the_others_go_on(self):
        self.with_memory()
        self.arm.falls = {"scissors": "gone"}
        self.arm.always = {"scissors": "slipped"}
        s = self.run_it()
        self.assertEqual((len(s["done"]), s["missing"], self.picks().count("scissors")), (5, ["scissors"], 1), s)
        self.assertIn("lost - look for it", s["message"]["text"].lower())
        self.assertEqual(s["skipped"][0]["reason"], "Lost - look for it")

    def test_slips_every_time_and_the_other_five_get_done(self):
        self.with_memory()
        self.arm.always = {"scissors": "slipped"}                    # the first one in the order
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"]), s["missing"]), ("paused", 5, ["scissors"]), s)
        got = self.picks()
        self.assertNotIn("scissors", got[2:3], "two failures, then another tool")
        ways = [tuple(r["way"]) for r in self.rows() if r.get("tool") == "scissors"]
        self.assertEqual(len(ways), len(set(ways)), "the same try was made twice")

    def test_empty_on_arrival_does_not_go_down(self):
        self.with_memory(["stick"])
        self.arm.after_place = "slipped"
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
        self.assertEqual([r.get("result") for r in self.rows()][:2], ["slipped", "ok"])

    def test_restart_in_the_middle(self):
        self.with_memory(["stick", "scissors", "tweezers"])
        self.arm.falls, self.arm.always = {"scissors": "gone"}, {"scissors": "slipped"}

        def hook(what):
            if what.startswith("PLACE"):
                self.auto.pause()
        self.arm.hook = hook
        self.assertEqual(self.run_it()["state"], "paused")
        self.arm.hook = lambda what: None
        self.auto.close()
        self.auto = A.AutoMode(self.arm, self.arm.dets, self.path, log=self.said.append, memory_path=self.memory)      # the program was started again
        self.auto.countdown_s = 0.05
        self.addCleanup(self.auto.close)
        s = self.run_it()
        self.assertEqual((s["progress"]["done"], s["missing"]), (2, ["scissors"]), s)
        self.assertIn("lost - look for it", s["message"]["text"].lower())

    def test_starts_with_what_worked_most_often(self):
        self.with_memory(["stick"])
        for way, result in (((0.0, True, 0), "ok"),) * 3 + (((0.0, False, 0), "ok"),):
            self.auto.memory.add(tool="stick", before=[0, 0], way=list(way), result=result, grip="wide")
        self.run_it()
        self.assertEqual(self.variants("stick")[-1], (0, True))
        self.assertEqual(len(self.picks()), 1)

    def test_a_bad_or_missing_memory_never_blocks(self):
        d = tempfile.mkdtemp()
        bad = os.path.join(d, "bad.jsonl")
        with open(bad, "wb") as f:
            f.write(b'\xff\x00{"tool": "stick"}\n[1]\n{"tool":"stick","result":"ok","way":["a",1,2],"before":[0,0],"t":1}\nnot json\n{"tool":"stick","result":"ok","way":[0,true],"before":null,"t":null}\n')
        for path in (bad, os.path.join(d, "none.jsonl"), d, None):         # (a folder cannot be written)
            self.make(["stick"], memory_path=path)
            self.assertEqual(self.run_it()["state"], "done", path)

    def test_stop_in_each_of_them(self):
        for name, falls, when in (("lifting", {}, "HOME"), ("falls elsewhere", {"stick": (-300.0, 180.0)}, "plan"), ("disappears", {"stick": "gone"}, "TRAY"),
                                  ("in the tray", {"stick": "there"}, "TRAY"), ("at once", {}, "PICK stick")):
            self.with_memory(["stick"])
            self.arm.always, self.arm.falls = {"stick": "slipped"}, falls
            seen = []

            def hook(what):
                if what == when and (when != "plan" or len(self.picks()) > 0) and not seen:
                    seen.append(len(self.arm.log))
                    self.auto.stop()
            self.arm.hook = hook
            if name == "lifting":
                self.arm.always = {"stick": "contact"}                  # (this one really goes HOME by the brain's own command)
            s = self.run_it()
            self.assertEqual((s["state"], len(seen)), ("stopped", 1), (name, s))
            self.assertLessEqual(len([w for w in self.arm.log[seen[0]:] if w != "STOP"]), 0, (name, self.arm.log))


class OnlyWhatItMeant(Brain):
    """30 Dec 2026, seen on the whole fake lab: the detector missed the tool for a moment, the plan was a move over the empty table, and it was sent."""

    def wrong(self, make, times):
        self.make(["stick"])
        real, sent, left = self.arm.plan, [], [times]
        go = self.arm.go

        def plan(u, v, **k):
            p = real(u, v, **k)
            if left[0] > 0 and p["kind"] == "pick":
                left[0] -= 1
                p.update(make)
            return p
        self.arm.plan = plan
        self.arm.go = lambda token: (sent.append((self.arm._plan["kind"], self.arm._plan["class"])), go(token))[1]
        p = mock.patch.object(A, "WRONG_KIND_S", 0.4)
        p.start()
        self.addCleanup(p.stop)
        return self.run_it(), sent

    def test_an_empty_move_or_another_tool_is_never_sent(self):
        for make in ({"kind": "move", "class": None}, {"class": "tweezers"}):
            s, sent = self.wrong(make, 2)
            self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
            self.assertEqual(sent, [("pick", "stick"), ("place", None)])

    def test_never_seen_again_ends_without_a_move(self):
        s, sent = self.wrong({"kind": "move", "class": None}, 10 ** 6)
        self.assertEqual((s["state"], sent), ("paused", []), s)
        self.assertIn("not seen clearly enough", s["message"]["text"].lower())


class NoRepeats(Brain):
    def test_the_same_refusal_is_not_planned_again(self):
        """30 Dec 2026: the small scissors were planned 14 times in 45 s with the same answer."""
        self.make(["stick", "scissors", "tweezers"])
        self.arm.refuse = {"scissors": lambda w: ("Too close - no room for the fingers", "stick")}
        s = self.run_it()
        plans = [k for k in self.arm.plans if k[0] == "pick" and k[1] == "scissors"]
        self.assertEqual(len(s["done"]), 2, s)
        self.assertLessEqual(len(plans), 6)
        self.assertLessEqual(len(plans), 2 * (1 + len(s["done"])))

    def test_the_neighbour_goes_first(self):
        self.make({"scissors": (-410.0, 150.0), "stick": (-380.0, 150.0)})
        self.arm.refuse = {"scissors": lambda w: ("Too close - no room for the fingers", "stick") if "stick" in w.table else None}
        s = self.run_it()
        self.assertEqual((s["message"]["text"], self.picks()), ("Done - 2 of 2 in the tray", ["stick", "scissors"]))

    def test_another_chance_is_called_later_while_it_runs(self):
        self.make(["stick", "scissors"])
        self.arm.script = ["slipped", "slipped", "slipped", "slipped"]
        seen = set()
        self.arm.hook = lambda what: seen.update(t["state"] for t in self.auto.state()["skipped"])
        self.run_it()
        self.assertEqual(seen, {"later"})


class Close(Brain):
    """Tools close together: the others first, then a careful try, and only then the person."""

    @mock.patch.dict(SIZE, {"scissors_large": (20.0, 150.0), "scissors_small": (10.0, 125.0)})   # (full-length boxes are much wider than the real tools: the stick has 8 mm there)
    def test_a_careful_try_at_once_and_it_solves_it(self):
        self.make()
        near = lambda other: lambda w: ("Too close - no room for the fingers", other) if other in w.table and not w.careful else None      # noqa: E731
        self.arm.refuse = {"stick": near("tweezers"), "tweezers": near("stick")}
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 6 of 6 in the tray", s)
        self.assertEqual(len(self.picks()), 6)

    def test_a_careful_try_that_moved_them_is_planned_new_the_normal_way(self):
        self.make(["stick", "tweezers"])
        free = []
        self.arm.refuse = {c: (lambda w, c=c: None if w.careful or free else ("Too close - no room for the fingers", "stick" if c == "tweezers" else "tweezers")) for c in ("stick", "tweezers")}
        self.arm.script = ["caught_more"]
        self.arm.hook = lambda what: free.append(1) if what.startswith("PICK") else None
        s = self.run_it()
        self.assertEqual(s["state"], "done", s)

    def test_asks_only_when_all_of_it_failed(self):
        self.make()
        self.arm.refuse = {"stick": lambda w: ("Too close - no room for the fingers", "tweezers"), "tweezers": lambda w: ("Too close - no room for the fingers", "stick")}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"])), ("paused", 4), s)
        self.assertIn("separate them and press Start", s["message"]["text"])
        self.assertTrue(any("careful" in line for line in self.said))


class Tries(Brain):
    def test_a_miss_then_another_place_then_it_works(self):
        self.make(["stick"])
        self.arm.script = ["miss", "ok"]
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray")
        self.assertEqual(self.variants("stick"), [(0, False), (-A.SHIFT_MM, False, -1)])

    def test_the_other_way_round_when_there_is_no_other_place(self):
        self.make(["stick"])
        self.arm.script = ["miss", "ok"]
        real = self.arm.plan
        self.arm.plan = lambda u, v, **k: dict(real(u, v, **k), allowed=False, refused="No other place") if k.get("shift_mm") else real(u, v, **k)
        s = self.run_it()
        self.assertEqual(s["state"], "done", s)
        self.assertEqual(self.variants("stick")[-1], (0, True, -1))

    def test_a_contact_goes_home_and_is_tried_once_more(self):
        self.make(["stick"])
        self.arm.script = ["contact", "ok"]
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
        first = self.arm.log.index("PICK stick")
        self.assertEqual(self.arm.log[first:first + 3], ["PICK stick", "HOME", "PICK stick"])

    def test_a_second_contact_leaves_that_tool_for_good(self):
        self.make(["stick", "scissors", "tweezers"])
        self.arm.always = {"stick": "contact"}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"]), self.picks().count("stick")), ("paused", 2, 2), s)
        self.assertIn("touched something", s["message"]["text"].lower())

    def test_two_tries_a_visit_then_the_others_then_again(self):
        self.make(["stick", "scissors", "tweezers"])
        self.arm.always = {"scissors": "miss"}

        def hook(what):
            if what == "PLACE tweezers":
                self.arm.always = {}                                 # the table has changed: now it can be held
        self.arm.hook = hook
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 3 of 3 in the tray")
        got = self.picks()
        self.assertEqual(got[:2], ["scissors"] * 2)
        self.assertNotEqual(got[2], "scissors")

    def test_missed_every_time_while_others_succeed_ends(self):
        self.make()
        self.arm.always = {"scissors": "miss"}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"])), ("paused", 5))
        self.assertLessEqual(self.picks().count("scissors"), 7 * A.VISIT_TRIES)
        self.assertRegex(s["message"]["text"], r"^5 of 6 in the tray. Cannot take the scissors: missed \(\d+ tries\), lies at the same place - move it and press Start$")
        self.assertEqual(s["skipped"][0]["tries"], self.picks().count("scissors"))
        self.assertEqual((self.arm.at, self.arm.holding()), ("home", False))

    def test_missed_every_time_alone_ends_and_start_gives_a_new_chance(self):
        self.make(["stick"])
        self.arm.always = {"stick": "caught_more"}
        s = self.run_it()
        self.assertEqual((s["state"], self.picks()), ("paused", ["stick"] * 2 * A.VISIT_TRIES))
        self.arm.always = {}
        self.assertEqual(self.run_it()["message"]["text"], "Done - 1 of 1 in the tray")

    def test_after_caught_more_the_other_way_round_is_reached_even_alone(self):
        self.make(["scissors_large"])
        real = self.arm.plan

        def plan(u, v, **k):                                         # one way round always catches more, the other one works
            p = real(u, v, **k)
            self.arm.always = {} if k.get("avoid") else {"scissors_large": "caught_more"}
            return p
        self.arm.plan = plan
        s = self.run_it()
        self.assertEqual(s["message"]["text"], "Done - 1 of 1 in the tray", s)
        self.assertEqual(self.variants("scissors_large"), [(0, False, -1), (0, False), (0, True)])      # 1 mm, 2 mm, the other way round

    def test_only_impossible_ones_left(self):
        self.make()
        near = lambda w: ("Too close - no room for the fingers", "tweezers") if "tweezers" in w.table else None              # noqa: E731
        self.arm.refuse = {"stick": near, "tweezers": lambda w: ("Too close - no room for the fingers", "stick") if "stick" in w.table else None}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"])), ("paused", 4))
        self.assertRegex(s["message"]["text"], "^4 of 6 in the tray. (Tweezers and stick|Stick and tweezers) are too close - separate them and press Start$")
        self.arm.refuse = {}
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"]), s["progress"]["total"]), ("done", 6, 6))

    def test_a_nudged_tool_is_the_same_tool(self):
        self.make(["stick"])
        self.arm.script = ["miss", "ok"]
        self.arm.hook = lambda what: self.arm.table.update(stick=(-440.0, 160.0)) if what == "PICK stick" and len(self.picks()) == 1 else None
        s = self.run_it()
        self.assertEqual(s["progress"], {"done": 1, "total": 1, "where": "Tray"})


class Stops(Brain):
    def test_nothing_moves_before_start_nor_in_the_countdown(self):
        self.make()
        time.sleep(0.1)
        self.assertEqual(self.auto.state()["state"], "idle")
        self.auto.countdown_s = 0.5
        self.auto.start()
        s = self.auto.state()
        self.assertEqual((s["state"], s["can"]["pause"], s["can"]["start"]), ("countdown", True, False))
        time.sleep(0.2)
        self.assertEqual(self.arm.log, [])
        self.auto.pause()
        self.assertEqual(self.finish()["state"], "paused")
        self.auto.start()
        self.auto.stop()
        self.assertEqual(self.auto.state()["state"], "stopped")
        self.assertEqual(self.finish()["state"], "stopped")
        self.assertEqual(self.arm.log, ["STOP"])

    def test_pause_finishes_the_tool(self):
        self.make()
        self.arm.hook = lambda what: self.auto.pause() if what.startswith("PICK") else None
        s = self.run_it()
        self.assertEqual((s["state"], len(s["done"]), self.arm.at, self.arm.holding()), ("paused", 1, "tray", False))
        self.arm.hook = lambda what: None
        self.assertEqual(self.run_it()["message"]["text"], "Done - 6 of 6 in the tray")

    def test_stop_in_every_step(self):
        for where in ("plan", "PICK", "PLACE", "HOME"):
            for button in ("auto", "another page"):
                with self.subTest(where=where, button=button):
                    self.make(["stick", "scissors"])
                    self.arm.busy_s = 0.2
                    press = self.auto.stop if button == "auto" else self.arm.stop
                    done = []

                    def hook(what):
                        if what.startswith(where) and not done:
                            done.append(1)
                            threading.Timer(0.0 if where == "plan" else 0.05, press).start() if where != "plan" else press()
                    self.arm.hook = hook
                    s = self.run_it()
                    self.assertEqual(s["state"], "stopped")
                    self.assertTrue(s["message"]["text"].startswith("Stopped"), s["message"])
                    after = [w for w in self.arm.log[self.arm.log.index("STOP"):] if w != "STOP"]
                    self.assertEqual(after, [], "something was sent after STOP")
                    if self.arm.holding():
                        self.assertIn("Continue by hand", s["message"]["text"])
                        self.assertTrue(s["can"]["handover"])
                        self.assertFalse(self.auto.start()["ok"])
                        self.assertTrue(self.auto.handover()["ok"])
                        self.assertEqual(self.arm.owner, "manual")

    def test_a_stop_that_was_not_sent_is_said(self):
        self.make()
        self.arm.sent = False
        r = self.auto.stop()
        self.assertFalse(r["ok"])
        self.assertIn("E-STOP", r["error"])

    def test_stop_answers_within_a_second_even_when_the_channel_hangs(self):
        self.make()
        self.arm.stop = lambda: time.sleep(5.0)
        t0 = time.monotonic()
        r = self.auto.stop()
        self.assertLess(time.monotonic() - t0, 1.1)
        self.assertFalse(r["ok"])
        self.assertIn("E-STOP", r["error"])

    def test_a_stop_while_start_is_still_being_worked_out_wins(self):
        self.make()
        self.auto.block = lambda: (self.auto.stop(), "")[1] if not self.arm.stops else ""
        self.assertEqual(self.auto.start(), {"ok": False, "error": "Stopped", "message": ""})
        self.assertFalse(self.auto.running())
        time.sleep(0.2)
        self.assertEqual((self.auto.state()["state"], self.arm.log), ("stopped", ["STOP"]))

    def test_what_ends_the_run_at_once(self):
        for code in ("robot_error", "unclear_hold", "table_check"):
            with self.subTest(code=code):
                self.make()
                self.arm.script = [code]
                s = self.run_it()
                self.assertEqual((s["state"], s["message"]["kind"], len(self.picks())), ("stopped", "bad", 1))

    def test_a_lost_link(self):
        self.make()
        self.arm.hook = lambda what: self.arm.link.append("the robot is not connected to this PC") if what.startswith("PLACE") else None
        s = self.run_it()
        self.assertEqual((s["state"], s["message"]["kind"]), ("stopped", "bad"))
        self.assertIn("Robot not connected", s["message"]["text"])
        self.assertNotIn("HOME", self.arm.log)

    def test_the_script_belongs_to_another_home(self):
        self.make()
        self.arm.link = [AM.MIXED]
        self.assertEqual(self.auto.start()["error"], AM.MIXED)
        self.assertEqual(self.arm.log, [])
        self.arm.link = []
        self.arm.hook = lambda what: self.arm.link.append(AM.MIXED) if what.startswith("PLACE") else None
        s = self.run_it()
        self.assertEqual((s["state"], s["message"]["kind"]), ("stopped", "bad"))
        self.assertIn(AM.MIXED, s["message"]["text"])
        self.assertNotIn("HOME", self.arm.log)

    def test_home_that_needs_a_full_turn_and_a_bad_table_check(self):
        self.make(["stick"])
        self.arm.home_says = "warning"
        self.arm.at = "tray"
        s = self.run_it()
        self.assertEqual((s["state"], self.arm.log), ("stopped", []))
        self.assertIn("press Home in Manual", s["message"]["text"])
        self.make(["stick", "scissors"])
        self.arm.home_says = "table_check"
        s = self.run_it()
        self.assertEqual((s["state"], len(self.picks())), ("done", 2), "a picture of the table never ends the run")

    def test_an_error_in_here_stops_the_arm(self):
        self.make()
        self.auto._choose = lambda: 1 / 0
        s = self.run_it()
        self.assertEqual((s["state"], s["message"]["kind"], self.arm.log), ("stopped", "bad", ["STOP"]))

    def test_start_is_refused_with_a_plain_sentence(self):
        self.make()
        self.arm._holding, self.arm.held_name = True, "stick"
        self.assertIn("holds the stick", self.auto.start()["error"])
        self.arm._holding = False
        self.auto.block = lambda: "The arm is moving - wait"
        self.assertEqual(self.auto.start()["error"], "The arm is moving - wait")
        self.auto.block = lambda: ""
        self.arm.dry_run = True
        self.assertIn("Dry run", self.auto.start()["error"])
        self.assertEqual(self.arm.log, [])
        self.make(slots=None)
        self.assertFalse(self.auto.state()["available"])
        self.assertFalse(self.auto.start()["ok"])

    def test_no_picture_pauses(self):
        self.make()
        self.arm.blind = True
        with mock.patch.object(A, "PATIENCE_S", 1.0):
            s = self.run_it()
        self.assertEqual(s["state"], "paused")
        self.assertIn("No picture of the table", s["message"]["text"])


class Placing(Brain):
    def test_the_slot_is_taken(self):
        slot = read(SLOTS)["slots"]["stick"]
        self.make(["stick"], tray=[("round box", (slot["x_mm"], slot["y_mm"]))])
        s = self.run_it()
        self.assertEqual(s["done"][0]["note"], "nearest free spot (its slot was taken)")
        self.assertEqual(s["message"]["text"], "Done - 2 of 2 in the tray")

    def test_no_room_is_known_before_the_pick(self):
        self.make(["stick"])
        self.auto._to_seen = [("round box", [[-460, -240], [-130, -240], [-130, 40], [-460, 40]])]
        s = self.run_it()
        self.assertEqual((s["state"], self.arm.log), ("paused", []))
        self.assertIn("No room in the tray for the stick", s["message"]["text"])

    def test_put_down_is_done_whether_the_model_sees_it_or_not(self):
        self.make(["stick", "scissors"])
        self.arm.after_place = "not_seen"
        self.arm.hook = lambda what: self.arm.hide.add(self.arm.held_name) if what.startswith("PLACE") else None
        s = self.run_it()
        self.assertEqual((s["message"]["text"], s["skipped"], s["missing"]), ("Done - 2 of 2 in the tray", [], []))
        self.assertEqual({d["note"] for d in s["done"]}, {"own slot - not confirmed by camera"})
        self.assertEqual(sorted(c for c, _o in self.arm.known_in_tray), ["scissors", "stick"])

    def test_an_unseen_tool_keeps_its_place(self):
        self.make(["stick", "tweezers"])
        slot = read(SLOTS)["slots"]["stick"]
        self.auto._placed = [("scissors", np.array(slot["outline_mm"], float), np.array([slot["x_mm"], slot["y_mm"]]))]
        self.arm.known_in_tray = [(c, o) for c, o, _xy in self.auto._placed]
        s = self.run_it()
        self.assertEqual({d["class"]: d["note"] for d in s["done"]}["stick"], "nearest free spot (its slot was taken)")

    def test_the_gripper_that_did_not_open_stops(self):
        self.make(["stick", "scissors"])
        self.arm.grip_now = lambda: 210
        s = self.run_it()
        self.assertEqual((s["state"], len(self.picks())), ("stopped", 1))
        self.assertIn("did not open", s["message"]["text"])

    def test_the_picture_before_and_after(self):
        a = np.full((480, 640, 3), 120, np.uint8)
        a[::7] += 6
        b, poly = a.copy(), [[300, 100], [330, 100], [330, 300], [300, 300]]
        b[110:290, 305:325] = 60
        self.assertTrue(A.AutoMode._changed(a, b, poly))
        self.assertFalse(A.AutoMode._changed(a, a + 3, poly), "a change of the light is no tool")
        self.assertFalse(A.AutoMode._changed(a, a, poly))
        self.assertFalse(A.AutoMode._changed(None, a, poly))

    def test_not_seen_at_first_but_on_the_next_pictures(self):
        self.make(["stick"])
        self.arm.after_place = "not_seen"
        self.assertEqual(self.run_it()["message"]["text"], "Done - 1 of 1 in the tray")


class Reverse(Brain):
    def test_all_six_onto_the_table(self):
        slots = read(SLOTS)["slots"]
        self.make({}, tray=[(c, (s["x_mm"], s["y_mm"])) for c, s in slots.items()])
        self.assertTrue(self.auto.set_direction("tray_to_table")["ok"])
        seen = []
        self.arm.hook = lambda what: seen.append(self.arm.forced_direction)
        s = self.run_it()
        self.assertEqual((s["state"], s["message"]["text"]), ("done", "Done - 6 of 6 on the table"))
        self.assertEqual(s["progress"]["where"], "Table")
        self.assertEqual(set(seen), {AM.TO_TABLE})
        self.assertEqual(self.arm.log[0], "TRAY")
        edge = TR.footprint()
        for c, (x, y) in self.arm.table.items():
            self.assertFalse(TR.in_tray(x, y, edge, 20.0), c)
        self.assertEqual(self.arm.trayed, {})

    def test_the_switch(self):
        self.make()
        self.assertEqual(self.auto.state()["direction"], "table_to_tray")
        self.assertFalse(self.auto.set_direction("sideways")["ok"])
        self.auto.countdown_s = 0.4
        self.auto.start()
        self.assertFalse(self.auto.set_direction("tray_to_table")["ok"])
        self.auto.stop()
        self.finish()


class Layout(Brain):
    def test_only_at_the_tray_with_empty_fingers(self):
        self.make()
        self.assertEqual(self.auto.save_layout()["error"], "Press Tray in Manual first")
        s = self.auto.state()
        self.assertEqual((s["can"]["save_layout"], s["save_layout_why"], s["slots"]), (False, "Press Tray in Manual first", []))
        self.arm.at = "tray"
        self.assertIn("No tools", self.auto.save_layout()["error"])
        s = self.auto.state()
        self.assertEqual(sorted(k["class"] for k in s["slots"]), sorted(CLASSES))
        json.dumps(s)                                                # (what the page gets)
        self.arm._holding, self.arm.held_name = True, "stick"
        self.assertEqual(self.auto.save_layout()["error"], "Put the tool down first")

    def test_saves_the_places_and_moves_a_taken_slot(self):
        old = read(SLOTS)["slots"]
        self.make({}, tray=[("stick", (old["tweezers"]["x_mm"], old["stick"]["y_mm"]))])
        self.arm.at = "tray"
        r = self.auto.save_layout()
        self.assertTrue(r["ok"], r)
        self.assertIn("New place for the tweezers", r["message"])
        new = A.load_slots(self.path)["slots"]
        self.assertAlmostEqual(new["stick"]["x_mm"], old["tweezers"]["x_mm"], delta=0.2)
        self.assertEqual(set(new), set(CLASSES))
        self.assertNotEqual(new["tweezers"]["x_mm"], old["tweezers"]["x_mm"])
        for c in ("scissors", "scissors_small", "scissors_large", "round box"):
            self.assertEqual(new[c], dict(old[c]), c)
        backs = [f for f in os.listdir(os.path.dirname(self.path)) if "_backup_" in f]
        self.assertEqual(len(backs), 1)
        with open(os.path.join(os.path.dirname(self.path), backs[0]), encoding="utf-8") as f:
            self.assertEqual(json.load(f)["slots"], old)
        self.assertFalse(os.path.exists(self.path + ".tmp"))
        check_slots(self, self.path)

    def test_a_layout_that_leaves_no_room_for_the_others_is_not_saved(self):
        old = read(SLOTS)
        self.make({}, tray=[("round box", (old["slots"]["stick"]["x_mm"], old["slots"]["stick"]["y_mm"]))])      # the widest one in the middle
        self.arm.at = "tray"
        self.assertIn("no room left for the", self.auto.save_layout()["error"])
        self.assertEqual(read(self.path), old)

    def test_refuses_what_the_arm_cannot_reach_and_changes_nothing(self):
        self.make({}, tray=[("stick", (-439.0, -100.0))])
        self.arm.at = "tray"
        before = read(self.path)
        self.assertIn("cannot put the stick there", self.auto.save_layout()["error"])
        self.assertEqual(read(self.path), before)
        self.assertEqual(len(os.listdir(os.path.dirname(self.path))), 1)


def check_slots(case, path):
    """Every pair, both ways: open fingers and the held tool over a slot stay off every other slot's tool, and off the walls. So any order works."""
    doc, a, up = A.load_slots(path), TR.area(), -87.98
    case.assertEqual(sorted(doc["order"]), sorted(CLASSES))
    for c, s in doc["slots"].items():
        at = np.array([s["x_mm"], s["y_mm"]])
        o = np.asarray(s["outline_mm"], float)
        d, n = A._axes(up)
        mid = sum(k * ((o @ k).min() + (o @ k).max()) / 2.0 for k in (d, n))
        case.assertLess(float(np.linalg.norm(mid - at)), 2.5, "%s: x, y is not the middle" % c)
        need = A.needs_of(s, up) + at
        case.assertTrue(need[:, 0].min() >= a["x_lo"] and need[:, 0].max() <= a["x_hi"] and need[:, 1].min() >= a["y_lo"] and need[:, 1].max() <= a["y_hi"], c)
        for other, t in doc["slots"].items():
            if other != c:
                case.assertGreaterEqual(A._Floor([t["outline_mm"]]).room(need), FF.NEIGHBOUR_MM, "%s over %s" % (c, other))


class TheFile(unittest.TestCase):
    def test_no_slot_can_block_another(self):
        check_slots(self, SLOTS)

    def test_the_fingers_really_fit_beside_the_others(self):
        """finger_fit itself, on masks drawn from the slots: letting go and picking up again with the five others there."""
        doc, T, z = A.load_slots(SLOTS)["slots"], VIEW["tray"], -6.14
        import cv2
        masks = {}
        for c, s in doc.items():
            m = np.zeros((480, 640), np.uint8)
            cv2.fillPoly(m, [np.int32(np.round(TR.pixels(s["outline_mm"], T, INTR, z)))], 1)
            masks[c] = SimpleNamespace(mask=m > 0, class_name=c)
        for c, s in doc.items():
            for hand in A.hands_of(s, -87.98):
                xy = np.mean(hand, 0)
                r = FF.fit_release(xy, s["opening_mm"] - FF.RELEASE_ROOM_MM, None, [d for k, d in masks.items() if k != c], T, INTR, z, 2.02, walls=TR.area(), keepout=TR.footprint())
                self.assertTrue(r["ok"], (c, r["reason"]))
                self.assertGreaterEqual(r["opening_mm"], s["opening_mm"] - 1.0, c)

    def test_a_broken_file_is_a_plain_sentence(self):
        path = os.path.join(tempfile.mkdtemp(), "s.json")
        for text in ("", "[]", '{"slots": {"stick": {"x_mm": 1}}}'):
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
            with self.assertRaisesRegex(ValueError, "not set up"):
                A.load_slots(path)


class RealLab(_Day):
    """The fake lab with the camera calibration of data/calib (the generic one looks at another part of the table and the tray upside down)."""

    def setUp(self):
        super().setUp()
        with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
            he = json.load(f)
        T = np.array(he["T_base_cam"], float)
        T[:2, 3] += [0.9, -25.0]                                     # (lab() takes the fingertip error off again)
        for name, value in (("T_CAP", T), ("INTR", he["intrinsics"]), ("hand_eye_doc", lambda *a: json.loads(json.dumps(he)))):
            p = mock.patch.object(V10, name, value)
            p.start()
            self.addCleanup(p.stop)

    def begin(self, tools, direction):
        self.day(tools)
        self.auto = A.AutoMode(self.arm, self.cam.detections, SLOTS, log=lambda s: None)
        self.addCleanup(self.auto.close)
        self.auto.countdown_s = 0.2
        self.auto.set_direction(direction)
        self.assertTrue(self.auto.start()["ok"])
        self.assertTrue(wait_until(lambda: not self.auto.running(), 200.0), self.auto.state())
        self.assertEqual(self.robot.runtime_error, "")
        return self.auto.state()

    def test_three_tools_out_of_the_tray(self):
        slots = A.load_slots(SLOTS)["slots"]
        s = self.begin([F.Tool(c, slots[c]["x_mm"] + ERR_MM[0], slots[c]["y_mm"] + ERR_MM[1], -88.0 if c != "round box" else 0.0, tips=c == "tweezers")
                        for c in ("scissors_large", "tweezers", "round box")], "tray_to_table")
        self.assertEqual((s["state"], s["message"]["text"]), ("done", "Done - 3 of 3 on the table"), s)
        edge = TR.footprint(self.arm._tray_file())
        for t in self.cam.tools:
            self.assertFalse(TR.in_tray(t.xy[0] - ERR_MM[0], t.xy[1] - ERR_MM[1], edge, 20.0), t.cls)

    def test_a_miss_and_a_taken_slot_into_the_tray(self):
        slots = A.load_slots(SLOTS)["slots"]
        keep = self.day

        def day(tools):
            keep(tools)
            self.robot.gripper.surprises = ["miss"]
        self.day = day
        s = self.begin([F.Tool("scissors_small", -300.0, 240.0, 90.0), F.Tool("round box", slots["scissors_small"]["x_mm"] + ERR_MM[0], slots["scissors_small"]["y_mm"] + ERR_MM[1], 0.0)], "table_to_tray")
        self.assertEqual((s["state"], s["message"]["text"]), ("done", "Done - 2 of 2 in the tray"), s)
        self.assertIn("nearest free spot", s["done"][0]["note"])


for name in [n for n in dir(_Day) if n.startswith("test_")]:       # (the parent's own tests run in its own file)
    setattr(RealLab, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
