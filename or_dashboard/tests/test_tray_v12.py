"""The tray in one motion (robot script v12): one click, one countdown, one command from TRAY and back to TRAY; Flip 180 before the click; what is
refused before anything moves; tray_path.py on a grid of the whole tray floor."""
import math
import time
import unittest
from unittest import mock

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import plain as P
from or_dashboard import tray
from or_dashboard import tray_path as TP
from or_dashboard.arm_move import ArmError
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, TCP_AT_CAPTURE, wait_until
from or_dashboard.tests.test_tray_moves import AREA, CENTRE_MM, TCP_AT_TRAY, Lab as _Lab

V11 = "v4-monitor-robotiq-move-pick-put-rot-dz1-view-safestop3-tray1"
REF = [2.1774, 2.2573, -0.0857]
TABLE_Z = -14.14
BAR = [[-30, -5], [30, -5], [30, 5], [-30, 5]]


class Base(_Lab):
    def hold(self, name="stick", **kw):
        self.arm.held, self.arm.held_name = True, name
        self.arm.held_info = dict({"rot": 0, "dz": 2, "width_mm": 10.0, "shape": BAR, "heading_deg": 0.0, "tool_deg": 0.0}, **kw)

    def words(self):
        return [c.split("#")[0] for c in self.link.sent]


class OneMotion(Base):
    def test_every_click_has_the_same_countdown_and_sends_one_command_without_home(self):
        seen = []
        for what in ("dip", "pick", "place"):
            with self.subTest(what=what):
                self.link.sent.clear()
                self.dets = [self.tool(*CENTRE_MM)] if what == "pick" else []
                if what == "place":
                    self.hold()
                p = self.click(*CENTRE_MM)
                self.assertTrue(p["allowed"], p["refused"])
                self.assertNotIn("confirm", p)
                self.assertEqual(p["countdown_s"], self.arm.countdown_s)
                self.assertTrue(p["draw"]["pads"])
                with self.assertRaises(ArmError):                       # not before the countdown is over
                    self.arm.go(p["token"])
                self.assertEqual(self.link.sent, [])
                self.assertEqual(self.run_cycle(p), [p["command"]])
                seen.append(self.words()[0])
        self.assertEqual(seen, ["TDIP", "PICK", "PLACEAT"])

    def test_stop_in_the_countdown_sends_nothing(self):
        self.hold()
        p = self.click(*CENTRE_MM)
        self.arm.stop()
        time.sleep(p["countdown_s"] + 0.05)
        with self.assertRaises(ArmError):
            self.arm.go(p["token"])
        self.assertEqual([c for c in self.link.sent if c != "STOP"], [])

    def test_stop_while_the_plan_is_worked_out_leaves_no_plan(self):
        self.hold()
        real = self.arm._put_way

        def slow(*a, **k):
            self.arm.stop()
            return real(*a, **k)
        self.arm._put_way = slow
        with self.assertRaises(ArmError):
            self.click(*CENTRE_MM)
        self.assertIsNone(self.arm.plan_)

    def test_a_miss_in_the_tray_stays_at_the_tray(self):
        self.dets = [self.tool(*CENTRE_MM)]
        for reply, text in (("MISS pos=229 z=-6.1 dz=1 rot=0 held=0", "Missed - nothing in the gripper"), ("ERR PICK caught_more pos=80 held=0", "Caught more than one")):
            self.link.sent.clear()
            p = self.click(*CENTRE_MM)
            self.link.motion = lambda cmd, *a, _r=reply, **k: (self.link.sent.append(cmd), (False, _r))[1]
            self.assertEqual(self.run_cycle(p), [p["command"]])
            self.assertEqual(self.arm.cycle.result["text"], text)
            self.assertFalse(self.arm.holding())

    def test_an_older_script_is_refused_for_every_click(self):
        self.link.script = V11
        for held in (False, True):
            if held:
                self.hold()
            with self.assertRaises(ArmError):
                self.click(*CENTRE_MM)
            self.assertEqual(self.arm.status()["text"], "The robot needs the new script - redeploy")
        self.assertEqual(self.link.sent, [])


@mock.patch.dict("or_dashboard.tray.ENDS", {"stick": "handles bottom"})      # (these tests use the stick as THE tool with a handle)
class Flip(Base):
    def test_flip_before_the_click(self):
        self.hold()
        self.assertTrue(self.arm.state()["can_flip"])
        a, b = self.click(*CENTRE_MM), self.click(*CENTRE_MM, turn=180)
        self.assertTrue(a["allowed"] and b["allowed"], (a["refused"], b["refused"]))
        ta, tb = (int(p["command"].split("#")[3]) for p in (a, b))
        self.assertEqual(abs(ta - tb), 180)
        self.assertEqual((a["flip"], b["flip"]), (False, True))
        self.assertLess(np.abs(np.mean(a["draw"]["held"], 0) - np.mean(b["draw"]["held"], 0)).max(), 4.0)

    def test_nothing_to_flip(self):
        self.assertFalse(self.arm.state()["can_flip"])                       # nothing held
        self.hold("round box")
        self.assertFalse(self.arm.state()["can_flip"])                       # no direction

    def test_a_put_down_is_never_flipped_by_itself_but_the_other_way_is_offered(self):
        self.hold()
        real = TP.check
        want = int(self.click(*CENTRE_MM)["command"].split("#")[3])

        def one_way(q, ref, xy, deg, *a, **k):
            r = real(q, ref, xy, deg, *a, **k)
            return dict(r, ok=False, detail="wrist_turn_too_big", sentence="The wrist can't turn that far there") if deg == want else r
        TP.check = one_way
        try:
            p = self.click(*CENTRE_MM)
        finally:
            TP.check = real
        self.assertFalse(p["allowed"])
        self.assertEqual(self.arm.status()["text"], "The wrist can't turn that far there - try Flip 180")
        self.assertEqual(self.link.sent, [])


class PathCheck(Base):
    def check(self, xy, deg, **k):
        q = [math.radians(v) for v in tray.joints_deg()]
        return TP.check(q, REF, xy, deg, TABLE_Z, k.pop("kind", "place"), k.pop("dz", 2), k.pop("held", 2), (25.0, 0.0, 200.0), (0.9, -25.0))

    def test_the_whole_floor_is_reached_both_ways(self):
        xs, ys = np.linspace(AREA["x_lo"] + 25, AREA["x_hi"] - 25, 8), np.linspace(AREA["y_lo"] + 15, AREA["y_hi"] - 15, 7)
        for deg in (89, -91):
            rs = [self.check((x, y), deg) for x in xs for y in ys]
            self.assertEqual((len(rs), [r["detail"] for r in rs if not r["ok"]]), (56, []))
            self.assertGreaterEqual(min(r["clearance_mm"] for r in rs), 20.0)
            self.assertLess(max(abs(r["w3_turn_deg"]) for r in rs), 200.6)

    def test_a_tool_hanging_low_is_refused_in_plain_words(self):
        self.hold(dz=30)
        p = self.click(*CENTRE_MM)
        self.assertFalse(p["allowed"])
        self.assertIn("joint_path_too_low", p["refused"])
        text = self.arm.status()["text"]
        self.assertTrue(P.clean(text), text)
        self.assertEqual(self.link.sent, [])

    def test_the_drawn_fingers_are_where_the_command_goes(self):
        """Up to v11 the overlay at TRAY was drawn 35 mm beside the target (the turned-view correction was missing there)."""
        self.arm.tcp_err_mm = (0.9, -25.0)
        self.hold()
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        mid = np.mean([np.mean(q, 0) for q in p["draw"]["pads"]], 0)
        self.assertLess(float(np.linalg.norm(mid - np.array(p["pixel"]))), 4.0)
        # ... and the command is that pixel's place + the correction, applied once: the tool error of a turned wrist
        self.assertLess(np.abs(np.array([p["x_mm"], p["y_mm"]]) - np.array(CENTRE_MM) - np.array([24.1, 25.4])).max(), 1.6,
                        (p["x_mm"] - CENTRE_MM[0], p["y_mm"] - CENTRE_MM[1]))


class TableStill(Base):
    def test_a_table_miss_goes_home_and_caught_more_too(self):
        from or_dashboard.tests.test_tray_moves import Table
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
        import types
        self.dets = [types.SimpleNamespace(mask=Table.bar(self), class_name="stick", score=0.9)]
        for reply in ("MISS pos=229 held=0", "ERR PICK caught_more pos=80 held=0"):
            self.link.sent.clear()
            p = self.arm.plan(320, 240)
            self.link.motion = lambda cmd, *a, _r=reply, **k: (self.link.sent.append(cmd), (True, "OK HOME") if cmd == "HOME" else (False, _r))[1]
            self.assertEqual(self.run_cycle(p), [p["command"], "HOME"])
            self.assertTrue(wait_until(lambda: self.arm.cycle.result is not None))


class OnlyThatOne(Base):
    """After the lift: the clicked tool is gone, every other one is still there."""

    def pick(self, after, reply="OK PICK pos=215 held=1"):
        """A stick with a round box 40 mm beside it; after = what the camera shows once the arm is back."""
        self.arm._hides = lambda *a: None                                     # (this test camera is not where the real one is: see the last test)
        self.stick, self.box = self.tool(*CENTRE_MM), self.tool(CENTRE_MM[0] - 10.0, CENTRE_MM[1] + 40.0, "round box", 24.0, 20.0)
        self.dets = [self.stick, self.box]
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        self.arm._fresh = lambda: after
        self.link.motion = lambda cmd, *a, **k: (self.link.sent.append(cmd), (True, reply))[1]
        self.run_cycle(p)
        return self.arm.cycle.result

    def spot(self, dx, dy, name="round box"):
        return self.tool(CENTRE_MM[0] - 10.0 + dx, CENTRE_MM[1] + 40.0 + dy, name, 24.0, 20.0)

    def test_only_the_clicked_tool_is_gone(self):
        self.assertTrue(self.pick([self.spot(0, 0)])["ok"])

    def test_a_small_nudge_or_another_name_for_it_is_fine(self):
        self.assertTrue(self.pick([self.spot(9, 6)])["ok"])
        self.arm.held = False
        self.assertTrue(self.pick([self.spot(1, 0, "stick")])["ok"])

    def test_the_neighbour_came_along(self):
        r = self.pick([])
        self.assertEqual((r["ok"], r["text"]), (False, "Caught more than one - check the gripper"))
        self.assertEqual(self.words(), ["PICK"])                              # nothing more is sent

    def test_the_clicked_tool_stayed(self):
        r = self.pick([self.tool(*CENTRE_MM), self.spot(0, 0)])
        self.assertIn("Grasp not confirmed", r["text"])

    def test_what_the_held_tool_hides_is_not_judged(self):
        from or_dashboard import cycle as CY
        m = np.zeros((480, 640), bool)
        m[380:470, 420:470] = True
        a = np.zeros((480, 640), bool)
        a[100:110, 100:200] = True
        before = [{"class": "stick", "mask": a, "clicked": True}, {"class": "tweezers", "mask": m, "clicked": False}]
        T, intr = self.cam.flange() @ self.arm.limits()[0]["T_fc"], self.arm._view(self.arm.limits()[0])[0].intr
        view = {"T": T, "intr": intr, "table_z_mm": TABLE_Z, "hides": [[430, 340], [465, 340], [465, 600], [430, 600]]}
        self.assertEqual((CY.compare(before, [], view)["gone"], CY.compare(before, [], view)["unseen"]), ([], [1]))
        self.assertEqual(CY.compare(before, [], dict(view, hides=None))["gone"], [1])

    def test_the_picture_part_it_hides_with_the_real_camera(self):
        """The fingertips are below the picture; a tool gripped across them reaches into it from the lower edge."""
        import json
        import os
        import types
        from robot.tcp_offset import flange_pose
        from or_dashboard import paths
        from or_dashboard.arm_move import load_limits
        calib = os.path.join(paths.REPO, "data", "calib")
        with open(os.path.join(calib, "capture_pose.json"), encoding="utf-8") as f:
            cap = json.load(f)
        lim = load_limits(os.path.join(calib, "hand_eye.json"), cap)
        with open(os.path.join(calib, "hand_eye.json"), encoding="utf-8") as f:
            intr = json.load(f)["intrinsics"]
        F = np.array(flange_pose([math.radians(v) for v in tray.joints_deg()]))
        F[:3, 3] *= 1000.0
        frame = types.SimpleNamespace(flange=F, tcp_offset=[0.025, 0, 0.2, 0, 0, 0])
        shape = [[-60, -5], [60, -5], [60, 5], [-60, 5]]
        hides = np.array(self.arm._hides(frame, F @ lim["T_fc"], intr, lim, {"shape": shape, "dz_mm": 2}, 89, 89))
        self.assertGreater(hides[:, 1].max(), 480)
        turned = np.array(self.arm._hides(frame, F @ lim["T_fc"], intr, lim, {"shape": shape, "dz_mm": 2}, 0, 89))
        self.assertGreater(np.ptp(hides[:, 0]) + np.ptp(turned[:, 0]), 200)     # it turns with the gripper
        print("\n  the held tool hides", hides.round().tolist(), "/ turned", turned.round().tolist())


class Opening(Base):
    def table(self, script=None):
        import types
        from or_dashboard.tests.test_tray_moves import Table
        if script:
            self.link.script = script
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
        self.dets = [types.SimpleNamespace(mask=Table.bar(self), class_name="stick", score=0.9)]

    def test_the_table_uses_pickg_and_placeatg(self):
        self.table()
        p = self.arm.plan(320, 240)
        self.assertEqual(p["command"], "PICKG#%d#%d#%d#%d#%d#%d#" % (p["x_mm"], p["y_mm"], p["dz_mm"], p["rot_deg"], p["g"], p["m"]))
        self.dets = []
        self.hold(pos=200)
        q = self.arm.plan(380, 260)
        self.assertTrue(q["allowed"], q["refused"])
        self.assertEqual(q["command"], "PLACEATG#%d#%d#%d#%d#" % (q["x_mm"], q["y_mm"], q["turn_deg"], q["g"]))
        self.assertLess(q["g"], 200)                                          # it lets go
        self.assertGreater(q["g"], 0)                                         # ... without opening fully

    def test_an_older_script_only_when_fully_open_fits(self):
        self.table(V11)
        p = self.arm.plan(320, 240)
        self.assertTrue(p["allowed"] and p["command"].startswith("PICK#"), p["command"])
        import types
        m = np.zeros((480, 640), bool)
        m[280:292, 280:360] = True                                            # a neighbour under the open finger
        self.dets.append(types.SimpleNamespace(mask=m, class_name="tweezers", score=0.9))
        p = self.arm.plan(320, 240)
        self.assertFalse(p["allowed"], (p["command"], p["g"]))
        self.assertEqual(self.arm.status()["text"], "The robot needs the new script - redeploy")

    def test_letting_go_beside_another_tool(self):
        self.hold(pos=200)
        want = int(self.click(*CENTRE_MM)["command"].split("#")[3])
        self.assertTrue(80 < abs(want) < 100, want)                           # it lies along base y: the fingers move along base x
        self.dets = [self.tool(CENTRE_MM[0] + 30.0, CENTRE_MM[1], "tweezers", 60.0, 6.0, along=90.0)]
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertGreaterEqual(p["clearance_mm"], 2.0)
        self.dets = [self.tool(CENTRE_MM[0] + 13.0, CENTRE_MM[1], "tweezers", 60.0, 6.0, along=90.0)]
        p = self.click(*CENTRE_MM)
        self.assertFalse(p["allowed"])
        self.assertEqual(self.link.sent, [])


class ShortestWay(Base):
    """Amendment 2: the round box is not turned; other tools: the way round with the least real wrist-3 travel, pick and put-down together."""

    def setUp(self):
        super().setUp()
        self.link.motion = self.answer
        self.reply = "OK PICK pos=220 rot=%s held=1 w3=-74.6,-120.0,-120.0"

    def answer(self, cmd, *a, **k):
        self.link.sent.append(cmd)
        if cmd.startswith("PICK"):
            r = self.reply % cmd.split("#")[4] if "%s" in self.reply else self.reply
            return r.startswith("OK"), r
        return (False, "ERR VIEW joint_limit") if cmd == "VIEW#3#" and getattr(self, "no_view", False) else (True, "OK " + cmd.split("#")[0].replace("PLACEATG", "PLACEAT"))

    def table(self, along=0.0, name="stick", length=80.0, width=10.0, at=(-250.0, 170.0)):
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
        self.at = at
        return self.tool(at[0], at[1], name, length, width, along)

    def test_the_round_box_is_not_turned_on_the_table_nor_in_the_tray(self):
        self.dets = [self.table(35.0, "round box", 44.0, 30.0)]
        p = self.click(*self.at)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertEqual(p["rot_deg"], 0)
        self.go_to(self.arm.tray_deg(), TCP_AT_TRAY)
        self.dets = [self.tool(*CENTRE_MM, "round box", 44.0, 30.0, 35.0)]
        p = self.click(*CENTRE_MM)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertEqual(p["rot_deg"], 89)                                     # as the fingers stand at TRAY
        self.dets = []
        self.hold("round box", rot=0, shape=[[-20, -15], [20, -15], [20, 15], [-20, 15]], width_mm=30.0, pos=150)
        p = self.click(*CENTRE_MM, turn=180)                                   # (nothing to flip either)
        self.assertEqual((p["allowed"], p["turn_deg"]), (True, 89), p["refused"])

    def test_the_round_box_turns_only_as_far_as_a_neighbour_makes_it(self):
        self.go_to(self.arm.tray_deg(), TCP_AT_TRAY)
        x, y = CENTRE_MM
        self.dets = [self.tool(x, y, "round box", 30.0, 30.0), self.tool(x + 23.0, y, "stick", 12.0, 8.0, 90.0)]
        t0 = time.time()
        p = self.click(x, y)
        print("\n  round box beside a tool: turn %s, %.2f s" % (p["rot_deg"], time.time() - t0))
        self.assertTrue(p["allowed"], p["refused"])
        self.assertNotEqual(p["rot_deg"], 89)
        self.assertLess(min(abs(p["rot_deg"] - 89), abs(p["rot_deg"] + 91)), 91)

    def test_no_other_way_round_would_turn_the_wrist_less(self):
        lim = self.arm.limits()[0]
        for along in (0, 20, 45, 70, 90, 110, 135, 160):
            self.dets = [self.table(float(along))]
            p = self.click(*self.at)
            self.assertTrue(p["allowed"], (along, p["refused"]))
            q = [math.radians(v) for v in self.arm.home_deg()]
            from or_dashboard import grasp as G
            from or_dashboard import grasp_orientation as O
            cfg, ocfg = G.settings(self.arm.grasp_path)[0], O.settings(self.arm.orient_path)[0]
            for other in (p["rot_deg"] + 180, p["rot_deg"] - 180):
                if abs(other) > 180:
                    continue
                keep, AM.ROT_PICK_MAX = AM.ROT_PICK_MAX, 180
                real = O.wrist_path
                try:                                                          # only this one allowed
                    O.wrist_path = lambda *a, _o=other, **k: real(*a, **k) if a[5] == _o else dict(ok=False, why="not asked")
                    r = self.arm._pick_way(False, q, lim, lim["table_z_mm"], (p["x_mm"], p["y_mm"]), 3, other, "stick", p["heading_deg"], ocfg, cfg)
                finally:
                    O.wrist_path, AM.ROT_PICK_MAX = real, keep
                if r["deg"] is not None and r["via"] == "tray":
                    self.assertGreaterEqual(r["travel"]["total"], p["travel"]["total"] - 0.2, (along, other))

    def test_straight_to_the_tray_without_home_then_the_table_is_checked_at_the_next_home(self):
        stick, box = self.table(), self.table(0.0, "round box", 24.0, 20.0, (-250.0, 230.0))
        for gone, text in ((False, "At home"), (True, "Check the tray - the round box is missing from the table too")):
            self.link.sent.clear()
            self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
            self.dets = [stick, box]
            p = self.click(-250.0, 170.0)
            self.assertTrue(p["allowed"], p["refused"])
            self.assertEqual(p["via"], "tray")
            self.assertEqual(self.run_cycle(p), [p["command"], "VIEW#3#"])
            self.assertTrue(self.arm.holding())
            self.assertIsNotNone(self.arm.pending)
            self.arm.held = False                                              # (put down in the tray)
            self.arm._fresh = lambda g=gone: [] if g else [box]
            r = self.arm.home()
            self.assertTrue(r["sent"])
            self.assertTrue(wait_until(lambda: not self.arm.busy(), 10))
            self.assertEqual(self.link.sent[-1], "HOME")
            self.assertEqual(self.arm.status()["text"], text)
            self.assertIsNone(self.arm.pending)

    def test_too_far_out_goes_over_home_and_says_so_before(self):
        real = TP.carry
        TP.carry = lambda *a, **k: dict(real(*a, **k), ok=False, why="unreachable (other arm side)")
        try:
            self.dets = [self.table()]
            p = self.click(*self.at)
        finally:
            TP.carry = real
        self.assertTrue(p["allowed"], p["refused"])
        self.assertIn("Too far out to go straight to the tray - goes over Home", p["cut_note"])
        self.arm._fresh = lambda: []
        self.assertEqual(self.run_cycle(p), [p["command"], "HOME", "VIEW#3#"])

    def test_an_older_script_goes_over_home_without_a_word(self):
        self.link.script = V11
        self.dets = [self.table()]
        self.cam.q = [math.radians(v) for v in CAPTURE_FULL["joints_deg"]]       # its HOME is the +285 one
        self.cam.current_sample = lambda: {"q": self.cam.q, "t": time.time()}
        p = self.click(*self.at)
        self.assertTrue(p["allowed"], p["refused"])
        self.assertNotIn("goes over Home", p.get("cut_note", ""))
        self.arm._fresh = lambda: []
        self.assertEqual(self.run_cycle(p), [p["command"], "HOME", "VIEW#3#"])

    def test_the_grip_is_checked_by_the_finger_width_before_going_to_the_tray(self):
        opened = []
        self.arm.gripper = lambda word, in_cycle=False: opened.append(word) or setattr(self.arm, "held", False) or {"done": True}
        for pos, text, after in ((228, "The stick slipped out - click a tool again", ["HOME"]), (5, "Caught more than one - press Home", [])):
            self.dets = [self.table()]
            self.reply = "OK PICK pos=%d held=1" % pos
            self.link.sent.clear()
            p = self.click(*self.at)
            self.assertEqual(self.run_cycle(p), [p["command"]] + after)
            self.assertEqual(self.arm.status()["text"], text)
            self.arm.held = False
        self.assertEqual(opened, ["RELEASE"])

    def test_a_refused_carry_stays_there_holding(self):
        self.no_view = True
        self.dets = [self.table()]
        p = self.click(*self.at)
        self.assertEqual(self.run_cycle(p), [p["command"], "VIEW#3#"])
        self.assertEqual((self.arm.status()["text"], self.arm.holding()), ("Holding - press Home", True))

    def test_the_turning_is_logged_planned_and_measured(self):
        events = []
        self.arm._event = lambda what, **k: events.append((what, k))
        self.dets = [self.table()]
        p = self.click(*self.at)
        self.run_cycle(p)
        w = [k for e, k in events if e == "wrist"][0]
        self.assertEqual((w["w3_deg"], w["measured_deg"], w["planned_deg"]), ([-74.6, -120.0, -120.0], 45.4, p["travel"]["pick"]))
        self.assertIn("total", [k for e, k in events if e == "plan"][0]["wrist_travel_deg"])

    def test_a_contact_in_the_tray_says_press_home(self):
        self.dets = [self.tool(*CENTRE_MM)]
        self.reply = "ERR PICK contact held=0 q=1,2,3,4,5,6"
        p = self.click(*CENTRE_MM)
        self.assertEqual(self.run_cycle(p), [p["command"]])
        self.assertEqual(self.arm.status()["text"], "Touched something in the tray - press Home")

    def test_a_wrist_a_whole_turn_off_needs_home_first(self):
        self.dets = [self.table()]
        q = [math.radians(v) for v in self.arm.home_deg()]
        q[5] += 2 * math.pi if q[5] < 0 else -2 * math.pi
        self.cam.q = q
        self.cam.current_sample = lambda: {"q": q, "t": time.time()}
        with self.assertRaises(ArmError):
            self.click(*self.at)
        self.assertEqual(self.arm.status()["text"], "Press Home first")
        with self.assertRaises(ArmError):
            self.arm.tray()
        self.assertEqual(self.link.sent, [])


class TravelTable(unittest.TestCase):
    def test_v12_never_turns_the_wrist_more_than_v11_and_w3_back_never_makes_it_worse(self):
        from or_dashboard.tools import wrist_travel as W
        for reverse in (False, True):
            for angle, old, off, on in W.rows(reverse)[2]:
                self.assertLess(off["total"], old["total"], (angle, reverse))
                self.assertLessEqual(on["total"], off["total"] + 0.2, (angle, reverse))
                self.assertEqual((off["note"], on["note"]), ("", ""))


class HomeWarning(Base):
    """A HOME that turns wrist 3 a whole turn is announced first; the SERVER sends nothing before the countdown is over."""

    def setUp(self):
        super().setUp()
        self.keep, AM.HOME_WARN_S = AM.HOME_WARN_S, 0.3
        self.addCleanup(setattr, AM, "HOME_WARN_S", self.keep)

    def stand(self, w3):
        q = [math.radians(v) for v in list(CAPTURE_FULL["joints_deg"][:5]) + [w3]]
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)
        self.cam.q = q
        self.cam.current_sample = lambda: {"q": q, "t": time.time()}

    def idle(self):
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 10))

    def test_the_warning_comes_first_and_home_only_after_it(self):
        home = self.arm.home_deg()[5]
        for off in (360.0, -360.0):                                           # a turn off, either way
            self.link.sent.clear()
            self.stand(home + off)
            w = self.arm.home()
            self.assertEqual((w["sent"], w["warning"]["turn_deg"], w["warning"]["seconds"]), (False, -off, 22))
            self.assertEqual(w["warning"]["text"], "Wrist 3 will make one full turn (about 22 s). Watch the cables, keep STOP ready.")
            self.assertTrue(P.clean(w["warning"]["text"]))
            with self.assertRaises(ArmError):                                  # too early
                self.arm.home(w["warning"]["token"])
            again = self.arm.home()                                            # a second click / a reloaded page: warned again, from the start
            self.assertFalse(again["sent"])
            time.sleep(0.35)
            with self.assertRaises(ArmError):
                self.arm.home(w["warning"]["token"])                            # the old one is worth nothing
            self.assertEqual(self.link.sent, [])
            w = self.arm.home()["warning"]
            time.sleep(0.35)
            self.link.hold = True
            self.assertTrue(self.arm.home(w["token"])["sent"])
            self.assertIn("full turn", self.arm.status()["text"])              # ... and while it turns
            self.link.release.set()
            self.idle()
            self.link.hold = False
            self.link.release.clear()
            self.assertEqual(self.link.sent, ["HOME"])

    def test_stop_or_cancel_in_the_countdown_sends_nothing(self):
        for stop in (self.arm.stop, self.arm.cancel):
            self.stand(self.arm.home_deg()[5] + 360.0)
            w = self.arm.home()["warning"]
            stop()
            time.sleep(0.35)
            with self.assertRaises(ArmError):
                self.arm.home(w["token"])
            self.assertNotIn("HOME", self.link.sent)

    def test_an_ordinary_home_starts_at_once(self):
        self.stand(self.arm.home_deg()[5])
        self.assertTrue(self.arm.home()["sent"])
        self.idle()
        self.go_to(self.arm.tray_deg(), TCP_AT_TRAY)
        self.assertTrue(self.arm.home()["sent"])
        self.idle()
        self.assertEqual(self.link.sent, ["HOME", "HOME"])

    def test_the_older_script_has_its_own_home(self):
        self.link.script = V11
        self.stand(CAPTURE_FULL["joints_deg"][5])
        self.assertTrue(self.arm.home()["sent"])
        self.idle()

    def test_no_job_makes_that_turn_by_surprise(self):
        self.stand(self.arm.home_deg()[5] + 360.0)
        r = self.arm.cycle._home({})
        self.assertEqual((r[0], r[1]), (False, "Press Home first"))
        self.assertEqual(self.link.sent, [])


class AgainstTheScript(unittest.TestCase):
    """tray_path.py and the real v12 script text on the fake robot give the same verdict, both ways round, W3_BACK off and on."""

    def test_the_same_verdict(self):
        import re
        from robot.tests.kin_rig import TCP_ERR, VIEW_Q3, KinRig
        with open(TP.TR.SCRIPT, encoding="utf-8") as f:
            text = f.read()
        ref = [float(re.search(r"^global REF_%s\s*=\s*(-?[\d.eE+-]+)" % k, text, re.M).group(1)) for k in ("RX", "RY", "RZ")]
        table = 1000.0 * float(re.search(r"^global TABLE_Z\s*=\s*(-?[\d.eE+-]+)", text, re.M).group(1))
        seen = {}
        for back in (False, True):
            q = list(VIEW_Q3[:5]) + [VIEW_Q3[5] - (2 * math.pi if back else 0)]
            for x, y in ((-294, -94), (-370, -180), (-370, -20), (-215, -180), (-215, -20)):
                for a in (89, -91, 0, 180, 45, -45):
                    r = KinRig(["TDIP#%d#%d#%d#" % (x, y, a)], back=back)
                    r.run()
                    said = [s for s in r.sent if s.startswith(("OK", "ERR"))][-1]
                    if "tray_wall" in said:
                        continue                                              # (the fingers' room: another check)
                    mine = TP.check(q, ref, (x, y), a, table, "move", tcp_err_mm=[1000 * v for v in TCP_ERR])
                    self.assertEqual(mine["ok"], said.startswith("OK"), (back, x, y, a, said, mine["detail"]))
                    if not mine["ok"]:
                        self.assertIn(mine["why"], said, (back, x, y, a))
                    seen[mine["why"]] = seen.get(mine["why"], 0) + 1
        print("\n  same verdict as the script:", seen)
        self.assertGreater(seen.get("", 0), 20)


del _Lab

if __name__ == "__main__":
    unittest.main()
