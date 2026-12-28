"""The tray in one motion (robot script v12): one click, one countdown, one command from TRAY and back to TRAY; Flip 180 before the click; what is
refused before anything moves; tray_path.py on a grid of the whole tray floor."""
import math
import time
import unittest

import numpy as np

from or_dashboard import plain as P
from or_dashboard import tray
from or_dashboard import tray_path as TP
from or_dashboard.arm_move import ArmError
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, TCP_AT_CAPTURE, wait_until
from or_dashboard.tests.test_tray_moves import AREA, CENTRE_MM, Lab as _Lab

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
        real = self.arm._tray_path

        def slow(*a, **k):
            self.arm.stop()
            return real(*a, **k)
        self.arm._tray_path = slow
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

    def pick(self, after, reply="OK PICK pos=150 held=1"):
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


del _Lab

if __name__ == "__main__":
    unittest.main()
