"""Page and robot script v12 TOGETHER, no hardware: (1) the page's own path checks against the real script text on a fake arm with the UR3e's nominal
joints, refusals included; (2) clicks through the real RobotLink, STOP channel, RTDE client and ArmMove into that script, W3_BACK on as shipped.
A passing fake robot is not proof (docs/V12_CONTRACT.md)."""
import json
import math
import os
import re
import tempfile
import time
import unittest
from unittest import mock

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import grasp_orientation as O
from or_dashboard import paths
from or_dashboard import tray as TR
from or_dashboard import tray_path as TP
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests import test_v10_integration as LAB
from or_dashboard.tests.test_v10_integration import Lab as _Lab
from robot import current
from robot.tests import kin_rig as KR
from robot.tests.kin_rig import TCP_ERR, VIEW_Q3, KinRig
from robot.tests.test_motion_v9 import CAP_Q

REF, TABLE = [2.1774, 2.2573, -0.0857], -14.14
ERR_MM = [1000.0 * v for v in TCP_ERR]
NEW = current.VERSION != "v12"
if NEW:                                                        # the newest script: its HOME, REF and fingertip error, and the calibration files made for it
    TCP_ERR = F.home_of(current.VERSION)["TCP_ERR"]
    ERR_MM = [1000.0 * v for v in TCP_ERR]
    CAP_Q, REF = F.home_of(current.VERSION)["CAP_Q"], F.home_of(current.VERSION)["REF"]
TRAY = {"corners_mm": [[-130.5, -230.2], [-452.3, -241.5], [-451.3, 30.6], [-137.8, 30.9]], "angle_deg": 2.02}


def wound(q, back):
    return list(q[:5]) + [q[5] - (2 * math.pi if back else 0.0)]


def said(r):
    return [s for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


class SameVerdict(unittest.TestCase):
    """... for the script this PC works with (robot/current.py)."""

    def setUp(self):
        for name, value in (("TCP_ERR", TCP_ERR), ("CAP_Q", CAP_Q)):
            p = mock.patch.object(KR, name, value)
            p.start()
            self.addCleanup(p.stop)

    def test_tray_picks_with_refusals(self):
        seen = {}
        for back in (False, True):
            for x, y in ((-294, -94), (-390, -160), (-390, -30), (-200, -160), (-200, -30)):
                for a, dz in ((89, 2), (-91, 2), (0, 2), (180, 2), (30, 2), (-30, 2), (150, 2), (89, 15), (89, 20), (-91, 25)):
                    r = KinRig(["PICK#%d#%d#%d#%d#170#0#" % (x, y, dz, a)], back=back, version=current.VERSION)
                    r.run()
                    s = said(r)[-1]
                    if "tray_wall" in s:
                        continue
                    mine = TP.check(wound(VIEW_Q3, back), REF, (x, y), a, TABLE, "pick", dz, 0, tcp_err_mm=ERR_MM)
                    self.assertEqual(mine["ok"], s.startswith("OK"), (back, x, y, a, dz, s, mine["detail"]))
                    if not mine["ok"]:
                        self.assertIn(mine["why"], s)
                        self.assertEqual((r.moves, r.gripper.sets), ([], []), "refused only after something moved")
                    seen[mine["why"] or "ok"] = seen.get(mine["why"] or "ok", 0) + 1
        print("\n  tray picks, same verdict:", seen)
        self.assertGreater(seen["ok"], 30)
        self.assertGreater(sum(v for k, v in seen.items() if k != "ok"), 15)

    def test_the_carry_from_the_table_with_refusals(self):
        seen, same = {}, 0
        for back in (False, True):
            for x, y in ((-330, 125), (-450, 150), (-400, 250), (-120, 300), (-70, 200), (-200, 400)) if NEW else ((-330, 125), (-480, 100), (-450, 230), (-250, 200), (-220, 100)):
                for a, dz in ((0, 2), (60, 2), (120, 2), (180, 2), (-60, 2), (-120, 2), (-170, 2), (0, 30)):
                    r = KinRig(["PICKG#%d#%d#%d#%d#150#0#" % (x, y, dz, a), "VIEW#3#"], q=CAP_Q, back=back, version=current.VERSION)
                    stood = []
                    keep = r.movej
                    r.movej = lambda q, keep=keep, r=r, **k: (stood.append(list(r.q)), keep(q, **k))          # where the carry started
                    r.run()
                    s = said(r)
                    if not s[0].startswith("OK PICK"):
                        continue
                    above = stood[0] if stood else list(r.q)
                    mine = TP.carry(above, wound(VIEW_Q3, back), dz, TABLE)
                    self.assertEqual(mine["ok"], s[1].startswith("OK VIEW 3"), (back, x, y, a, dz, s[1], mine))
                    if not mine["ok"]:
                        self.assertIn(mine["why"], s[1])
                    p = O.wrist_path(wound(CAP_Q, back), REF, (x, y), TABLE, dz, a, 349.5, back=True, tcp_err_mm=ERR_MM)
                    z = float(re.search(r"above target z=(-?[\d.]+)", " ".join(r.sent)).group(1)) - TABLE
                    if p["ok"] and abs(z - p["height_mm"]) < 1.0:  # the joints the page expects above the tool are the ones the script gets there
                        same += 1                                  # (at the edge of reach the two may choose heights 5 mm apart)
                        self.assertLess(max(abs(math.degrees(u - v)) for u, v in zip(p["q_above"], above)), 0.5, (back, x, y, a))
                    seen[mine["why"] or "ok"] = seen.get(mine["why"] or "ok", 0) + 1
        print("\n  carries, same verdict:", seen, "same joints:", same)
        self.assertGreater(same, 0.9 * sum(seen.values()))
        self.assertGreater(seen["ok"], 20)
        self.assertGreater(sum(v for k, v in seen.items() if k != "ok"), 5)


class WholeDay(_Lab):
    def day(self, tools, **kw):
        tray = TRAY
        if NEW:
            F.stand_at(self, current.VERSION)
            with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
                doc = json.load(f)
            with open(os.path.join(paths.CALIB_DIR, "tray_position.json"), encoding="utf-8") as f:
                tray = json.load(f)
            T = np.array(doc["T_base_cam"], float)
            T[:2, 3] += ERR_MM[:2]                                  # the camera stands where it really is; the file is off by the fingertip error
            doc.pop("T_flange_cam", None)
            for name, value in (("T_CAP", T), ("INTR", doc["intrinsics"]), ("hand_eye_doc", lambda: json.loads(json.dumps(doc))), ("CAPTURE_FULL", doc["capture_pose"])):
                p = mock.patch.object(LAB, name, value)
                p.start()
                self.addCleanup(p.stop)
        return self.lab(tools, rotate_pc=True, rotate_robot=True, tcp_err_m=TCP_ERR, jaw_axis="x", fixed=True, world=True, version=current.VERSION, back=True, tray=tray,
                        destinations={}, **kw)

    def words(self):
        return [s[3:].strip("<>") for s in self.robot.log if s.startswith("-> ") and "PING" not in s]

    def click(self, xy, z=TABLE, turn=0):
        self.wait_still()
        p = self.arm.plan(*self.pixel(xy, z), turn=turn)
        self.assertTrue(p["allowed"], (p["refused"], p["command"]))
        return p

    def go(self, p):
        time.sleep(self.arm.countdown_s + 0.02)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.assertEqual(self.robot.runtime_error, "")

    def test_table_to_tray_to_tray_with_no_home_in_between(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0), F.Tool("tweezers", -250.0, 200.0, 100.0)])
        self.arm.forced_direction = AM.TO_TRAY                                   # (as Auto: by hand it goes HOME after the put-down, test_slips_lab.py)
        stick = self.cam.tools[0]
        self.go(self.click(stick.base(75.0), TABLE + 4))
        self.assertTrue(self.arm.cycle.result["ok"], (self.arm.cycle.result, self.robot.sent[-4:]))
        self.assertTrue(self.arm.at_tray() and self.arm.held)
        w = self.words()
        self.assertRegex(w[0], r"^PICKG#")
        self.assertEqual(w[1:], ["VIEW#3#"])
        spot = (-294.0, -100.0)
        self.go(self.click(spot, TABLE + 8))
        self.assertFalse(self.arm.held)
        self.assertTrue(self.arm.at_tray())
        put = [t for t in self.cam.tools if t.cls == "stick"][0]
        near = min(np.linalg.norm(put.base(s) - np.array(spot)) for s in np.arange(0.0, 150.0, 1.0))
        self.assertLess(near, 8.0, "it lies %.1f mm beside the clicked spot" % near)
        self.assertLess(min(abs((put.deg - 2.02 - 90.0) % 180.0), 180 - abs((put.deg - 2.02 - 90.0) % 180.0)), 4.0, "not straight: %.1f" % put.deg)
        self.go(self.click(put.base(75.0), TABLE + 12))                          # and out of the tray again
        self.assertTrue(self.arm.held and self.arm.at_tray(), self.arm.cycle.result)
        w = self.words()
        self.assertRegex(" ".join(w[2:]), r"^PLACEAT#\S+ PICK#\S+$")
        self.assertNotIn("HOME", w)
        self.assertEqual(self.status()[:13], "Holding stick")

    def test_stop_during_a_tray_joint_move_then_home(self):
        self.day([F.Tool("stick", -330.0, 125.0, 40.0)], step_s=0.05)
        self.arm.tray()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        p = self.click((-294.0, -100.0), TABLE + 8)
        time.sleep(self.arm.countdown_s + 0.02)
        n = len(self.robot.moves)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: len(self.robot.moves) > n, 10.0))
        time.sleep(0.12)
        self.assertTrue(self.arm.stop()["sent"])
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 20.0))
        self.assertEqual(self.robot.runtime_error, "")
        self.assertGreater(self.robot.tcp[2] * 1000.0, 80.0)
        self.assertEqual([m[0] for m in self.robot.moves[n:]], ["movej"], "something moved after STOP")
        self.arm.home()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.assertAlmostEqual(math.degrees(self.robot.joints()[5]), -74.58, delta=0.05)

    def test_home_from_where_the_wrist_was_stopped_on_28_december(self):
        self.day([])
        self.robot.q[5] = math.radians(-3.59)
        self.robot.tcp = self.robot.get_forward_kin(self.robot.q)
        self.robot._q_for = list(self.robot.tcp)
        self.assertTrue(wait_until(lambda: abs((self.arm.joints_now() or [0] * 6)[5] + 3.59) < 0.05, 5.0))
        r = self.arm.home()
        self.assertNotIn("warning", r)                                          # 71 deg, no full turn
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.assertAlmostEqual(math.degrees(self.robot.joints()[5]), -74.58, delta=0.05)


class TrayToTable(_Lab):
    """The page's default since 29 Dec 2026: click a tool in the tray, click where it goes on the table; everything else happens by itself."""
    day, words, click, go = WholeDay.day, WholeDay.words, WholeDay.click, WholeDay.go

    def start(self, tools, **kw):
        self.day(tools, **kw)
        self.arm.direction = AM.TO_TABLE
        self.assertEqual(self.status(), "Press Tray to start, or click a tool on the table")
        self.assertEqual(self.robot.moves, [], "the arm moved by itself")
        self.arm.tray()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.wait_still()

    def sent(self):
        return [w.split("#")[0] for w in self.words()]

    def pick(self, tool, along=None):
        L = F.F_length(tool.cls)
        self.go(self.click(tool.base(L / 2.0 if along is None else along), TABLE + 4))

    def test_three_tools_one_after_the_other_with_a_miss(self):
        tools = [F.Tool("stick", -380.0, -95.0, 92.0), F.Tool("tweezers", -290.0, -95.0, 88.0), F.Tool("scissors", -210.0, -95.0, 100.0)]
        self.start(tools)
        self.assertEqual(self.status(), "Click a tool in the tray")
        with self.assertRaises(AM.ArmError):                                        # an empty spot: no test descent in this direction
            self.arm.plan(*self.pixel((-335.0, -95.0)))
        p = self.click(tools[0].base(75.0), TABLE + 4)                              # one miss first: the tool is gone when the fingers get there
        self.cam.tools = tools[1:]
        self.go(p)
        self.assertEqual(self.status(), "Missed - click a tool again")
        self.assertTrue(self.arm.at_tray() and not self.arm.held)
        self.assertEqual(self.sent(), ["VIEW", "PICK"])
        self.cam.tools = list(tools)
        for tool, spot in zip(tools, ((-370.0, 240.0), (-300.0, 240.0), (-230.0, 240.0)) if NEW else ((-300.0, 85.0), (-300.0, 150.0), (-300.0, 215.0))):
            n = len(self.sent())
            self.pick(tool)
            self.assertTrue(self.arm.held, (self.arm.cycle.result, self.robot.sent[-3:]))
            self.assertEqual(self.sent()[n:], ["PICK", "HOME"])
            self.wait_still()
            self.assertEqual(self.status(), "Holding %s - click where to put it" % tool.cls)
            self.go(self.click(spot))
            self.assertTrue(self.arm.cycle.result["ok"], self.arm.cycle.result)
            self.assertEqual(self.sent()[n:], ["PICK", "HOME", "PLACEATG", "HOME", "VIEW"])
            self.assertTrue(wait_until(self.arm.at_tray, 1.0) and not self.arm.held)      # (the position reading may be a moment behind)
            put = [t for t in self.cam.tools if t.cls == tool.cls][0]
            self.assertLess(min(np.linalg.norm(put.base(s) - np.array(spot)) for s in np.arange(0.0, F.F_length(tool.cls), 1.0)), 8.0)
            up = 92.02 if NEW else TR.up_deg(self.arm.limits()[0]["T"], dict(self.cam.intr), TABLE)      # (new HOME: along the tray's short side)
            self.assertLess(abs((put.deg - up + 90.0) % 180.0 - 90.0), 4.0, "not straight: %.1f" % put.deg)
            self.wait_still()
        self.assertTrue(wait_until(lambda: self.arm.status()["text"] == "Tray is empty - done", 5.0), self.arm.status())

    def test_stop_while_holding_ends_it_and_the_tool_can_go_back(self):
        tool = F.Tool("stick", -290.0, -95.0, 92.0)
        self.start([tool], step_s=0.05)
        p = self.click(tool.base(75.0), TABLE + 4)
        time.sleep(self.arm.countdown_s + 0.02)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.sent()[-1] == "HOME" and self.arm.moving is not None and self.arm.moving.get("started"), 60.0))
        time.sleep(0.12)
        self.assertTrue(self.arm.stop()["sent"])
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 20.0))
        self.assertEqual(self.robot.runtime_error, "")
        n = len(self.words())
        time.sleep(1.0)
        self.assertEqual(len(self.words()), n, "something went on after STOP")
        self.assertTrue(self.arm.held)
        self.assertRegex(self.status(), "^Stopped - Holding stick - press Home$")
        with self.assertRaises(AM.ArmError):
            self.arm.set_direction(AM.TO_TRAY)
        self.arm.home()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.arm.tray()                                                             # changed my mind: back into the tray
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.wait_still()
        self.assertEqual(self.status(), "Holding stick - press Home, or click in the tray to put it back")
        n = len(self.sent())
        self.go(self.click((-290.0, -95.0), TABLE + 8))
        self.assertEqual(self.sent()[n:], ["PLACEAT"])
        self.assertTrue(self.arm.at_tray() and not self.arm.held)

    def finish(self, act):
        act()
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 60.0))
        self.wait_still()

    def test_a_tool_on_the_table_can_be_moved_on_the_table_and_put_in_the_tray(self):
        other = F.Tool("tweezers", -290.0, -95.0, 88.0)
        self.day([F.Tool("stick", -300.0, 125.0, 40.0), other])
        self.arm.direction = AM.TO_TABLE
        stick = self.cam.tools[0]
        with self.assertRaises(AM.ArmError):                                        # an empty spot with empty fingers: nothing
            self.arm.plan(*self.pixel((-200.0, 220.0)))
        self.pick(stick)
        self.assertEqual(self.sent(), ["PICKG", "HOME"])
        self.wait_still()
        self.assertEqual(self.status(), "Holding stick - click where to put it, or press Tray")
        self.go(self.click((-300.0, 200.0)))                                        # moved on the table: it stays at HOME
        self.assertTrue(self.arm.cycle.result["ok"], self.arm.cycle.result)
        self.assertEqual(self.sent(), ["PICKG", "HOME", "PLACEATG", "HOME"])
        self.wait_still()
        self.assertEqual(self.status(), "Press Tray to start, or click a tool on the table")
        self.pick([t for t in self.cam.tools if t.cls == "stick"][0])               # again, and now into the tray
        self.assertTrue(self.arm.held, self.arm.cycle.result)
        self.finish(self.arm.tray)
        self.go(self.click((-360.0, -100.0), TABLE + 8))
        self.assertEqual(self.sent()[4:], ["PICKG", "HOME", "VIEW", "PLACEAT"])
        self.assertTrue(self.arm.at_tray() and not self.arm.held)
        self.wait_still()
        self.pick(other)                                                            # and one from the tray: back to TRAY afterwards
        self.wait_still()
        self.go(self.click((-300.0, 150.0)))
        self.assertEqual(self.sent()[8:], ["PICK", "HOME", "PLACEATG", "HOME", "VIEW"])

    def test_a_miss_on_the_table_ends_at_home(self):
        self.day([F.Tool("stick", -300.0, 125.0, 40.0)])
        self.arm.direction = AM.TO_TABLE
        p = self.click(self.cam.tools[0].base(75.0), TABLE + 4)
        self.cam.tools = []
        self.go(p)
        self.assertEqual(self.sent(), ["PICKG", "HOME"])
        self.assertEqual(self.status(), "Missed - click a tool again")
        self.assertFalse(self.arm.held)

    def test_not_seen_on_the_table_stops_at_home(self):
        tool = F.Tool("stick", -290.0, -95.0, 92.0)
        self.start([tool])
        self.pick(tool)
        p = self.click((-300.0, 150.0))
        self.robot.gripper.held = None                                             # lost on the way: it never appears on the table
        self.go(p)
        self.assertEqual(self.sent()[-2:], ["PLACEATG", "HOME"])
        self.assertRegex(self.status(), "not seen")

    def test_not_on_another_tool_nor_on_the_tray(self):
        tool, other = F.Tool("stick", -290.0, -95.0, 92.0), F.Tool("tweezers", -200.0, 230.0 if NEW else 150.0, 90.0)
        self.start([tool, other])
        self.pick(tool)
        self.wait_still()
        self.assertRegex(self.arm.plan(*self.pixel((-190.0, 230.0) if NEW else (-275.0, 150.0)))["refused"], "lie on the tweezers|tweezers")
        self.assertRegex(self.arm.plan(*self.pixel((-300.0, 42.0)))["refused"], "tray")


class Switch(unittest.TestCase):
    def test_it_is_remembered_and_the_default_is_tray_to_table(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "arm_direction.json")
            self.assertEqual(AM.ArmMove._load_direction(path), AM.TO_TABLE)
            for text, want in (('{"direction": "table_to_tray"}', AM.TO_TRAY), ("broken", AM.TO_TABLE), ('{"direction": "x"}', AM.TO_TABLE)):
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)
                self.assertEqual(AM.ArmMove._load_direction(path), want)


del _Lab

if __name__ == "__main__":
    unittest.main()
