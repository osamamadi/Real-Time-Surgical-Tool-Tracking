"""The new HOME (robot/tools/make_home.py): the same tool gives the same grasp point in the real world from the old and the new HOME, on the table and
in the tray; the table zone; the picture mask; the script and the files belong together. Fake robot: no proof."""
import functools
import json
import math
import os
import tempfile
import unittest
from unittest import mock

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import paths
from or_dashboard import table_zone as TZ
from or_dashboard import tray as TR
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests import test_v12_integration as I
from or_dashboard.tests.test_arm_move import wait_until
from robot import current, deploy                                       # noqa: F401
from robot.tcp_offset import rotvec_to_matrix
from robot.tools import make_home as H

OLD = os.path.join(paths.CALIB_DIR, "backup_old_home")
V12 = os.path.join(paths.REPO, "robot", "versions", "v12", "setup.script")


@unittest.skipIf(current.VERSION == "v12", "needs the new script")
class SameTool(I.WholeDay):
    def world(self, plan, err_m, turn_ref):
        """Where the fingers' middle really is for that plan: the commanded point plus the fingertip error of that REF."""
        return np.array([plan["x_mm"], plan["y_mm"]], float) + 1000.0 * np.array(err_m)

    def grasps(self, tools, tray):
        out = []
        for t in tools:
            self.cam.tools = [t]
            self.wait_still()
            p = self.arm.plan(*self.pixel(t.base(F.F_length(t.cls) * 0.45), I.TABLE + (12 if tray else 4)))
            self.assertTrue(p["allowed"], (t.cls, t.xy, p["refused"]))
            out.append((self.world(p, self.err, None), (p["rot_deg"] + self.ref_deg) % 180.0))
        return out

    def old_lab(self, tools):
        """The program with the old HOME: v12, the backed-up calibration."""
        doc = json.load(open(os.path.join(OLD, "hand_eye.json"), encoding="utf-8"))
        tray = json.load(open(os.path.join(OLD, "tray_position.json"), encoding="utf-8"))
        h = F.stand_at(self, "v12")
        T = np.array(doc["T_base_cam"], float)
        T[:2, 3] += 1000.0 * np.array(h["TCP_ERR"])
        doc.pop("T_flange_cam", None)
        area = (lambda real: lambda *a: real(V12))(TR.area)
        for target, name, value in ((I.LAB, "T_CAP", T), (I.LAB, "INTR", doc["intrinsics"]), (I.LAB, "hand_eye_doc", lambda: json.loads(json.dumps(doc))),
                                    (I.LAB, "CAPTURE_FULL", doc["capture_pose"]), (TZ, "zone", lambda *a: None), (TR, "area", area)):
            p = mock.patch.object(target, name, value)
            p.start()
            self.addCleanup(p.stop)
        self.lab(tools, rotate_pc=True, rotate_robot=True, tcp_err_m=h["TCP_ERR"], jaw_axis="x", fixed=True, world=True, version="v12", back=True, tray=tray, destinations={})
        return h

    def test_from_both_homes(self):
        table = [F.Tool("scissors_small", -330.0, 150.0, a) for a in (20.0, 110.0, 200.0)] + [F.Tool("stick", -260.0, 190.0, 60.0), F.Tool("tweezers", -360.0, 120.0, 150.0, tips=True)]
        tray = [F.Tool("scissors_small", -300.0, -130.0, 270.0), F.Tool("stick", -220.0, -120.0, 85.0)]
        got = []
        for old in (True, False):
            with self.subTest(old=old):
                h = self.old_lab(table) if old else (self.day(table), F.home_of(current.VERSION))[1]
                R = rotvec_to_matrix(h["REF"])
                self.err, self.ref_deg = h["TCP_ERR"], math.degrees(math.atan2(R[1, 0], R[0, 0]))
                a = self.grasps(table, False)
                self.cam.tools = []
                self.arm.tray()
                self.assertTrue(wait_until(lambda: not self.arm.busy() and self.arm.at_tray(), 20.0))
                got.append(a + self.grasps(tray, True))
                self.doCleanups()
                self.setUp()
        across, along = [], []
        for t, (p, a), (q, b) in zip(table + tray, *got):
            d = np.array([math.cos(math.radians(t.deg)), math.sin(math.radians(t.deg))])
            along.append(abs(float((p - q) @ d)))
            across.append(abs(float((p - q) @ [-d[1], d[0]])))
            self.assertLess(across[-1], 2.0, (t.cls, p, q))              # where the fingers close: whole-mm commands, half a pixel
            self.assertLess(along[-1], 5.0, (t.cls, p, q))               # the class rules choose the place along the tool on another pixel grid
            self.assertLess(abs((a - b + 90.0) % 180.0 - 90.0), 2.5, (a, b))
        print("\n  grasp points, old against new HOME: worst %.1f mm across the tool, %.1f mm along it" % (max(across), max(along)))

    def test_outside_the_line_says_out_of_reach(self):
        self.day([F.Tool("stick", -300.0, 240.0, 90.0)])
        self.arm.direction = AM.TO_TABLE
        for xy, word in (((-240.0, 428.0), "Out of reach"), ((-300.0, 0.0), "Out of reach - press Tray")):
            u, v = self.pixel(xy)
            with self.assertRaises(AM.ArmError):
                self.arm.plan(u, v)
            self.assertTrue(self.arm.status()["text"].startswith(word), self.arm.status())

    def test_the_detector_sees_only_the_table_and_the_page_gets_one_line(self):
        self.day([])
        f = self.gate.newest()
        m = self.arm.table_mask(f)
        see = lambda xy: bool(m[tuple(int(round(k)) for k in self.pixel(xy)[::-1])])                                  # noqa: E731
        self.assertTrue(see((-250.0, 250.0)) and see((-150.0, 380.0)))
        self.assertFalse(see((-300.0, 0.0)), "the tray")
        s = self.arm.shading()
        self.assertEqual(set(s), {"available", "key", "line"})
        self.assertGreaterEqual(len(s["line"]), 1)
        self.arm.tray()
        self.assertTrue(wait_until(lambda: not self.arm.busy() and self.arm.at_tray(), 20.0))
        self.wait_still()
        self.assertIsNone(self.arm.table_mask(self.gate.newest()))
        self.assertEqual(self.arm.shading()["line"], [])


class Hidden(unittest.TestCase):
    def test_outside_is_painted_in_the_colour_of_the_table(self):
        from or_dashboard.detector import DetectionLoop, hide
        pic = np.full((480, 640, 3), 128, np.uint8)
        pic[:, :100] = 7
        see = np.ones((480, 640), bool)
        see[:, :100] = False
        self.assertTrue((hide(pic, see) == 128).all())
        self.assertIs(hide(pic, np.ones((480, 640), bool)), pic)
        got = []
        frame = type("F", (), {"seq": 1, "t": 0.0, "color": pic})()
        loop = DetectionLoop(type("Cam", (), {"wait_new": lambda s, n, timeout: frame})(), type("Det", (), {"crop": (1, 2, 3, 4), "detect": lambda s, c, full=False: got.append((c, full)) or loop._stop.set() or []})(),
                             full_frame=lambda f: True, mask_of=lambda f: see)
        loop._run()
        self.assertTrue((got[0][0] == 128).all() and got[0][1])


class Zone(unittest.TestCase):
    Z = {"r_min": 150.0, "r_max": 480.0, "x_hi": -60.0, "y_hi": 415.0, "y_lo": -81.0, "edge_y": 455.0, "metal": (14.0, 24.0, 309.0, 419.0), "metal_room": 40.0}

    def test_targets(self):
        for xy, ok in (((-250, 250), True), ((-60, 200), True), ((-59, 200), False), ((-100, 416), False), ((-100, 90), False), ((-470, 120), False), ((-450, 160), True)):
            self.assertEqual(TZ.bad_target(*xy, self.Z) == "", ok, xy)

    def test_edge_and_metal(self):
        self.assertEqual(TZ.clear_of([[(-200, 440)]], (-200, 380), 60, self.Z), ("", ""))
        self.assertEqual(TZ.clear_of([[(-200, 456)]], (-200, 380), 60, self.Z)[1], TZ.NEAR_EDGE)
        self.assertEqual(TZ.clear_of([], (-80, 350), 60, self.Z)[1], TZ.NEAR_METAL)
        self.assertEqual(TZ.clear_of([], (-90, 350), 60, self.Z), ("", ""))
        self.assertEqual(TZ.clear_of([], (-90, 350), 60, self.Z, (12.0, 0.0))[1], TZ.NEAR_METAL, "the stricter of the two")


@unittest.skipIf(current.VERSION == "v12", "needs the new script")
class RobotSide(unittest.TestCase):
    def test_the_script_itself_refuses_targets_outside_the_zone(self):
        from robot.tests import kin_rig as KR
        h = F.home_of(current.VERSION)
        for name, value in (("TCP_ERR", h["TCP_ERR"]), ("CAP_Q", h["CAP_Q"])):
            p = mock.patch.object(KR, name, value)
            p.start()
            self.addCleanup(p.stop)
        z = TZ.zone()
        for x, y in ((-250, 250), (-60, 200), (-59, 200), (-100, 416), (-90, 100), (-470, 130), (-300, -50), (-300, 40), (-200, 400)):
            r = KR.KinRig(["PICKG#%d#%d#3#0#100#0#" % (x, y)], q=h["CAP_Q"], back=True, version=current.VERSION)
            r.run()
            said = [t for t in r.sent if t.startswith(("OK", "ERR", "MISS"))][-1]
            out = bool(TZ.bad_target(x, y, z)) or TR.in_tray(x, y, TR.footprint(), 15.0)
            self.assertEqual("outside_zone" in said, out, (x, y, said))
            if out:
                self.assertEqual((r.moves, r.gripper.sets), ([], []), "something moved")


@unittest.skipIf(current.VERSION == "v12", "needs the new script")
class Files(unittest.TestCase):
    def test_script_and_files_belong_together(self):
        h = F.home_of(current.VERSION)
        read = lambda n: json.load(open(os.path.join(paths.CALIB_DIR, n), encoding="utf-8"))                         # noqa: E731
        cap, eye = read("capture_pose.json"), read("hand_eye.json")
        self.assertEqual([round(math.degrees(v), 2) for v in h["CAP_Q"][:5]], [-97.58, -92.67, 41.6, -37.26, -87.01])
        self.assertAlmostEqual(math.degrees(h["CAP_Q"][0]), cap["joints_deg"][0], places=3)
        self.assertEqual(cap["joints_deg"], eye["capture_pose"]["joints_deg"])
        self.assertTrue(np.allclose(rotvec_to_matrix(h["REF"]), rotvec_to_matrix(eye["reference_orientation"]["rotvec"]), atol=1e-4))
        old = json.load(open(os.path.join(OLD, "hand_eye.json"), encoding="utf-8"))
        self.assertEqual((old["T_flange_cam"], old["table_z_mm"]), (eye["T_flange_cam"], eye["table_z_mm"]))
        from or_dashboard import viewpose as V
        doc = dict(eye)
        doc.pop("T_flange_cam")
        self.assertTrue(np.allclose(V.flange_cam(doc), np.array(eye["T_flange_cam"]), atol=0.05), "the turned files give the same camera on the flange")

    def test_the_tool_makes_exactly_these_files_and_refuses_a_second_time(self):
        d = tempfile.mkdtemp()
        for n in os.listdir(OLD):
            with open(os.path.join(OLD, n), "rb") as f, open(os.path.join(d, n), "wb") as g:
                g.write(f.read())
        H.write_calib(d, [0.9, -25.0], reach=False, log=lambda s: None)
        for n in ("hand_eye.json", "capture_pose.json", "tray_position.json"):       # (the slots were laid out again since: the stick may lie either end up)
            made, now = (json.load(open(os.path.join(k, n))) for k in (d, paths.CALIB_DIR))
            for k in (made, now):
                k.pop("floor_above_table_mm", None)                  # (measured again on 30 Dec 2026: 4.9, not 8.1)
            self.assertEqual(made, now, n)
        with self.assertRaises(SystemExit):
            H.write_calib(d, [0.9, -25.0], reach=False)
        with open(V12, encoding="utf-8") as f, open(V12.replace("v12", "v13"), encoding="utf-8") as g, open(os.path.join(OLD, "tray_position.json"), encoding="utf-8") as t:
            self.assertEqual(H.script(f.read(), json.load(t)["corners_mm"]), g.read())


for name in [n for n in dir(I.WholeDay) if n.startswith("test_")]:
    setattr(SameTool, name, None)

if __name__ == "__main__":
    unittest.main()
