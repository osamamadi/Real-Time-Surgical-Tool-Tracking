"""tools/tcp_offset_lab.py: the fit, the refusals, the numbers written into a copy of a script folder, and whole runs over HTTP on the fake lab with a KNOWN wrong tip error.
A passing fake robot is not proof."""
import json
import math
import os
import re
import shutil
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from or_dashboard import control as C
from or_dashboard import grasp_orientation as O
from or_dashboard import paths
from or_dashboard import server as SV
from or_dashboard import viewpose as V
from or_dashboard.detector import mask_polygon
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.helpers import free_port
from or_dashboard.tests.test_arm_move import T_CAP, TCP_OFFSET
from or_dashboard.tests.test_v10_integration import Lab as FakeLab
from or_dashboard.tests import test_v12_integration as I
from or_dashboard.tests.test_v12_integration import TRAY
from or_dashboard.tools import tcp_offset_lab as L
from robot.tcp_offset import matrix_to_rotvec, rotvec_to_matrix
from robot import current
from robot.tests.kin_rig import TCP_ERR

REF = [2.1774, 2.2573, -0.0857]
NEW = current.VERSION != "v12"                                  # the newest script: its HOME, REF and TCP_ERR, and a spot in the middle of its table zone
SHIFT = (70.0, 110.0) if NEW else (0.0, 0.0)
if NEW:
    REF, TCP_ERR = F.home_of(current.VERSION)["REF"], F.home_of(current.VERSION)["TCP_ERR"]
JAW = O.jaw_angle_deg(REF, "x")
N = L.rot(JAW)[:, 0]


def made_up(e, d, noise=0.0, turns=(180, 90, 270, 0) * 2, seed=1, pick_turn=0):
    rng, out = np.random.default_rng(seed), []
    for t in turns:
        m = {"box": rng.uniform(-0.5, 0.5, 2) + [-300, 150], "pick": [-300, 150], "pick_turn": pick_turn, "put": [-300, 150], "put_turn": pick_turn + t}
        out.append(dict(m, landed=L.landing(m, e, d, JAW) + rng.normal(0, noise, 2) if noise else L.landing(m, e, d, JAW)))
    return out


class Fit(unittest.TestCase):
    def test_exact(self):
        for e, along in (((3.0, -2.0), 0.0), ((0.0, 4.0), 1.5), ((-2.5, 1.0), -1.0)):
            r = L.fit(made_up(e, along * N), JAW)
            self.assertTrue(r["ok"], r)
            np.testing.assert_allclose(r["f_mm"], np.array(e) - along * N, atol=1e-6)
            self.assertAlmostEqual(r["home_offset_mm"], along, places=6)

    def test_an_offset_across_the_closing_line_only_shows_as_f(self):
        across = np.array([-N[1], N[0]])
        e, d = np.array([3.0, -2.0]), 0.8 * N + 1.7 * across
        np.testing.assert_allclose(L.fit(made_up(e, d), JAW)["f_mm"], e - d, atol=1e-6)

    def test_noise_stays_within_the_uncertainty(self):
        inside = 0
        for seed in range(60):
            r = L.fit(made_up((3.0, -2.0), (0, 0), 0.4, seed=seed), JAW)
            self.assertTrue(r["ok"], r)
            self.assertLess(math.hypot(r["f_mm"][0] - 3.0, r["f_mm"][1] + 2.0), 1.2)
            inside += all(abs(a - b) <= u for a, b, u in zip(r["f_mm"], (3.0, -2.0), r["uncertainty_mm"]))
        self.assertGreater(inside, 48)

    def test_one_bad_round_is_left_out(self):
        for bad in range(8):
            ms = made_up((3.0, -2.0), (0, 0), 0.2)
            ms[bad]["landed"] = ms[bad]["landed"] + np.array([9.0, -6.0])
            r = L.fit(ms, JAW)
            self.assertTrue(r["ok"], (bad, r))
            self.assertIn(bad, r["left_out"])
            self.assertLess(math.hypot(r["f_mm"][0] - 3.0, r["f_mm"][1] + 2.0), 0.6, (bad, r))

    def test_no_result_when_the_rounds_disagree_or_the_turns_are_too_few(self):
        r = L.fit(made_up((3.0, -2.0), (0, 0), 6.0), JAW)
        self.assertFalse(r["ok"])
        self.assertFalse(L.verdict(r)[0])
        self.assertFalse(L.fit(made_up((3.0, -2.0), (0, 0), turns=(180,) * 6), JAW)["ok"])

    def test_verdict(self):
        ok = {"ok": True, "why": "", "uncertainty_mm": [0.3, 0.3]}
        self.assertTrue(L.verdict(dict(ok, f_mm=[3.0, 0.0]))[0])
        for f, u in (([0.5, 0.5], 0.3), ([20.0, 0.0], 0.3), ([2.0, 0.0], 2.0)):
            self.assertFalse(L.verdict(dict(ok, f_mm=f, uncertainty_mm=[u, u]))[0], (f, u))


@unittest.skipIf(NEW, "works on a copy of v12: run in the old world (run_all.py does)")
class WriteTheNumbers(unittest.TestCase):
    """--write-tcp-err, only ever on a copy in a temp folder."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.v12, self.v13 = os.path.join(paths.REPO, "robot", "versions", "v12"), os.path.join(self.tmp, "v13")
        shutil.copytree(self.v12, self.v13)
        self.file = os.path.join(self.v13, "setup.script")

    def new_home(self, deg=-25.0, tilt=0.0):
        """The copy as the lead makes v13: REF and TCP_ERR turned about base z."""
        x, y = L.rot(deg) @ [0.0009, -0.025]
        ref = matrix_to_rotvec(O.rot_z(deg) @ rotvec_to_matrix([math.radians(tilt), 0, 0]) @ rotvec_to_matrix(REF))
        with open(self.file, encoding="utf-8", newline="") as f:
            text = f.read()
        for name, v in zip(("REF_RX", "REF_RY", "REF_RZ", "TCP_ERR_X", "TCP_ERR_Y"), [*ref, x, y]):
            text, n = re.subn(r"(?m)^(global %s\s*=\s*)-?[\d.]+" % name, r"\g<1>%.7f" % v, text)
            self.assertEqual(n, 1)
        with open(self.file, "w", encoding="utf-8", newline="") as f:
            f.write(text)

    def measured(self, **kw):
        path = os.path.join(self.tmp, "m.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(dict({"kind": "tcp_err_measured", "old_mm": [0.9, -25.0], "measured_mm": [3.4, -28.1], "worth_it": True, "sentence": "", "ref_rotvec": REF}, **kw), f)
        return path

    def read(self):
        out = {}
        for n in sorted(os.listdir(self.v13)):
            with open(os.path.join(self.v13, n), "rb") as f:
                out[n] = f.read()
        return out

    def only_two_lines(self, before):
        after = self.read()
        self.assertEqual(list(before), list(after))
        for name in before:
            a, b = before[name].split(b"\n"), after[name].split(b"\n")
            diff = [x[:16] for x, y in zip(a, b) if x != y]
            self.assertEqual((len(a), diff), (len(b), [b"global TCP_ERR_X", b"global TCP_ERR_Y"] if name == "setup.script" else []), name)

    def test_the_same_home(self):
        before = self.read()
        L.write_tcp_err(self.measured(), self.v13)
        self.only_two_lines(before)
        np.testing.assert_allclose(L.script_numbers(self.file), (3.4, -28.1), atol=0.006)

    def test_the_new_home_turned_by_minus_25_deg(self):
        self.new_home()
        before = self.read()
        self.assertEqual(L.main(["--write-tcp-err", self.measured(), "--into", self.v13]), 0)
        self.only_two_lines(before)
        c, s = math.cos(math.radians(25)), math.sin(math.radians(25))
        np.testing.assert_allclose(L.script_numbers(self.file), (3.4 * c - 28.1 * s, -3.4 * s - 28.1 * c), atol=0.006)

    def test_turning_the_value_there_and_back(self):
        for deg in (-25.0, 40.0, 179.0):
            ref = matrix_to_rotvec(O.rot_z(deg) @ rotvec_to_matrix(REF))
            self.assertAlmostEqual(L.turn_between(REF, ref), deg, places=4)
            np.testing.assert_allclose(L.at_ref(L.at_ref((3.0, -28.0), REF, ref), ref, REF), (3.0, -28.0), atol=1e-6)

    def test_refusals_change_nothing(self):
        before = self.read()
        for kw in (dict(worth_it=False), dict(kind="x"), dict(ref_rotvec=None), dict(measured_mm=[30.0, -25.0]), dict(measured_mm=None)):
            with self.assertRaises(ValueError, msg=str(kw)):
                L.write_tcp_err(self.measured(**kw), self.v13)
        for old in ("v12", "V12", "v9", "copy"):
            folder = os.path.join(self.tmp, "x", old)
            shutil.copytree(self.v12, folder)
            with self.assertRaisesRegex(ValueError, "frozen"):
                L.write_tcp_err(self.measured(), folder)
            shutil.rmtree(folder)
        self.assertEqual(before, self.read())
        self.new_home(tilt=5.0)
        with self.assertRaisesRegex(ValueError, "more than a turn"):
            L.write_tcp_err(self.measured(), self.v13)


class Refusals(unittest.TestCase):
    GOOD = {"arm_move": {"enabled": True, "dry_run": False, "ready": True, "fixed": True, "direction": "tray_to_table"}, "view": {"have_pose": True, "moving": False, "warning": ""}}

    def test_every_reason(self):
        self.assertEqual(L.why_not(self.GOOD), "")
        for k, v in (("enabled", False), ("dry_run", True), ("ready", False), ("fixed", False), ("direction", "table_to_tray"), ("holding", True), ("at_tray", True), ("cycle", "pick")):
            self.assertTrue(L.why_not(dict(self.GOOD, arm_move=dict(self.GOOD["arm_move"], **{k: v}))), k)
        self.assertIn("Home", L.why_not(dict(self.GOOD, view={"have_pose": True, "warning": "not at HOME - press Home to pick"})))
        self.assertIn("Auto", L.why_not(self.GOOD, {"modes": [{"key": "manual", "ok": False, "why": "Auto is running"}]}))


    def test_a_lost_reading_is_waited_out_but_not_a_real_reason(self):
        lab = L.Lab.__new__(L.Lab)
        lab.script, lab.ref, lab.poll_s = current.SETUP, REF, 0.0
        with open(lab.script, encoding="utf-8") as f:
            version = re.search(r'VERSION = "([^"]*)"', f.read()).group(1)
        good = dict(self.GOOD, arm_move=dict(self.GOOD["arm_move"], robot_script=version))
        gap, holding = dict(good, view={"have_pose": False}), dict(good, arm_move=dict(good["arm_move"], holding=True))
        for states, ok in (([gap, gap, good], True), ([holding, good], False)):
            lab.dash = SimpleNamespace(state=lambda states=states: states.pop(0), menu=lambda: None)
            if ok:
                lab.check()
            else:
                self.assertRaises(L.Stop, lab.check)


class _Loop:
    """The detector's stand-in: a new result for every still picture."""
    detector = None

    def __init__(self, arm, cam):
        self.arm, self.cam, self.seq = arm, cam, 0

    def result(self):
        dets = self.arm.fresh_tools()
        self.seq += 1
        for d in dets or []:
            d.polygon = mask_polygon(d.mask)
        return {"seq": self.seq, "t": time.time(), "detections": [d.to_json() for d in dets or []], "error": ""}

    def close(self):
        pass


class _App(C.ControlApp):
    def _other_view(self, seq):
        return self.arm_move.fresh_tools() is None


class OnTheFakeLab(FakeLab):
    """wrong_mm: the real fingertips stand this much beside where the script's (and the PC's) TCP_ERR says; the hand-eye calibration absorbed it."""

    def start(self, wrong_mm, home_mm=(0.0, 0.0), tools=None):
        for t in tools or []:
            t.xy = (t.xy[0] + SHIFT[0], t.xy[1] + SHIFT[1])
        tools = tools or [F.Tool("round box", -320.0 + SHIFT[0], 140.0 + SHIFT[1], 0.0)]
        if NEW:
            I.WholeDay.day(self, tools, step_s=0.002)
        else:
            self.lab(tools, rotate_pc=True, rotate_robot=True, tcp_err_m=TCP_ERR, jaw_axis="x", fixed=True, world=True, version="v12",
                 back=True, tray=TRAY, destinations={}, step_s=0.002)
        self.arm.direction = "tray_to_table"
        tcp = self.capture["tcp_pose"]
        T = (I.LAB.T_CAP if NEW else T_CAP).copy()
        T[:2, 3] += wrong_mm
        self.cam.T_fc = np.linalg.inv(V.flange_matrix(tcp, TCP_OFFSET)) @ T
        self.cam._cache = (None, None)                            # (a picture from before the camera was moved)
        self.robot.gripper.tip_err_m = tuple(b + (w + h) / 1000.0 for b, w, h in zip(TCP_ERR, wrong_mm, home_mm))
        app = _App(self.gate, _Loop(self.arm, self.cam), F.SceneDetector(self.cam), live=self.cam)
        app.arm_move = self.arm
        port = free_port()
        httpd = SV.serve(app, "127.0.0.1", port)
        threading.Thread(target=httpd.serve_forever, args=(0.05,), daemon=True).start()
        self.addCleanup(lambda: (httpd.shutdown(), httpd.server_close()))
        self.said, self.asked = [], []
        self.url = "http://127.0.0.1:%d" % port
        self.wait_still()
        return L.Lab(L.Dashboard(self.url), self.tmp, say=self.said.append, ask=self.asked.append, looks=3, poll_s=0.02)

    def measure(self, wrong, home=(0.0, 0.0)):
        r = self.start(wrong, home).run(rounds=1)
        self.assertEqual(len(self.asked), 1)
        self.assertTrue(r["ok"], (r, self.said))
        err = np.array(r["f_mm"]) - wrong
        print("\n  put in %s (home offset %s), measured %s, +-%s, rms %.2f, home offset %.2f" % (
            wrong, home, np.round(r["f_mm"], 2), np.round(r["uncertainty_mm"], 2), r["rms_mm"], r["home_offset_mm"]))
        self.assertLess(float(np.linalg.norm(err)), 0.5, (r, self.said))
        return r

    def test_it_finds_a_wrong_tip_error(self):
        r = self.measure((3.0, -2.0))
        self.assertTrue(L.verdict(r)[0])

    def test_another_one_with_an_offset_at_turn_0_too(self):
        r = self.measure((-1.5, 3.5), tuple(1.2 * N))
        self.assertAlmostEqual(r["home_offset_mm"], 1.2, delta=0.6)

    def test_nothing_to_find_from_the_command_line_two_rounds(self):
        self.start((0.0, 0.0))
        with mock.patch("builtins.input", self.asked.append):
            self.assertEqual(L.main(["--url", self.url, "--calib", self.tmp]), 0)
        self.assertEqual(len(self.asked), 1)
        name = [n for n in os.listdir(self.tmp) if n.startswith("tcp_err_measured_")]
        with open(os.path.join(self.tmp, name[0]), encoding="utf-8") as f:
            doc = json.load(f)
        self.assertEqual((doc["old_mm"], doc["worth_it"], len(doc["rounds"])), ([round(1000.0 * v, 2) for v in TCP_ERR], False, 8))
        self.assertLess(math.hypot(doc["measured_mm"][0] - 1000.0 * TCP_ERR[0], doc["measured_mm"][1] - 1000.0 * TCP_ERR[1]), 0.5)
        self.assertEqual(len(doc["home_joints_deg"]), 6)
        self.assertLess(max(abs(a - b) for a, b in zip(doc["ref_rotvec"], REF)), 1e-3)
        self.assertIn("-tray2", doc["script"])

    def test_a_miss_ends_the_run_and_nothing_is_tried_again(self):
        lab = self.start((0.0, 0.0))
        self.robot.gripper.surprises = ["miss"]
        with self.assertRaisesRegex(L.Stop, "Missed"):
            lab.run(rounds=1)
        time.sleep(0.5)
        self.assertEqual(len([s for s in self.robot.log if s.startswith("-> PICK")]), 1)
        self.assertEqual(lab.measured, [])

    def test_a_refused_plan_and_a_wrong_direction_send_nothing(self):
        lab = self.start((0.0, 0.0), tools=[F.Tool("round box", -320.0, 140.0, 0.0), F.Tool("stick", -320.0, 175.0, 0.0), F.Tool("stick", -320.0, 105.0, 0.0),
                                            F.Tool("stick", -283.0, 140.0, 90.0), F.Tool("stick", -357.0, 140.0, 90.0)])
        with self.assertRaisesRegex(L.Stop, "refused"):
            lab.run(rounds=1)
        self.arm.direction = "table_to_tray"
        with self.assertRaisesRegex(L.Stop, "Tray -> Table"):
            lab.run(rounds=1)
        self.assertEqual(self.robot.moves, [])

    def test_a_script_or_a_home_that_does_not_match_the_calibration(self):
        lab = self.start((0.0, 0.0))
        lab.ref = [float(v) for v in matrix_to_rotvec(O.rot_z(-25.0) @ rotvec_to_matrix(REF))]
        with self.assertRaisesRegex(L.Stop, "same HOME"):
            lab.run(rounds=1)
        lab.script = os.path.join(paths.REPO, "robot", "versions", "v11", "setup.script")
        with self.assertRaisesRegex(L.Stop, "another one"):
            lab.run(rounds=1)
        self.assertEqual(self.robot.moves, [])

    def test_ctrl_c_sends_stop(self):
        self.start((0.0, 0.0))
        old = L.Lab.run

        def interrupted(*a, **k):
            raise KeyboardInterrupt
        L.Lab.run = interrupted
        try:
            self.assertEqual(L.main(["--url", self.url, "--calib", self.tmp]), 130)
        finally:
            L.Lab.run = old
        self.assertEqual(self.arm.stops, 1)


if __name__ == "__main__":
    unittest.main()
