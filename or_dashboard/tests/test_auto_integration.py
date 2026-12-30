"""One whole Auto run on the fake lab (the real script v12 on a fake arm, real sockets, the real ArmMove and AutoMode): six tools, one miss, one
"caught more", two tools too close to each other, and a STOP while a tool is carried. A passing fake robot is not proof."""
import json
import os
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from or_dashboard import control as C
from or_dashboard import paths
from or_dashboard import tray as TR
from or_dashboard.auto_mode import AutoMode
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests import test_v10_integration as LAB
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_v12_integration import ERR_MM, WholeDay as _Day

TOOLS = (("stick", -462.0, 150.0, 90.0), ("tweezers", -450.0, 150.0, 90.0), ("scissors", -400.0, 150.0, 270.0), ("scissors_small", -350.0, 160.0, 90.0),
         ("scissors_large", -285.0, 150.0, 90.0), ("round box", -225.0, 200.0, 0.0))          # the first two: too close to each other


class WholeRun(_Day):
    def begin(self):
        """The REAL calibration (the slots only fit that one): the camera stands where it really is, the file is off by the fingertip error."""
        with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
            doc = json.load(f)
        T = np.array(doc["T_base_cam"], float)
        T[:2, 3] += ERR_MM[:2]
        doc.pop("T_flange_cam", None)
        for name, value in (("T_CAP", T), ("INTR", doc["intrinsics"]), ("hand_eye_doc", lambda: json.loads(json.dumps(doc)))):
            p = mock.patch.object(LAB, name, value)
            p.start()
            self.addCleanup(p.stop)
        self.day([F.Tool(*t, tips=t[0] in ("tweezers", "stick", "scissors")) for t in TOOLS])
        self.auto = AutoMode(self.arm, self.cam.detections, os.path.join(paths.CALIB_DIR, "tray_slots.json"), log=lambda s: None,
                             block=lambda: C.ControlApp.mode_block(self.app, "auto"))
        self.app = SimpleNamespace(arm_move=self.arm, auto=self.auto)
        self.addCleanup(self.auto.close)

    def in_tray(self):
        edge = TR.footprint(os.path.join(self.tmp, "tray_position.json"))
        return {t.cls for t in self.cam.tools if TR.in_tray(t.xy[0] - ERR_MM[0], t.xy[1] - ERR_MM[1], edge, 0.0)}

    def run_until_quiet(self, seconds):
        self.assertTrue(wait_until(lambda: self.auto.state()["state"] in ("paused", "stopped", "done"), seconds), self.auto.state())
        self.assertEqual(self.robot.runtime_error, "")
        return self.auto.state()

    def test_six_tools_with_a_miss_a_caught_more_and_two_too_close(self):
        self.begin()
        self.robot.gripper.surprises = ["", "miss", "", "caught_more"]
        time.sleep(0.5)
        self.assertEqual(self.words(), [], "something moved before Start")
        r = self.auto.start()
        self.assertTrue(r["ok"], r)
        self.assertEqual(self.auto.state()["state"], "countdown")
        time.sleep(1.5)
        self.assertEqual(self.words(), [], "something moved during the countdown")
        self.assertIn("Auto is running", C.ControlApp.mode_block(self.app, "manual"))
        s = self.run_until_quiet(400.0)
        print("\n  first part:", s["message"]["text"], "| done", [d["class"] for d in s["done"]], "| skipped", s["skipped"])
        self.assertEqual(s["state"], "paused")
        self.assertEqual(self.in_tray(), {"scissors", "scissors_small", "scissors_large", "round box"})
        self.assertRegex(s["message"]["text"].lower(), r"(?=.*tweezers)(?=.*stick)")
        picks = [w for w in self.words() if w.startswith("PICKG")]
        self.assertGreaterEqual(len(picks), 6, "4 good picks, a miss and a caught more")
        self.cam.tools = [t if t.cls != "stick" else F.Tool("stick", -380.0, 150.0, 90.0, tips=True) for t in self.cam.tools]          # the person separates them
        self.wait_still()
        r = self.auto.start()
        self.assertTrue(r["ok"], r)
        s = self.run_until_quiet(200.0)
        self.assertEqual((s["state"], s["progress"]["done"], s["progress"]["total"]), ("done", 6, 6), s)
        self.assertIn("6 of 6", s["message"]["text"])
        self.assertEqual(self.in_tray(), {t[0] for t in TOOLS})
        for t in self.cam.tools:                                       # straight, handles at the bottom (tweezers: either end)
            if t.cls != "round box":
                off = (t.deg - 2.02 + 90.0 + 180.0) % 360.0 - 180.0
                off = (off + 90.0) % 180.0 - 90.0 if TR.either_end(t.cls) else off
                self.assertLess(abs(off), 6.0, "%s lies at %.0f deg" % (t.cls, t.deg))
        self.assertFalse(self.arm.held)
        self.assertIsNone(self.arm.forced_direction)

    def test_stop_while_carrying_ends_everything(self):
        self.begin()
        self.robot.step_s = 0.05
        self.assertTrue(self.auto.start()["ok"])
        self.assertTrue(wait_until(lambda: self.arm.moving and self.arm.moving["cmd"] == "VIEW" and self.arm.held, 60.0), self.auto.state())
        t0 = time.time()
        self.auto.stop()
        self.assertLess(time.time() - t0, 0.5)
        s = self.run_until_quiet(20.0)
        self.assertEqual(s["state"], "stopped", s)
        self.assertTrue(wait_until(lambda: not self.arm.busy(), 20.0))
        sent = len(self.words())
        time.sleep(3.0)
        self.assertEqual(len(self.words()), sent, "something moved after STOP")
        self.assertTrue(self.arm.held)
        self.assertIn("Continue by hand", C.ControlApp.mode_block(self.app, "manual"))
        self.assertTrue(self.auto.state()["can"]["handover"])
        self.assertTrue(self.auto.handover()["ok"])
        self.assertEqual(C.ControlApp.mode_block(self.app, "manual"), "")
        self.assertTrue(C.ControlApp.mode_block(self.app, "auto"))


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(WholeRun, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
