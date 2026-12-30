"""/collect "Tray" mode on the fake lab: the arm goes to TRAY by ArmMove, Space saves a picture with the model's suggestions, the counts, the pack."""
import json
import os
import re
import tempfile
import unittest
import zipfile

from or_dashboard.collect.tray import TrayCollector
from or_dashboard.detector import mask_polygon
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_v12_integration import ERR_MM, WholeDay as _Day

STATIC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "static")


class Tray(_Day):
    def begin(self, why=""):
        self.day([F.Tool("stick", -249.0 + ERR_MM[0], -112.0 + ERR_MM[1], 92.0), F.Tool("tweezers", -176.0 + ERR_MM[0], -120.0 + ERR_MM[1], 92.0, tips=True)])
        lab = self

        class Det:
            crop = (39, 31, 604, 387)

            def info(self):
                return {"name": "fake", "weights": None, "loaded": True, "conf": 0.35, "crop": list(self.crop)}

            def detect(self, bgr, full=False):
                assert full, "the training crop belongs to the table view"
                out = lab.cam.detections()
                for d in out:
                    d.polygon = mask_polygon(d.mask)
                return out
        self.root, self.why = tempfile.mkdtemp(), why
        self.tc = TrayCollector(self.gate, self.arm, Det, self.root, blocked=lambda: self.why, log=lambda s: None)
        return self.tc

    def go(self):
        self.assertEqual(self.tc.go(), (True, ""))
        self.assertTrue(wait_until(lambda: not self.arm.busy() and self.arm.at_tray(), 20.0))
        self.wait_still()

    def test_go_save_count_and_pack(self):
        tc = self.begin()
        self.assertFalse(tc.capture()[0], "not at the tray yet")
        self.go()
        self.assertEqual([w for w in self.words()], ["VIEW#3#"])
        for t in ("scissors", "scissors_small", "scissors_large", "round box"):
            tc.toggle(t)
        self.assertEqual(tc.capture(), (True, ""))
        self.assertEqual(tc.capture(), (True, ""))
        s = tc.snapshot()
        self.assertEqual({t["tool"]: t["n"] for t in s["tools"] if t["n"]}, {"stick": 2, "tweezers": 2})
        self.assertEqual((s["shots"], s["pose"]["at_pose"]), (2, True))
        shot = os.path.join(tc.day_dir, "scene_001_shot_1")
        self.assertEqual(sorted(os.listdir(shot)), ["color.png", "depth_mm.png", "intrinsics.json", "prelabels.json", "shot.json"])
        meta, pre = (json.load(open(os.path.join(shot, n), encoding="utf-8")) for n in ("shot.json", "prelabels.json"))
        self.assertEqual((meta["kind"], meta["tools_on_card"], meta["crop"]["rect_x0_y0_x1_y1"]), ("tray_shot", ["stick", "tweezers"], None))
        self.assertEqual(sorted(i["class"] for i in pre["instances"]), ["stick", "tweezers"])
        from labelling import make_overlap_pack as M
        out, n = M.pack(tc.day_dir, os.path.join(self.root, "p.zip"))
        self.assertEqual((n, len([x for x in zipfile.ZipFile(out).namelist() if x.endswith(".png")])), (2, 2))
        again = TrayCollector(self.gate, self.arm, None, self.root, log=lambda s: None)      # after a restart it counts on
        self.assertEqual((again.snapshot()["shots"], again.card["scene"]), (2, 3))

    def test_the_arm_moves_only_when_it_may(self):
        tc = self.begin(why="Auto is running - press Pause or STOP on the Auto page first")
        self.assertEqual(tc.go(), (False, self.why))
        self.why = ""
        self.arm.held = True
        self.assertIn("holds a tool", tc.go()[1])
        self.arm.held = False
        self.assertEqual(self.words(), [])
        self.go()
        for t in list(tc.on):
            tc.toggle(t)
        self.assertIn("Switch on", tc.capture()[1])


class Page(unittest.TestCase):
    def test_every_id_exists_and_space_is_stop_while_the_arm_moves(self):
        html, js = (open(os.path.join(STATIC, n), encoding="utf-8").read() for n in ("collect.html", "traycollect.js"))
        for i in set(re.findall(r'\$\("(\w+)"\)', js)) | set(re.findall(r'\["(tr\w+)"', js)):
            self.assertIn('id="%s"' % i, html)
        self.assertIn('if (S && S.moving) stop()', js)
        self.assertNotIn("innerHTML", js)


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(Tray, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
