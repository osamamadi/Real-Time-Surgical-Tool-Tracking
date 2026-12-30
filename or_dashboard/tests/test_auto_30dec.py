"""The first real Auto run (30 Dec 2026, 10:45-10:53) again on the fake lab: box and tweezers are never seen in the tray, the stick and the large scissors
slip out twice, the large scissors are not seen once, the small scissors lie 12 mm from the stick. Auto must reach 6 of 6 without a click."""
import json
import math
import os
import time
import unittest

from or_dashboard import auto_mode as A
from or_dashboard import paths
from or_dashboard.auto_mode import AutoMode
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests import test_auto_integration as I

TOOLS = (("scissors_large", -330.0, 170.0, 60.0), ("round box", -360.0, 270.0, 0.0), ("tweezers", -310.0, 330.0, 20.0), ("scissors", -130.0, 330.0, 40.0),
         ("stick", -215.0, 200.0, 90.0), ("scissors_small", -199.0 + 14.0, 200.0, 90.0))


class ThatRun(I.WholeRun):
    def test_six_of_six_without_a_click(self):
        keep, I.TOOLS = I.TOOLS, TOOLS
        self.addCleanup(lambda: setattr(I, "TOOLS", keep))
        self.begin()
        grip, slips = self.robot.gripper, {"stick": 2, "scissors_large": 2}
        self.arm.grip_read = lambda: {"known": True, "position": grip.pos}
        real_set = grip.set

        def closing(line):
            held = grip.held
            real_set(line)
            if grip.held is not None and held is None and slips.get(grip.held[0].cls, 0) > 0:
                slips[grip.held[0].cls] -= 1
                grip._slip = ("lift", None)
        grip.set = closing
        real, unseen = self.cam.detections, [3]

        def seen():
            out = real()
            if self.arm.at_tray():
                return [d for d in out if d.class_name not in ("round box", "tweezers")]
            if slips["scissors_large"] == 0 and unseen[0] > 0:
                unseen[0] -= 1
                return [d for d in out if d.class_name != "scissors_large"]
            return out
        self.cam.detections = seen
        self.arm.tools = seen
        self.auto.close()
        memory, missed = os.path.join(self.tmp, "m.jsonl"), os.path.join(self.tmp, "tray_missed")
        self.auto = AutoMode(self.arm, seen, os.path.join(paths.CALIB_DIR, "tray_slots.json"), log=lambda s: None, on_event=self.arm._event, memory_path=memory, missed_dir=missed)
        self.app.auto = self.auto
        self.addCleanup(self.auto.close)
        t0 = time.time()
        self.assertTrue(self.auto.start()["ok"])
        s = self.run_until_quiet(500.0)
        self.assertEqual((s["state"], s["progress"]["done"], s["progress"]["total"]), ("done", 6, 6), s)
        self.assertEqual(self.in_tray(), {t[0] for t in TOOLS})
        self.assertEqual((s["skipped"], slips), ([], {"stick": 0, "scissors_large": 0}))
        with open(memory, encoding="utf-8") as f:
            lines = f.readlines()
        rows = [r for r in map(json.loads, lines) if "tool" in r]
        for c in ("stick", "scissors_large"):
            tries = [dict(at=r["grasp_mm"], xy=r["before"], dz=r["height_mm"], turn=r["turn_deg"]) for r in rows if r["tool"] == c]
            print("  ", c, tries)
            for i, a in enumerate(tries):                              # what was really sent, unless the tool has clearly moved since
                for b in tries[:i]:
                    self.assertFalse(math.dist(a["xy"], b["xy"]) <= A.SAME_MM and A._same_try(a, b), "the same try twice: %s" % tries)
        from or_dashboard import refused_pictures
        refused_pictures.wait()
        self.assertGreaterEqual(len([n for n in os.listdir(missed) if n.endswith(".png")]), 2)
        plans = [json.loads(line) for line in open(self.arm.log_path, encoding="utf-8")]
        small = [p for p in plans if p["event"] == "plan" and p.get("cls") == "scissors_small"]
        self.assertLessEqual(len(small), 6, "planned again and again")
        for d in [p for p in plans if p["event"] == "tool_done"]:
            print("  ", d["cls"], d["seconds"], d["steps"], d["note"])
        print("   whole run %.0f s, picks %d" % (time.time() - t0, len(rows)))


for name in [n for n in dir(I.WholeRun) if n.startswith("test_")]:
    setattr(ThatRun, name, None)

if __name__ == "__main__":
    unittest.main()
