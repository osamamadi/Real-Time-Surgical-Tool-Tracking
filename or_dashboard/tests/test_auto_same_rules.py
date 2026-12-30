"""Whole Auto runs with the tray's floor as it really is, both directions, all six tools: a miss, two slips, two tools close together and a put-down that
touches something once. On the fake robot, with the script this PC works with; a passing fake robot is not proof."""
import json
import os
import time
import unittest
from types import SimpleNamespace

import numpy as np

from or_dashboard import arm_move as AM
from or_dashboard import control as C
from or_dashboard import paths
from or_dashboard import tray as TR
from or_dashboard.auto_mode import AutoMode
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_arm_move import wait_until
from or_dashboard.tests.test_same_rules import SameRules as _Same
from or_dashboard.tests.test_v12_integration import ERR_MM, TABLE

ON_TABLE = (("stick", -386.0, 235.0, 90.0), ("tweezers", -362.0, 235.0, 90.0), ("scissors", -300.0, 250.0, 270.0), ("scissors_small", -262.0, 250.0, 90.0),
            ("scissors_large", -200.0, 255.0, 90.0), ("round box", -130.0, 260.0, 0.0))
TIPS = ("tweezers", "stick", "scissors")


def in_the_tray():
    """The six tools as Auto lays them (tray_slots.json), in the fake world's frame."""
    with open(os.path.join(paths.CALIB_DIR, "tray_slots.json"), encoding="utf-8") as f:
        slots = json.load(f)["slots"]
    return [F.Tool(c, s["x_mm"] + ERR_MM[0], s["y_mm"] + ERR_MM[1], 92.0, tips=c in TIPS) for c, s in slots.items()]


class BothWays(_Same):
    def run_all(self, tools, direction, contact=3):
        self.begin(tools, True, direction)
        grip = self.robot.gripper
        self.arm.grip_read = lambda: {"known": True, "position": grip.pos}
        memory = os.path.join(self.tmp, "m.jsonl")
        self.auto = AutoMode(self.arm, self.cam.detections, os.path.join(paths.CALIB_DIR, "tray_slots.json"), log=lambda s: None, on_event=self.arm._event,
                             memory_path=memory, missed_dir=os.path.join(self.tmp, "missed"), block=lambda: C.ControlApp.mode_block(self.app, "auto"))
        self.app = SimpleNamespace(arm_move=self.arm, auto=self.auto)
        self.addCleanup(self.auto.close)
        self.assertTrue(self.auto.set_direction(direction)["ok"])
        grip.surprises = ["", "miss"]
        grip.slips = [None, ("lift", None), None, ("lift", None)]
        touched = []

        def force(robot):                                        # that put-down touches something at 25 mm, once
            puts = [w for w in self.words() if w.startswith("PLACEAT")]
            if len(puts) == contact and robot.tcp[2] < (TABLE + 25.0) / 1000.0 and grip.held is not None and len(touched) < 3:
                touched.append(puts[-1])
                return 40.0
            return 0.0
        self.robot.force_fn = force
        t0 = time.time()
        self.assertTrue(self.auto.start()["ok"])
        self.assertTrue(wait_until(lambda: self.auto.state()["state"] in ("paused", "stopped", "done"), 500.0), self.auto.state())
        s = self.auto.state()
        with open(memory, encoding="utf-8") as f:
            rows = [r for r in map(json.loads, f) if "tool" in r]
        print("\n  %s: %s, %.0f s, tries %s" % (direction, s["message"]["text"], time.time() - t0, [(r["tool"], r["result"], r["height_mm"] + r["floor_add_mm"]) for r in rows]))
        self.assertEqual(self.robot.runtime_error, "")
        self.assertFalse(self.arm.held)
        self.assertEqual(bool(touched), bool(contact))
        if contact and direction == AM.TO_TRAY and s["state"] == "paused":      # the tool that touched took other room: the six only just fit into the tray
            self.assertEqual((s["progress"]["done"], [k["class"] for k in s["skipped"]]), (5, ["round box"]), s)
            self.assertIn("No room", s["message"]["text"])
        else:
            self.assertEqual((s["state"], s["progress"]["done"]), ("done", 6), s)
        self.assertIn("miss", [r["result"] for r in rows])
        self.assertIn("slipped", [r["result"] for r in rows])
        for a, b in zip(rows, rows[1:]):                          # after a miss or a slip lower, down to 1 mm
            if a["tool"] == b["tool"] and a["result"] in ("miss", "slipped"):
                self.assertEqual(b["height_mm"] + b["floor_add_mm"], max(1, a["height_mm"] + a["floor_add_mm"] - 1), (a, b))
        for a, b in zip(rows, rows[1:]):                          # never the same command twice for a tool that did not move
            if a["tool"] == b["tool"] and a["result"] != "ok":
                self.assertFalse(a["height_mm"] == b["height_mm"] and a["turn_deg"] == b["turn_deg"] and np.hypot(*np.subtract(a["grasp_mm"], b["grasp_mm"])) < 5.0, (a, b))
        edge = TR.footprint(os.path.join(self.tmp, "tray_position.json"))
        return [TR.in_tray(t.xy[0] - ERR_MM[0], t.xy[1] - ERR_MM[1], edge, 0.0) for t in self.cam.tools]

    def test_table_to_tray(self):
        there = self.run_all([F.Tool(*t, tips=t[0] in TIPS) for t in ON_TABLE], AM.TO_TRAY, contact=0)
        self.assertEqual(there, [True] * 6)

    def test_table_to_tray_with_a_put_down_contact(self):
        there = self.run_all([F.Tool(*t, tips=t[0] in TIPS) for t in ON_TABLE], AM.TO_TRAY, contact=1)
        self.assertGreaterEqual(sum(there), 5)

    def test_tray_to_table(self):
        there = self.run_all(in_the_tray(), AM.TO_TABLE)
        self.assertEqual(there, [False] * 6)


for name in [n for n in dir(_Same) if n.startswith("test_")]:
    setattr(BothWays, name, None)
del _Same

if __name__ == "__main__":
    unittest.main()
