"""scissors and scissors_large are held on the blades (blade_grip.py), the other tools as before; heights 1 then 2 mm; the memory of the old middle is ignored."""
import os
import tempfile
import unittest

import numpy as np

from or_dashboard import auto_mode as A
from or_dashboard import blade_grip as BG
from or_dashboard import grasp_height as GH
from or_dashboard.auto_memory import Memory
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_v12_integration import TABLE, WholeDay as _Day


class OnTheBlades(_Day):
    def plan(self, tool, **kw):
        self.cam.tools = [tool]
        self.wait_still()
        return self.arm.plan(*self.pixel(tool.base(F.F_length(tool.cls) * 0.6), TABLE + 4), **kw)

    def share(self, tool, p):
        """Where along the tool the fingers go: 0 = ring end, 1 = tip."""
        L = F.F_length(tool.cls)
        at = np.array([p["x_mm"], p["y_mm"]], float) + 1000.0 * np.array(F.home_of("v14")["TCP_ERR"])
        d = (tool.base(L) - tool.base(0.0)) / L
        return float((at - tool.base(0.0)) @ d) / L

    def test_every_heading(self):
        self.day([])
        for cls in BG.TOOLS:
            for deg in range(0, 360, 60):
                t = F.Tool(cls, -260.0, 250.0, deg, tips=cls == "scissors")
                p = self.plan(t)
                self.assertTrue(p["allowed"], (cls, deg, p["refused"]))
                s = self.share(t, p)
                self.assertTrue(0.53 <= s <= 0.74 and (1.0 - s) * F.F_length(cls) >= 23.0, (cls, deg, s))
                self.assertGreater(p["m"], 165, "the expected width is that of the blades")
                self.assertGreater(abs(self.share(t, self.plan(t, blade_at=0.57)) - self.share(t, self.plan(t, blade_at=0.67))), 0.05)

    def test_the_small_ones_stay_as_they_are(self):
        self.day([])
        p = self.plan(F.Tool("scissors_small", -260.0, 250.0, 60.0))
        self.assertTrue(p["allowed"])
        self.assertEqual((p.get("blade"), p["grasp_rule"]), (None, "grasp_point.select"))


class Order(unittest.TestCase):
    def ways(self, memory=(), last=None, code=""):
        m = Memory(None, lambda: 1000.0, lambda: "", lambda s: None)
        for r in memory:
            m.add(**r)
        t = A._Tool("scissors", np.array([-300.0, 200.0]))
        if last:
            t.failed = [{"way": last, "at": (-300.0, 200.0), "xy": (-300.0, 200.0), "dz": 1, "turn": 0, "moved": 0.0, "code": code}]
        holder = type("X", (), {"memory": m})()
        return A.AutoMode._ways(holder, t)

    def test_67_then_57_then_the_other_way_round(self):
        self.assertEqual(self.ways()[:4], [(0.0, False, 0), (5.0, False, 0), (-5.0, False, 0), (0.0, True, 0)])
        first = (0.0, False, 0)
        self.assertEqual(self.ways(last=first, code="slipped")[0], (5.0, False, 0))
        self.assertEqual(self.ways(last=first, code="caught_more")[0], (0.0, False, 1))
        self.assertEqual((GH.for_class("scissors"), GH.for_class("scissors_large"), GH.for_class("scissors_small"), GH.raise_for("scissors"), GH.raise_for("stick")), (1, 1, 2, 1, 2))

    def test_the_old_middle_does_not_pull_it_back(self):
        old = [dict(tool="scissors", before=[-300.0, 200.0], way=[12.0, True, 0], height_mm=1, result="ok")] * 5 + [dict(tool="scissors", before=[-300.0, 200.0], way=[0.0, False, 0], height_mm=1, result="slipped")]
        self.assertEqual(self.ways(old)[0], (0.0, False, 0))
        new = [dict(tool="scissors", before=[0.0, 0.0], way=[-5.0, False, 0], height_mm=1, result="ok", grip="blade")] * 2
        self.assertEqual(self.ways(old + new)[0], (-5.0, False, 0))


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(OnTheBlades, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
