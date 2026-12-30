"""The robot's script and this PC's calibration must belong to the same HOME (arm_move.mixed): else every arm command is refused, from HOME and from
TRAY; STOP and the gripper still work."""
import re
import unittest
from types import SimpleNamespace
from unittest import mock

from robot import current
from or_dashboard import arm_move as AM
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_v12_integration import TABLE, WholeDay as _Day

TABLE_XY = (-330.0, 150.0)


class HomeMatch(_Day):
    def as_if(self, script_tag, base_deg):
        """The connected script says this tag ("": the old HOME), the PC's files this base angle."""
        real = self.link.state
        p = mock.patch.object(self.link, "state", lambda: dict(real(), script=re.sub(r"-homeB\d+", "", real()["script"] or "") + script_tag))
        p.start()
        self.addCleanup(p.stop)
        self.arm.capture = dict(self.arm.capture, joints_deg=[base_deg] + list(self.arm.capture["joints_deg"][1:]))

    def refused(self, xy, z):
        before = len(self.words())
        for act in (lambda: self.arm.plan(*self.pixel(xy, z)), self.arm.home, self.arm.tray, lambda: self.arm._start("HOME", "HOME", {})):
            with self.assertRaises(AM.ArmError):
                act()
            self.assertIn("don't match - deploy the right script", self.arm.status()["text"])
        self.assertEqual(len(self.words()), before, "something was sent")
        self.assertTrue(self.arm.state()["grip_ok"])
        self.assertTrue(self.arm.gripper("RELEASE")["done"])
        self.assertTrue(self.arm.stop()["sent"])

    def limits_ok(self):
        """The files of one PC always match each other: only the script is wrong here."""
        lim = self.arm.limits()[0]
        self.arm.limits = lambda: (lim, "")

    def pair(self, tag, base, tray):
        self.day([F.Tool("stick", -294.0, -100.0, 90.0) if tray else F.Tool("stick", *TABLE_XY, 40.0)])
        self.limits_ok()
        if tray:
            self.arm.tray()
            from or_dashboard.tests.test_arm_move import wait_until
            self.assertTrue(wait_until(lambda: not self.arm.busy() and self.arm.at_tray(), 20.0))
            self.wait_still()
        self.as_if(tag, base)
        self.refused((-294.0, -100.0) if tray else TABLE_XY, TABLE + (12 if tray else 4))

    def test_v12_script_with_the_new_files_from_home(self):
        self.pair("", -97.58, False)

    def test_v12_script_with_the_new_files_from_tray(self):
        self.pair("", -97.58, True)

    def test_v13_script_with_the_old_files_from_home(self):
        self.pair("-homeB9758", -72.58, False)

    def test_v13_script_with_the_old_files_from_tray(self):
        self.pair("-homeB9758", -72.58, True)

    def test_matching_pairs(self):
        for script, base, bad in (("v12-move-pick", -72.58, False), ("v15-move-homeB9758-pickfloor40", -97.58, False), ("v14-move-tray2-homeB9758", -97.58, current.VERSION != "v12"), ("v13-move-homeB9758", -72.58, True),
                                  ("v12-move-pick", -97.58, True), ("", -97.58, False)):
            a = SimpleNamespace(robot=SimpleNamespace(state=lambda s=script: {"script": s}), capture={"joints_deg": [base, 0, 0, 0, 0, 0]})
            self.assertEqual(AM.ArmMove.mixed(a), bad, (script, base))


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(HomeMatch, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
