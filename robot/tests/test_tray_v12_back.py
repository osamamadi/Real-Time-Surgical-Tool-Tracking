"""Every test of test_tray_v12 again with W3_BACK switched ON (wrist 3 of all stored poses one full turn less)."""
import unittest

from robot.tests import test_tray_v12 as V


class OneMotionBack(V.OneMotion):
    BACK = True


class ArmSideBack(V.ArmSide):
    BACK = True


class RefusalsBack(V.Refusals):
    BACK = True


class TableOpeningBack(V.TableOpening):
    BACK = True


class NoUselessTurningBack(V.NoUselessTurning):
    BACK = True


class StopsBack(V.Stops):
    BACK = True


if __name__ == "__main__":
    unittest.main()
