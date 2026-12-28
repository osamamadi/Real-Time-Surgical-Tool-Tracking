"""Robot script v9 one-click PICK / PLACE (and the force guard) run on the fake robot: the real script text, a fake arm, gripper and force
sensor. The fake is not a URScript compiler; force readings, thread timing and stopl are checked on the real robot at low speed."""
import math
import os
import sys
import time
import unittest

from .urscript_fake import REPO, Later, P
from .test_motion_v9 import CAPTURE_TCP, REF, TABLE_Z, Z_ABOVE, Rig, set_const

sys.path.insert(0, os.path.join(REPO, "robot"))
sys.path.insert(0, REPO)
from robot.robot_guard import is_allowed                                  # noqa: E402

OPEN = "SET POS 0 SPE 128 FOR 60 GTO 1"
CLOSE = "SET POS 255 SPE 128 FOR 60 GTO 1"
Z_GRASP = TABLE_Z + 0.010                                                 # the default dz = 10 mm
Z_LIFTED = Z_GRASP + 0.050


def pick_rig(*commands, at=153, **kw):
    """A robot at the capture pose with a tool in the jaws' way: the fingers stop at position `at` (None = nothing there)."""
    r = Rig(list(commands), **kw)
    r.gripper.object_at = at
    return r


def pts(moves):
    return [[round(v, 5) for v in m[2][:3]] for m in moves if m[0] == "movel"]


class PutDownHeight(unittest.TestCase):
    def test_a_put_down_never_goes_lower_than_3_mm_above_the_table(self):
        for picked, placed in ((1, 3), (2, 3), (3, 3), (10, 10)):
            r = pick_rig("PICK#-300#100#%d#" % picked, "PLACEAT#-250#150#")
            r.run()
            self.assertEqual(r.says()[1], "OK PLACEAT x=-250 y=150 z=%.2f held=0" % (-14.14 + placed), picked)


class Pick(unittest.TestCase):
    def test_one_command_opens_goes_above_descends_closes_and_lifts(self):
        r = pick_rig("PICK#-300#100#10#")
        r.run()
        self.assertEqual(r.says(), ["OK PICK pos=153 z=-4.14 dz=10 held=1"])
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])                           # open first, close once
        cx, cy = CAPTURE_TCP[0], CAPTURE_TCP[1]
        self.assertEqual(pts(r.moves), [[cx, cy, round(Z_ABOVE + 0.030, 5)], [cx, cy, round(Z_ABOVE, 5)],      # down at the capture x y
                                        [-0.3, 0.1, round(Z_ABOVE, 5)],                                          # across at +100 mm
                                        [-0.3, 0.1, round(Z_GRASP + 0.030, 5)], [-0.3, 0.1, round(Z_GRASP, 5)],  # down, last 30 mm slow
                                        [-0.3, 0.1, round(Z_LIFTED, 5)]])                                        # lift 50 mm
        self.assertEqual([(m[3], m[4]) for m in r.moves], [(0.3, 0.1), (0.1, 0.02), (0.3, 0.1), (0.3, 0.1), (0.1, 0.02), (0.3, 0.1)])
        self.assertTrue(all(list(m[2][3:]) == REF for m in r.moves))             # never an Rz: the reference orientation, always
        self.assertEqual(r.zeros, 1)                                              # the force sensor was zeroed for the descent
        steps = [s for s in r.sent if s.startswith("STEP")]
        self.assertEqual([s.split(" z=")[0] for s in steps], ["STEP Gripper opening", "STEP Arm -> above target",
                                                             "STEP Arm -> descending (force guard on)", "STEP Gripper closing", "STEP Arm -> lifting"])

    def test_a_closed_gripper_with_nothing_in_it_is_a_miss_that_lifts_then_opens(self):
        r = pick_rig("PICK#-300#100#10#", at=None)
        r.run()
        self.assertEqual(r.says(), ["MISS pos=228 z=-4.14 dz=10 held=0"])
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE, OPEN])
        self.assertEqual(pts(r.moves)[-1], [-0.3, 0.1, round(Z_LIFTED, 5)])      # still lifted 50 mm before opening
        r = pick_rig("PICK#-300#100#10#", at=225)                                 # 225 is the limit: closed that far holds nothing
        r.run()
        self.assertTrue(r.says()[0].startswith("MISS pos=225"), r.says())
        r = pick_rig("PICK#-300#100#10#", at=224)
        r.run()
        self.assertTrue(r.says()[0].startswith("OK PICK pos=224"), r.says())

    def test_the_grasp_height_is_1_to_60_mm_on_the_robot_and_anything_else_is_refused_not_clamped(self):
        for dz in (1, 2, 3, 10, 25, 60):
            r = pick_rig("PICK#-300#100#%d#" % dz)
            r.run()
            self.assertEqual(r.says(), ["OK PICK pos=153 z=%.6g dz=%d held=1" % ((TABLE_Z + dz / 1000.0) * 1000, dz)], dz)
            self.assertAlmostEqual(min(m[2][2] for m in r.moves), TABLE_Z + dz / 1000.0, places=6)
        for dz in (0, 61, 100):
            r = pick_rig("PICK#-300#100#%d#" % dz)
            r.run()
            self.assertEqual(r.says(), ["ERR PICK dz_out_of_range (grasp height must be 1 to 60 mm, got %d)" % dz], dz)
            self.assertEqual((r.moves, r.gripper.sets), ([], []), dz)                 # nothing moved, nothing opened

    def test_the_script_floor_is_the_python_constant(self):
        from robot import motion_constants as MC
        import re
        text = open(os.path.join(REPO, "robot", "versions", "v9", "setup.script"), encoding="utf-8").read()
        self.assertAlmostEqual(float(re.search(r"global DZ_PICK_MIN = ([0-9.]+)", text).group(1)), MC.PICK_DZ_MIN_MM / 1000.0)
        self.assertAlmostEqual(float(re.search(r"global DZ_PICK_MAX = ([0-9.]+)", text).group(1)), MC.PICK_DZ_MAX_MM / 1000.0)
        self.assertIn("-dz1", re.search(r'global VERSION = "([^"]+)"', text).group(1))

    def test_nothing_opens_or_moves_when_a_check_fails(self):
        cases = [("PICK#-100#100#10#", "ERR PICK outside_box"), ("PICK#-300#100#10", "ERR PICK bad_arguments"),
                 ("PICK#-300#100#", "ERR PICK bad_arguments"), ("PICK#-300#100#-5#", None)]
        for cmd, want in cases:
            r = pick_rig(cmd)
            r.run()
            if want:
                self.assertTrue(r.says()[0].startswith(want), (cmd, r.says()))
                self.assertEqual((r.moves, r.gripper.sets), ([], []), cmd)
        r = pick_rig("PICK#-300#100#10#")                                          # the grasp height is not reachable: nothing happens
        r.ik_ok = lambda q, tol=None: q[2] > TABLE_Z + 0.04
        r.run()
        self.assertEqual(r.says(), ["ERR PICK grasp_unreachable"])
        self.assertEqual((r.moves, r.gripper.sets), ([], []))
        for field, value, want in (("act", 0, "ERR PICK gripper_not_activated"), ("flt", 3, "ERR PICK gripper_fault")):
            r = pick_rig("PICK#-300#100#10#")
            setattr(r.gripper, field, value)
            r.run()
            self.assertEqual((r.says()[0], r.moves, r.gripper.sets), (want, [], []))
        r = pick_rig("PICK#-300#100#10#")
        r.offset = [0.0, 0.0, 0.174]
        r.run()
        self.assertEqual((r.says(), r.moves, r.gripper.sets), (["ERR PICK active_tcp_is_not_the_calibrated_one"], [], []))
        r = pick_rig("PICK#-300#100#10#")
        r.stop_channel = False
        r.run()
        self.assertEqual((r.says(), r.moves, r.gripper.sets), (["ERR PICK no_stop_channel"], [], []))

    def test_a_pick_while_holding_is_refused_so_nothing_is_dropped(self):
        r = pick_rig("PICK#-300#100#10#", "PICK#-250#150#10#")
        r.run()
        self.assertEqual(r.says()[1], "ERR PICK already_holding (put it down or Open first)")
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])
        r = pick_rig("PICK#-300#100#10#")                                          # after a program restart the flag is 0, but the fingers
        r.gripper.pre, r.gripper.obj, r.gripper.pos = 255, 2, 153                # still hold it: refused from the driver's own values
        r.run()
        self.assertEqual((r.says(), r.gripper.sets, r.moves), (["ERR PICK already_holding (put it down or Open first)"], [], []))
        r = pick_rig("PICK#-300#100#10#", "RELEASE", "PICK#-300#100#10#")          # after Open a new pick is fine
        r.run()
        self.assertEqual([s.split(" pos=")[0] for s in r.says()], ["OK PICK", "OK RELEASE", "OK PICK"])


class ForceGuard(unittest.TestCase):
    def rig(self, force, commands=("PICK#-300#100#10#",), step_s=0.02, **kw):
        r = pick_rig(*commands, step_s=step_s, **kw)
        r.force_fn = force
        return r

    def test_contact_during_the_descent_stops_retreats_20_mm_and_never_closes(self):
        hit = TABLE_Z + 0.050                                                     # something 40 mm taller than expected
        r = self.rig(lambda robot: -20.0 if robot.tcp[2] < hit else 0.0)
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK contact held=0"), r.says())
        self.assertEqual(r.gripper.sets, [OPEN])                                  # never closed
        self.assertEqual((len(r.stopls), r.runtime_error), (1, ""))             # the motion thread is ended, then ONE stopl
        self.assertEqual([r.threads[h]._target_name for h in r.killed_threads], ["motion_thread"])   # kill mv_hd kills the motion thread
        self.assertGreater(r.tcp[2], TABLE_Z + 0.050)                              # it stands above where it touched: 20 mm up
        last = r.moves[-1]
        self.assertAlmostEqual(last[2][2] - last[1][2], 0.020, places=4)
        self.assertGreater(min(m[1][2] for m in r.moves), Z_GRASP + 0.015)         # it never got near the grasp height
        self.assertTrue(any("CONTACT Fz" in t for t in r.texts), r.texts)

    def test_a_single_spike_is_not_a_contact_and_a_constant_offset_is_zeroed_away(self):
        seen = {"n": 0}

        def spike(robot):
            seen["n"] += 1
            return 30.0 if seen["n"] == 40 else 0.0                               # one reading only
        r = self.rig(spike)
        r.run()
        self.assertTrue(r.says()[0].startswith("OK PICK"), r.says())
        r = self.rig(lambda robot: 12.0, step_s=0.01)                             # a payload error of 12 N: zeroed at the above point
        r.run()
        self.assertTrue(r.says()[0].startswith("OK PICK"), r.says())
        r = self.rig(lambda robot: 12.0, step_s=0.0)
        r.zero_works = False                                                      # the sensor does not zero: not trusted, nothing descends
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK force_sensor"), r.says())
        self.assertEqual(r.gripper.sets, [OPEN])
        self.assertGreater(r.tcp[2], TABLE_Z + 0.09)

    def test_the_guard_is_only_armed_during_the_descent(self):
        r = self.rig(lambda robot: 25.0 if robot.tcp[2] > TABLE_Z + 0.12 else 0.0)      # a big force while moving across up high: ignored
        r.run()
        self.assertTrue(r.says()[0].startswith("OK PICK"), r.says())

    def test_lower_uses_the_same_guard(self):
        r = self.rig(lambda robot: 20.0 if robot.tcp[2] < TABLE_Z + 0.04 else 0.0, commands=("MOVEABOVE#-300#100#", Later("LOWER")))
        r.run()
        self.assertEqual(r.says()[1], "ERR LOWER contact")
        self.assertGreater(r.tcp[2], TABLE_Z + 0.04)


class Stop(unittest.TestCase):
    def stop_when(self, r, condition):
        """press STOP (on the stop channel) as soon as condition(robot) is true"""
        import threading

        def watch():
            end = time.time() + 10
            while time.time() < end and not r.shutdown:
                if condition(r):
                    r.stop_in.put("STOP")
                    return
                time.sleep(0.002)
        threading.Thread(target=watch, daemon=True).start()

    def test_stop_during_the_descent_stops_and_nothing_else_happens(self):
        r = pick_rig("PICK#-300#100#10#", step_s=0.03)
        self.stop_when(r, lambda x: x.tcp[2] < TABLE_Z + 0.06 and abs(x.tcp[0] + 0.3) < 1e-6)
        r.run()
        self.assertEqual(r.stop_out, ["STOPPED"])
        self.assertTrue(r.says()[0].startswith("ERR PICK stopped held=0"), r.says())
        self.assertEqual(r.gripper.sets, [OPEN])                                  # no close, no retreat: STOP means stop
        self.assertGreater(r.tcp[2], Z_GRASP)

    def test_stop_while_the_fingers_close_stops_the_fingers(self):
        r = pick_rig("PICK#-300#100#10#", step_s=0.01)
        real_set = r.gripper.set

        def never_arrives(line):
            if "POS 255" in line:
                r.gripper.moving = 10 ** 6                                        # closing: the fingers keep "moving": STOP must end the wait
            real_set(line)
        r.gripper.set = never_arrives
        real_get = r.gripper.get

        def slow_get(name):                                                       # the fake's sleep() is instant for the main program:
            if name == "OBJ":                                                     # give STOP a moment to arrive, as 20 ms polls would
                time.sleep(0.002)
            return real_get(name)
        r.gripper.get = slow_get
        self.stop_when(r, lambda x: CLOSE in x.gripper.sets)
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK grip stopped held=0"), r.says())
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE, "SET GTO 0"])
        self.assertAlmostEqual(r.tcp[2], Z_GRASP, places=4)                        # no lift after STOP

    def test_stop_during_the_lift_keeps_the_object_held(self):
        r = pick_rig("PICK#-300#100#10#", Later("PICK#-300#100#10#"), step_s=0.02)
        self.stop_when(r, lambda x: CLOSE in x.gripper.sets and x.tcp[2] > Z_GRASP + 0.01)
        r.run()
        self.assertTrue(r.says()[0].startswith("ERR PICK stopped (lift) held=1"), r.says())
        self.assertEqual(r.says()[1], "ERR PICK already_holding (put it down or Open first)")

    def test_after_a_stop_low_down_home_can_still_get_out_upwards(self):
        r = pick_rig("PICK#-300#100#3#", Later("HOME"), step_s=0.02)
        self.stop_when(r, lambda x: x.tcp[2] < TABLE_Z + 0.015 and abs(x.tcp[0] + 0.3) < 1e-6)
        r.run()
        self.assertEqual(r.says()[-1], "OK HOME")
        r = pick_rig("MOVEABOVE#-250#150#", start_tcp=[-0.3, 0.1, TABLE_Z + 0.005, *REF])   # below the normal floor: only up is allowed
        r.run()
        self.assertEqual(r.says(), ["OK MOVEABOVE x=-250 y=150 z=85.86"])
        self.assertTrue(all(m[2][2] >= TABLE_Z + 0.005 - 1e-9 for m in r.moves))


class PlaceAt(unittest.TestCase):
    def test_put_down_goes_above_the_spot_then_down_to_the_pick_height_opens_and_lifts(self):
        r = pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#")
        r.run()
        self.assertEqual(r.says()[1], "OK PLACEAT x=-250 y=150 z=-4.14 held=0")
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE, OPEN])
        after = pts(r.moves)[6:]                                                  # after the pick (6 legs)
        self.assertEqual(after[0], [-0.3, 0.1, round(Z_ABOVE, 5)])              # up from the lift height first (rise, then across)
        self.assertEqual(after[1], [-0.25, 0.15, round(Z_ABOVE, 5)])
        self.assertEqual(after[2:], [[-0.25, 0.15, round(Z_GRASP + 0.030, 5)], [-0.25, 0.15, round(Z_GRASP, 5)], [-0.25, 0.15, round(Z_LIFTED, 5)]])
        self.assertEqual([(m[3], m[4]) for m in r.moves[8:10]], [(0.3, 0.1), (0.1, 0.02)])
        self.assertEqual(r.zeros, 2)                                              # guarded like the pick

    def test_put_down_needs_something_held_and_a_good_target(self):
        r = pick_rig("PLACEAT#-300#100#")
        r.run()
        self.assertEqual((r.says(), r.moves, r.gripper.sets), (["ERR PLACEAT nothing_held (PICK first) held=0"], [], []))
        r = pick_rig("PICK#-300#100#10#", "PLACEAT#-100#100#", "PLACEAT#-300#100")
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT outside_box held=1")
        self.assertTrue(r.says()[2].startswith("ERR PLACEAT bad_arguments"), r.says())
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])                            # nothing opened: the object stays held
        r = pick_rig("PICK#-300#100#10#", "PLACEAT#-250#150#")
        r.ik_ok = lambda q, tol=None: not (q[1] > 0.14 and q[2] < TABLE_Z + 0.02)   # the put-down height there is out of reach
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT place_unreachable held=1")
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])

    def test_contact_while_putting_down_keeps_holding(self):
        r = pick_rig("PICK#-300#100#10#", Later("PLACEAT#-250#150#"), step_s=0.02)
        r.force_fn = lambda robot: 20.0 if robot.tcp[1] > 0.14 and robot.tcp[2] < TABLE_Z + 0.05 else 0.0
        r.run()
        self.assertEqual(r.says()[1], "ERR PLACEAT contact held=1")
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE])
        self.assertGreater(r.tcp[2], TABLE_Z + 0.05)

    def test_home_while_holding_goes_home_and_keeps_the_object(self):
        r = pick_rig("PICK#-300#100#10#", "HOME", "PLACEAT#-250#150#")
        r.run()
        self.assertEqual(r.says()[1], "OK HOME")
        self.assertEqual(r.says()[2], "OK PLACEAT x=-250 y=150 z=-4.14 held=0")     # from home, straight to a new place
        self.assertEqual(r.gripper.sets, [OPEN, CLOSE, OPEN])


class Speeds(unittest.TestCase):
    def test_home_joint_move_is_0_3_rad_per_s_and_capped(self):
        r = Rig(["HOME"])
        r.run()
        self.assertEqual((r.moves[-1][3], r.moves[-1][4]), (0.3, 0.3))
        r = Rig(["HOME"], edit=set_const("JV_HOME", "global JV_HOME   = 0.3 ", "global JV_HOME   = 1.5 "))
        r.run()
        self.assertEqual(r.moves[-1][4], 0.3)

    def test_the_guard_accepts_pick_and_place_only_with_allow_motion(self):
        for cmd in ("PICK#-300#100#10#", "PICK#-300#100#3#", "PLACEAT#-300#100#"):
            self.assertTrue(is_allowed(cmd, allow_motion=True), cmd)
            self.assertFalse(is_allowed(cmd), cmd)
        for cmd in ("PICK#-300#100#", "PICK#-300#100#10", "PICK#-300#100#-3#", "PICK#1#2#3#4#5#6#7#", "PICK#1#2#3#1000#", "PICK#1#2#3#--4#", "PICK#1#2#3#4", "PICK", "PLACE", "PLACE#1#", "PLACEAT", "PLACEAT#1#",
                    "PLACEAT#1#2#3#4#5#", "PLACEAT#1#2#3", "PLACEAT#1#2#1000#", "pick#1#2#3#",
                    "PICK#-300#100#10#REF", "PICK#-300#100#1000#"):
            self.assertFalse(is_allowed(cmd, allow_motion=True), cmd)
        for cmd in ("PICK#-300#100#10#90#", "PICK#-300#100#10#-45#", "PICK#-300#100#10#0#", "PLACEAT#-300#100#90#", "PLACEAT#-300#100#-45#"):   # the optional turn: whole degrees, 3 digits at most
            self.assertTrue(is_allowed(cmd, allow_motion=True), cmd)
            self.assertFalse(is_allowed(cmd), cmd)
            self.assertFalse(is_allowed(cmd, allow_arm=True), cmd)


if __name__ == "__main__":
    unittest.main()
