"""One-click PICK on the main page: the grasp geometry (grasp.py) and the pick / place / gripper flow (arm_move.py), all on fakes."""
import json
import math
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

from or_dashboard import arm_move as AM                          # noqa: E402
from or_dashboard import grasp as G                              # noqa: E402
from or_dashboard.detector import Detected                       # noqa: E402
from or_dashboard.robot_link import RobotLink                    # noqa: E402
from or_dashboard.tests.helpers import free_port                 # noqa: E402
from or_dashboard.tests.test_arm_move import (CAPTURE_FULL, GOOD_SCRIPT, Base, FakeLink, Http as ArmHttp, hand_eye_doc,  # noqa: E402
                                              on_table, wait_until)
from or_dashboard.tests.test_calib import INTR                   # noqa: E402

PICK_SCRIPT = GOOD_SCRIPT + "-pick-put-rot"
REF = [2.1774, 2.2573, -0.0857]
T = np.array(hand_eye_doc()["T_base_cam"])
TABLE_Z = -14.14


def bar(cx, cy, length, width, vertical=False):
    """A straight tool in a 640x480 mask: `length` x `width` pixels, long side horizontal unless vertical."""
    m = np.zeros((480, 640), bool)
    lx, ly = (width, length) if vertical else (length, width)
    m[cy - ly // 2:cy - ly // 2 + ly, cx - lx // 2:cx - lx // 2 + lx] = True
    return m


def ring(cx, cy, outer, inner):
    yy, xx = np.mgrid[0:480, 0:640]
    r = np.hypot(xx - cx, yy - cy)
    return (r <= outer) & (r >= inner)


def det(mask, name="scissors", score=0.9):
    ys, xs = mask.nonzero()
    return Detected(1, name, score, [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], [], mask)


class Geometry(unittest.TestCase):
    def setUp(self):
        self.jaw = G.jaw_direction(REF, "y")
        self.jpx, self.ppm = G.jaw_in_picture(320, 240, T, INTR, TABLE_Z, self.jaw)

    def test_the_jaw_line_comes_from_the_reference_orientation_and_the_calibration(self):
        self.assertAlmostEqual(float(np.linalg.norm(self.jaw)), 1.0)
        self.assertGreater(abs(self.jaw[0]), 0.99)                        # tool y at REF is about the base x axis
        self.assertGreater(abs(G.jaw_direction(REF, "x")[1]), 0.99)       # tool x is about the base y axis
        self.assertGreater(abs(self.jpx[1]), 0.99)                        # in this camera: the y jaw line is vertical in the picture
        self.assertAlmostEqual(self.ppm, INTR["fx"] / 494.14, delta=0.03)   # pixels per mm on the table 494 mm below the camera
        p = G.table_points(100, 400, T, INTR, TABLE_Z)[0]
        self.assertAlmostEqual(p[2], TABLE_Z, places=6)
        self.assertTrue(np.allclose(G.pixel_of(p, T, INTR), [100, 400], atol=1e-6))
        a, b = G.jaw_line_px(320, 240, T, INTR, TABLE_Z, self.jaw, 85.0)
        self.assertAlmostEqual(math.dist(a, b), 85 * self.ppm, delta=2)
        self.assertTrue(np.allclose([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], [320, 240], atol=1.0))

    def test_a_tool_across_the_jaws_is_grasped_in_its_middle(self):
        m = bar(330, 200, 160, 12)                                          # horizontal tool, vertical jaw line: across
        g = G.grasp_point(m, self.jpx, self.ppm)
        self.assertTrue(m[int(round(g["v"])), int(round(g["u"]))])
        self.assertAlmostEqual(g["u"], 329.5, delta=2.0)
        self.assertAlmostEqual(g["v"], 199.5, delta=1.0)
        self.assertAlmostEqual(g["width_mm"], 12 / self.ppm, delta=1.0)                 # the thickness of the tool ...
        self.assertLess(g["span_mm"], 12 / self.ppm + 3.0)                              # ... and hardly more room than that
        angle, ratio = G.long_axis(m, T, INTR, TABLE_Z, self.jaw)
        self.assertGreater(angle, 75)
        self.assertGreater(ratio, 5)

    def test_a_tool_along_the_jaws_is_found_out(self):
        short = bar(300, 240, 50, 12, vertical=True)                        # 41 mm long: the jaws could still close over its length
        self.assertIsNotNone(G.grasp_point(short, self.jpx, self.ppm))
        self.assertLess(G.long_axis(short, T, INTR, TABLE_Z, self.jaw)[0], 15)
        long_one = bar(300, 240, 180, 12, vertical=True)                    # 150 mm along the jaws: nowhere narrow enough
        self.assertIsNone(G.grasp_point(long_one, self.jpx, self.ppm))

    def test_the_grasp_point_is_inside_the_mask_even_when_the_centroid_is_in_a_finger_ring(self):
        m = ring(300, 220, 30, 22)
        cy, cx = [float(c.mean()) for c in m.nonzero()]
        self.assertFalse(m[int(cy), int(cx)])                               # the centroid is in the hole
        g = G.grasp_point(m, self.jpx, self.ppm)
        self.assertTrue(m[int(round(g["v"])), int(round(g["u"]))], g)
        self.assertTrue(3 <= g["width_mm"] <= 70)

    def test_too_thin_or_too_wide_is_refused(self):
        self.assertIsNone(G.grasp_point(bar(300, 240, 120, 2), self.jpx, self.ppm))              # 1.7 mm
        self.assertIsNone(G.grasp_point(bar(300, 240, 140, 120), self.jpx, self.ppm))            # 99 mm
        self.assertIsNone(G.grasp_point(np.zeros((480, 640), bool), self.jpx, self.ppm))
        self.assertIsNotNone(G.grasp_point(bar(300, 240, 140, 80), self.jpx, self.ppm))          # 66 mm: fits the 85 mm opening

    def test_a_round_box_has_no_long_axis(self):
        angle, ratio = G.long_axis(ring(300, 220, 25, 0), T, INTR, TABLE_Z, self.jaw)
        self.assertLess(ratio, G.ELONGATED)

    def test_the_tool_under_a_click_is_the_smallest_mask_there(self):
        big, small = det(bar(300, 240, 200, 60), "stick"), det(bar(300, 240, 40, 10), "tweezers")
        self.assertEqual(G.tool_at([big, small], 300, 240).class_name, "tweezers")
        self.assertEqual(G.tool_at([big, small], 220, 265).class_name, "stick")
        self.assertEqual(G.tool_at([small], 300, 248).class_name, "tweezers")                    # 3 px outside still means it
        self.assertIsNone(G.tool_at([big, small], 100, 100))

    def test_the_jaw_axis_can_be_switched_in_grasp_json(self):
        import tempfile
        path = os.path.join(tempfile.mkdtemp(), "grasp.json")
        self.assertEqual(G.settings(path), (G.DEFAULTS, ""))
        with open(path, "w") as f:
            json.dump({"jaw_axis": "x", "max_width_mm": 60}, f)
        cfg, err = G.settings(path)
        self.assertEqual((cfg["jaw_axis"], cfg["max_width_mm"], cfg["min_width_mm"], err), ("x", 60.0, 3.0, ""))
        with open(path, "w") as f:
            json.dump({"jaw_axis": "z", "opening_mm": -1}, f)
        cfg, err = G.settings(path)
        self.assertEqual(cfg, G.DEFAULTS)
        self.assertIn("jaw_axis", err)


class PickLink(FakeLink):
    def __init__(self):
        super().__init__(script=PICK_SCRIPT)
        self.grip_calls, self.grip_reply = [], None

    def motion(self, cmd, timeout=90.0, on_line=None, first_reply_timeout=None):
        if self.reply is None:
            word = cmd.split("#")[0]
            auto = {"PICK": (True, "OK PICK pos=153 z=-9.14 dz=5 held=1 hb_max=0"),
                    "PLACEAT": (True, "OK PLACEAT x=-250 y=150 z=-9.14 held=0 hb_max=0")}.get(word)
            if auto:
                self.reply = auto
                try:
                    return super().motion(cmd, timeout, on_line, first_reply_timeout)
                finally:
                    self.reply = None
        return super().motion(cmd, timeout, on_line, first_reply_timeout)

    def gripper(self, word, timeout=30.0):
        self.grip_calls.append(word)
        return self.grip_reply or (True, "%s pos=%d object=no" % (word, 3 if word == "RELEASE" else 228))


class Flow(Base):
    def setUp(self):
        super().setUp()
        self.link = PickLink()
        self.tools = [det(bar(320, 150, 120, 12))]
        self.arm = self.make_arm(countdown_s=0.1, tools=lambda: self.tools)

    def run_plan(self, p):
        time.sleep(self.arm.countdown_s + 0.05)
        self.go_and_wait(p)

    def events(self, name):
        with open(os.path.join(self.tmp, "arm.jsonl"), encoding="utf-8") as fh:
            return [e for e in (json.loads(line) for line in fh) if e["event"] == name]

    def test_a_click_on_a_tool_plans_a_pick_at_its_grasp_point_with_the_jaw_line(self):
        p = self.arm.plan(300, 150)
        self.assertEqual((p["kind"], p["class"], p["allowed"], p["dz_mm"]), ("pick", "scissors", True, 3))
        self.assertRegex(p["command"], r"^PICK#-?\d+#-?\d+#3#$")
        u, v = p["pixel"]
        self.assertTrue(self.tools[0].mask[int(round(v)), int(round(u))])         # the grasp pixel, not the click, inside the mask
        xs = np.nonzero(self.tools[0].mask)[1]                                      # scissors: on the blades (blade_grip.py), from whichever end counts as the ring end
        share = (u - xs.min()) / float(xs.max() - xs.min())
        self.assertTrue(0.54 <= max(share, 1.0 - share) <= 0.73, share)
        self.assertEqual(p["depth"]["from"], "mask")                                # the whole mask's depth, not 25 pixels
        self.assertEqual(len(p["jaw_px"]), 2)
        self.assertEqual((p["jaw_axis"], p["label"]), ("y", "Picking scissors"))
        self.assertEqual(p["warnings"], [])                                        # it lies across the jaws
        self.assertEqual(self.link.sent, [])
        want = T[:3, :3] @ np.array([(u - 320) / 600 * 450, (v - 240) / 600 * 450, 450]) + T[:3, 3]
        self.assertEqual((p["x_mm"], p["y_mm"]), (int(round(want[0])), int(round(want[1]))))

    def test_a_tool_cut_off_at_the_edge_is_picked_with_a_note(self):
        self.tools = [det(bar(60, 150, 120, 12))]                                  # runs into the left border
        p = self.arm.plan(60, 150)
        self.assertEqual((p["allowed"], p["refused"]), (True, ""))
        self.assertIn("not fully in the picture", p["cut_note"])
        self.assertIn(p["cut_note"], p["warnings"])

    def test_cut_off_scissors_without_visible_rings_fall_back_to_the_ordinary_grasp_point(self):
        with open(self.arm.grasp_path, "w", encoding="utf-8") as fh:
            json.dump({"jaw_axis_verified": True}, fh)
        self.tools = [det(bar(60, 150, 120, 12), "scissors_large")]
        p = self.arm.plan(60, 150)
        self.assertEqual((p["allowed"], p["refused"]), (True, ""))
        self.assertIn("not fully in the picture", p["cut_note"])

    def test_without_a_believable_depth_the_target_is_on_the_table_plane(self):
        for depth in (0, 200):                                                      # no depth (too close) / nonsense (240 mm above the table)
            self.cam.depth = np.full((480, 640), depth, np.uint16)
            p = self.arm.plan(300, 150)
            self.assertEqual((p["kind"], p["depth"]), ("pick", {"from": "table"}))
            want = on_table(*p["pixel"], z=TABLE_Z + AM.TOOL_TOP_MM)
            self.assertTrue(abs(p["x_mm"] - want[0]) <= 1.0 and abs(p["y_mm"] - want[1]) <= 1.0, (depth, p["x_mm"], p["y_mm"], want))

    def test_a_click_on_empty_table_is_a_move_above_when_not_holding(self):
        p = self.arm.plan(320, 300)
        self.assertEqual(p["kind"], "move")
        self.assertRegex(p["command"], r"^MOVEABOVE#-?\d+#-?\d+#$")
        self.run_plan(p)
        self.assertEqual(self.link.sent, [p["command"]])

    def test_the_grasp_height_field_is_1_to_60_mm_and_3_by_default(self):
        for ok in (1, 2, 3, 25, "60", "", None):
            self.assertIn("PICK#", self.arm.plan(300, 150, dz_mm=ok)["command"])
        self.assertTrue(self.arm.plan(300, 150, dz_mm="")["command"].endswith("#3#"))
        self.assertTrue(self.arm.plan(300, 150, dz_mm=25)["command"].endswith("#25#"))
        for bad in (-1, 0, 61, 2.5, -5, "x"):
            with self.assertRaisesRegex(AM.ArmError, "from 1 to 60"):
                self.arm.plan(300, 150, dz_mm=bad)
            self.assertEqual(self.status(), "Grasp height must be 1 to 60 mm")

    def test_no_grasp_point_and_a_tool_along_the_jaws(self):
        self.tools = [det(bar(320, 240, 130, 110), "round box")]
        p = self.arm.plan(320, 240)
        self.assertFalse(p["allowed"])
        self.assertIn("no grasp point", p["refused"])
        self.assertEqual(self.status(), "No place to grab the round box - move it")
        with self.assertRaisesRegex(AM.ArmError, "no such plan"):
            self.arm.go(p["token"])
        self.tools = [det(bar(320, 150, 50, 12, vertical=True), "tweezers")]
        p = self.arm.plan(320, 150)
        self.assertTrue(p["allowed"])                                               # a warning, not a refusal
        self.assertTrue(any("ALONG the jaw line" in w for w in p["warnings"]), p["warnings"])
        self.assertEqual(self.status(), "Picking tweezers - lies along the jaws, may miss")

    def test_pick_then_click_an_empty_spot_puts_it_down_there(self):
        self.tools = [det(bar(320, 150, 120, 12), "tweezers")]
        p = self.arm.plan(300, 150, dz_mm=12)
        self.assertEqual(self.status(), "Picking tweezers")
        self.run_plan(p)
        self.assertEqual(self.link.sent, [p["command"]])                           # one command: no MOVEABOVE, no LOWER, no HOME
        st = self.arm.state()
        self.assertTrue(st["holding"])
        self.assertEqual((st["gripper"]["pos"], st["gripper"]["closed"]), (153, True))
        self.assertEqual((st["last"]["result"], st["last"]["class"]), ("OK", "tweezers"))
        self.assertEqual(self.status(), "Holding tweezers - click an empty spot to put it down")
        self.arm.msg = None
        self.assertEqual(self.status(), "Holding tweezers")
        ev = self.events("pick")[-1]
        self.assertEqual((ev["cls"], ev["dz_mm"], ev["pos"], ev["result"]), ("tweezers", 12, 153, "OK"))
        self.assertEqual((ev["x_mm"], ev["y_mm"]), (p["x_mm"], p["y_mm"]))
        with self.assertRaisesRegex(AM.ArmError, "while holding"):
            self.arm.plan(300, 150)                                                  # no second pick while holding
        self.assertEqual(self.status(), "Hand is full")
        self.assertIsNone(self.arm.state()["plan"])
        self.arm.home()                                                              # HOME keeps the object
        self.assertTrue(wait_until(lambda: self.arm.moving is None))
        self.assertTrue(self.arm.state()["holding"])
        q = self.arm.plan(320, 300)                                                  # empty table while holding: put it there
        self.assertEqual((q["kind"], q["command"], q["label"]), ("place", "PLACEAT#%d#%d#" % (q["x_mm"], q["y_mm"]), "Placing tweezers"))
        self.run_plan(q)
        self.assertEqual(self.link.sent[1:], ["HOME", q["command"]])
        self.assertFalse(self.arm.state()["holding"])
        self.assertEqual(self.status(), "Placed")
        self.assertEqual(self.arm.plan(320, 300)["kind"], "move")                    # empty-handed again

    def test_a_miss_is_not_an_error_and_holds_nothing(self):
        self.link.reply = (False, "MISS pos=228 z=-9.14 dz=5 held=0 hb_max=0")
        self.run_plan(self.arm.plan(300, 150))
        st = self.arm.state()
        self.assertEqual((st["last"]["result"], st["last"]["miss"], st["last"]["ok"]), ("MISS", True, False))
        self.assertFalse(st["holding"])
        self.assertEqual(st["gripper"]["pos"], 228)
        self.assertEqual(self.stop.sent, [])                                         # not an emergency
        self.assertEqual(self.events("pick")[-1]["result"], "MISS")
        self.assertEqual(self.status(), "Missed - nothing in the gripper")

    def test_an_error_reply_reports_what_the_robot_holds(self):
        self.link.reply = (False, "ERR PICK stopped (lift) held=1 hb_max=1")
        self.run_plan(self.arm.plan(300, 150))
        self.assertTrue(self.arm.state()["holding"])                               # the robot's word
        self.assertEqual(self.arm.state()["last"]["result"], "ERR")
        self.assertEqual(self.status(), "Stopped")

    def test_pick_and_put_down_need_the_new_script_but_moving_above_does_not(self):
        self.link.script = GOOD_SCRIPT
        with self.assertRaisesRegex(AM.ArmError, "PICK needs the new v9"):
            self.arm.plan(300, 150)
        p = self.arm.plan(320, 300)
        self.run_plan(p)
        self.assertEqual(self.link.sent, [p["command"]])
        self.link.script, self.arm.held = GOOD_SCRIPT + "-pick", True              # an older v9 on the robot: it has no PLACEAT
        with self.assertRaisesRegex(AM.ArmError, "putting down needs"):
            self.arm.plan(320, 300)
        self.assertEqual(self.status(), "The robot needs the new script - redeploy")

    def test_dry_run_rehearses_pick_and_put_down_and_sends_nothing(self):
        self.arm = self.make_arm(countdown_s=0.1, tools=lambda: self.tools, dry_run=True)
        self.run_plan(self.arm.plan(300, 150))
        self.assertTrue(self.arm.state()["holding"])
        q = self.arm.plan(320, 300)
        self.assertEqual(q["kind"], "place")
        self.run_plan(q)
        self.assertFalse(self.arm.state()["holding"])
        self.arm.gripper("GRIP")
        self.assertTrue(self.arm.state()["gripper"]["closed"])
        self.arm.gripper("RELEASE")
        self.assertFalse(self.arm.state()["gripper"]["closed"])
        self.assertEqual((self.link.sent, self.link.grip_calls), ([], []))

    def test_open_and_close_use_the_v7_commands_and_show_the_state(self):
        self.assertIsNone(self.arm.state()["gripper"]["closed"])                    # unknown until something is read
        r = self.arm.gripper("GRIP")
        self.assertEqual((r["done"], self.arm.state()["gripper"]), (True, {"closed": True, "pos": 228}))
        self.assertEqual(self.status(), "Gripper closed")
        self.arm.held = True
        self.arm.gripper("RELEASE")
        self.assertEqual(self.link.grip_calls, ["GRIP", "RELEASE"])
        self.assertEqual(self.arm.state()["gripper"], {"closed": False, "pos": 3})
        self.assertFalse(self.arm.state()["holding"])                              # opened: nothing held
        self.link.grip_reply = (False, "ERR GRIP not_activated (activate the gripper on the tablet)")
        r = self.arm.gripper("GRIP")
        self.assertFalse(r["done"])
        self.assertIn("not_activated", self.arm.state()["last"]["reply"])
        self.assertEqual(self.status(), "Gripper not activated - activate it on the tablet")
        with self.assertRaises(AM.ArmError):
            self.arm.gripper("NUDGE#z#1#")
        self.arm.grip_probe = lambda: {"known": True, "position": 2}                  # the gripper's own reading wins
        self.assertEqual(self.arm.state()["gripper"], {"closed": False, "pos": 2})
        self.link.hold = True
        p = self.arm.plan(320, 300)
        time.sleep(0.15)
        self.arm.go(p["token"])
        self.assertTrue(wait_until(lambda: self.arm.moving is not None))
        with self.assertRaisesRegex(AM.ArmError, "moving"):
            self.arm.gripper("RELEASE")                                              # not while the arm moves
        self.link.release.set()
        self.assertTrue(wait_until(lambda: self.arm.moving is None))


class Http(ArmHttp):
    def test_gripper_over_http(self):
        self.arm.robot = PickLink()
        r = self.req("POST", "/api/arm/gripper", {"word": "GRIP"})[1]
        self.assertTrue(r["ok"] and r["sent"], r)
        self.assertEqual(r["status"]["text"], "Gripper closed")
        self.assertFalse(self.req("POST", "/api/arm/gripper", {"word": "SET"})[1]["ok"])
        r = self.req("POST", "/api/arm/plan", {"u": 320, "v": 240, "dz": 15})[1]
        self.assertTrue(r["ok"])
        self.assertEqual(r["plan"]["kind"], "move")

    def test_the_page_sends_the_toggle_word_for_the_state_it_shows(self):
        js = self.req("GET", "/static/control.js")[1].decode()
        with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "static", "view.js"), encoding="utf-8") as f:
            js += f.read()                                         # the drawing, shared with the Auto page
        for needle in ("d.jaw", "d.pads", "d.axis", "d.contacts", "d.turn", "arm-dz", "/api/arm/gripper", 'closed === false ? "GRIP" : "RELEASE"'):
            self.assertIn(needle, js)


class Wire(unittest.TestCase):
    def test_a_miss_ends_a_pick_and_the_guard_lets_pick_and_place_through(self):
        import socket
        port = free_port()
        link = RobotLink("127.0.0.1", port=port, dash_port=free_port(), bind="127.0.0.1", poll_every=60, ping_every=600).start()
        try:
            robot = socket.create_connection(("127.0.0.1", port), timeout=5)
            robot.sendall(("HELLO test.urp ready %s\n" % PICK_SCRIPT).encode())
            self.assertTrue(wait_until(lambda: link.conn is not None and link.version))
            self.assertIn("-pick", link.version)
            res = {}
            for cmd, reply in (("PICK#-300#100#10#", b"STEP Gripper opening\nOK RELEASE pos=3 object=no\nMISS pos=228 z=-4.14 dz=10 held=0 hb_max=0\n"),
                               ("PLACEAT#-250#150#", b"OK PLACEAT x=-250 y=150 z=-4.14 held=0 hb_max=0\n")):
                t = threading.Thread(target=lambda c=cmd: res.update(r=link.motion(c, timeout=5)))
                t.start()
                robot.settimeout(5)
                self.assertEqual(robot.recv(100), ("<%s>\n" % cmd).encode())
                robot.sendall(reply)
                t.join(5)
                if cmd.startswith("PLACEAT"):
                    self.assertEqual(res["r"], (True, "OK PLACEAT x=-250 y=150 z=-4.14 held=0 hb_max=0"))
                else:
                    self.assertEqual(res["r"], (False, "MISS pos=228 z=-4.14 dz=10 held=0 hb_max=0"))
            robot.close()
        finally:
            link.close()


if __name__ == "__main__":
    unittest.main()
