"""Put-down always straight: a tool picked at any angle ends up-down in the picture, handle at the bottom; and the fingers beside the tray.

The check is independent of the planner: after the grip the tool lies across the finger direction (the nearest way to how it lay), and the
put-down turns it by (put-down turn - pick turn)."""
import json
import math
import os
import types
import unittest
from unittest import mock

import cv2
import numpy as np

from or_dashboard import grasp as G
from or_dashboard import grasp_orientation as O
from or_dashboard import tray
from or_dashboard.tests.test_arm_move import CAPTURE_FULL, INTR, TCP_AT_CAPTURE, wait_until
from or_dashboard.tests.test_tray_moves import CENTRE_MM, Lab, TCP_AT_TRAY

ANGLES = (0, 30, 45, 90, 135, 180)
FAR = [[2000, 2000], [2100, 2000], [2100, 2100], [2000, 2100]]                 # table work: the tray out of the way
REF = [2.1774, 2.2573, -0.0857]


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


@mock.patch.dict("or_dashboard.tray.ENDS", {"stick": "handles bottom"})      # (these tests use the stick as THE tool with a handle)
class Straight(Lab):
    def setUp(self):
        super().setUp()
        with open(os.path.join(self.tmp, "orientation.json"), "w", encoding="utf-8") as f:
            json.dump({"rotate": True}, f)
        self.corners(FAR)
        self.link.motion = self.motion

    def corners(self, c):
        with open(os.path.join(self.tmp, "tray_position.json"), "w", encoding="utf-8") as f:
            json.dump({"corners_mm": c, "angle_deg": 2.0}, f)

    def motion(self, cmd, timeout=90.0, on_line=None, first_reply_timeout=None):
        self.link.sent.append(cmd)
        p = [x for x in cmd.split("#") if x]
        if p[0] in ("PICK", "PICKG"):
            return True, "OK PICK pos=150 rot=%s held=1" % (p[4] if len(p) > 4 else 0)
        return True, "OK PLACEAT held=0" if p[0] in ("PLACEAT", "PLACEATG") else "OK " + p[0]

    def at_home(self):
        self.corners(FAR)
        self.go_to(CAPTURE_FULL["joints_deg"], TCP_AT_CAPTURE)

    def at_tray(self):
        self.corners(tray.footprint().tolist())
        self.go_to(tray.joints_deg(), TCP_AT_TRAY)

    def T(self):
        return self.cam.flange() @ self.arm.limits()[0]["T_fc"]

    def z(self, in_tray):
        return self.arm.limits()[0]["table_z_mm"] + (8.0 if in_tray else 0.0)

    def px(self, x, y, in_tray):
        u, v = G.pixel_of([x, y, self.z(in_tray)], self.T(), INTR)
        return float(u), float(v)

    def handled_tool(self, x, y, heading, in_tray, name="stick"):
        """A thin blade towards `heading` and a wide handle behind, gripped at (x, y)."""
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        m = np.zeros((480, 640), np.uint8)
        for a0, a1, w in ((-20.0, 40.0, 7.0), (-45.0, -20.0, 16.0)):
            quad = [self.px(x + c * a - s * b, y + s * a + c * b, in_tray) for a, b in ((a0, -w / 2), (a1, -w / 2), (a1, w / 2), (a0, w / 2))]
            cv2.fillPoly(m, [np.int32(np.round(quad))], 1)
        return types.SimpleNamespace(mask=m.astype(bool), class_name=name, score=0.9)

    def up(self, in_tray):
        a, b = G.table_points([320.0, 320.0], [300.0, 180.0], self.T(), INTR, self.z(in_tray))[:, :2]
        up = math.degrees(math.atan2(*(b - a)[::-1]))
        return min((92.0, -88.0), key=lambda c: abs(wrap(c - up))) if in_tray else up

    def table_spots(self):
        a = G.table_points(250, 240, self.T(), INTR, self.z(False))[0]
        b = G.table_points(420, 260, self.T(), INTR, self.z(False))[0]
        return (float(a[0]), float(a[1])), (float(b[0]), float(b[1]))

    def pick(self, heading, in_tray, spot):
        self.dets = [self.handled_tool(spot[0], spot[1], heading, in_tray)]
        p = self.arm.plan(*self.px(spot[0], spot[1], in_tray))
        self.assertTrue(p["allowed"], (heading, p["refused"]))
        self.run_cycle(p)
        self.dets = []
        parts = p["command"].strip("#").split("#")
        return int(parts[4]) if len(parts) > 4 else 0

    def put(self, heading, in_tray, spot, pick_turn, flip=0):
        p = self.arm.plan(*self.px(spot[0], spot[1], in_tray), turn=flip)
        self.assertTrue(p["allowed"], (heading, p["refused"]))
        self.assertTrue(p["draw"]["held"], heading)
        self.assertEqual(p["countdown_s"], self.arm.countdown_s)                  # shown first, with the same countdown as a pick
        parts = p["command"].strip("#").split("#")
        put_turn = int(parts[3]) if len(parts) > 3 else pick_turn
        jaw = O.jaw_angle_deg(REF, "x", pick_turn)
        gripped = min((jaw + 90, jaw - 90), key=lambda c: abs(wrap(c - heading)))
        final = gripped + put_turn - pick_turn
        want = self.up(in_tray) + (180 if flip or "at the TOP" in p.get("cut_note", "") else 0)
        self.assertLess(abs(wrap(final - want)), 1.0, (heading, pick_turn, put_turn, final, want, p["command"]))
        # the preview lies the same way: its long axis along `final`
        pts = G.table_points([q[0] for q in p["draw"]["held"]], [q[1] for q in p["draw"]["held"]], self.T(), INTR, self.z(in_tray))[:, :2]
        axis = np.linalg.svd(pts - pts.mean(0), full_matrices=False)[2][0]
        self.assertLess(abs((math.degrees(math.atan2(axis[1], axis[0])) - final + 90) % 180 - 90), 8.0, (heading, "preview"))
        return p

    def done(self, p):
        self.run_cycle(p)
        self.arm.held = False

    def all_angles(self, from_tray, to_tray):
        notes = {}
        for heading in ANGLES:
            with self.subTest(heading=heading):
                if from_tray:
                    self.at_tray()
                    turn = self.pick(heading, True, (CENTRE_MM[0] - 45.0, CENTRE_MM[1]))
                else:
                    self.at_home()
                    turn = self.pick(heading, False, self.table_spots()[0])
                if to_tray:
                    self.at_tray()
                    p = self.put(heading, True, (CENTRE_MM[0] + 45.0, CENTRE_MM[1]), turn)
                else:
                    self.at_home()
                    p = self.put(heading, False, self.table_spots()[1], turn)
                notes[heading] = p.get("cut_note", "") or "handle bottom"
                self.done(p)
        print("\n  %s -> %s: %s" % ("tray" if from_tray else "table", "tray" if to_tray else "table", notes))

    def test_tray_to_tray(self):
        self.all_angles(True, True)

    def test_table_to_tray(self):
        self.all_angles(False, True)

    def test_table_to_table(self):
        self.all_angles(False, False)

    def test_tray_to_table(self):
        self.all_angles(True, False)

    def test_flip_turns_it_end_for_end(self):
        self.at_home()
        turn = self.pick(30, False, self.table_spots()[0])
        a = self.put(30, False, self.table_spots()[1], turn)
        b = self.put(30, False, self.table_spots()[1], turn, flip=180)
        self.assertNotEqual(a["command"], b["command"])

    def test_the_open_fingers_stay_5mm_off_the_tray(self):
        self.at_home()
        (x, y), _ = self.table_spots()
        self.dets = [self.handled_tool(x, y, 0, False)]
        u, v = self.px(x, y, False)
        y = self.arm.plan(u, v)["y_mm"]                                       # the grasp point the planner chose
        for edge, ok in ((20.0, False), (40.0, False), (52.0, True), (60.0, True)):     # the tray's edge this far along base y (the finger links need 50 mm)
            self.corners([[x - 80, y + edge], [x + 80, y + edge], [x + 80, y + edge + 200], [x - 80, y + edge + 200]])
            p = self.arm.plan(u, v)
            self.assertEqual(p["allowed"], ok, (edge, p["refused"], p["command"]))
            if ok:
                far = max(G.table_points(q[0], q[1], self.T(), INTR, self.z(False))[0][1] for pad in p["draw"]["pads"] for q in pad)
                self.assertLess(far, y + edge - 4.9)
            else:
                self.assertEqual(self.arm.status()["text"], "Too close to the tray for the fingers")


del Lab                                                                       # only this file's tests run from here

if __name__ == "__main__":
    unittest.main()
