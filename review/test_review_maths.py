"""Reviewer's independent maths tests for orientation-aware grasping. The ORACLE is the UR3e's own forward kinematics (robot/tcp_offset.flange_pose)
and plain numpy written here: nothing below uses grasp_orientation's own rotation helpers to decide what is right.
Physical rotation stays disabled; nothing talks to a robot."""
import math
import os
import sys
import unittest

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)

from robot.tcp_offset import flange_pose, rotvec_to_matrix           # noqa: E402
from robot.tools import ur3e_ik as K                                  # noqa: E402

REF = [2.1774, 2.2573, -0.0857]
Q_CAP = np.array([-1.26676, -1.617394, 0.726052, -0.650314, -1.518608, 4.981518])
TZ = -14.14
T_CAM = np.array([[-0.042246, 0.997618, -0.054523, -298.845938], [0.998629, 0.040474, -0.033205, 138.789039],
                  [-0.030919, -0.055851, -0.99796, 429.440705], [0.0, 0.0, 0.0, 1.0]])           # hand_eye.json T_base_cam (read-only copy)
INTR = {"fx": 609.2943725585938, "fy": 608.269775390625, "ppx": 317.60107421875, "ppy": 246.88851928710938}
OFF = np.eye(4)
OFF[:3, 3] = [0.025, 0.0, 0.2]                                        # the active TCP 25 / 0 / 200


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def solve(R, p_m, q0):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p_m
    q, ok = K.solve(T @ np.linalg.inv(OFF), np.array(q0, float))
    assert ok
    return q


def tcp_of(q):
    T = flange_pose(q) @ OFF
    return T[:3, :3], T[:3, 3]


def line_diff(a, b):
    d = abs((a - b) % 180.0)
    return min(d, 180.0 - d)


R_REF = rotvec_to_matrix(REF)
P0 = np.array([-0.30, 0.10, 0.09])
Q0 = solve(R_REF, P0, Q_CAP)


class Rotation(unittest.TestCase):
    def test_a_positive_turn_is_counter_clockwise_seen_from_above_about_the_table_normal(self):
        """FK of the IK solution: the tool's horizontal axes turn by +theta about base z, and the tool's z axis keeps its height component
        (rotation about the VERTICAL, not about the tool's own 3.3 deg tilted z)."""
        q = Q0
        for deg in (30, 60, 90, -30, -45):
            q = solve(rz(deg) @ R_REF, P0, Q0)
            R, p = tcp_of(q)
            self.assertTrue(np.allclose(R, rz(deg) @ R_REF, atol=1e-4), deg)
            self.assertTrue(np.allclose(p, P0, atol=1e-4), "the TCP does not move")
            for axis in (0, 1):
                a0 = math.degrees(math.atan2(R_REF[1, axis], R_REF[0, axis]))
                a1 = math.degrees(math.atan2(R[1, axis], R[0, axis]))
                self.assertAlmostEqual((a1 - a0 - deg + 180.0) % 360.0 - 180.0, 0.0, places=2, msg=(deg, axis))
            self.assertAlmostEqual(R[2, 2], R_REF[2, 2], places=6)

    def test_the_other_multiplication_order_is_a_different_motion(self):
        """R_REF * Rz is a turn about the TOOL z axis: it keeps the tilt DIRECTION and changes the finger/table relationship. It must not be what the code does."""
        right = R_REF @ rz(90)
        left = rz(90) @ R_REF
        self.assertFalse(np.allclose(right, left, atol=1e-3))
        tilt_dir_left = math.degrees(math.atan2(left[1, 2], left[0, 2]))
        tilt_dir_ref = math.degrees(math.atan2(R_REF[1, 2], R_REF[0, 2]))
        self.assertAlmostEqual((tilt_dir_left - tilt_dir_ref - 90 + 180) % 360 - 180, 0.0, places=6)     # rz(theta) * R: the tilt direction turns WITH the jaws
        tilt_dir_right = math.degrees(math.atan2(right[1, 2], right[0, 2]))
        self.assertAlmostEqual((tilt_dir_right - tilt_dir_ref + 180) % 360 - 180, 0.0, places=6)        # R * rz(theta): the tilt direction stays in the world

    def test_the_half_turn_away_grasp_is_the_same_jaw_line_with_the_tool_turned_end_for_end_in_the_hand(self):
        for theta in (30, -62, 88):
            a, b = rz(theta) @ R_REF, rz(theta - 180) @ R_REF
            for axis in (0, 1):
                self.assertAlmostEqual(line_diff(math.degrees(math.atan2(a[1, axis], a[0, axis])), math.degrees(math.atan2(b[1, axis], b[0, axis]))), 0.0, places=6)
            self.assertTrue(np.allclose(b, rz(-180) @ a, atol=1e-9))
            self.assertFalse(np.allclose(a, b, atol=1e-3), "the two orientations differ by 180 deg about the vertical: a held tool is reversed end for end")


class TcpError(unittest.TestCase):
    """b = (real jaw centre) - (TCP point), horizontal, base frame, at REF. The calibration touched points with the closed fingertips AT REF, so the
    commanded TCP for a grasp at REF already is D - b. A turn must move the TCP by (I - Rz) b to keep the fingertip at D."""

    B = np.array([0.004, -0.003, 0.0])

    def fingertip(self, q):
        R, p = tcp_of(q)
        eps_tool = R_REF.T @ self.B                                   # the error is a fixed vector in the TOOL frame
        return p + R @ eps_tool

    def test_compensation_keeps_the_fingertip_where_it_is_at_ref_for_every_turn(self):
        tip0 = self.fingertip(Q0)
        for deg in (30, 60, 90, 135, -30, -60):
            p_cmd = P0 + (np.eye(3) - rz(deg)) @ self.B
            q = solve(rz(deg) @ R_REF, p_cmd, Q0)
            self.assertLess(np.linalg.norm(self.fingertip(q) - tip0), 2e-5, deg)          # 20 micrometres: the numeric IK's own precision

    def test_without_it_a_5_mm_error_moves_the_fingertip_by_2_sin_half_the_turn(self):
        tip0 = self.fingertip(Q0)
        for deg in (30, 90, 180):
            q = solve(rz(deg) @ R_REF, P0, Q0 if deg < 150 else solve(rz(90) @ R_REF, P0, Q0))
            self.assertAlmostEqual(np.linalg.norm(self.fingertip(q) - tip0), 2 * np.linalg.norm(self.B) * math.sin(math.radians(deg) / 2), places=4)


class DynamicCamera(unittest.TestCase):
    """The camera is on the wrist: T_base_cam = flange(now) @ T_flange_cam, tilted up to 3 deg and shifted by tens of mm from the capture pose."""

    @staticmethod
    def mask(T, centre_xy, deg, z, length=120.0, width=12.0):
        import cv2
        a = math.radians(deg)
        d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        pts = [np.array(centre_xy) + s * length / 2 * d + t * width / 2 * n for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        px = []
        for p in pts:
            cam = T[:3, :3].T @ (np.array([p[0], p[1], z]) - T[:3, 3])
            px.append([cam[0] / cam[2] * INTR["fx"] + INTR["ppx"], cam[1] / cam[2] * INTR["fy"] + INTR["ppy"]])
        m = np.zeros((480, 640), np.uint8)
        cv2.fillPoly(m, [np.round(np.array(px)).astype(np.int32)], 1)
        return m.astype(bool)

    def poses(self):
        rng = np.random.default_rng(3)
        for _ in range(12):
            T = T_CAM.copy()
            k = rng.normal(size=3)
            k /= np.linalg.norm(k)
            a = math.radians(rng.uniform(0, 3.0))
            Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            T[:3, :3] = (np.eye(3) + math.sin(a) * Kx + (1 - math.cos(a)) * Kx @ Kx) @ T[:3, :3]
            T[:3, 3] += [rng.uniform(-120, 120), rng.uniform(-120, 120), rng.uniform(-60, 40)]
            yield T

    def test_the_tool_axis_is_right_from_any_still_pose_not_only_from_the_capture_pose(self):
        from or_dashboard import grasp_orientation as O
        for T in self.poses():
            c = (T[0, 3] + 20.0, T[1, 3] - 30.0)                          # roughly below the camera
            for deg in (0, 35, 90, 140):
                ax = O.tool_axis(self.mask(T, c, deg, TZ), T, dict(INTR, width=640, height=480), TZ)
                self.assertTrue(ax["reliable"], (deg, ax))
                self.assertLess(line_diff(ax["angle_deg"], deg), 1.0, (deg, ax["angle_deg"]))

    def test_a_tool_8_mm_above_the_table_does_not_change_the_axis_angle(self):
        """Parallax scales the picture about the camera's nadir (same factor in every direction): directions survive, so the plane z = table is fine for ANGLES."""
        from or_dashboard import grasp_orientation as O
        for T in self.poses():
            c = (T[0, 3] + 60.0, T[1, 3] + 40.0)
            ax = O.tool_axis(self.mask(T, c, 55.0, TZ + 8.0), T, dict(INTR, width=640, height=480), TZ)
            self.assertLess(line_diff(ax["angle_deg"], 55.0), 1.0, ax)

    def test_using_the_capture_T_for_a_picture_taken_elsewhere_gives_the_wrong_angle(self):
        """What a naive merge does (lim['T'] instead of flange @ T_fc): shows the size of the error the integration must avoid."""
        from or_dashboard import grasp_orientation as O
        worst = 0.0
        for T in self.poses():
            c = (T[0, 3] + 20.0, T[1, 3] - 30.0)
            ax = O.tool_axis(self.mask(T, c, 35.0, TZ), T_CAM, dict(INTR, width=640, height=480), TZ)     # wrong T on purpose
            worst = max(worst, line_diff(ax["angle_deg"], 35.0))
        self.assertGreater(worst, 0.5, "a 3 deg tilt of the camera alone already shifts the axis; a yaw error would shift it 1:1")


if __name__ == "__main__":
    unittest.main()
