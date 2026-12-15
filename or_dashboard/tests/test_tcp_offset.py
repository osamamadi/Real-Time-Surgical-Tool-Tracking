"""Stage 3 TCP check by numbers: the active TCP offset estimated from the 30013 data, and the 2 mm rule."""
import math
import os
import random
import socket
import struct
import sys
import threading
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard import tcp_offset as T                         # noqa: E402


def packet(q, tcp, size=1220):
    b = bytearray(size)
    struct.pack_into(">i", b, 0, size)
    struct.pack_into(">6d", b, 252, *q)
    struct.pack_into(">6d", b, 444, *tcp)
    return bytes(b)


class Maths(unittest.TestCase):
    def test_ur3e_zero_pose_flange_position(self):
        # same construction as the published UR5 zero pose (x = a2+a3, y = -(d4+d6), z = d1-d5), with the UR3e numbers
        p = T.flange_pose([0.0] * 6)[:3, 3]
        self.assertAlmostEqual(p[0], -0.45675, places=5)
        self.assertAlmostEqual(p[1], -(0.13105 + 0.0921), places=5)
        self.assertAlmostEqual(p[2], 0.15185 - 0.08535, places=5)

    def test_rotvec_round_trip(self):
        rnd = random.Random(3)
        for _ in range(50):
            r = np.array([rnd.uniform(-3, 3) for _ in range(3)])
            r *= min(1.0, 3.0 / np.linalg.norm(r))
            R = T.rotvec_to_matrix(r)
            R2 = T.rotvec_to_matrix(T.matrix_to_rotvec(R))
            self.assertTrue(np.allclose(R, R2, atol=1e-9))

    def test_the_offset_is_recovered_from_joints_and_tcp_pose(self):
        rnd = random.Random(7)
        for _ in range(20):
            q = [rnd.uniform(-math.pi, math.pi) for _ in range(6)]
            off = np.array([0.012, -0.003, 0.174, 0.0, 0.0, 0.1])
            tcp_T = T.flange_pose(q) @ T.pose_to_matrix(off)
            tcp = list(tcp_T[:3, 3]) + list(T.matrix_to_rotvec(tcp_T[:3, :3]))
            mm, rv = T.implied_offset(q, tcp)
            self.assertTrue(np.allclose(mm, [12.0, -3.0, 174.0], atol=1e-6))
            self.assertTrue(np.allclose(rv, off[3:], atol=1e-6))


class Rule(unittest.TestCase):
    def test_within_two_mm_is_accepted(self):
        ok, diff, msg = T.compare([0.5, -0.4, 174.9], [0, 0, 174])
        self.assertTrue(ok)
        self.assertLess(diff, 2.0)
        self.assertIn("OK", msg)

    def test_more_than_two_mm_is_refused(self):
        ok, diff, msg = T.compare([0.0, 0.0, 176.5], [0, 0, 174])
        self.assertFalse(ok)
        self.assertIn("REFUSED", msg)

    def test_a_pen_tcp_is_refused_against_the_gripper_tcp(self):
        pen = [25.0, 0.0, 200.0]                  # like the installation's grip_cam_pen in urscript_fake.py
        ok, diff, _ = T.compare(pen, [0, 0, 174])
        self.assertFalse(ok)
        self.assertGreater(diff, 25)

    def test_a_sideways_error_counts_too(self):
        self.assertFalse(T.compare([3.0, 0.0, 174.0], [0, 0, 174])[0])


class Reading(unittest.TestCase):
    def test_parse_and_read_one_packet_without_sending_anything(self):
        q = [0.1, -1.2, 1.0, -1.5, 0.3, 0.2]
        tcp_T = T.flange_pose(q) @ T.pose_to_matrix([0, 0, 0.174, 0, 0, 0])
        tcp = list(tcp_T[:3, 3]) + list(T.matrix_to_rotvec(tcp_T[:3, :3]))
        data = packet(q, tcp)
        self.assertEqual(T.parse_packet(data)[0], q)
        srv = socket.socket()
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        got = []

        def serve():
            c, _ = srv.accept()
            c.settimeout(0.3)
            c.sendall(data)
            try:
                got.append(c.recv(10))                 # whatever the PC sent (nothing)
            except socket.timeout:
                got.append(b"")
            c.close()
        t = threading.Thread(target=serve, daemon=True)
        t.start()
        q2, tcp2 = T.read_state("127.0.0.1", port=srv.getsockname()[1])
        t.join(3)
        srv.close()
        self.assertEqual(got, [b""])
        mm, _ = T.implied_offset(q2, tcp2)
        self.assertTrue(np.allclose(mm, [0, 0, 174], atol=1e-5))

    def test_a_bad_packet_size_is_refused(self):
        srv = socket.socket()
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        threading.Thread(target=lambda: srv.accept()[0].sendall(struct.pack(">i", 10) + b"x" * 20), daemon=True).start()
        with self.assertRaises(ConnectionError):
            T.read_state("127.0.0.1", port=srv.getsockname()[1])
        srv.close()


if __name__ == "__main__":
    unittest.main()
