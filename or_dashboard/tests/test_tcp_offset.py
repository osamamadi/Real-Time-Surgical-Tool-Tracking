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


class FakeRtde(threading.Thread):
    """A fake robot RTDE server (port 30004). Records the type of every packet the PC sends."""
    VARS = {"tcp_offset": "VECTOR6D", "actual_TCP_pose": "VECTOR6D", "actual_q": "VECTOR6D"}

    def __init__(self, offset, tcp, q, has_offset=True, accept_v2=True, text_first=False):
        super().__init__(daemon=True)
        self.offset, self.tcp, self.q = offset, tcp, q
        self.has_offset, self.accept_v2, self.text_first = has_offset, accept_v2, text_first
        self.types, self.setup_names = [], None
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]

    @staticmethod
    def _pkt(t, payload=b""):
        return struct.pack(">HB", 3 + len(payload), t) + payload

    def _read(self, c):
        head = b""
        while len(head) < 3:
            chunk = c.recv(3 - len(head))
            if not chunk:
                return None, None
            head += chunk
        size, t = struct.unpack(">HB", head)
        body = b""
        while len(body) < size - 3:
            body += c.recv(size - 3 - len(body))
        return t, body

    def run(self):
        try:
            c, _ = self.srv.accept()
        except OSError:
            return
        c.settimeout(5)
        with c:
            while True:
                try:
                    t, body = self._read(c)
                except (OSError, socket.timeout):
                    return
                if t is None:
                    return
                self.types.append(t)
                if t == 86:
                    c.sendall(self._pkt(86, b"\x01" if self.accept_v2 else b"\x00"))
                elif t == 79:
                    names = body[8:].decode()
                    self.setup_names = names
                    types = []
                    for n in names.split(","):
                        ok = n in self.VARS and (n != "tcp_offset" or self.has_offset)
                        types.append(self.VARS[n] if ok else "NOT_FOUND")
                    rid = 0 if "NOT_FOUND" in types else 1
                    c.sendall(self._pkt(79, bytes([rid]) + ",".join(types).encode()))
                elif t == 83:
                    c.sendall(self._pkt(83, b"\x01"))
                    if self.text_first:
                        c.sendall(self._pkt(77, bytes([2]) + b"hi" + bytes([3]) + b"RTD" + bytes([3])))
                    data = bytes([1]) + struct.pack(">6d", *self.offset) + struct.pack(">6d", *self.tcp) + struct.pack(">6d", *self.q)
                    for _ in range(3):
                        c.sendall(self._pkt(85, data))
                elif t == 80:
                    c.sendall(self._pkt(80, b"\x01"))
                    return

    def close(self):
        self.srv.close()


class FakeState(threading.Thread):
    """A fake 30013 server for the fallback."""

    def __init__(self, data):
        super().__init__(daemon=True)
        self.data = data
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]

    def run(self):
        try:
            c, _ = self.srv.accept()
            c.sendall(self.data)
            c.close()
        except OSError:
            pass


Q = [0.1, -1.2, 1.0, -1.5, 0.3, 0.2]


def tcp_for(offset6):
    m = T.flange_pose(Q) @ T.pose_to_matrix(offset6)
    return list(m[:3, 3]) + list(T.matrix_to_rotvec(m[:3, :3]))


class Rtde(unittest.TestCase):
    def setUp(self):
        self.offset = [0.0004, -0.0011, 0.1752, 0.0, 0.0, 0.0]           # the ROBOT'S own value (calibrated: 175.2, not 174)
        self.tcp = tcp_for([0.0, 0.0, 0.174, 0.0, 0.0, 0.0])             # nominal FK would say 174.0
        self.fake = None

    def tearDown(self):
        if self.fake:
            self.fake.close()

    def start(self, **kw):
        self.fake = FakeRtde(self.offset, self.tcp, Q, **kw)
        self.fake.start()
        return self.fake.port

    def test_the_robots_own_offset_is_the_main_source(self):
        port = self.start()
        r = T.read_active_offset("127.0.0.1", rtde_port=port, state_port=1)
        self.assertEqual(r["source"], "rtde")
        self.assertTrue(r["exact"])
        self.assertEqual(r["why_not_rtde"], "")
        self.assertTrue(np.allclose(r["offset_mm"], [0.4, -1.1, 175.2], atol=1e-9))     # exactly what the robot said
        self.assertTrue(np.allclose(r["joints"], Q))
        self.assertIn("RTDE", r["label"])

    def test_only_read_only_packets_are_sent_and_never_inputs(self):
        port = self.start()
        T.read_rtde("127.0.0.1", port=port)
        self.fake.join(3)
        self.assertEqual(self.fake.types, [86, 79, 83, 80])                  # version, OUTPUTS, start, pause - nothing else
        self.assertNotIn(73, self.fake.types)                                # SETUP_INPUTS never
        self.assertEqual(self.fake.setup_names, "tcp_offset,actual_TCP_pose,actual_q")

    def test_a_text_message_before_the_data_is_skipped(self):
        port = self.start(text_first=True)
        self.assertAlmostEqual(T.read_rtde("127.0.0.1", port=port)["offset_mm"][2], 175.2)

    def test_not_found_falls_back_to_the_labelled_estimate(self):
        port = self.start(has_offset=False)
        with self.assertRaises(T.RtdeUnavailable) as cm:
            T.read_rtde("127.0.0.1", port=port)
        self.assertIn("tcp_offset", str(cm.exception))
        self.fake.close()
        port = self.start(has_offset=False)
        st = FakeState(packet(Q, self.tcp))
        st.start()
        r = T.read_active_offset("127.0.0.1", rtde_port=port, state_port=st.port)
        self.assertEqual(r["source"], "estimate")
        self.assertFalse(r["exact"])
        self.assertIn("ESTIMATE", r["label"])
        self.assertIn("NOT_FOUND", r["why_not_rtde"])
        self.assertAlmostEqual(r["offset_mm"][2], 174.0, places=4)            # the FK number, 1.2 mm from the robot's own

    def test_unreachable_or_refusing_rtde_falls_back(self):
        st = FakeState(packet(Q, self.tcp))
        st.start()
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        dead = s.getsockname()[1]
        s.close()
        r = T.read_active_offset("127.0.0.1", rtde_port=dead, state_port=st.port)
        self.assertEqual(r["source"], "estimate")
        self.assertIn("not usable", r["why_not_rtde"])
        port = self.start(accept_v2=False)
        with self.assertRaises(T.RtdeUnavailable):
            T.read_rtde("127.0.0.1", port=port)

    def test_the_rule_uses_the_exact_value_and_labels_an_estimate(self):
        ok, diff, msg = T.compare([0.4, -1.1, 175.2], [0, 0, 174], exact=True)     # 1.7 mm: inside the limit
        self.assertTrue(ok)
        self.assertNotIn("ESTIMATE", msg)
        ok, diff, msg = T.compare([0.0, 0.0, 176.5], [0, 0, 174], exact=False)
        self.assertFalse(ok)
        self.assertIn("ESTIMATE", msg)


class RtdeGuard(unittest.TestCase):
    def test_inputs_and_every_other_packet_type_are_refused(self):
        from robot_guard import SafetyViolation, guarded_rtde_send

        class Conn:
            sent = []

            def sendall(self, b):
                self.sent.append(b)
        c = Conn()
        guarded_rtde_send(c, 86, struct.pack(">H", 2))
        self.assertEqual(c.sent[-1], struct.pack(">HB", 5, 86) + struct.pack(">H", 2))
        guarded_rtde_send(c, 83)
        self.assertEqual(c.sent[-1], struct.pack(">HB", 3, 83))
        n = len(c.sent)
        for bad in (73, 72, 77, 85, 0, 255):
            with self.assertRaises(SafetyViolation):
                guarded_rtde_send(c, bad, b"x")
        self.assertEqual(len(c.sent), n)


if __name__ == "__main__":
    unittest.main()
