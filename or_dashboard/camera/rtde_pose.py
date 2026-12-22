"""rtde_pose.py - the robot's pose, joint speeds and active TCP offset, streamed over RTDE (port 30004). READ ONLY.

Only OUTPUTS are set up: the PC sends protocol-version, setup-outputs, start (and pause at the end), each through
robot/robot_guard.guarded_rtde_send, which refuses every other packet type - nothing can be written into the robot.
"""
import collections
import socket
import struct
import threading
import time

RTDE_PORT = 30004
FIELDS = "timestamp,actual_q,actual_qd,actual_TCP_pose,tcp_offset"
SIZE = 1 + 8 + 4 * 48                 # recipe id + timestamp (double) + four 6-vectors
FREQ_HZ = 125.0


def parse_data(payload):
    """An RTDE data package of FIELDS -> {"robot_t", "q" [rad], "qd" [rad/s], "tcp" [m, rad], "offset" [m, rad]}."""
    if len(payload) != SIZE:
        raise ValueError("unexpected RTDE data package (%d bytes)" % len(payload))
    robot_t = struct.unpack(">d", payload[1:9])[0]
    v = [list(struct.unpack(">6d", payload[9 + 48 * k:9 + 48 * (k + 1)])) for k in range(4)]
    return {"robot_t": robot_t, "q": v[0], "qd": v[1], "tcp": v[2], "offset": v[3]}


class RtdePose:
    """Newest robot state, with the PC's clock on every sample (about 4 s of history at 125 Hz)."""

    def __init__(self, ip, port=RTDE_PORT, freq=FREQ_HZ, clock=time.time, log=print):
        self.ip, self.port, self.freq, self.clock, self.log = ip, port, freq, clock, log
        self._lock = threading.Lock()
        self._hist = collections.deque(maxlen=500)
        self._stop = threading.Event()
        self._thread = None
        self.error = "not started"

    def start(self):
        self._thread = threading.Thread(target=self._run, name="rtde-pose", daemon=True)
        self._thread.start()
        return self

    def close(self):
        self._stop.set()

    def add(self, sample, t=None):
        with self._lock:
            self._hist.append(dict(sample, t=self.clock() if t is None else t))

    def latest_sample(self):
        with self._lock:
            return dict(self._hist[-1]) if self._hist else None

    def samples(self, t0, t1=None):
        """All samples with t0 <= t <= t1 (t1 None = up to now)."""
        with self._lock:
            return [s for s in self._hist if s["t"] >= t0 and (t1 is None or s["t"] <= t1)]

    def _run(self):
        from robot.robot_guard import guarded_rtde_send
        from robot.tcp_offset import RtdeUnavailable, _exactly, _rtde_expect, _rtde_packet
        said = None
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.ip, self.port), timeout=3.0) as s:
                    guarded_rtde_send(s, 86, struct.pack(">H", 2))                       # protocol version 2
                    if _rtde_expect(s, 86, 3.0)[:1] != b"\x01":
                        raise RtdeUnavailable("the robot did not accept RTDE protocol version 2")
                    guarded_rtde_send(s, 79, struct.pack(">d", self.freq) + FIELDS.encode("ascii"))     # OUTPUTS only
                    reply = _rtde_expect(s, 79, 3.0)
                    types = reply[1:].decode("ascii", "replace").split(",")
                    if reply[0] == 0 or "NOT_FOUND" in types or len(types) != 5:
                        raise RtdeUnavailable("RTDE outputs not available: %s" % ",".join(types))
                    guarded_rtde_send(s, 83)                                               # start
                    if _rtde_expect(s, 83, 3.0)[:1] != b"\x01":
                        raise RtdeUnavailable("the robot did not start the RTDE output")
                    self.error, said = "", None
                    while not self._stop.is_set():
                        ptype, payload = _rtde_packet(s, 2.0)
                        if ptype == 85:
                            self.add(parse_data(payload))
                    try:
                        guarded_rtde_send(s, 80)                                            # pause
                    except OSError:
                        pass
            except (OSError, ConnectionError, struct.error, ValueError, RtdeUnavailable) as e:
                self.error = "no robot pose (RTDE %s:%d: %s)" % (self.ip, self.port, str(e) or e.__class__.__name__)
                if said != self.error:
                    said = self.error
                    self.log("rtde: " + self.error)
                self._stop.wait(1.0)


__all__ = ["RtdePose", "parse_data", "FIELDS", "SIZE"]
