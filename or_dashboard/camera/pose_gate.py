"""pose_gate.py - the D415 sits on the wrist (eye-in-hand), so a picture only means something when the arm stands at the
saved capture pose. Two small parts, both READ ONLY on the robot (port 30013 sends nothing, we only listen):

    ArmPose   keeps the newest joint angles of the robot (a thread reading the real-time port).
    PoseGate  wraps the camera: a frame is passed on (to the detector, the page and the picture stream) ONLY when every joint is
              within TOL_DEG of the capture pose AND has been for STILL_S (the arm is not passing through). Otherwise the last
              good frame stays: the picture and the detection freeze, nothing new reaches 3D or robot code.

The wrapper has the same few methods as the camera (newest, wait_new, alive, ...; everything else is the camera's own), so the
rest of the app does not change. /collect keeps the raw camera.
Fail safe: if the joints cannot be read (robot off, cable out) the gate stays CLOSED. Developer escape: --no-pose-gate.

data/calib/capture_pose.json (written by `python -m or_dashboard.tools.capture_pose save`):
    {"saved": ..., "robot_ip": ..., "joints_deg": [6 numbers], "joints_rad": [6], "tcp_pose": [x y z rx ry rz] (m / rad),
     "tolerance_deg": 0.1, "note": ...}
"""
import collections
import json
import socket
import struct
import threading
import time

TOL_DEG = 0.1            # every joint must be this close to the capture pose
STILL_S = 0.3            # ... and must have been for this long (the arm is standing, not passing through)
FRESH_S = 0.5            # a joint reading older than this counts as "unknown"
STATE_PORT = 30013       # the robot's read-only real-time port
NAMES = ("J1", "J2", "J3", "J4", "J5", "J6")


def load_capture(path):
    """The saved capture pose as a dict with at least "joints_deg" (6 numbers), or None if there is no usable file."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        q = [float(v) for v in d["joints_deg"]]
        return d if len(q) == 6 else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def _exactly(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("the robot closed the connection")
        data += chunk
    return data


class ArmPose:
    """Newest joints (degrees) from the robot's real-time port. Only reads. Reconnects by itself."""

    def __init__(self, ip, port=STATE_PORT, clock=time.time):
        self.ip, self.port, self.clock = ip, port, clock
        self._lock = threading.Lock()
        self._hist = collections.deque(maxlen=400)        # (t, [6 deg]) - about 3 s at 125 Hz
        self._tcp_hist = collections.deque(maxlen=400)    # (t, [x y z rx ry rz]) of the ACTIVE TCP (m / rad), same readings
        self._stop = threading.Event()
        self._thread = None
        self.error = "not started"

    def start(self):
        self._thread = threading.Thread(target=self._run, name="arm-pose", daemon=True)
        self._thread.start()
        return self

    def close(self):
        self._stop.set()

    def _run(self):
        import math
        from robot.tcp_offset import parse_packet
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.ip, self.port), timeout=3) as s:
                    s.settimeout(3)
                    self.error = ""
                    while not self._stop.is_set():
                        head = _exactly(s, 4)
                        size = struct.unpack(">i", head)[0]
                        if not 492 <= size <= 4096:
                            raise ConnectionError("unexpected state packet (%d bytes)" % size)
                        q, tcp = parse_packet(head + _exactly(s, size - 4))
                        with self._lock:
                            now = self.clock()
                            self._hist.append((now, [math.degrees(v) for v in q]))
                            self._tcp_hist.append((now, list(tcp)))
            except (OSError, ConnectionError, struct.error) as e:
                self.error = "cannot read the robot on %s:%d (%s)" % (self.ip, self.port, str(e) or e.__class__.__name__)
                self._stop.wait(1.0)

    def latest(self):
        """(joints in degrees, time of the reading) or (None, 0.0)."""
        with self._lock:
            return (list(self._hist[-1][1]), self._hist[-1][0]) if self._hist else (None, 0.0)

    def since(self, t):
        """All (time, joints) readings from time t on."""
        with self._lock:
            return [(ts, list(q)) for ts, q in self._hist if ts >= t]

    def latest_tcp(self):
        """([x y z rx ry rz] of the active TCP in m / rad, time of the reading) or (None, 0.0)."""
        with self._lock:
            return (list(self._tcp_hist[-1][1]), self._tcp_hist[-1][0]) if self._tcp_hist else (None, 0.0)

    def tcp_since(self, t):
        """All (time, [x y z rx ry rz]) readings of the active TCP from time t on."""
        with self._lock:
            return [(ts, list(p)) for ts, p in self._tcp_hist if ts >= t]


def joint_diff(a, b):
    """a - b in degrees, ignoring whole turns: a joint at -74.58 stands where 285.42 does (HOME takes the turn nearest to it)."""
    return (a - b + 180.0) % 360.0 - 180.0


def check(arm, capture_q, tol=TOL_DEG, still=STILL_S, fresh=FRESH_S, now=None):
    """Is the arm at the capture pose, and standing there? -> {"at_pose", "max_diff_deg", "worst", "diffs_deg", "reason"}."""
    now = time.time() if now is None else now
    q, t = arm.latest()
    out = {"at_pose": False, "max_diff_deg": None, "worst": None, "diffs_deg": None, "reason": ""}
    if q is None or now - t > fresh:
        out["reason"] = "arm position unknown (%s)" % (getattr(arm, "error", "") or "no reading")
        return out
    diffs = [joint_diff(a, b) for a, b in zip(q, capture_q)]
    worst = max(range(6), key=lambda i: abs(diffs[i]))
    out.update(max_diff_deg=round(abs(diffs[worst]), 3), worst=NAMES[worst], diffs_deg=[round(d, 3) for d in diffs])
    if abs(diffs[worst]) > tol:
        out["reason"] = "%s is %.2f deg off the capture pose (limit %.2f)" % (NAMES[worst], abs(diffs[worst]), tol)
        return out
    recent = arm.since(now - still)
    if not recent or any(max(abs(joint_diff(a, b)) for a, b in zip(r, capture_q)) > tol for _t, r in recent) or \
            min(ts for ts, _r in recent) > now - still + 0.15:
        out["reason"] = "arm just arrived or is moving - waiting %.1f s" % still
        return out
    out["at_pose"] = True
    return out


class PoseGate:
    """Same methods as the camera for newest / wait_new / alive; anything else comes from the camera itself."""

    def __init__(self, cam, arm, capture, tol=TOL_DEG, still=STILL_S, clock=time.time):
        self._cam, self._arm, self.capture = cam, arm, capture
        self._q = [float(v) for v in capture["joints_deg"]]
        self.tol, self.still, self._clock = tol, still, clock
        self._cv = threading.Condition()
        self._good = None
        self._stop = threading.Event()
        self._thread = None
        self.dropped = 0

    def start(self):
        self._thread = threading.Thread(target=self._run, name="pose-gate", daemon=True)
        self._thread.start()
        return self

    def close(self):                                    # stops the gate only; the camera is closed by its owner
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2.0)

    def _run(self):
        seq = 0
        while not self._stop.is_set():
            f = self._cam.wait_new(seq, timeout=1.0)
            if f is None:
                continue
            seq = f.seq
            if check(self._arm, self._q, self.tol, self.still, now=self._clock())["at_pose"]:
                with self._cv:
                    self._good = f
                    self._cv.notify_all()
            else:
                self.dropped += 1

    @property
    def arm(self):
        return self._arm

    # -- the camera's own interface
    def newest(self):
        with self._cv:
            return self._good

    def wait_new(self, after_seq, timeout=3.0):
        with self._cv:
            self._cv.wait_for(lambda: self._good is not None and self._good.seq > after_seq or self._stop.is_set(), timeout)
            g = self._good
            return g if g is not None and g.seq > after_seq else None

    def alive(self):
        return self._cam.alive()

    def __getattr__(self, name):                        # fps, error, describe(), facts, replay, ...
        if name.startswith("_"):
            raise AttributeError(name)
        return getattr(self._cam, name)

    # -- for the page
    def pose_status(self):
        s = check(self._arm, self._q, self.tol, self.still, now=self._clock())
        good = self.newest()
        s.update(enabled=True, tol_deg=self.tol, saved=self.capture.get("saved"), capture_deg=[round(v, 3) for v in self._q],
                 picture_age_s=None if good is None else round(self._clock() - good.t, 1), dropped=self.dropped)
        return s
