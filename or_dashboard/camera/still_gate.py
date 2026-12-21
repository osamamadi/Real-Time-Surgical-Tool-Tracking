"""still_gate.py - eye-in-hand from ANY pose: a picture counts for detection, 3D and targets only if the arm stood still while it was taken.

    StillGate(camera, pose)   passes on only frames taken while the arm was STILL: every joint speed ~0 for the last 300 ms before the frame and
                              the pose unchanged during that time. Each passed frame carries the robot's flange pose at that moment
                              (frame.flange: 4x4 mm, frame.tcp_offset), so T_base_cam = flange @ T_flange_cam.
    While the arm moves the last still frame stays (the page shows the live camera separately, with a "moving" badge).
    No robot pose (never seen, or none for LOST_S: the robot is off or unreachable): frames pass without a pose - pictures and
    detections keep working, but nothing can be targeted. A shorter gap closes the gate (we cannot know the arm is still).
"""
import math
import threading
import time

import numpy as np

STILL_S = 0.3              # the arm must have been still this long before the frame
QD_MAX = 0.01              # rad/s: "speed ~0"
Q_SPREAD_MAX = math.radians(0.05)       # the joints may not move more than this over the window
TCP_SPREAD_MAX = 0.0003                 # m
COVER_S = 0.1              # the samples must cover the window to within this
LOST_S = 2.0               # no robot reading for this long = no robot position (a plain camera again)


def stillness(samples, t_end, still_s=STILL_S):
    """-> (True, "") if the samples show the arm standing over [t_end - still_s, t_end], else (False, why)."""
    if not samples:
        return False, "no robot pose"
    if samples[0]["t"] > t_end - still_s + COVER_S or samples[-1]["t"] < t_end - COVER_S:
        return False, "not enough robot readings yet"
    if max(abs(v) for s in samples for v in s["qd"]) > QD_MAX:
        return False, "moving"
    q = np.array([s["q"] for s in samples])
    p = np.array([s["tcp"][:3] for s in samples])
    if float((q.max(axis=0) - q.min(axis=0)).max()) > Q_SPREAD_MAX or float((p.max(axis=0) - p.min(axis=0)).max()) > TCP_SPREAD_MAX:
        return False, "moving"
    return True, ""


class PosedFrame:
    """A camera frame + where the robot's flange was when it was taken. Everything else is the frame's own."""

    def __init__(self, frame, sample):
        self._f = frame
        self.flange = None
        self.tcp_offset = None
        self.q = None
        if sample is not None:
            from ..viewpose import flange_matrix
            self.flange = flange_matrix(sample["tcp"], sample["offset"])
            self.tcp_offset = list(sample["offset"])
            self.q = list(sample["q"])

    def __getattr__(self, name):
        return getattr(self._f, name)


class StillGate:
    """Same reading methods as the camera (newest / wait_new / alive; everything else is the camera's own)."""

    def __init__(self, cam, pose, clock=time.time, still_s=STILL_S):
        self._cam, self.pose, self._clock, self.still_s = cam, pose, clock, still_s
        self._cv = threading.Condition()
        self._good = None
        self._stop = threading.Event()
        self._thread = None
        self._was_still = False
        self.still_since_seq = 0            # the first still frame after the latest movement (older detections are another view)

    def start(self):
        self._thread = threading.Thread(target=self._run, name="still-gate", daemon=True)
        self._thread.start()
        return self

    def close(self):                                    # the gate only; the camera and the pose stream are closed by their owners
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2.0)

    def feed(self, f):
        """One camera frame: pass it (with its pose) if the arm was still when it was taken."""
        if not self._have_pose():                               # no robot: plain camera
            wrapped = PosedFrame(f, None)
        else:
            window = self.pose.samples(f.t - self.still_s, f.t + 0.02)
            ok, _why = stillness(window, f.t, self.still_s)
            if not ok:
                self._was_still = False
                return False
            wrapped = PosedFrame(f, window[-1])
        with self._cv:
            if not self._was_still:
                self.still_since_seq = f.seq
            self._was_still = True
            self._good = wrapped
            self._cv.notify_all()
        return True

    def _have_pose(self):
        s = None if self.pose is None else self.pose.latest_sample()
        return s is not None and self._clock() - s["t"] <= LOST_S

    def _run(self):
        seq = 0
        while not self._stop.is_set():
            f = self._cam.wait_new(seq, timeout=1.0)
            if f is None:
                continue
            seq = f.seq
            self.feed(f)

    def status(self):
        """Is the arm still NOW? -> {"still", "have_pose", "reason"}. Without a robot position: still (a plain camera)."""
        if not self._have_pose():
            return {"still": True, "have_pose": False, "reason": getattr(self.pose, "error", "") or "no robot pose"}
        now = self._clock()
        ok, why = stillness(self.pose.samples(now - self.still_s - 0.02, None), now - 0.02, self.still_s)
        return {"still": ok, "have_pose": True, "reason": why}

    def current_sample(self):
        return None if self.pose is None else self.pose.latest_sample()

    def moved_since(self, f, mm=1.0, deg=0.2):
        """Is the arm somewhere else now than when frame `f` was taken? (True also when we cannot know.)"""
        s = self.current_sample()
        if s is None or getattr(f, "flange", None) is None:
            return True
        from ..viewpose import flange_matrix, pose_differs
        return pose_differs(f.flange, flange_matrix(s["tcp"], s["offset"]), mm, deg)

    # -- the camera's own interface
    def newest(self):
        with self._cv:
            return self._good

    def wait_new(self, after_seq, timeout=3.0):
        with self._cv:
            self._cv.wait_for(lambda: (self._good is not None and self._good.seq > after_seq) or self._stop.is_set(), timeout)
            g = self._good
            return g if g is not None and g.seq > after_seq else None

    def alive(self):
        return self._cam.alive()

    def __getattr__(self, name):                        # fps, error, describe(), ...
        if name.startswith("_"):
            raise AttributeError(name)
        return getattr(self._cam, name)
