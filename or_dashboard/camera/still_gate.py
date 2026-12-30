"""still_gate.py - eye-in-hand from ANY pose: a picture counts for detection, 3D and targets only if the arm stood still while it was taken.

    StillGate(camera, pose)   passes on only frames taken while the arm was STILL: every joint speed ~0 for the last 300 ms before the frame and
                              the pose unchanged during that time. Each passed frame carries the robot's flange pose at that moment
                              (frame.flange: 4x4 mm, frame.tcp_offset), so T_base_cam = flange @ T_flange_cam.
    While the arm moves the last still frame stays (the page shows the live camera separately, with a "moving" badge).

    FIXED CAPTURE-POSE mode (the default, capture_q_deg given): a picture ALSO has to be taken AT the capture pose (every joint within
    CAPTURE_TOL_DEG, whole turns ignored); without a robot position nothing passes. The any-pose mode (--any-pose) is experimental.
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
CAPTURE_TOL_DEG = 0.1      # fixed mode: every joint this close to the capture pose (HOME ends within 0.02)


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

    def __init__(self, cam, pose, clock=time.time, still_s=STILL_S, capture_q_deg=None, also_q_deg=()):
        self._cam, self.pose, self._clock, self.still_s = cam, pose, clock, still_s
        self.capture_q_deg = None if capture_q_deg is None else [float(v) for v in capture_q_deg]
        self.also_q_deg = [[float(v) for v in q] for q in also_q_deg if q is not None]     # fixed mode: other official view poses
        self._cv = threading.Condition()
        self._good = None
        self._stop = threading.Event()
        self._thread = None
        self._was_still = False
        self._gap = False                   # the last frames were only without robot readings, nothing moved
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
        if not self._have_pose():                               # no robot: a plain camera (any-pose mode) or nothing (fixed mode)
            if self.capture_q_deg is not None:
                self._was_still = False
                return False
            wrapped = PosedFrame(f, None)
        else:
            window = self.pose.samples(f.t - self.still_s, f.t + 0.02)
            ok, why = stillness(window, f.t, self.still_s)
            if not ok or self._off_capture(window[-1])[0]:
                self._gap = (self._was_still or self._gap) and not ok and "readings" in why      # a busy PC, not a movement (checked when they come back)
                self._was_still = False
                return False
            wrapped = PosedFrame(f, window[-1])
        with self._cv:
            if not self._was_still and not (self._gap and self._stood_all_along(f.t)):
                self.still_since_seq = f.seq
            self._gap = False
            self._was_still = True
            self._good = wrapped
            self._cv.notify_all()
        return True

    def _stood_all_along(self, t):
        """After a short gap in the robot's readings: did the arm stand from the last good frame until t? Then the detections from before still count.
        (Without this, a gap every second threw away every detection: Auto waited 18 s at TRAY on 30 Dec 2026.)"""
        last = self._good
        if last is None or getattr(last, "q", None) is None or t - last.t > LOST_S:
            return False
        between = self.pose.samples(last.t - 0.05, t + 0.02)
        return bool(between) and max(abs(v) for s in between for v in s["qd"]) <= QD_MAX and all(
            max(abs(a - b) for a, b in zip(s["q"], last.q)) <= Q_SPREAD_MAX for s in between)

    def _off_capture(self, sample):
        """-> (True, "J4 is 0.69 deg off") if the sample is not at the capture pose (fixed mode), else (False, "")."""
        if self.capture_q_deg is None:
            return False, ""
        from .pose_gate import joint_diff
        for pose in self.also_q_deg:
            if max(abs(joint_diff(math.degrees(a), b)) for a, b in zip(sample["q"], pose)) <= CAPTURE_TOL_DEG:
                return False, ""
        d = [abs(joint_diff(math.degrees(a), b)) for a, b in zip(sample["q"], self.capture_q_deg)]
        worst = max(range(6), key=lambda i: d[i])
        return (True, "J%d is %.2f deg off the capture pose" % (worst + 1, d[worst])) if d[worst] > CAPTURE_TOL_DEG else (False, "")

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
        """Is the arm still NOW, and usable for targets? -> {"still", "have_pose", "at_pose", "reason"}. at_pose: always True in any-pose
        mode. Without a robot position: still (a plain camera), at_pose False in fixed mode."""
        fixed = self.capture_q_deg is not None
        if not self._have_pose():
            return {"still": True, "have_pose": False, "at_pose": not fixed, "reason": getattr(self.pose, "error", "") or "no robot pose"}
        now = self._clock()
        window = self.pose.samples(now - self.still_s - 0.02, None)
        ok, why = stillness(window, now - 0.02, self.still_s)
        off, why_off = self._off_capture(window[-1]) if ok else (False, "")
        return {"still": ok, "have_pose": True, "at_pose": not off, "reason": why or why_off}

    def passed_newest(self):
        """True if the last camera frame passed. False while the arm is away: detections from before are then not the current view,
        even in the instant after it arrives and before the first new frame is in."""
        return self._was_still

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
