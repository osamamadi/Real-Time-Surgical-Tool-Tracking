"""A whole fake lab on localhost, so the integrated pipeline can be run end to end without any hardware:

    KinematicRobot   the REAL v9 URScript (robot/versions/v9) on a fake arm with the UR3e's nominal kinematics, talking to the PC over real
                     sockets (robot link + STOP channel)
    FakeRtde         RTDE outputs (joints, speeds, TCP, TCP offset) of that arm, for the real RtdePose client
    SceneCamera      a wrist camera that renders tools lying on the table (given in BASE millimetres) from wherever the arm is
    (FakeDashboard   the robot's status server: or_dashboard/tests/helpers.py)

Used by test_v10_integration.py and by the browser check:

    .venv\\Scripts\\python -m or_dashboard.tests.fake_stack --port 8790 --calib <data\\calib, read only> --weights <surgical_v2_best.pt>
        --picture <color.png> [--live] [--rotate] [--jaw-axis x]

Nothing here can reach a real robot: every address is 127.0.0.1.
"""
import argparse
import json
import math
import os
import queue
import select
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time

import cv2
import numpy as np

from or_dashboard import grasp as G
from or_dashboard import viewpose as V
from or_dashboard.camera import usb_camera as U
from or_dashboard.detector import Detected
from robot.tcp_offset import flange_pose, matrix_to_rotvec, pose_to_matrix, rotvec_to_matrix
from robot.tests.test_motion_v9 import CAP_Q, CAPTURE_TCP, REF, Rig, set_const
from robot.tests.urscript_fake import FakeGripper, Halt, P, ThreadKilled, interpolate_pose
from robot.tools import ur3e_ik as K

ON = set_const("ROTATE_OK", "ROTATE_OK = False", "ROTATE_OK = True")     # only ever on the FAKE robot's copy of the script


def home_of(version):
    """What belongs to a script's HOME, read from the script itself: {"CAP_Q", "REF", "TCP_ERR" (m)}."""
    import re
    from or_dashboard import paths
    with open(os.path.join(paths.REPO, "robot", "versions", version, "setup.script"), encoding="utf-8") as f:
        s = f.read()
    one = lambda n: float(re.search(r"^global %s\s*=\s*(-?[\d.]+)" % n, s, re.M).group(1))                       # noqa: E731
    return {"CAP_Q": [float(v) for v in re.search(r"^global CAP_Q\s*=\s*\[([^\]]*)\]", s, re.M).group(1).split(",")], "REF": [one("REF_R" + a) for a in "XYZ"],
            "TCP_ERR": (one("TCP_ERR_X"), one("TCP_ERR_Y"))}


def stand_at(test, version):
    """For this test the fake arm's HOME and REF are those of that script (the fakes' own constants are the old HOME's)."""
    from unittest import mock
    h = home_of(version)
    for name in ("CAP_Q", "REF"):
        p = mock.patch.object(sys.modules[__name__], name, h[name])
        p.start()
        test.addCleanup(p.stop)
    return h


def tcp_error_edit(err_m, then=None):
    """The fake robot's script with TCP_ERR_X / _Y set (and `then` applied first)."""
    ex = set_const("TCP_ERR_X", "TCP_ERR_X = 0.0", "TCP_ERR_X = %r" % float(err_m[0]))
    ey = set_const("TCP_ERR_Y", "TCP_ERR_Y = 0.0", "TCP_ERR_Y = %r" % float(err_m[1]))

    def edit(name, text):
        if then:
            text = then(name, text)
        return ey(name, ex(name, text))
    return edit


# ------------------------------------------------------------------------------------------------ what the gripper does to the tools
def turn_of(tcp):
    """How far a TCP pose (rotation vector at [3:6]) is turned about the table normal from the reference orientation (deg)."""
    R = rotvec_to_matrix(list(tcp[3:6])) @ rotvec_to_matrix(REF).T
    return math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))


def _rz2(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


class WorldGripper(FakeGripper):
    """Closing on a tool near the fingertips takes it off the table; opening puts it down where the fingers are, turned as the gripper
    turned since. tip_err_m: how far the real fingertips are from the TCP (at REF). slippery: it "grips" but the tool stays behind."""

    def __init__(self, robot):
        super().__init__()
        self.robot, self.camera, self.held, self.slippery, self.table_z = robot, None, None, False, -14.14
        self.tip_err_m = (0.0, 0.0)
        self.slips = []                              # per good pick: None or ("lift" | "carry", None = falls under the hand | (x, y) world mm | "gone")
        self._slip = None
        self.real_floor_mm = None                    # how high the tray's floor REALLY is above the table (None: heights do not matter, as before)
        self.surprises = []                          # what the next closings do instead: "miss", "caught_more" or "" (as usual)
        self.jaw_deg = math.degrees(math.atan2(*G.jaw_direction(REF, "x")[1::-1]))                           # the closing line at REF (base frame): a round box is pushed to the middle of the fingers along it

    def jaw(self):
        tcp = list(self.robot.tcp)
        return np.array(tcp[:2]) * 1000.0 + (_rz2(turn_of(tcp)) @ np.array(self.tip_err_m)) * 1000.0

    def reaches(self, tool, tip_mm):
        """Do the fingertips, tip_mm above the table, close beside this tool or above it? Thin tools are 4 mm thick, the round box is tall."""
        if self.real_floor_mm is None:
            return True
        x, y = tool.xy
        floor = self.real_floor_mm if -445.0 < x < -120.0 and -245.0 < y < 30.0 else 0.0
        return tip_mm - floor <= (30.0 if tool.cls in ROUND else tool.thick)

    def follow(self):
        """Called while the arm moves: does the held tool slip out here? The fingers then close all the way."""
        if self.held is None or self._slip is None:
            return
        when, where = self._slip
        x, y, z = (1000.0 * v for v in list(self.robot.tcp)[:3])
        if (when == "lift" and z > self.table_z + 50.0) or (when == "carry" and z > self.table_z + 80.0 and (y < 20.0 or x > -200.0)):
            t, self.held, self._slip = self.held[0], None, None
            if where != "gone":
                at = self.jaw() if where is None else where
                self.camera.tools = self.camera.tools + [Tool(t.cls, at[0], at[1], t.deg, t.thick, t.tips)]
            self.pos, self.object_at = 230, None

    def stops_at(self, tool):
        """The position the fingers stop at on this tool (robot script v12 looks at it: "caught more than one")."""
        if not self.robot.by_width:
            return 153
        if tool.cls in ROUND:
            return int(230 - 227 * ROUND[tool.cls] / 85.0)
        return int(230 - 227 * (BARS[tool.cls][1] if tool.cls in BARS else 9.0) / 85.0)

    def set(self, line):
        words = line.split()
        v = {words[i]: int(words[i + 1]) for i in range(1, len(words), 2)}
        if self.camera is not None and v.get("POS") == 255:
            jaw, tip = self.jaw(), self.robot.tcp[2] * 1000.0 - self.table_z
            low = tip < 45.0
            best = None
            for t in self.camera.tools:
                a, b = t.base(0.0), t.base(F_length(t.cls))
                k = max(0.0, min(1.0, float((jaw - a) @ (b - a) / max(1e-9, float((b - a) @ (b - a))))))
                d = float(np.linalg.norm(jaw - (a + k * (b - a))))
                if low and d < 14.0 and self.reaches(t, tip) and (best is None or d < best[0]):
                    best = (d, t)
            surprise = self.surprises.pop(0) if self.surprises and low else ""
            if best is None or surprise == "miss":
                self.object_at = None
            elif surprise == "caught_more":                  # much wider than one tool: the robot opens again
                self.object_at = 90
            else:
                self.object_at = self.stops_at(best[1])
                if not self.slippery:
                    t = best[1]
                    if t.cls in ROUND:
                        a = math.radians(self.jaw_deg + turn_of(self.robot.tcp))
                        d = np.array([math.cos(a), math.sin(a)])
                        t = Tool(t.cls, *(np.array(t.xy) - d * float((np.array(t.xy) - jaw) @ d)), t.deg, t.thick)
                    self.held = (t, np.array(t.xy) - jaw, turn_of(self.robot.tcp))
                    self._slip = self.slips.pop(0) if self.slips else None
                    self.camera.tools = [x for x in self.camera.tools if x is not best[1]]
        if self.camera is not None and v.get("POS", 255) < 225 and self.held is not None:        # (v12 opens only partly)
            t, offset, turn = self.held
            delta = turn_of(self.robot.tcp) - turn
            xy = self.jaw() + _rz2(delta) @ offset
            self.camera.tools = self.camera.tools + [Tool(t.cls, xy[0], xy[1], (t.deg + delta) % 360.0, t.thick, t.tips)]
            self.held = None
        super().set(line)


# ------------------------------------------------------------------------------------------------ the robot
class KinematicRobot(Rig):
    """The v9 script on nominal UR3e kinematics: joints, forward and inverse kinematics are the real robot's (to about 1-2 mm), a movel is a
    straight line with the orientation turned the shortest way, and the two PC connections are real sockets."""

    def __init__(self, pc_port, stop_port, step_s=0.0, edit=None, start_tcp=CAPTURE_TCP, at_capture_joints=False, version="v10", back=False):
        """at_capture_joints: stand at exactly CAP_Q (the TCP is then where the nominal kinematics put it, about 1 mm from start_tcp).
        back: W3_BACK as v12 ships it, and the arm stands there too (wrist 3 one turn less)."""
        super().__init__([], step_s=step_s, edit=edit, heartbeat=False, start_tcp=start_tcp, port=pc_port, version=version, back=back)
        self.by_width = version not in ("v9", "v10", "v11")
        self._klock = threading.RLock()
        self.gripper = WorldGripper(self)
        if at_capture_joints:
            self.q = list(CAP_Q[:5]) + [CAP_Q[5] - (2 * math.pi if back else 0.0)]
            self.tcp = self.get_forward_kin(CAP_Q)
        else:
            self.q = list(K.solve(self._flange_of(P(start_tcp)), np.array(CAP_Q))[0])
        self._q_for = list(self.tcp)
        self.ik_fn = lambda pose, qnear: self._ik(pose, qnear)[0]
        self.ik_ok = lambda pose, tol=None: self._ik(pose, self.q)[1]
        self.stop_port = stop_port
        self.gripper.object_at = 153                 # without a world (camera None): something is between the jaws when they close
        self.run_thread = threading.Thread(target=self.run, daemon=True, name="fake-robot")
        self.bridge = threading.Thread(target=self._bridge, daemon=True, name="fake-robot-stop")

    # ---- kinematics (metres, rotation vectors)
    def _off(self):
        return pose_to_matrix(list(self.offset) + [0.0, 0.0, 0.0])

    def _flange_of(self, pose):
        return pose_to_matrix(list(pose)) @ np.linalg.inv(self._off())

    def _ik(self, pose, qnear):
        if self.by_width:                            # v12: all solutions, the nearest one (the iterative solver may end anywhere after a half turn)
            q = K.nearest(list(pose), np.array(qnear, float), list(self.offset) + [0.0, 0.0, 0.0])
            if q is None:
                return list(qnear), False
            return [float(a + 2 * math.pi * round((b - a) / (2 * math.pi))) for a, b in zip(q, qnear)], True
        q, ok = K.solve(self._flange_of(pose), np.array(qnear, float))
        return list(q), ok

    def get_forward_kin(self, q, tcp=None):
        T = flange_pose(np.array(q, float)) @ self._off()
        return P([float(v) for v in T[:3, 3]] + [float(v) for v in matrix_to_rotvec(T[:3, :3])])

    def joints(self):
        with self._klock:
            if list(self.tcp) != self._q_for:
                q, ok = self._ik(self.tcp, self.q)
                if ok:
                    self.q = q
                self._q_for = list(self.tcp)
            return list(self.q)

    def teleport(self, tcp):
        """Somebody moved the arm by hand (freedrive)."""
        with self._klock:
            self.tcp = P(tcp)
        self.joints()

    def _travel(self, to):
        start = P(self.tcp)
        self.gripper.follow()
        if self.step_s <= 0:
            for i in range(1, 11):                               # follow the joints along the way, also when instant
                self.tcp = interpolate_pose(start, P(to), i / 10.0)
                self.joints()
                self.gripper.follow()
            return
        me = threading.get_ident()
        self._stopped.discard(me)
        self._movers.add(me)
        try:
            for i in range(1, 11):
                self._check_killed()
                if me in self._stopped:
                    return
                time.sleep(self.step_s)
                self._check_killed()
                if me in self._stopped:
                    return
                self.tcp = interpolate_pose(start, P(to), i / 10.0)
                self.joints()
                self.gripper.follow()
        finally:
            self._movers.discard(me)

    def movej(self, q, a, v):
        before = len(self.stopls)
        super().movej(q, a, v)
        if len(self.stopls) == before:                          # it arrived: exactly these joints (not just a pose that has them)
            with self._klock:
                self.q, self._q_for = list(q), list(self.tcp)

    # ---- the two sockets
    def socket_read_string(self, name, prefix, suffix, timeout):
        if name == "stop":                                      # blocks a little, as on the robot (the PC beats every 0.25 s)
            if self.shutdown:
                raise ThreadKilled()
            self._check_killed()
            try:
                return self.stop_in.get(timeout=0.1)
            except queue.Empty:
                return ""
        if name == "pc" and self.sock:                           # poll, never block the program while the motion thread runs
            end = time.time() + (timeout if timeout and timeout > 0 else 3600.0)
            while b">" not in self.buf:
                if self.shutdown:
                    raise Halt()
                ready, _, _ = select.select([self.sock], [], [], max(0.0, min(0.02, end - time.time())))
                if ready:
                    try:
                        chunk = self.sock.recv(1024)
                    except OSError:
                        raise Halt()
                    if not chunk:
                        raise Halt()
                    self.buf += chunk
                elif time.time() >= end:
                    return ""
            head, self.buf = self.buf.split(b">", 1)
            text = head.split(b"<", 1)[1].decode()
            self.log.append("-> " + text)
            return text
        return super().socket_read_string(name, prefix, suffix, timeout)

    def _bridge(self):
        conn = None
        while not self.shutdown and conn is None:
            try:
                conn = socket.create_connection(("127.0.0.1", self.stop_port), timeout=1.0)
            except OSError:
                time.sleep(0.1)
        if conn is None:
            return
        buf, sent = b"", 0
        with conn:
            while not self.shutdown:
                try:
                    while sent < len(self.stop_out):
                        conn.sendall((self.stop_out[sent] + "\n").encode())
                        sent += 1
                    ready, _, _ = select.select([conn], [], [], 0.02)
                    if ready:
                        chunk = conn.recv(256)
                        if not chunk:
                            return
                        buf += chunk
                        while b">" in buf:
                            head, buf = buf.split(b">", 1)
                            self.stop_in.put(head.split(b"<", 1)[-1].decode())
                except OSError:
                    return

    def start(self):
        self.run_thread.start()
        self.bridge.start()
        return self

    def stop(self):
        self.shutdown = True
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.run_thread.join(3.0)


# ------------------------------------------------------------------------------------------------ RTDE outputs of that arm
class FakeRtde(threading.Thread):
    def __init__(self, robot, port=0, hz=60.0):
        super().__init__(daemon=True, name="fake-rtde")
        self.robot, self.period = robot, 1.0 / hz
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(2)
        self.srv.settimeout(0.2)
        self.port = self.srv.getsockname()[1]
        self.done = False

    @staticmethod
    def _pack(ptype, payload):
        return struct.pack(">HB", 3 + len(payload), ptype) + payload

    def run(self):
        while not self.done:
            try:
                conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                self._serve(conn)
            except (OSError, ConnectionError, struct.error):
                pass
            finally:
                conn.close()

    def _serve(self, conn):
        conn.settimeout(5.0)

        def exactly(n):
            data = b""
            while len(data) < n:
                chunk = conn.recv(n - len(data))
                if not chunk:
                    raise ConnectionError("closed")
                data += chunk
            return data

        while True:                                              # the three set-up packets
            size, ptype = struct.unpack(">HB", exactly(3))
            exactly(size - 3)
            if ptype == 86:
                conn.sendall(self._pack(86, b"\x01"))
            elif ptype == 79:
                conn.sendall(self._pack(79, b"\x01DOUBLE,VECTOR6D,VECTOR6D,VECTOR6D,VECTOR6D"))
            elif ptype == 83:
                conn.sendall(self._pack(83, b"\x01"))
                break
        q_prev, t_prev = self.robot.joints(), time.time()
        while not self.done:
            time.sleep(self.period)
            q, now = self.robot.joints(), time.time()
            qd = [(a - b) / max(1e-3, now - t_prev) for a, b in zip(q, q_prev)]
            q_prev, t_prev = q, now
            data = b"\x01" + struct.pack(">d", now) + b"".join(struct.pack(">6d", *v) for v in (
                q, qd, list(self.robot.tcp), list(self.robot.offset) + [0.0, 0.0, 0.0]))
            conn.sendall(self._pack(85, data))

    def close(self):
        self.done = True
        self.srv.close()


# ------------------------------------------------------------------------------------------------ tools on the table, seen by the wrist camera
# mm in the tool's own frame: x along the tool from its ring end, y across
SCISSORS = {"scissors_small": {"L": 128.0, "ring_c": 14.0, "ring_dy": 11.0, "ring_r": 13.0, "hole_r": 7.5, "shank": 4.5, "apex": None},
            "scissors_large": {"L": 164.0, "ring_c": 16.0, "ring_dy": 24.0, "ring_r": 17.0, "hole_r": 11.0, "shank": 4.0, "apex": 66.0}}
ROUND = {"round box": 57.0}                                       # diameter
BARS = {"tweezers": (120.0, 9.0), "stick": (150.0, 7.0), "scissors": (110.0, 14.0)}
BG, DARK, FACE = (128, 128, 128), (55, 55, 55), (95, 95, 95)


def F_length(cls):
    return 0.0 if cls in ROUND else SCISSORS.get(cls, {}).get("L") or BARS.get(cls, (50.0,))[0]


class Tool:
    def __init__(self, cls, x, y, deg, thick=4.0, tips=False):
        """tips: drawn with its real ends, not as a plain bar: tweezers with a joined end (x = 0) and two open arms, stick and
        scissors with a thicker handle end."""
        self.tips = bool(tips)
        self.cls, self.xy, self.deg, self.thick = cls, (float(x), float(y)), float(deg), float(thick)

    def base(self, x_mm, y_mm=0.0):
        """A point of the tool's own frame (x from the ring end) -> base (x, y) mm."""
        L = F_length(self.cls)
        a = math.radians(self.deg)
        d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        return np.array(self.xy) + d * (x_mm - L / 2.0) + n * y_mm


def _circle(cx, cy, r, n=40):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def render(tools, T, intr, table_z):
    """-> (colour picture, depth picture, [(tool, mask)]) as the camera at T_base_cam = T sees them. Masks are FILLED (like a YOLO mask: the
    finger-ring holes count as tool); the picture and the depth show the table through the holes."""
    w, h = int(intr["width"]), int(intr["height"])
    color = np.full((h, w, 3), BG, np.uint8)
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    rz = (np.stack([(u - intr["ppx"]) / intr["fx"], (v - intr["ppy"]) / intr["fy"], np.ones_like(u)], axis=2) @ T[:3, :3].T)[:, :, 2]
    depth = (table_z - T[2, 3]) / rz
    out = []
    for t in tools:
        z = table_z + t.thick

        def px(pts):
            return np.array([np.round(G.pixel_of([*t.base(*p), z], T, intr)) for p in pts], np.int32)

        def fill(img, pts, col):
            cv2.fillPoly(img, [px(pts)], col)
        mask, holes = np.zeros((h, w), np.uint8), np.zeros((h, w), np.uint8)
        if t.cls in SCISSORS:
            s = SCISSORS[t.cls]
            L, rc, dy, ap = s["L"], s["ring_c"], s["ring_dy"], s["apex"]
            for sg in (-1, 1):
                fill(color, _circle(rc, sg * dy, s["ring_r"]), DARK)
                fill(mask, _circle(rc, sg * dy, s["ring_r"]), 1)
                fill(holes, _circle(rc, sg * dy, s["hole_r"]), 1)
            if ap is None:
                body = [(rc, -s["shank"]), (L, -s["shank"] * 0.8), (L, s["shank"] * 0.8), (rc, s["shank"])]
                fill(mask, body, 1)
                fill(color, body, FACE)
            else:                                                                   # open handles: two bars meet at the apex, air between
                fill(mask, [(rc, -dy), (34, -10), (ap, -3.5), (ap, 3.5), (34, 10), (rc, dy)], 1)
                for sg in (-1, 1):
                    fill(color, [(rc, sg * dy - 2.25), (34, sg * 8 - 2.25), (ap, sg * 2.5 - 2.25), (ap, sg * 2.5 + 2.25), (34, sg * 8 + 2.25),
                                 (rc, sg * dy + 2.25)], DARK)
                blade = [(ap, -4.0), (L, -3.5), (L, 3.5), (ap, 4.0)]
                fill(mask, blade, 1)
                fill(color, blade, FACE)
                fill(holes, [(38, -5.0), (38, 5.0), (ap - 3, 1.5), (ap - 3, -1.5)], 1)
            color[holes > 0] = BG
        elif t.cls in ROUND:
            fill(mask, _circle(0.0, 0.0, ROUND[t.cls] / 2.0), 1)
            fill(color, _circle(0.0, 0.0, ROUND[t.cls] / 2.0), DARK)
        else:
            L, W = BARS[t.cls]
            bodies = [[(0, -W / 2), (L, -W / 2), (L, W / 2), (0, W / 2)]]
            if t.tips and t.cls != "tweezers":
                hw, hl = {"stick": (5.5, 60.0), "scissors": (17.0, 24.0)}[t.cls]
                bodies.append([(0, -hw), (hl, -hw), (hl, hw), (0, hw)])
            elif t.tips:
                bodies = [[(0, -W / 2), (50, -W / 2), (50, W / 2), (0, W / 2)]] + [[(45, 0.0), (45, s * W / 2), (L, s * 11.0), (L, s * 8.0)] for s in (-1, 1)]
            for body in bodies:
                fill(mask, body, 1)
                fill(color, body, DARK)
        solid = (mask > 0) & (holes == 0)
        depth = np.where(solid, (z - T[2, 3]) / rz, depth)
        out.append((t, mask > 0))
    return color, np.clip(np.round(depth), 0, 65535).astype(np.uint16), out


class SceneCamera:
    """The wrist camera of the fake arm (usb_camera's interface). true_T_fc: the camera's REAL transform to the flange (mm) - in the TCP
    error tests it differs from the calibration's by exactly the error the hand-eye calibration absorbed."""
    fps, error, replay = 30.0, "", False

    def __init__(self, robot, true_T_fc, intr, table_z, tools):
        self.robot, self.T_fc, self.intr, self.table_z, self.tools = robot, true_T_fc, dict(intr), table_z, tools
        self.seq, self._cache = 0, (None, None)
        self.cloth = None                            # (the tray's 4 corners in the world, mm; how high its cloth lies above the table, mm): only in the depth picture

    def T(self, tcp=None):
        return V.flange_matrix(list(self.robot.tcp if tcp is None else tcp), list(self.robot.offset) + [0.0, 0.0, 0.0]) @ self.T_fc

    def look(self):
        key = (tuple(round(v, 4) for v in self.robot.tcp), tuple((t.cls, t.xy, t.deg) for t in self.tools))
        if self._cache[0] != key:
            color, depth, out = render(self.tools, self.T(), self.intr, self.table_z)
            if self.cloth is not None:
                T, m = self.T(), np.zeros(depth.shape, np.uint8)
                cv2.fillPoly(m, [np.int32([np.round(G.pixel_of([p[0], p[1], self.table_z], T, self.intr)) for p in self.cloth[0]])], 1)
                depth = np.where((m > 0) & (depth > 0), depth - int(round(self.cloth[1])), depth).astype(np.uint16)
            self._cache = (key, (color, depth, out))
        return self._cache[1]

    def detections(self):
        _c, _d, masks = self.look()
        out = []
        for t, m in masks:
            ys, xs = m.nonzero()
            if xs.size < 150:
                continue
            out.append(Detected(0, t.cls, 0.95, [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], [], m))
        return out

    def _frame(self):
        color, depth, _m = self.look()
        return U.UsbFrame(color, depth, time.time(), self.seq, dict(self.intr))

    def newest(self):
        return self._frame()

    def wait_new(self, after_seq, timeout=3.0):
        time.sleep(0.03)
        self.seq = max(self.seq, after_seq) + 1
        return self._frame()

    def alive(self):
        return True

    def page_url(self):
        return ""

    def describe(self):
        return {"camera": "Intel RealSense D415 (fake)", "usb": "2.1", "has_depth": True}

    def close(self):
        pass


class SceneDetector:
    """The model's stand-in for rendered tools."""
    crop, conf, bench_ms, crop_warning = None, 0.35, None, ""

    def __init__(self, camera):
        self.camera = camera

    def info(self):
        names = ["stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers"]
        return {"name": "fake scene (no model)", "loaded": True, "classes": names, "known": names, "warning": "", "error": "",
                "conf": 0.35, "crop": None, "weights": None}

    def detect(self, bgr):
        out = self.camera.detections()
        for d in out:
            cnts, _ = cv2.findContours(d.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            d.polygon = [[int(x), int(y)] for x, y in max(cnts, key=cv2.contourArea)[:, 0, :]]
        return out


class PictureCamera(SceneCamera):
    """A saved real picture (colour + depth) as the camera: what it 'sees' does not change with the arm's pose."""

    def __init__(self, color_path):
        folder = os.path.dirname(color_path)
        self.color = cv2.imread(color_path)
        depth = os.path.join(folder, "depth_mm.png")
        self.depth = cv2.imread(depth, cv2.IMREAD_UNCHANGED) if os.path.isfile(depth) else None
        with open(os.path.join(folder, "intrinsics.json"), encoding="utf-8") as f:
            self.intr = json.load(f)
        self.seq = 0

    def _frame(self):
        return U.UsbFrame(self.color, self.depth, time.time(), self.seq, dict(self.intr))


# ------------------------------------------------------------------------------------------------ the browser check: the real dashboard on fakes
def calib_copy(src, jaw_axis=None, rotate=False, into=None):
    """A private copy of the calibration (the source is only read). jaw_axis / rotate: offline settings, written into the COPY only."""
    d = into or tempfile.mkdtemp(prefix="v10_calib_")
    for name in ("hand_eye.json", "capture_pose.json", "reach_map.json", "tray_position.json", "tray_slots.json"):
        p = os.path.join(src, name)
        if os.path.isfile(p):
            shutil.copy2(p, os.path.join(d, name))
    if jaw_axis:
        with open(os.path.join(d, "grasp.json"), "w", encoding="utf-8") as f:
            json.dump({"jaw_axis": jaw_axis}, f)
    if rotate:
        with open(os.path.join(d, "orientation.json"), "w", encoding="utf-8") as f:
            json.dump({"rotate": True}, f)
    return d


DEMO_TOOLS = (("scissors_small", -300.0, 170.0, 132.0), ("tweezers", -260.0, 80.0, 60.0))          # base mm, heading deg
DEMO_TRAY = (("stick", -380.0, -95.0, 92.0), ("tweezers", -290.0, -95.0, 88.0), ("scissors", -210.0, -95.0, 100.0))       # --tray
DEMO_AUTO = (("stick", -385.0, 235.0, 80.0, 4.0, True), ("tweezers", -350.0, 240.0, 90.0, 4.0, True), ("scissors", -310.0, 250.0, 270.0, 4.0, True),
             ("scissors_small", -262.0, 250.0, 90.0), ("scissors_large", -198.0, 255.0, 90.0), ("round box", -130.0, 260.0, 0.0))       # --auto
DEMO_DESTINATIONS = {"scissors_small": [{"x_mm": -340.0, "y_mm": 90.0, "axis_deg": 90.0}],
                     "tweezers": [{"x_mm": -230.0, "y_mm": 215.0, "axis_deg": 90.0}]}


def at_fake_capture(calib, robot):
    """In the COPY: the capture pose's TCP is where the fake (nominal) arm really stands at CAP_Q. -> (T_base_cam, intrinsics, table z)."""
    with open(os.path.join(calib, "hand_eye.json"), encoding="utf-8") as f:
        doc = json.load(f)
    tcp = [float(v) for v in robot.tcp]
    doc["capture_pose"] = dict(doc["capture_pose"], tcp_pose=tcp)
    doc.pop("T_flange_cam", None)
    for name, new in (("hand_eye.json", doc), ("capture_pose.json", doc["capture_pose"])):
        with open(os.path.join(calib, name), "w", encoding="utf-8") as f:
            json.dump(new, f)
    return np.array(doc["T_base_cam"], float), doc["intrinsics"], float(doc["table_z_mm"]), tcp


def main(argv=None):
    from or_dashboard import __main__ as M
    from or_dashboard.tests.helpers import FakeDashboard, free_port
    ap = argparse.ArgumentParser(description="The dashboard on a fake lab (127.0.0.1 only)")
    ap.add_argument("--port", type=int, default=8790)
    ap.add_argument("--calib", required=True, help="a data/calib folder: READ ONLY (copied)")
    ap.add_argument("--picture", help="a saved color.png as the camera; without it: rendered tools on a fake table that the fake gripper moves")
    ap.add_argument("--weights", required=True)
    ap.add_argument("--live", action="store_true", help="send commands to the FAKE robot")
    ap.add_argument("--tray", action="store_true", help="the newest robot script with the tools in the tray (use with --live --rotate)")
    ap.add_argument("--auto", action="store_true", help="six tools on the table for /auto (switches --tray --live --rotate on)")
    ap.add_argument("--rotate", action="store_true", help="gripper rotation on: PC copy of orientation.json AND the fake robot's ROTATE_OK")
    ap.add_argument("--jaw-axis", choices=("x", "y"), default="x", help="written into the private calibration copy only (FAKE fingers)")
    ap.add_argument("--step-s", type=float, default=0.12, help="the fake arm takes 10 x this per straight leg")
    ap.add_argument("--seconds", type=float, default=600.0, help="stop by itself after this long")
    a = ap.parse_args(argv)
    if a.auto:
        a.tray = a.live = a.rotate = True
    calib = calib_copy(a.calib, a.jaw_axis, a.rotate)
    data = tempfile.mkdtemp(prefix="v10_data_")
    ports = {k: free_port() for k in ("robot", "dash", "stop")}
    from robot import current
    err = (0.0009, -0.025)
    if a.tray:
        h = home_of(current.VERSION)
        globals().update(CAP_Q=h["CAP_Q"], REF=h["REF"])
        err = h["TCP_ERR"]
    dash = FakeDashboard(ports["dash"])
    dash.start()
    robot = KinematicRobot(ports["robot"], ports["stop"], step_s=a.step_s, edit=tcp_error_edit(err, ON) if a.tray else ON if a.rotate else None, at_capture_joints=True,
                           **(dict(version=current.VERSION, back=True) if a.tray else {}))
    T, intr, table_z, tcp = at_fake_capture(calib, robot)
    if a.rotate:
        with open(os.path.join(calib, "grasp.json"), "w", encoding="utf-8") as f:
            json.dump({"jaw_axis": a.jaw_axis, "jaw_axis_verified": True}, f)
    if a.picture:
        camera = PictureCamera(a.picture)
    else:
        with open(os.path.join(calib, "destinations.json"), "w", encoding="utf-8") as f:
            json.dump({} if a.tray else DEMO_DESTINATIONS, f)
        if a.tray:                                           # the calibration absorbed the fingertip error: the real camera stands that much further
            T = T.copy()
            T[:2, 3] += [1000.0 * v for v in err]
        true_fc = np.linalg.inv(V.flange_matrix(tcp, list(robot.offset) + [0.0, 0.0, 0.0])) @ T
        camera = SceneCamera(robot, true_fc, intr, table_z, [Tool(*t) for t in (DEMO_AUTO if a.auto else DEMO_TRAY if a.tray else DEMO_TOOLS)])
        robot.gripper.camera, robot.gripper.table_z = camera, table_z
        robot.gripper.tip_err_m = err if a.tray else (0.0, 0.0)
    rtde = FakeRtde(robot)
    rtde.start()
    M.open_camera = lambda args: camera
    args, app, httpd, cam, log = M.build(
        ["--robot-ip", "127.0.0.1", "--robot-port", str(ports["robot"]), "--dash-port", str(ports["dash"]), "--stop-port", str(ports["stop"]),
         "--rtde-port", str(rtde.port), "--port", str(a.port), "--data", data, "--calib-dir", calib,
         "--capture-pose", os.path.join(calib, "capture_pose.json"), "--no-pose-gate", "--weights", a.weights,
         "--usb-root", os.path.join(data, "raw")] + (["--live"] if a.live else []))
    if not a.picture:                       # rendered tools: their masks stand in for the model (the real one was trained on real tools)
        app.loop.detector = app.detector = SceneDetector(camera)
    app.loop.start()
    app.robot.start()
    app.gripper.start()
    time.sleep(0.3)
    robot.start()
    for line in M.banner(args, app):
        print(line, flush=True)
    print("FAKE LAB ready on http://127.0.0.1:%d/ (robot: a fake one; nothing leaves this PC)" % a.port, flush=True)
    threading.Timer(a.seconds, os._exit, (0,)).start()
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main())
