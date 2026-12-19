"""A fake robot that RUNS our .script files (translated line by line to Python), with a fake arm, camera and
gripper. It tests the logic of the real script text; it is not a URScript compiler (PolyScope is the judge of that).
"""
import math
import os
import re
import socket
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "robot"))
from urscript_check import strip_comment                      # noqa: E402

DOWN = [0.0, 3.14159, 0.0]                  # tool pointing down
CAMERA = [0.0, -0.30, 0.30] + DOWN
ACTIVE_TCP = [0.025, 0.0, 0.2]              # the installation's active TCP (grip_cam_pen)


class Halt(Exception):
    pass


class P(list):
    def __str__(self):
        return "p[%s]" % ",".join("%.6g" % x for x in self)


# ------------------------------------------------------------------ translate
def to_python(text):
    out = []
    for raw in text.splitlines():
        line = strip_comment(raw)
        body = line.strip()
        if not body or body == "end":
            continue
        pad = line[:len(line) - len(line.lstrip(" "))]
        if body == "halt":
            body = "raise Halt()"
        body = re.sub(r"^global\s+", "", body)
        while True:                                            # p[...] -> P([...])
            m = re.search(r"\bp\[", body)
            if not m:
                break
            depth, i = 0, m.start() + 1
            while True:
                depth += {"[": 1, "]": -1}.get(body[i], 0)
                if depth == 0:
                    break
                i += 1
            body = body[:m.start()] + "P([" + body[m.end():i] + "])" + body[i + 1:]
        out.append(pad + body)
    return "\n".join(out) + "\n"


# ------------------------------------------------------------------ pose math (rotation vectors)
def _matrix(r):
    a = math.sqrt(sum(x * x for x in r))
    if a < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = (v / a for v in r)
    c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def _rotvec(m):
    c = max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return [0.0, 0.0, 0.0]
    if math.pi - a < 1e-3:
        v = [math.sqrt(max(0.0, (m[i][i] + 1) / 2)) for i in range(3)]
        k = v.index(max(v))
        v = [v[i] if i == k or m[k][i] >= 0 else -v[i] for i in range(3)]
        return [a * x for x in v]
    f = a / (2 * math.sin(a))
    return [f * (m[2][1] - m[1][2]), f * (m[0][2] - m[2][0]), f * (m[1][0] - m[0][1])]


def _apply(m, v):
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def pose_trans(a, b):
    ra, rb = _matrix(a[3:]), _matrix(b[3:])
    t = _apply(ra, b[:3])
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return P([a[i] + t[i] for i in range(3)] + _rotvec(r))


def pose_inv(a):
    back = [-x for x in a[3:]]
    return P([-x for x in _apply(_matrix(back), a[:3])] + back)


def interpolate_pose(a, b, k):
    return P([a[i] + (b[i] - a[i]) * k for i in range(6)])


def joints_of(tcp):
    """Fake arm: joints follow the TCP 1:1 enough for "am I at the camera pose"."""
    return [tcp[0] * 3, tcp[1] * 3, tcp[2] * 3, tcp[3], tcp[4], tcp[5]]


def fmt(x):
    if isinstance(x, float):
        return "%.6g" % x
    return str(x)


# ------------------------------------------------------------------ gripper (the Robotiq driver, port 63352)
class FakeGripper:
    def __init__(self):
        self.driver, self.act, self.sta, self.flt = True, 1, 3, 0
        self.pos, self.pre, self.obj = 3, 0, 3
        self.object_at = None                # position where something stops the closing fingers
        self.answers, self.takes, self.moving = True, True, 2
        self.sets, self._left = [], 0

    def get(self, name):
        if name == "OBJ" and self._left > 0:
            self._left -= 1
            return 0
        return {"ACT": self.act, "STA": self.sta, "FLT": self.flt, "POS": self.pos, "PRE": self.pre,
                "OBJ": self.obj}[name]

    def set(self, line):
        self.sets.append(line)
        words = line.split()
        assert words[0] == "SET"
        v = {words[i]: int(words[i + 1]) for i in range(1, len(words), 2)}
        if "POS" not in v or not self.takes:
            return
        self.pre, self._left = v["POS"], self.moving
        if self.object_at is not None and v["POS"] > self.object_at:
            self.pos, self.obj = self.object_at, 2
        else:
            self.pos, self.obj = max(3, min(228, v["POS"])), 3


# ------------------------------------------------------------------ the robot
class ScriptRobot:
    """Runs setup.script, then wait_cmd.script for ever, like test.urp. Commands come from a list (an item may
    also be a function, run at that moment: "somebody moved the arm") or from a TCP connection to `port`."""

    def __init__(self, version="v8", commands=(), port=None, camera=None, items=(), edit=None):
        folder = os.path.join(REPO, "robot", "versions", version)
        self.code = {}
        for name in ("setup", "wait_cmd", "collect", "report"):
            with open(os.path.join(folder, name + ".script"), encoding="utf-8") as f:
                text = f.read()
            if edit:                                          # e.g. a taught pose, or "the TCP is measured"
                text = edit(name, text)
            self.code[name] = compile(to_python(text), name + ".script", "exec")
        self.commands, self.port, self.sock, self.buf = list(commands), port, None, b""
        self.camera, self.items = P(camera or CAMERA), [P(i) for i in items]
        self.tcp = P([0.05, -0.28, 0.35] + DOWN)
        self.sent, self.moves, self.log, self.gripper, self.ik_ok = [], [], [], FakeGripper(), True
        self.offset, self.joint_bias, self.on_move = list(ACTIVE_TCP), [0.0] * 6, None

    # ---- the arm: self.tcp is the pose of the ACTIVE TCP; TCPs here only shift, they do not rotate
    def _shift(self, pose, offset, sign):
        d = _apply(_matrix(pose[3:]), offset[:3])
        return P([pose[i] + sign * d[i] for i in range(3)] + list(pose[3:]))

    def flange(self):
        return self._shift(self.tcp, self.offset, -1)

    def set_tcp(self, offset):
        flange = self.flange()
        self.offset = list(offset[:3])
        self.tcp = self._shift(flange, self.offset, 1)

    def get_forward_kin(self, q, tcp):
        return self._shift([q[0] / 3, q[1] / 3, q[2] / 3] + list(q[3:]), tcp, 1)

    def joints(self):
        return [v + b for v, b in zip(joints_of(self.flange()), self.joint_bias)]

    # ---- what the script calls
    def socket_open(self, ip, port, name):
        if name == "gripper":
            assert (ip, port) == ("127.0.0.1", 63352)
            return self.gripper.driver
        if self.port:
            self.sock = socket.create_connection(("127.0.0.1", self.port), timeout=10)
        return True

    def socket_send_line(self, text, name):
        if name == "gripper":
            self.gripper.set(text)
            return
        self.sent.append(text)
        if self.sock:
            self.sock.sendall((text + "\n").encode())

    def socket_read_string(self, name, prefix, suffix, timeout):
        if self.sock:
            while b">" not in self.buf:
                chunk = self.sock.recv(1024)
                if not chunk:
                    raise Halt()
                self.buf += chunk
            head, self.buf = self.buf.split(b">", 1)
            return head.split(b"<", 1)[1].decode()
        while self.commands:
            c = self.commands.pop(0)
            if callable(c):
                c(self)
                continue
            self.log.append("-> " + c)
            return c
        raise Halt()

    def socket_get_var(self, var, name):
        assert name == "gripper"
        return self.gripper.get(var)

    def socket_read_byte_list(self, number, name, timeout):
        assert (name, number) == ("gripper", 3)
        return [3, 97, 99, 107] if self.gripper.answers else [0, -1, -1, -1]

    def movel(self, pose, a, v):
        if self.on_move:
            self.on_move(self, pose)
        self.moves.append(("movel", P(self.tcp), P(pose), a, v))
        self.tcp = P(pose)

    def movej(self, q, a, v):
        to = self.get_forward_kin(q, self.offset)
        self.moves.append(("movej", P(self.tcp), to, a, v))
        self.tcp = to

    def run(self):
        g = {
            "P": P, "Halt": Halt, "sqrt": math.sqrt, "norm": abs, "sync": lambda: None, "sleep": lambda s: None,
            "textmsg": lambda *a: None, "socket_open": self.socket_open, "socket_send_line": self.socket_send_line,
            "socket_read_string": self.socket_read_string, "socket_close": lambda name: None,
            "socket_get_var": self.socket_get_var, "socket_read_byte_list": self.socket_read_byte_list,
            "str_cat": lambda a, b: fmt(a) + fmt(b), "str_find": lambda s, sub: s.find(sub), "str_len": len,
            "str_at": lambda s, i: s[i], "str_sub": lambda s, i, n: s[i:i + n],
            "pose_trans": pose_trans, "pose_inv": pose_inv, "interpolate_pose": interpolate_pose,
            "get_actual_tcp_pose": lambda: P(self.tcp), "get_actual_joint_positions": self.joints,
            "set_tcp": self.set_tcp, "get_tcp_offset": lambda: P(self.offset + [0.0, 0.0, 0.0]),
            "get_forward_kin": self.get_forward_kin,
            "get_inverse_kin_has_solution": lambda q, near: self.ik_ok, "movel": self.movel, "movej": self.movej,
        }
        self.g = g
        try:
            exec(self.code["setup"], g)
            while True:
                exec(self.code["wait_cmd"], g)                  # leaves the loop on LOCATE / WATCH
                self.moves.append(("eyes", P(self.tcp), P(self.camera), None, None))
                self.tcp = P(self.camera)                       # Eyes Locate goes to the camera pose
                for i, pose in enumerate(self.items):
                    g.update(EyesWorkpPose=P(pose), EyesWorkpiece=1, EyesWorkpCount=len(self.items) - 1 - i)
                    exec(self.code["collect"], g)
                exec(self.code["report"], g)
        except Halt:
            pass
        finally:
            if self.sock:
                self.sock.close()
        return self

    def replies(self):
        return [s for s in self.sent if s.startswith(("OK", "ERR"))]

    def arm_moves(self):
        return [m for m in self.moves if m[0] != "eyes"]
