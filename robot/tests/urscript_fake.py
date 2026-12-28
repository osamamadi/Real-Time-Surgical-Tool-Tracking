"""A fake robot that RUNS our .script files (translated line by line to Python), with a fake arm, camera and
gripper. It tests the logic of the real script text; it is not a URScript compiler (PolyScope is the judge of that).
"""
import contextlib
import math
import os
import queue
import re
import socket
import sys
import threading
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "robot"))
from urscript_check import strip_comment                      # noqa: E402
from urscript_builtins import BUILTINS                         # noqa: E402  (the 5.22 manual's function list)
import dis                                                     # noqa: E402

DOWN = [0.0, 3.14159, 0.0]                  # tool pointing down
CAMERA = [0.0, -0.30, 0.30] + DOWN
ACTIVE_TCP = [0.025, 0.0, 0.2]              # the installation's active TCP (grip_cam_pen)


class Halt(Exception):
    pass


class ThreadKilled(BaseException):
    """kill_thread() reached a fake URScript thread (BaseException: the script text can never catch it)."""


class P(list):
    def __str__(self):
        return "p[%s]" % ",".join("%.6g" % x for x in self)


# ------------------------------------------------------------------ translate
def global_names(texts):
    """Names URScript treats as global: declared `global`, or assigned on the first scope level (manual, Scoping rules)."""
    names = set()
    for text in texts:
        for raw in text.splitlines():
            line = strip_comment(raw)
            m = re.match(r"^(?:global\s+)?([A-Za-z_]\w*)\s*=(?!=)", line) or re.match(r"^\s*global\s+([A-Za-z_]\w*)\s*=(?!=)", line)
            if m:
                names.add(m.group(1))
    return names


def add_globals(python, names):
    """URScript: assigning a name inside a function or thread assigns THE GLOBAL if there is one (Python would make a local)."""
    lines = python.splitlines()
    out, i = [], 0
    while i < len(lines):
        m = re.match(r"^def\s+\w+\((.*)\):\s*$", lines[i])
        out.append(lines[i])
        i += 1
        if not m:
            continue
        params = {x.strip() for x in m.group(1).split(",") if x.strip()}
        body = []
        while i < len(lines) and (lines[i].startswith(" ") or not lines[i].strip()):
            body.append(lines[i])
            i += 1
        assigned = set()
        for line in body:
            a = re.match(r"^\s+([A-Za-z_]\w*)\s*=(?!=)", line)
            if a:
                assigned.add(a.group(1))
        both = sorted((assigned & names) - params)
        if both and body:
            indent = len(body[0]) - len(body[0].lstrip(" "))
            out.append(" " * indent + "global " + ", ".join(both))
        out.extend(body)
    return "\n".join(out) + "\n"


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
        if body.startswith("thread "):                          # v9: a thread is a function that `run` starts
            body = "def " + body[len("thread "):]
        m = re.match(r"^(\w+)\s*=\s*run\s+(\w+)\(\)$", body)             # URScript: thrd = run myThread()   /   kill thrd   /   join thrd
        if m:
            body = "%s = _run(%s)" % m.groups()
        m = re.match(r"^(kill|join)\s+(\w+)$", body)
        if m:
            body = "_%s(%s)" % m.groups()
        if body in ("enter_critical", "exit_critical"):
            body = "_%s()" % body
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


def _mul(x, y):
    return [[sum(x[i][k] * y[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def interpolate_pose(a, b, k):
    """Position linear; orientation along the SHORTEST ROTATION a -> b (not component-wise on the rotation vectors: near 180 deg that is nonsense)."""
    pos = [a[i] + (b[i] - a[i]) * k for i in range(3)]
    if list(a[3:]) == list(b[3:]):
        return P(pos + list(a[3:]))
    ra, rb = _matrix(a[3:]), _matrix(b[3:])
    rel = _rotvec(_mul([list(c) for c in zip(*ra)], rb))
    return P(pos + _rotvec(_mul(ra, _matrix([x * k for x in rel]))))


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


# Names the fake gives to the script besides the URScript builtins: our own helpers and Python glue. Everything else a script
# CALLS or READS must be a real URScript builtin (BUILTINS = the PolyScope 5.22 manual) or be defined by the scripts themselves.
GLUE = {"P", "Halt", "_run", "_kill", "_join", "_enter_critical", "_exit_critical",
        "EyesWorkpCount", "EyesWorkpPose", "EyesWorkpiece"}      # variables the OnRobot Eyes URCap's node puts in scope (collect.script), not builtins


def free_names(code):
    """Names a compiled script reads (LOAD_NAME / LOAD_GLOBAL), recursively, and the names it assigns / defines."""
    loads, stores = set(), set()
    for ins in dis.get_instructions(code):
        if ins.opname in ("LOAD_NAME", "LOAD_GLOBAL"):
            loads.add(ins.argval)
        elif ins.opname in ("STORE_NAME", "STORE_GLOBAL"):
            stores.add(ins.argval)
    for const in code.co_consts:
        if hasattr(const, "co_code"):
            l2, s2 = free_names(const)
            loads |= l2
            stores |= s2
            stores.add(const.co_name)
    return loads, stores


class Later(str):
    """A command the PC sends only when the robot is waiting in its main loop again (not while it is busy with a move)."""


# ------------------------------------------------------------------ the robot
class ScriptRobot:
    """Runs setup.script, then wait_cmd.script for ever, like test.urp. Commands come from a list (an item may
    also be a function, run at that moment: "somebody moved the arm") or from a TCP connection to `port`."""

    def __init__(self, version="v8", commands=(), port=None, camera=None, items=(), edit=None, step_s=0.0):
        folder = os.path.join(REPO, "robot", "versions", version)
        self.code = {}
        texts = {}
        for name in ("setup", "wait_cmd", "collect", "report"):
            with open(os.path.join(folder, name + ".script"), encoding="utf-8") as f:
                text = f.read()
            if name == "setup":                               # the fake starts with turning off and no TCP error: a test that wants them says so
                text = re.sub(r"(?m)^(global ROTATE_OK = )True ", r"\1False", text)
                text = re.sub(r"(?m)^(global TCP_ERR_[XY] = )-?[0-9.]+", r"\g<1>0.0", text)
            if edit:                                          # e.g. a taught pose, or "the TCP is measured"
                text = edit(name, text)
            texts[name] = text
        names = global_names(texts.values())
        for name, text in texts.items():
            self.code[name] = compile(add_globals(to_python(text), names), name + ".script", "exec")
        # a name the script reads must be a URScript builtin, glue, or something the scripts define: otherwise it is NOT URScript
        # (the robot says "Compile error: name 'kill_thread' is not defined" at Play, and so does this fake now, at construction)
        reads, writes = set(), set()
        for code in self.code.values():
            r, w = free_names(code)
            reads |= r
            writes |= w
        unknown = sorted(n for n in reads - writes - BUILTINS - GLUE - {"True", "False"} if not n.startswith("__"))
        if unknown:
            raise AssertionError("not URScript (not a builtin of the PolyScope 5.22 manual, not defined by the scripts): " + ", ".join(unknown))
        self.commands, self.port, self.sock, self.buf = list(commands), port, None, b""
        self.camera, self.items = P(camera or CAMERA), [P(i) for i in items]
        self.tcp = P([0.05, -0.28, 0.35] + DOWN)
        self.sent, self.moves, self.log, self.gripper, self.ik_ok = [], [], [], FakeGripper(), True
        self.ik_fn = None                                     # None: the fake's 1:1 joints; else fn(pose, qnear) -> joints for get_inverse_kin
        self.offset, self.joint_bias, self.on_move = list(ACTIVE_TCP), [0.0] * 6, None
        # v9: the stop channel (a queue the test fills), threads, and a movel that takes step_s * 10 seconds and can be stopped
        self.step_s, self.stop_in, self.stop_out, self.stop_channel = step_s, queue.Queue(), [], True
        self.threads, self.shutdown = [], False
        self._movers, self._stopped = set(), set()            # threads with a motion running / motions a stopl() has ended
        self.stopls, self.killed_threads, self.texts = [], [], []
        # the controller's rule (lab, 28 Dec 2026): only ONE live thread may command the arm (movel / movej / stopl)
        self._ctl, self._ctl_lock, self.runtime_error = None, threading.Lock(), ""
        self._crit = threading.RLock()                       # enter_critical / exit_critical
        self._just_started = None                            # the motion thread the main program has just started
        self._side_killed = False                            # the running motion thread was ended by another thread than its starter
        # the flange force sensor: force_fn(robot) = the true vertical force (N); zero_ftsensor() subtracts the reading at that moment
        self.force_fn, self.f_zero, self.zero_works, self.zeros, self._main = None, 0.0, True, 0, None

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

    def get_forward_kin(self, q, tcp=None):
        return self._shift([q[0] / 3, q[1] / 3, q[2] / 3] + list(q[3:]), self.offset if tcp is None else tcp, 1)

    def get_inverse_kin(self, pose, qnear=None):
        if self.ik_fn:                                          # a test may give the arm real kinematics (see test_rotate_v9)
            return list(self.ik_fn(pose, qnear))
        return [v + b for v, b in zip(joints_of(self._shift(pose, self.offset, -1)), self.joint_bias)]

    def joints(self):
        return [v + b for v, b in zip(joints_of(self.flange()), self.joint_bias)]

    # ---- what the script calls
    def socket_open(self, ip, port, name):
        if name == "stop":
            return self.stop_channel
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
        if name == "stop":
            self.stop_out.append(text)
            return
        self.sent.append(text)
        if self.sock:
            self.sock.sendall((text + "\n").encode())

    def _check_killed(self):
        if getattr(threading.current_thread(), "killed", False):
            raise ThreadKilled()

    def socket_read_string(self, name, prefix, suffix, timeout):
        if self.runtime_error and threading.current_thread() is self._main:
            raise Halt()
        if name == "stop":                                      # the stop thread's socket: whatever the test queued
            while not self.shutdown:
                self._check_killed()
                try:
                    return self.stop_in.get(timeout=0.005)
                except queue.Empty:
                    return ""
            raise ThreadKilled()
        if timeout < 1.0 and not self.sock:                     # a poll (v9 waits for a move this way): "" when nothing is there
            time.sleep(0.002)
            if self.commands and not isinstance(self.commands[0], Later):
                c = self.commands.pop(0)
                if callable(c):
                    c(self)
                    return ""
                self.log.append("-> " + c)
                return c
            return ""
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
            return str(c)
        raise Halt()

    def socket_get_var(self, var, name):
        assert name == "gripper"
        return self.gripper.get(var)

    def socket_read_byte_list(self, number, name, timeout):
        assert (name, number) == ("gripper", 3)
        return [3, 97, 99, 107] if self.gripper.answers else [0, -1, -1, -1]

    def _travel(self, to):
        """Go to `to` in 10 steps of step_s seconds. stopl() ends the motions that are RUNNING (not the next one, as on the robot);
        kill_thread() ends the calling thread."""
        start = P(self.tcp)
        if self.step_s <= 0:
            self.tcp = P(to)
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
                self.tcp = P([start[k] + (to[k] - start[k]) * i / 10.0 for k in range(6)])
        finally:
            self._movers.discard(me)

    @contextlib.contextmanager
    def controlling(self):
        """Around every motion command. A second live thread is what the real robot answers with a runtime error: the program dies."""
        me = threading.current_thread()
        if me is not self._main and getattr(me, "_target_name", "motion_thread") != "motion_thread":
            self._crash("Another thread is already controlling the robot")      # lab rule: a stop / force thread never moves the arm
        with self._ctl_lock:
            other = self._ctl
            if other is not None and other is not me and other.is_alive() and not getattr(other, "killed", False):
                self._crash("Another thread is already controlling the robot")
            self._ctl = me
        try:
            yield
        finally:
            with self._ctl_lock:
                if self._ctl is me:
                    self._ctl = None

    def _crash(self, why):
        self.runtime_error = why
        self.shutdown = True
        self._stopped |= set(self._movers)                   # a stopped program moves nothing
        if self.sock:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        raise Halt() if threading.current_thread() is self._main else ThreadKilled()

    def _enter_critical(self):
        self._crit.acquire()
        if getattr(threading.current_thread(), "killed", False):     # killed while it waited for the section: it runs no more
            self._crit.release()
            raise ThreadKilled()

    def _exit_critical(self):
        self._crit.release()
        # As on the robot, a thread started in the section runs now. An INSTANT fake move (step_s 0) is waited for, however busy the PC
        # is: a timed guess let the next queued command arrive "during" it and be answered busy (a flaky test, 28 Dec 2026).
        if threading.current_thread() is self._main:
            started, self._just_started = self._just_started, None
            if started is not None and self.step_s <= 0:
                started.join(2.0)
            else:
                time.sleep(0.003)

    def movel(self, pose, a, v):
        if self.on_move:
            self.on_move(self, pose)
        with self.controlling():
            self.moves.append(("movel", P(self.tcp), P(pose), a, v))
            self._travel(pose)

    def movej(self, q, a, v):
        to = self.get_forward_kin(q, self.offset)
        with self.controlling():
            self.moves.append(("movej", P(self.tcp), to, a, v))
            self.joint_moves = getattr(self, "joint_moves", []) + [list(q)]
            self._travel(to)

    def true_fz(self):
        return float(self.force_fn(self)) if self.force_fn else 0.0

    def zero_ftsensor(self):
        self.zeros += 1
        if self.zero_works:
            self.f_zero = self.true_fz()

    def get_tcp_force(self):
        return [0.0, 0.0, self.true_fz() - self.f_zero, 0.0, 0.0, 0.0]

    def _pause(self, s=0.0005):
        """sleep() / sync() of a thread: give the other fake threads a turn (the main program's sleeps stay instant)."""
        if threading.current_thread() is self._main and self.runtime_error:
            raise Halt()
        if threading.current_thread() is not self._main:
            self._check_killed()
            if self.shutdown:
                raise ThreadKilled()
            time.sleep(min(max(float(s), 0.0005), 0.002))

    # ---- v9 threads
    def start_thread(self, fn):
        def body():
            try:
                fn()
            except ThreadKilled:
                pass
            except Halt:
                pass
            except Exception as e:                            # e.g. a type error in a side thread: the real program stops, it does not wait for ever
                self.runtime_error, self.shutdown = "%s in a thread: %s" % (type(e).__name__, e), True
                raise
        t = threading.Thread(target=body, daemon=True)
        t.killed = False
        t._target_name = getattr(fn, "__name__", "?")
        self.threads.append(t)
        if t._target_name == "motion_thread":
            self._just_started = t
            self._side_killed = False
        t.start()
        return len(self.threads) - 1

    def kill_thread(self, handle):
        if getattr(self.threads[handle], "_target_name", "") == "motion_thread" and threading.current_thread() is not self._main:
            self._side_killed = True
        self.killed_threads.append(handle)
        self.threads[handle].killed = True

    def stopl(self, a):
        if threading.current_thread() is not self._main:     # lab, 28 Dec: refused in a side thread even after the moving thread was ended
            self._crash("Another thread is already controlling the robot")
        if self._side_killed:                                # never proven on the robot, so never allowed here: a motion thread ended by
            self._crash("Another thread is already controlling the robot")   # a side thread, then stopped by the main program
        with self.controlling():
            self.stopls.append(a)
            self._stopped |= set(self._movers)
            if self.step_s > 0:
                time.sleep(2 * self.step_s)                  # decelerating takes time: nothing else may command the arm meanwhile

    def run(self):
        self._main = threading.current_thread()
        g = {
            "P": P, "Halt": Halt, "sqrt": math.sqrt, "norm": abs, "sync": lambda: self._pause(), "sleep": self._pause, "d2r": math.radians, "cos": math.cos, "sin": math.sin,
            "get_tcp_force": self.get_tcp_force, "zero_ftsensor": self.zero_ftsensor, "is_steady": lambda: True, "r2d": math.degrees, "floor": math.floor,
            "textmsg": lambda *a: None, "socket_open": self.socket_open, "socket_send_line": self.socket_send_line,
            "socket_read_string": self.socket_read_string, "socket_close": lambda name: None,
            "socket_get_var": self.socket_get_var, "socket_read_byte_list": self.socket_read_byte_list,
            "_enter_critical": self._enter_critical, "_exit_critical": self._exit_critical,
            "str_cat": lambda a, b: fmt(a) + fmt(b), "str_find": lambda s, sub: s.find(sub), "str_len": len,
            "str_at": lambda s, i: s[i], "str_sub": lambda s, i, n: s[i:i + n],
            "pose_trans": pose_trans, "pose_inv": pose_inv, "interpolate_pose": interpolate_pose,
            "get_actual_tcp_pose": lambda: P(self.tcp), "get_actual_joint_positions": self.joints,
            "set_tcp": self.set_tcp, "get_tcp_offset": lambda: P(self.offset + [0.0, 0.0, 0.0]),
            "get_forward_kin": self.get_forward_kin,
            "get_inverse_kin_has_solution": lambda q, near=None, pe=None, oe=None: self.ik_ok(q, pe) if callable(self.ik_ok) else self.ik_ok,
            "movel": self.movel, "movej": self.movej, "_run": self.start_thread, "_kill": self.kill_thread, "_join": lambda h: None,
            "stopl": self.stopl, "get_inverse_kin": self.get_inverse_kin,
        }
        extra = sorted(k for k, v in g.items() if callable(v) and k not in BUILTINS and k not in GLUE)
        if extra:                                   # the FAKE itself must not hand out functions that do not exist on the robot
            raise AssertionError("the fake offers names that are not URScript builtins: " + ", ".join(extra))
        g["__builtins__"] = {}                      # no Python builtins (abs, min, round, print ...) inside a script
        g["textmsg"] = lambda *a: self.texts.append("".join(fmt(x) for x in a))      # URScript joins textmsg's arguments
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
            self.shutdown = True
            for t in self.threads:
                t.join(2.0)
            if self.sock:
                self.sock.close()
        return self

    def replies(self):
        return [s for s in self.sent if s.startswith(("OK", "ERR"))]

    def arm_moves(self):
        return [m for m in self.moves if m[0] != "eyes"]
