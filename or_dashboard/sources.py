"""Where camera shots come from: the simulator, a recorded log, or the real robot.

All three give the engine the same thing: `shots(k, look_no)` -> k lists of brain Detection.
Every shot is written to a look log in the same RAW format advisor.py writes, so any run (also a simulated
one) can be replayed later with  --source replay <file>.

The robot link is the same line protocol tray_brain/advisor.py uses:
the robot is the TCP client and connects to this PC on port 50007 when Play is pressed on the tablet.
"""
import collections
import datetime
import math
import random
import re
import socket
import threading
import time

import advisor                                  # tray_brain/advisor.py: the robot line format lives there
from ports import listen                        # tray_brain/ports.py: one owner of 50007, PID if busy
from robot_guard import guarded_send            # tray_brain/robot_guard.py: only PING / LOCATE / QUIT
from brain.world import Detection
from sim.benchmark import or_kit_specs
from sim.simulator import TraySim, Truth

# Final lines of LOCATE that mean "this shot is valid" (an empty tray is a valid answer).
# Anything else (a camera error, a timeout) cancels the look: it must never be read as "the tray is empty".
VALID_LOCATE = ("OK", "ERR LOCATE no_object", "ERR LOCATE no_reachable_tool", "ERR WATCH no_object",
                "ERR WATCH no_reachable_tool")
EV_REMOVED = re.compile(r"^EV look=\d+ removed=(#\d+|none)$")
REPLY_TIMEOUT = 90.0
ARM_VERSIONS = ("v3-armguide", "v4-monitor", "v5-snap")
WATCH_VERSIONS = ("v4-monitor", "v5-snap")     # the robot script knows WATCH
SNAP_VERSIONS = ("v5-snap",)                   # ... and SNAP (a clean picture, robot/versions/v5)
PICK_KINDS = ("pick", "extract", "push", "human")


class ArmInterrupted(Exception):
    """The robot left its normal running state (Stop, E-stop, protective stop, link lost) during an arm move.
    Where the arm is now is unknown: the dashboard locks every arm step until the next Look."""


class NotAtPose(Exception):
    """WATCH refused: the arm is not at the camera pose (someone moved it). Nothing moved."""


class NotReady(Exception):
    """The robot cannot look right now (not connected, stopped, safety stop). Nothing was sent."""


class LookFailed(Exception):
    """A look started but did not finish cleanly. Its shots are thrown away."""


def item_line(d):
    """A Detection as the robot sends it: metres, and the tool-down orientation as a rotation vector."""
    half = math.radians(d.yaw) / 2.0
    return "ITEM type=%d reach=%s pose=p[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]" % (
        d.type, d.reach, d.x / 1000.0, d.y / 1000.0, d.z / 1000.0, math.pi * math.cos(half),
        math.pi * math.sin(half), 0.0)


class LookLog:
    """The robot log: every line sent and received. Kept in memory for the engineer page and appended to a file."""

    def __init__(self, path=None, keep=400):
        self.lines = collections.deque(maxlen=keep)
        self.lock = threading.Lock()
        self.f = open(path, "a", encoding="utf-8") if path else None
        self.path = path
        if self.f:
            self.f.write("==== or_dashboard started %s ====\n" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
            self.f.flush()

    def add(self, line, to_file=True):
        stamp = datetime.datetime.now().strftime("%H:%M:%S")
        with self.lock:
            self.lines.append("%s  %s" % (stamp, line))
            if self.f and to_file:
                self.f.write(line + "\n")
                self.f.flush()

    def raw(self, look, shot, line):
        self.add("RAW look=%d shot=%d %s" % (look, shot, line))

    def tail(self, n=200):
        with self.lock:
            return list(self.lines)[-n:]

    def close(self):
        if self.f:
            self.f.close()
            self.f = None


# ======================================================================= simulator
class SimSource:
    """The tray_brain simulator with the three lab tools, and a pretend nurse who takes tools out by hand.

    To make a run show the brain's unsure moments, two things are built in (both can be turned off):
      blink    the round box is shiny: the camera sees it in only about half the shots
      phantom  once, early in the run, the camera reports a stick for one shot where there is nothing
    The nurse waits a few looks when a "Please check" is open, as a person reading the screen would."""

    kind = "sim"
    fixed_looks = False

    def __init__(self, seed=1, types=(1, 2, 3), log=None, blink_type=3, blink_p=0.4, phantom_at=2,
                 take_every=2, wait_for_check=4, next_tray_after=3):
        self.seed, self.types, self.log = seed, list(types), log or LookLog()
        self.next_tray_after = next_tray_after
        self.blink_type, self.blink_p, self.phantom_at = blink_type, blink_p, phantom_at
        self.take_every, self.wait_for_check = take_every, wait_for_check
        self.run_no = 0
        self.new_tray()

    def specs(self):
        return or_kit_specs()

    def new_tray(self):
        self.run_no += 1
        self.rng = random.Random(self.seed * 1000 + self.run_no)
        T = Truth()
        T.phantom = 0.0          # the one false detection is scripted below, so every run shows it once
        T.type_conf = 0.0
        self.sim = TraySim(self.rng, or_kit_specs(), self.types, tray=(300.0, 220.0), truth=T)
        self.running_looks = 0
        self.waited = 0
        self.waited_for = set()
        self.empty_left = self.next_tray_after if self.run_no > 1 else 0   # a few empty looks before the next tray
        self.log.add("SIM new tray: %s" % ", ".join("%s at x=%.0f y=%.0f" % (
            or_kit_specs()[t["type"]].name, t["x"], t["y"]) for t in self.sim.tools.values()), to_file=False)

    def tray_outline(self):
        return {"cx": self.sim.centre[0], "cy": self.sim.centre[1], "w": self.sim.tray[0], "h": self.sim.tray[1]}

    def state(self):
        return {"word": "Working", "detail": "simulated robot", "ready": True, "linked": True}

    def shots(self, k, look_no, first=0):
        out = []
        if self.empty_left and first == 0:
            self.empty_left -= 1
        for s in range(first, first + k):
            if self.empty_left:
                self.log.add("-> LOCATE")
                self.log.raw(look_no, s, "END ERR LOCATE no_object")
                out.append([])
                continue
            dets = [d for d in self.sim.observe()
                    if d.type != self.blink_type or self.rng.random() < self.blink_p]
            if self.phantom_at and self.running_looks == self.phantom_at - 1 and s == 0 and first == 0:
                cx, cy = self.sim.centre
                w, h = self.sim.tray
                spot = max(((cx + fx * w, cy + fy * h) for fx in (-0.38, 0.38) for fy in (-0.36, 0.36)),
                           key=lambda p: min([math.hypot(p[0] - t["x"], p[1] - t["y"]) for t in self.sim.tools.values()]
                                             or [999.0]))
                dets.append(Detection(2, spot[0], spot[1], self.sim.nz[2], self.rng.uniform(0, 360)))
            for i, d in enumerate(dets):
                d.index = i
            self.log.add("-> LOCATE")
            for d in dets:
                self.log.raw(look_no, s, item_line(d))
            self.log.raw(look_no, s, "END " + ("OK LOCATE items=%d" % len(dets) if dets else "ERR LOCATE no_object"))
            out.append(dets)
        return out

    def after_look(self, phase, rep, open_checks):
        """The pretend nurse. Only during the run, never during the start count."""
        if phase != "running" or rep is None:
            return
        self.running_looks += 1
        new = set(open_checks) - self.waited_for
        if new and self.waited < self.wait_for_check:
            self.waited += 1          # reading a new "Please check" box before carrying on
            return
        self.waited_for |= set(open_checks)
        self.waited = 0
        if self.running_looks % self.take_every or not self.sim.tools:
            return
        act = rep.action
        i = None
        if act.kind in PICK_KINDS and act.xy is not None and self.rng.random() < 0.85:
            i = self.sim._nearest(act.xy, 45.0)
        if i is None:                 # takes another tool: one nothing lies on
            R = self.sim._rel()
            free = [j for j in self.sim.tools if not R["above"][j]] or list(self.sim.tools)
            i = self.rng.choice(free)
        name = or_kit_specs()[self.sim.tools[i]["type"]].name
        xy = (self.sim.tools[i]["x"], self.sim.tools[i]["y"])
        self.sim._remove(i)
        self.sim._cache = None
        self.log.add("SIM the nurse took the %s and pressed Removed" % name, to_file=False)
        return xy                     # where the taken tool was: the engine commits that one, as "Removed" does

    def close(self):
        pass


# ========================================================================== replay
class ReplaySource:
    """Feeds the looks recorded in a log (advisor.py's brain_log_*.txt, or this dashboard's own look log)."""

    kind = "replay"
    fixed_looks = True

    def __init__(self, path, log=None):
        self.path = path
        self.log = log or LookLog()
        self.looks = []
        self.answers = {}             # look index -> what the person said they removed after it ("#3" / "none")
        self.served = -1
        cur, shots = None, None
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                ev = EV_REMOVED.match(line.strip())
                if ev and self.looks:
                    self.answers[len(self.looks) - 1] = ev.group(1)
                    continue
                if line.startswith("==== "):
                    cur = None                      # a new session / brain: look numbers start again
                    continue
                m = advisor.RAW_RE.search(line.strip())
                if not m:
                    continue
                look, s, rest = int(m.group(1)), int(m.group(2)), m.group(3)
                if look != cur:                     # a new look (also when a new session restarts at look 1)
                    cur, shots = look, {}
                    self.looks.append(shots)
                dets = shots.setdefault(s, [])
                if rest.startswith("ITEM"):
                    d = advisor.parse_item(rest, len(dets))
                    if d is not None:
                        dets.append(d)
        self.total = len(self.looks)
        self.log.add("REPLAY %d recorded looks from %s" % (self.total, path), to_file=False)

    def specs(self):
        return None

    def tray_outline(self):
        return None

    def state(self):
        left = len(self.looks)
        return {"word": "Replay", "detail": "%d of %d recorded looks left" % (left, self.total),
                "ready": left > 0, "linked": True}

    def shots(self, k, look_no, first=0):
        if first:
            return []                               # a recording cannot take extra shots
        if not self.looks:
            raise NotReady("the recording has ended")
        shots = self.looks.pop(0)
        self.served += 1
        out = [shots[s] for s in sorted(shots)]
        for s, dets in enumerate(out):
            for d in dets:
                self.log.raw(look_no, s, item_line(d))
            self.log.raw(look_no, s, "END replayed")
        return out

    def after_look(self, phase, rep, open_checks):
        pass

    def recorded_answer(self):
        """What the person said after the look just served: None (nothing recorded), "none" or "#id"."""
        return self.answers.get(self.served)

    def new_tray(self):
        pass

    def close(self):
        pass


# =========================================================================== robot
def query_dashboard(ip, port, timeout=3.0):
    """robotmode / safetystatus / programState from the robot's dashboard server. None if unreachable.
    These are status questions only; they do not move anything."""
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            s.settimeout(timeout)
            f = s.makefile("rw", encoding="utf-8", newline="\n")
            f.readline()                               # "Connected: Universal Robots Dashboard Server"
            st = {}
            for cmd in ("robotmode", "safetystatus", "programState"):
                f.write(cmd + "\n")
                f.flush()
                st[cmd] = f.readline().strip()
            return st
    except (OSError, ValueError):
        return None


def robot_word(st, linked):
    """One word for the OR screen, and a detail line for the engineer page."""
    if st is None:
        return "Not connected", "robot status server (port 29999) not reachable"
    mode, safety, prog = (st.get(k, "").upper() for k in ("robotmode", "safetystatus", "programState"))
    detail = "%s | %s | %s" % (st.get("robotmode", "?"), st.get("safetystatus", "?"), st.get("programState", "?"))
    if "NORMAL" not in safety and "REDUCED" not in safety:
        return "Safety stop", detail
    if "RUNNING" not in mode or "PLAYING" not in prog:
        return "Stopped", detail
    if not linked:
        return "Not connected", detail + " | program playing but not connected to this PC yet"
    return "Working", detail


class RobotSource:
    kind = "robot"
    fixed_looks = False

    def __init__(self, robot_ip, port=50007, dash_port=29999, log=None, poll_every=2.0, bind="0.0.0.0"):
        self.robot_ip, self.port, self.dash_port = robot_ip, port, dash_port
        self.log = log or LookLog()
        self.poll_every = poll_every
        self.conn, self.buf = None, b""
        self.io = threading.Lock()
        self.stop = threading.Event()
        self.status = None
        self.gen = 0                  # +1 for every new connection (Play pressed again)
        self.version = None           # "v3-armguide" when the robot script says so in its greeting
        self.look_id = None           # number of the robot's latest LOCATE in this program run (v3)
        self.last_items = []          # the items of that LOCATE, in the robot's order (HOVER#k# = item k)
        self.last_final = None        # the final OK / ERR line of the last LOCATE / WATCH (saved per shot by /collect)
        self.srv = listen(port, bind)   # exclusive: a second program fails with "Port ... busy (PID ...)"
        self.srv.settimeout(0.5)
        self.log.add("waiting for the robot on port %d - press Play on test.urp" % port, to_file=False)
        threading.Thread(target=self._accept_loop, daemon=True, name="robot-accept").start()
        threading.Thread(target=self._poll_loop, daemon=True, name="robot-status").start()

    def specs(self):
        return None

    def tray_outline(self):
        return None

    def new_tray(self):
        pass

    def after_look(self, phase, rep, open_checks):
        pass

    # ---------------------------------------------------------------- link
    def _accept_loop(self):
        # Always listening: when Play is pressed again the robot opens a new connection, and the old one is
        # dead even if this side has not noticed yet. The newest connection from the robot wins.
        while not self.stop.is_set():
            try:
                conn, addr = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            if addr[0] != self.robot_ip:
                self.log.add("refused a connection from %s (not the robot)" % addr[0])
                conn.close()
                continue
            with self.io:
                if self.conn is not None:
                    self.log.add("the robot connected again: the old connection is closed")
                    self._drop()
                self.conn, self.buf = conn, b""
                self.gen += 1
                self.version, self.look_id, self.last_items = None, None, []
                try:
                    hello = self._readline(10.0)
                except (OSError, ConnectionError) as e:
                    self.log.add("robot connected but sent no greeting: %s" % e)
                    self._drop()
                    continue
            self.log.add("<- %s" % hello)
            self.log.add("robot connected from %s" % addr[0])
            for v in ("v5-snap", "v4-monitor", "v3-armguide"):
                if v in hello:
                    self.version = v
                    break

    def _poll_loop(self):
        while not self.stop.is_set():
            self.status = query_dashboard(self.robot_ip, self.dash_port)
            self.stop.wait(self.poll_every)

    def _drop(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
        self.conn, self.buf = None, b""

    def _readline(self, timeout):
        self.conn.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self.conn.recv(1024)
            if not chunk:
                raise ConnectionError("robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    @staticmethod
    def _answers(cmd, line):
        """Is this OK/ERR line the answer to cmd? (A late answer to an earlier, interrupted move is not.)"""
        word = cmd.split("#")[0]
        return line.startswith(("OK " + word, "ERR " + word, "ERR unknown_command")) or line in ("OK " + word,)

    def command(self, cmd, timeout=REPLY_TIMEOUT, allow_arm=False, watch=False, allow_watch=False):
        """Send one command, read until ITS final OK/ERR line. Returns (final_line, item_lines).
        watch=True (arm moves): the robot state is read every 0.5 s while waiting; anything but normal running
        raises ArmInterrupted at once."""
        with self.io:
            if self.conn is None:
                raise NotReady("robot not connected")
            items = []
            try:
                guarded_send(self.conn, cmd, self.log.add, allow_arm=allow_arm, allow_watch=allow_watch)
                self.log.add("-> " + cmd)
                deadline = time.monotonic() + timeout
                while True:
                    left = deadline - time.monotonic()
                    if left <= 0:
                        raise TimeoutError("no answer to %s within %ds" % (cmd, timeout))
                    try:
                        line = self._readline(min(left, 0.5) if watch else left)
                    except socket.timeout:
                        if watch:
                            st = query_dashboard(self.robot_ip, self.dash_port, timeout=1.0)
                            self.status = st
                            word, detail = robot_word(st, True)
                            if word != "Working":
                                self.log.add("arm move interrupted: %s (%s)" % (word, detail))
                                raise ArmInterrupted("%s during %s" % (word, cmd))
                        continue
                    if line.startswith("ITEM"):
                        items.append(line)
                    elif line.startswith("OK") or line.startswith("ERR"):
                        if not self._answers(cmd, line):
                            self.log.add("<- (late, ignored) " + line)
                            continue
                        self.log.add("<- " + line)
                        return line, items
                    elif line:
                        self.log.add("<- " + line)
            except (OSError, ConnectionError, TimeoutError) as e:
                self.log.add("link lost: %s" % e)
                self._drop()
                if watch:
                    raise ArmInterrupted("link lost during %s" % cmd)
                raise LookFailed("link to the robot lost: %s" % e)

    def arm(self, cmd, timeout=90.0):
        """One arm-guide command (HOME / HOVER#k#L<n># / PLACE#s#), only with the v3 script, state watched."""
        if self.version not in ARM_VERSIONS:
            raise NotReady("the robot script does not support Arm guide (deploy first)")
        st = query_dashboard(self.robot_ip, self.dash_port)
        self.status = st
        word, detail = robot_word(st, self.conn is not None)
        if word != "Working":
            raise NotReady("robot is %s (%s)" % (word.lower(), detail))
        final, _ = self.command(cmd, timeout=timeout, allow_arm=True, watch=True)
        return final

    # --------------------------------------------------------------- state
    def state(self):
        word, detail = robot_word(self.status, self.conn is not None)
        return {"word": word, "detail": detail, "ready": word == "Working", "linked": self.conn is not None}

    def shots(self, k, look_no, first=0, watch=False):
        """k LOCATE commands (watch=True: WATCH, the robot refuses to move). Checked just before: the robot must be
        running normally (fresh status read), because a LOCATE may move the arm to its camera pose."""
        st = query_dashboard(self.robot_ip, self.dash_port)
        self.status = st
        word, detail = robot_word(st, self.conn is not None)
        if word != "Working":
            raise NotReady("robot is %s (%s)" % (word.lower(), detail))
        out = []
        for s in range(first, first + k):
            if watch and self.version not in WATCH_VERSIONS:
                raise NotReady("the robot script does not know WATCH (deploy v4 first)")
            final, items = self.command("WATCH" if watch else "LOCATE", allow_watch=watch)
            if final.startswith("ERR WATCH not_at_camera_pose"):
                self.log.raw(look_no, s, "END " + final)
                raise NotAtPose("the arm is not at the camera pose")
            dets = []
            for line in items:
                self.log.raw(look_no, s, line)
                d = advisor.parse_item(line, len(dets))
                if d is not None:
                    dets.append(d)
            self.log.raw(look_no, s, "END " + final)
            self.last_final = final
            m = re.search(r"look=(\d+)", final)
            self.look_id = int(m.group(1)) if m else None      # v3 numbers its looks; older scripts do not
            self.last_items = dets
            if not final.startswith(VALID_LOCATE):
                raise LookFailed("camera answered: %s" % final)
            out.append(dets)
        return out

    def snap(self):
        """v5: SNAP = the camera takes a picture with Eyes task "clean" (nothing drawn on it). The robot refuses it
        unless the arm is already at the camera pose; the tool list is not touched. Through robot_guard (watch)."""
        if self.version not in SNAP_VERSIONS:
            raise NotReady("the robot script does not know SNAP (robot/versions/v5 not deployed)")
        st = query_dashboard(self.robot_ip, self.dash_port)
        self.status = st
        word, detail = robot_word(st, self.conn is not None)
        if word != "Working":
            raise NotReady("robot is %s (%s)" % (word.lower(), detail))
        final, _ = self.command("SNAP", allow_watch=True)
        if final.startswith("ERR SNAP not_at_camera_pose"):
            raise NotAtPose("the arm is not at the camera pose")
        if not final.startswith("OK SNAP"):
            raise LookFailed("camera answered: %s" % final)
        return final

    def close(self):
        self.stop.set()
        if self.conn is not None:
            try:
                self.command("QUIT", 5)
            except Exception:
                pass
        with self.io:
            self._drop()
        try:
            self.srv.close()
        except OSError:
            pass
