"""The robot side of the control page, STAGE 1: read-only. Nothing here can move the arm or the fingers.

RobotLink
    - owns port 50007 (exclusive; if another program holds it the page says so and the rest keeps working),
    - accepts the robot's connection (only from the robot's IP), reads its greeting and the script version,
    - asks PING every few seconds (through robot/robot_guard.py: only PING / QUIT leave this PC in this stage),
    - reads the dashboard server (29999: robotmode / safetystatus / programState; status questions only).

GripperProbe
    - tries to read the Robotiq driver (robot_ip:63352) from this PC with `GET <word>` only. If the driver is not
      reachable from here the answer is "unknown" (never a guessed yes or no). `SET` is never written (see READ_WORDS).
"""
import re
import socket
import threading
import time

from robot.ports import PortBusy, listen
from robot.robot_guard import GRIPPER_READ_WORDS, SafetyViolation, guarded_gripper_get, guarded_send


VERSION_RE = re.compile(r"\bv\d+-[a-z0-9][A-Za-z0-9-]*")
PING_EVERY = 4.0
RQ_PORT = 63352
READ_WORDS = GRIPPER_READ_WORDS                                  # the ONLY words ever sent to the gripper driver (as GET)


def script_version(text):
    m = VERSION_RE.search(text or "")
    return m.group(0) if m else None



# ---------------------------------------------------------------- the robot's status server (port 29999), questions only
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

class RobotLink:
    def __init__(self, robot_ip, port=50007, dash_port=29999, log=None, poll_every=2.0, bind="0.0.0.0", ping_every=PING_EVERY):
        self.robot_ip, self.port, self.dash_port = robot_ip, port, dash_port
        self.log = log or (lambda s: None)
        self.poll_every, self.ping_every = poll_every, ping_every
        self.conn, self.buf = None, b""
        self.io = threading.Lock()
        self.stop = threading.Event()
        self.status = None                 # robotmode / safetystatus / programState, or None = 29999 not reachable
        self.status_at = 0.0
        self.version = None
        self.linked_at = 0.0
        self.last_reply = ""
        self.last_ping_ok = 0.0
        self.port_error = ""
        self.srv = None
        try:
            self.srv = listen(port, bind)
            self.srv.settimeout(0.5)
        except PortBusy as e:
            self.port_error = str(e)
            self.log("robot link: " + self.port_error)

    # -- threads
    def start(self):
        if self.srv is not None:
            threading.Thread(target=self._accept_loop, daemon=True, name="robot-accept").start()
            threading.Thread(target=self._ping_loop, daemon=True, name="robot-ping").start()
        threading.Thread(target=self._poll_loop, daemon=True, name="robot-status").start()
        return self

    def _poll_loop(self):
        while not self.stop.is_set():
            self.status = query_dashboard(self.robot_ip, self.dash_port)
            self.status_at = time.time()
            self.stop.wait(self.poll_every)

    def _accept_loop(self):
        while not self.stop.is_set():
            try:
                conn, addr = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            if addr[0] != self.robot_ip:
                self.log("refused a connection from %s (not the robot)" % addr[0])
                conn.close()
                continue
            with self.io:
                if self.conn is not None:
                    self.log("the robot connected again: the old connection is closed")
                    self._drop()
                self.conn, self.buf = conn, b""
                try:
                    hello = self._readline(10.0)
                except (OSError, ConnectionError) as e:
                    self.log("robot connected but sent no greeting: %s" % e)
                    self._drop()
                    continue
                self.version = script_version(hello)
                self.linked_at = time.time()
                self.last_reply = hello
            self.log("<- %s" % hello)
            self.log("robot connected from %s (script %s)" % (addr[0], self.version or "unknown"))

    def _ping_loop(self):
        while not self.stop.wait(self.ping_every):
            if self.conn is not None:
                self.ping()

    # -- the wire (stage 1: PING and QUIT only; robot_guard refuses everything else)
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

    def ping(self, timeout=3.0):
        """PING -> True if the robot answered `OK PING <version>`."""
        with self.io:
            if self.conn is None:
                return False
            try:
                guarded_send(self.conn, "PING", self.log)
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    line = self._readline(max(0.1, end - time.monotonic()))
                    if line.startswith("OK PING"):
                        self.last_reply = line
                        self.last_ping_ok = time.time()
                        self.version = script_version(line) or self.version
                        return True
                    if line:
                        self.log("<- (ignored) " + line)
                return False
            except socket.timeout:
                return False
            except (OSError, ConnectionError) as e:
                self.log("link lost: %s" % e)
                self._drop()
                return False

    def gripper(self, word, timeout=30.0):
        """GRIP or RELEASE (the fingers only, no arm motion), for the /calib page's confirmed buttons. -> (ok, reply line).
        Goes through robot_guard (allow_gripper); nothing else can be sent from here."""
        if word not in ("GRIP", "RELEASE"):
            raise ValueError("only GRIP and RELEASE")
        with self.io:
            if self.conn is None:
                return False, "the robot is not connected (press Play on test.urp)"
            try:
                guarded_send(self.conn, word, self.log, allow_gripper=True)
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    line = self._readline(max(0.1, end - time.monotonic()))
                    self.log("<- " + line)
                    if line.startswith("OK " + word):
                        return True, line
                    if line.startswith(("ERR " + word, "ERR unknown_command")):
                        return False, line
                return False, "no answer within %d s" % timeout
            except socket.timeout:
                return False, "no answer within %d s" % timeout
            except (OSError, ConnectionError) as e:
                self.log("link lost: %s" % e)
                self._drop()
                return False, "link lost: %s" % e

    def motion(self, cmd, timeout=30.0, on_line=None, first_reply_timeout=None, keepalive=5.0, max_total=900.0):
        """MOVEABOVE#x#y# / PICK#x#y#dz# / PLACEAT#x#y# / LOWER / HOME (robot script v9; the arm MOVES). -> (ok, reply line). A PICK that
        closed on nothing ends with `MISS pos=N ...`: (False, that line). Script v12: PICK / PLACEAT / TDIP in the tray, PICKG / PLACEATG (the
        table, with a gripper opening) - answered with the base word PICK / PLACEAT (docs/V12_CONTRACT.md).
        Goes through robot_guard (allow_motion): nothing else can be sent from here. The robot answers STEP ... while it moves and
        `OK <word>` on arrival or `ERR <word> <reason>`. STOP is NOT sent here (it has its own channel, or_dashboard/arm_move.py).
        on_line(line) is called for every line the robot sends (the page learns that the move STARTED from the first STEP line). If the robot sends
        NOTHING within first_reply_timeout seconds the answer is (False, "no reply ...") - the caller then stops the arm to be safe.
        `timeout` is the longest SILENCE once the robot has answered, NOT the length of the move (at a low speed slider a PICK takes minutes,
        and giving up would send STOP in the middle of it): while quiet the PC sends PING every `keepalive` s, which script v9 answers
        during a move. `max_total` caps the whole wait."""
        word = cmd.split("#", 1)[0]
        if word not in ("MOVEABOVE", "PICK", "PLACEAT", "PICKG", "PLACEATG", "LOWER", "HOME", "VIEW", "TDIP"):
            raise ValueError("only MOVEABOVE, PICK, PLACEAT, PICKG, PLACEATG, LOWER, HOME, VIEW and TDIP")
        with_opening = word in ("PICKG", "PLACEATG")
        word = word[:-1] if with_opening else word                    # what the robot answers with
        if word == "VIEW" and "-view" not in (self.version or ""):
            return False, "ERR VIEW needs robot script v10 (it is %s)" % (self.version or "unknown")
        parts = [x for x in cmd.split("#") if x]
        if with_opening and "-open1" not in (self.version or ""):
            return False, "ERR %s a set opening needs a newer robot script (it is %s)" % (word, self.version or "unknown")
        in_tray = not with_opening and (word == "TDIP" or (word == "PICK" and len(parts) in (6, 7)) or (word == "PLACEAT" and len(parts) == 5))
        if in_tray and "-tray2" not in (self.version or ""):
            return False, "ERR %s the tray needs robot script v12 (it is %s)" % (word, self.version or "unknown")
        turned = not with_opening and ((word == "PICK" and len(parts) == 5) or (word == "PLACEAT" and len(parts) == 4))
        if turned and "-rot" not in (self.version or ""):              # capability check: an older script cannot turn the gripper
            return False, "ERR %s rotation needs a newer robot script (it is %s)" % (word, self.version or "unknown")
        with self.io:
            if self.conn is None:
                return False, "the robot is not connected (press Play on test.urp)"
            try:
                guarded_send(self.conn, cmd, self.log, allow_motion=True)
                start = last = ping_at = time.monotonic()
                heard = False
                while True:
                    now = time.monotonic()
                    if now - start > max_total:
                        return False, "no answer within %d s" % max_total
                    if heard and now - last > timeout:
                        return False, "no answer: the robot was silent for %d s" % timeout
                    if not heard and now - start > (first_reply_timeout or timeout):
                        return False, "no reply from the robot within %d s" % (first_reply_timeout or timeout)
                    if heard and now - last >= keepalive and now >= ping_at:
                        guarded_send(self.conn, "PING", self.log)
                        ping_at = now + keepalive
                    try:
                        line = self._readline(min(1.0, max(0.05, keepalive / 4.0)))
                    except socket.timeout:
                        self.last_ping_ok = time.time()          # nothing yet, the connection is fine: the page must not call it lost
                        continue
                    last = time.monotonic()
                    self.last_ping_ok = time.time()
                    if line.startswith("OK PING"):               # the answer to a keep-alive (or a late one): not an answer to the command
                        continue
                    heard = True
                    self.log("<- " + line)
                    if on_line is not None:
                        try:
                            on_line(line)
                        except Exception:                        # noqa: BLE001  (a display callback must never break the move's bookkeeping)
                            pass
                    if line.startswith("OK " + word):
                        return True, line
                    if line.startswith(("ERR " + word, "ERR unknown_command")) or (word == "PICK" and line.startswith("MISS ")):
                        return False, line
            except (OSError, ConnectionError) as e:
                self.log("link lost: %s" % e)
                self._drop()
                return False, "link lost: %s" % e

    # -- what the page shows
    def state(self):
        word, detail = robot_word(self.status, self.conn is not None)
        prog = (self.status or {}).get("programState", "")
        playing = None if self.status is None else ("PLAYING" in prog.upper())
        linked = self.conn is not None and (time.time() - self.last_ping_ok < self.ping_every * 3 + 3
                                            or time.time() - self.linked_at < self.ping_every * 3 + 3)
        return {"ip": self.robot_ip, "port": self.port, "port_error": self.port_error,
                "linked": bool(linked), "playing": playing, "program_state": prog or None,
                "reachable": self.status is not None, "script": self.version, "word": word, "detail": detail,
                "robotmode": (self.status or {}).get("robotmode"), "safety": (self.status or {}).get("safetystatus")}

    def close(self):
        self.stop.set()
        with self.io:
            if self.conn is not None:
                try:
                    guarded_send(self.conn, "QUIT", self.log)
                except Exception:                                    # noqa: BLE001
                    pass
                self._drop()
        if self.srv is not None:
            try:
                self.srv.close()
            except OSError:
                pass


class GripperProbe:
    """Read-only look at the Robotiq driver from this PC. state() -> {"known": bool, ...}; known False = "unknown"."""

    def __init__(self, robot_ip, port=RQ_PORT, every=2.0, timeout=1.5, enabled=lambda: True, log=None):
        self.robot_ip, self.port, self.every, self.timeout = robot_ip, port, every, timeout
        self.enabled = enabled
        self.log = log or (lambda s: None)
        self._state = {"known": False, "why": "not read yet"}
        self.stop = threading.Event()
        self._logged = None

    def start(self):
        threading.Thread(target=self._run, daemon=True, name="gripper-probe").start()
        return self

    def close(self):
        self.stop.set()

    @staticmethod
    def _get(sock, f, word):
        guarded_gripper_get(sock, word)                                # nothing but GET <known word> is ever written
        line = f.readline().strip()
        parts = line.split()
        if len(parts) < 2 or parts[0] != word:
            raise ValueError("unexpected answer %r" % line)
        return int(parts[1])

    def read_once(self):
        with socket.create_connection((self.robot_ip, self.port), timeout=self.timeout) as s:
            s.settimeout(self.timeout)
            f = s.makefile("r", encoding="ascii", errors="replace", newline="\n")
            v = {w: self._get(s, f, w) for w in READ_WORDS}
        act = v["ACT"] == 1 and v["STA"] == 3
        return {"known": True, "activated": act, "fault": v["FLT"], "position": v["POS"], "object": v["OBJ"],
                "raw": v}

    def _run(self):
        while not self.stop.is_set():
            if not self.enabled():
                self._state = {"known": False, "why": "robot not reachable"}
            else:
                try:
                    self._state = self.read_once()
                    self._logged = None
                except (OSError, ValueError) as e:
                    why = "cannot read the gripper driver from this PC (%s)" % (str(e).splitlines()[0][:80] or e.__class__.__name__)
                    self._state = {"known": False, "why": why}
                    if self._logged != why:
                        self._logged = why
                        self.log("gripper: " + why)
            self.stop.wait(self.every)

    def state(self):
        return dict(self._state)
