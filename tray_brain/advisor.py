"""advisor.py - run the brain live on the real camera. The robot only LOOKS (and, if you ask, points).

    1) python advisor.py          2) press Play on test.urp

Each time you press Enter it takes 3 camera shots, tells you which tools it sees, what changed since the last
look, and the order to take them in the fewest steps. Take the tool it suggests (or any other) by hand, press
Enter again: it checks what really left the tray and plans again.

Keys:  Enter = look    p = DISABLED (safety rule: the robot is only sent PING / LOCATE / QUIT)
       o 2 1 = tell it "#2 lies on #1" (it then learns which of its clues to trust on this camera)
       m = what it has learned    q = quit
       (tool sizes are estimated in tools.json: nothing to measure or teach)

    python advisor.py --replay brain_log_20261117.txt     re-run a recorded session without the robot
Standard library only. Everything is appended to brain_log_YYYYMMDD.txt.
"""
import argparse
import datetime
import math
import os
import re
import socket
import sys
import time

from brain import Brain, Detection, rotvec_to_yaw_deg
from brain.tools import ToolSpec
from brain.world import merge_shots
from ports import PortBusy, listen
from robot_guard import guarded_send

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_IP = "192.168.1.2"
DASH_PORT = 29999
LISTEN_PORT = 50007
REPLY_TIMEOUT = 90

POSE_RE = re.compile(r"pose=p\[([^\]]+)\]")
TYPE_RE = re.compile(r"type=(-?\d+)")
REACH_RE = re.compile(r"reach=(\S+)")
RAW_RE = re.compile(r"^RAW look=(\d+) shot=(\d+) (.*)$")

LOG = None


def out(msg=""):
    try:
        print(msg)
    except UnicodeEncodeError:          # a tool name the Windows console cannot show must not stop the session
        print(msg.encode("ascii", "replace").decode("ascii"))
    if LOG:
        LOG.write(msg + "\n")
        LOG.flush()


def log_only(msg):
    if LOG:
        LOG.write(msg + "\n")
        LOG.flush()


def read_env(path):
    """ROBOT_IP from a .env file next to this script, if there is one."""
    env = {}
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                if "=" in line and not line.lstrip().startswith("#"):
                    k, v = line.strip().split("=", 1)
                    env[k.strip()] = v.strip()
    return env


def parse_item(line, index):
    """'ITEM type=1 reach=ok pose=p[x, y, z, rx, ry, rz]' (metres, radians) -> Detection (mm, degrees)."""
    m, t = POSE_RE.search(line), TYPE_RE.search(line)
    if not m or not t:
        return None
    try:
        x, y, z, rx, ry, rz = [float(v) for v in m.group(1).split(",")]
    except ValueError:
        return None
    r = REACH_RE.search(line)
    return Detection(int(t.group(1)), x * 1000.0, y * 1000.0, z * 1000.0, rotvec_to_yaw_deg(rx, ry, rz),
                     reach=r.group(1) if r else "ok", index=index)


def robot_ready(ip):
    """The robot moves to its camera pose on every look: only allow that when it is running normally."""
    try:
        with socket.create_connection((ip, DASH_PORT), timeout=3) as s:
            f = s.makefile("rw", encoding="utf-8", newline="\n")
            f.readline()
            st = {}
            for cmd in ("robotmode", "safetystatus", "programState"):
                f.write(cmd + "\n")
                f.flush()
                st[cmd] = f.readline().strip().upper()
    except OSError as e:
        out("[FAIL] dashboard unreachable: %s" % e)
        return False
    bad = []
    if "RUNNING" not in st["robotmode"]:
        bad.append("robot not RUNNING")
    if "NORMAL" not in st["safetystatus"]:
        bad.append("safety not NORMAL (protective stop / E-stop?)")
    if "PLAYING" not in st["programState"]:
        bad.append("test.urp not playing")
    if bad:
        out("[FAIL] not ready: " + "; ".join(bad))
    return not bad


class Robot:
    """The line protocol the robot scripts speak (see robot/README.md). The robot is the client; it connects when you press Play."""

    def __init__(self, ip, port):
        self.ip = ip
        srv = listen(port)                 # PortBusy (with the PID) if another program holds it
        srv.settimeout(300)
        out("Waiting for the robot - press Play on test.urp")
        try:
            self.conn, addr = srv.accept()
        finally:
            srv.close()
        if addr[0] != ip:
            self.conn.close()
            raise ConnectionError("unexpected connection from %s" % addr[0])
        self.buf = b""
        out("[OK] " + self.readline(10))

    def readline(self, timeout):
        self.conn.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self.conn.recv(1024)
            if not chunk:
                raise ConnectionError("robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def command(self, cmd, timeout=REPLY_TIMEOUT, quiet=False):
        """Send one command (PING / LOCATE / QUIT only - see robot_guard.py). Returns (ok, final_line, item_lines)."""
        guarded_send(self.conn, cmd, log_only)
        items = []
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("no answer to %s within %ds" % (cmd, timeout))
            line = self.readline(left)
            if line.startswith("ITEM"):
                items.append(line)
            elif line.startswith("OK") or line.startswith("ERR"):
                if not quiet or line.startswith("ERR") and "LOCATE" not in line:
                    out("  robot: " + line)
                return line.startswith("OK"), line, items
            elif line and not quiet:
                out("  robot: " + line.replace("STEP ", ""))

    def shots(self, k, look_no, tag="RAW", first=0):
        """k camera shots of the tray as lists of Detection. An empty tray is a valid answer.

        Every line the robot sent is logged under `tag`; only RAW lines are used by --replay.
        first: number of the first shot, when these are extra shots of a look already started."""
        result = []
        for s in range(first, first + k):
            out("  camera shot %d/%d -> LOCATE (arm moves to the camera capture pose)" % (s + 1, max(first + k, 3)))
            _, final, items = self.command("LOCATE", quiet=True)
            dets = []
            for line in items:
                log_only("%s look=%d shot=%d %s" % (tag, look_no, s, line))
                d = parse_item(line, len(dets))
                if d is not None:
                    dets.append(d)
            log_only("%s look=%d shot=%d END %s" % (tag, look_no, s, final))
            result.append(dets)
        return result

    def close(self):
        try:
            self.command("QUIT", 5, quiet=True)
        except Exception:
            pass
        self.conn.close()


class Replay:
    """Feeds the shots recorded in a log file back in, one look per Enter."""

    def __init__(self, path):
        self.looks = {}
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                m = RAW_RE.search(line.strip())
                if not m:
                    continue
                look, s, rest = int(m.group(1)), int(m.group(2)), m.group(3)
                shots = self.looks.setdefault(look, {})
                dets = shots.setdefault(s, [])
                if rest.startswith("ITEM"):
                    d = parse_item(rest, len(dets))
                    if d is not None:
                        dets.append(d)
        self.order = sorted(self.looks)
        out("Replaying %d recorded looks from %s" % (len(self.order), path))

    def shots(self, k, look_no, tag="RAW"):
        if not self.order:
            raise EOFError
        look = self.order.pop(0)
        return [self.looks[look][s] for s in sorted(self.looks[look])]

    def close(self):
        pass


def ask(prompt, default=None, cast=str):
    while True:
        raw = input("  %s%s: " % (prompt, " [%s]" % default if default is not None else "")).strip()
        log_only("  %s: %s" % (prompt, raw))
        if not raw and default is not None:
            return default
        try:
            return cast(raw)
        except ValueError:
            print("  please type a number")


def teach(src, brain, shots, look_no):
    """Teach one tool's shape: two looks tell the direction of its axis, a ruler gives the rest."""
    out("\nTEACH A TOOL. Put ONE tool alone on the tray, flat, away from the walls.")
    input("  Press Enter when it is there...")
    a = merge_shots(src.shots(shots, look_no, tag="TEACH"), brain.lib, brain.world.cfg)
    if len(a) != 1:
        out("  I see %d tools - there must be exactly one. Nothing saved." % len(a))
        return
    out("  seen: type %d at x=%.1f y=%.1f z=%.1f angle=%.0f" % (a[0].type, a[0].x, a[0].y, a[0].z, a[0].yaw))
    old = brain.lib.get(a[0].type)
    kind = ask("shape: 1 = straight (forceps, probe, scalpel)   2 = two finger rings (scissors, clamp)   "
               "3 = round (one circle: a small box, a cup)",
               {"ring_handle": 2, "round": 3}.get(old.kind, 1), int)
    if kind == 3:
        # A circle has no tip and no axis, so there is nothing to slide: its size is all the brain needs.
        d = old.to_dict()
        d["name"] = ask("name", old.name)
        d["kind"] = "round"
        d["diameter"] = ask("diameter across the circle, mm", old.diameter or 50.0, float)
        d["axis_deg"] = 0.0
        d["calibrated"] = True
        brain.lib.specs[a[0].type] = ToolSpec(a[0].type, d)
        brain.lib.save()
        brain.mem.see_z(a[0].type, a[0].z)           # alone on the tray: this is its resting height
        brain.mem.save()
        out("  saved '%s' (type %d): round, diameter %.0f mm, resting height %.1f mm -> %s" % (
            d["name"], a[0].type, d["diameter"], brain.mem.nominal_z(a[0].type), brain.lib.path))
        return
    out("  Now slide it about 5 cm in the direction of its TIP (the working end), WITHOUT turning it.")
    input("  Press Enter when done...")
    b = merge_shots(src.shots(shots, look_no, tag="TEACH"), brain.lib, brain.world.cfg)
    if len(b) != 1 or b[0].type != a[0].type:
        out("  The second look does not show the same single tool. Nothing saved.")
        return
    dx, dy = b[0].x - a[0].x, b[0].y - a[0].y
    dist = math.hypot(dx, dy)
    turn = min((b[0].yaw - a[0].yaw) % 360.0, (a[0].yaw - b[0].yaw) % 360.0)
    turn = min(turn, abs(180.0 - turn))              # a half-turn report is normal for look-alike ends
    if dist < 20.0:
        out("  It only moved %.0f mm - slide it further (4-6 cm). Nothing saved." % dist)
        return
    if turn > 10.0:
        out("  It turned by %.0f degrees while sliding - try again, keeping it straight. Nothing saved." % turn)
        return
    d = old.to_dict()
    d["axis_deg"] = (math.degrees(math.atan2(dy, dx)) - a[0].yaw) % 360.0
    d["name"] = ask("name", old.name)
    d["kind"] = "ring_handle" if kind == 2 else "straight"
    d["length"] = ask("length end to end, mm", old.length, float)
    d["width"] = ask("width where the gripper holds it (the middle), mm", old.width, float)
    if kind == 2:
        d["ring_d"] = ask("outer diameter of one finger ring, mm", old.ring_d, float)
        d["symmetry"] = 360.0
    else:
        same = ask("do both ends look the same to the camera? y/n", "n")
        d["symmetry"] = 180.0 if same.lower().startswith("y") else 360.0
    d["calibrated"] = True
    brain.lib.specs[a[0].type] = ToolSpec(a[0].type, d)
    brain.lib.save()
    for det in (a[0], b[0]):
        brain.mem.see_z(det.type, det.z)             # alone on the tray: this is its resting height
    brain.mem.save()
    out("  saved '%s' (type %d): axis offset %.0f deg, resting height %.1f mm -> %s" % (
        d["name"], a[0].type, d["axis_deg"], brain.mem.nominal_z(a[0].type), brain.lib.path))


def show_memory(brain):
    m = brain.mem
    out("\nWHAT I HAVE LEARNED")
    out("  clues about which tool is on top (how often each was right; 50%% = useless):")
    for k, label in (("z", "the higher one"), ("hits", "the one seen in every shot"),
                     ("rank", "the one the camera lists first"), ("landed", "the one just knocked")):
        c = m.counts.get("cue:" + k, (0, 0))
        out("    %-32s %3.0f%%  (%d checks)" % (label, 100 * m.rate("cue:" + k), c[0] + c[1]))
    out("  height noise of the camera: %.2f mm per shot%s" % (
        m.z_sigma(brain.world.cfg.z_sigma), "" if m.counts.get("z_var", (0, 0))[1] >= 10 else "  (default, not measured yet)"))
    for typ, spec in sorted(brain.lib.specs.items()):
        nz = m.nominal_z(typ)
        c = m.counts.get("pick:%d" % typ, (0, 0))
        out("  type %d %-10s %s  resting height %s  free picks %d/%d" % (
            typ, spec.name, "size estimated" if spec.estimated else ("size set" if spec.calibrated else "size unknown"),
            "%.1f mm" % nz if nz is not None else "unknown", c[0], c[0] + c[1]))


def main():
    global LOG
    ap = argparse.ArgumentParser(description="Live tray advisor (looks only).")
    ap.add_argument("--shots", type=int, default=3, help="camera shots per look (default 3)")
    ap.add_argument("--port", type=int, default=LISTEN_PORT)
    ap.add_argument("--robot-ip", default=None)
    ap.add_argument("--want", default="", help="only fetch these tool types, e.g. 1,3")
    ap.add_argument("--expect", default="", help="kit list as type:count, e.g. 1:1,2:1,3:2")
    ap.add_argument("--replay", default="", help="re-run a recorded log instead of using the robot")
    a = ap.parse_args()

    env = read_env(os.path.join(HERE, ".env"))
    ip = a.robot_ip or env.get("ROBOT_IP", ROBOT_IP)
    if not a.replay:
        LOG = open(os.path.join(HERE, "brain_log_%s.txt" % datetime.date.today().strftime("%Y%m%d")), "a",
                   encoding="utf-8")
    out("==== advisor started %s ====" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))

    expected = {int(k): int(v) for k, v in (e.split(":") for e in a.expect.split(",") if e)} or None
    brain = Brain(tools_path=os.path.join(HERE, "tools.json"),
                  memory_path=None if a.replay else os.path.join(HERE, "brain_memory.json"),
                  mode="human", expected=expected)
    if a.want:
        brain.goal = set(int(t) for t in a.want.split(","))
    try:
        src = Replay(a.replay) if a.replay else Robot(ip, a.port)
    except PortBusy as e:
        out("[STOP] %s" % e)
        out("==== advisor stopped ====")
        return
    untaught_warned = False
    suggestion = None
    try:
        while True:
            key = "" if a.replay else input("\n[Enter]=look  o A B=A lies on B  m=memory  q=quit > ").strip().lower()
            log_only("> " + key)
            if key == "q":
                break
            if key.startswith("o"):
                ids = re.findall(r"\d+", key)
                if len(ids) == 2 and brain.tell_on_top(int(ids[0]), int(ids[1])):
                    out("Noted: #%s lies on #%s." % (ids[0], ids[1]))
                    rep = brain.replan()
                    for st in rep.plan.steps:
                        out("  %-7s #%d  %3d%%" % (st.kind.upper(), rep.rel.ids[st.i], round(100 * st.p)))
                    suggestion = rep.action if rep.action.kind in ("pick", "extract") else None
                    brain.commit(rep.action)
                    brain.mem.save()
                    show_memory(brain)
                else:
                    out("Type it like:  o 2 1   (meaning #2 lies on #1). Both must be on the tray and touching.")
                continue
            if key == "m":
                show_memory(brain)
                continue
            if key == "t":
                if a.replay or robot_ready(ip):
                    teach(src, brain, a.shots, brain.look + 1)
                continue
            if key == "p":
                out("disabled: gripper/pointing not allowed now")     # safety rule: no POINT / MOVE is ever sent
                continue
            if not a.replay and not robot_ready(ip):
                continue
            try:
                shots = src.shots(a.shots, brain.look + 1)
            except EOFError:
                out("(end of the recording)")
                break
            while not a.replay and brain.want_more(shots):       # the shots disagree: one more settles it
                shots += src.shots(1, brain.look + 1, first=len(shots))
            rep = brain.observe(shots)
            out("")
            out(rep.text())
            if not untaught_warned and any(not brain.lib.get(t.type).calibrated for t in rep.tracks):
                out("NOTE: a camera number without a size in tools.json is treated as a circle.")
                untaught_warned = True
            suggestion = rep.action if rep.action.kind in ("pick", "extract") else None
            brain.commit(rep.action)
            brain.mem.save()
    except KeyboardInterrupt:
        out("Ctrl+C")
    except (ConnectionError, TimeoutError, OSError) as e:
        out("[FAIL] link lost: %s - check the tablet (error? protective stop?)" % e)
    finally:
        src.close()
        out("==== advisor stopped ====")


if __name__ == "__main__":
    main()
