"""live_priority.py - which tool to remove next, live on the real camera. A PERSON removes every tool by hand.

    1) python live_priority.py        (waits for the robot on port 50007)
    2) press Play on test.urp on the tablet
    3) Enter = look. Remove the tool it names by hand, Enter again: it asks which one you took, looks again
       and checks the camera agrees. Repeat until the tray is empty.

SAFETY: the robot is only ever sent PING, LOCATE and QUIT (robot_guard.py refuses anything else).
LOCATE makes the "Eyes Locate" node move the arm to its saved camera capture pose - the only motion.
Each look = 3 LOCATEs (up to 6 if the shots disagree), so the arm goes to that pose 3-6 times per Enter.

Keys:  Enter = look    o A B = "#A lies on #B"    m = what it learned    p = disabled    q = quit
Tool sizes are estimated in tools.json: nothing to measure or teach.
    python live_priority.py --replay brain_log_20261117.txt        re-run the last recorded session, no robot
Standard library only. Everything (raw robot lines + all printouts) is appended to brain_log_YYYYMMDD.txt.
"""
import argparse
import datetime
import json
import math
import os
import re
import time

from . import advisor as A
from . import priority as P
from . import Brain, Action
from .tools import GRIPPER, ToolSpec
from robot.ports import PortBusy, listen
from robot.robot_guard import SafetyViolation, guarded_send

HERE = os.path.dirname(os.path.abspath(__file__))
EV_RE = re.compile(r"^EV look=(\d+) (\w+)=(.*)$")
REMINDER = "Arm will move ONLY to the camera capture pose. Hand on E-stop."
LAST = {"suggestion": None}          # the latest recommendation (read by the tests' fake person)

out, log_only = A.out, A.log_only


# ------------------------------------------------------------------------------------------------ sources
class SafeLink:
    """The robot connects here when Play is pressed. Writes ONLY through robot_guard.guarded_send."""

    def __init__(self, ip, port, accept_timeout=300):
        srv = listen(port)                 # PortBusy (with the PID) if another program holds it
        srv.settimeout(accept_timeout)
        out("Waiting for the robot on port %d - press Play on test.urp now" % port)
        try:
            conn, addr = srv.accept()
        finally:
            srv.close()
        if addr[0] != ip:
            conn.close()
            raise ConnectionError("unexpected connection from %s (expected %s)" % (addr[0], ip))
        self._conn = conn
        self.buf = b""
        out("RAW connect %s" % self.readline(10))

    def readline(self, timeout):
        self._conn.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self._conn.recv(1024)
            if not chunk:
                raise ConnectionError("robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").rstrip("\r")

    def command(self, cmd, tag, look_no, shot, timeout=A.REPLY_TIMEOUT):
        """Send one allowed command; print + log every line received, exactly. Returns (final_line, item_lines)."""
        guarded_send(self._conn, cmd, log_only)
        items = []
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("no answer to %s within %ds" % (cmd, timeout))
            line = self.readline(left)
            out("%s look=%d shot=%d %s" % (tag, look_no, shot, line))
            if line.startswith("ITEM"):
                items.append(line)
            elif line.startswith("OK") or line.startswith("ERR"):
                return line, items

    def ping(self):
        return self.command("PING", "RAW-PING", 0, 0, timeout=10)[0]

    def shots(self, k, look_no, tag="RAW", first=0):
        result = []
        for s in range(first, first + k):
            if s < 3:
                out("LOOK %d - shot %d/%d: LOCATE -> arm moves to the camera capture pose" % (look_no, s + 1, max(k, 3)))
            else:
                out("LOOK %d - shot %d (extra: the first shots disagreed): LOCATE -> arm moves to the camera capture pose"
                    % (look_no, s + 1))
            final, items = self.command("LOCATE", tag, look_no, s)
            dets = []
            for line in items:
                d = A.parse_item(line, len(dets))
                if d is not None:
                    dets.append(d)
                else:
                    out("  (could not parse this ITEM line - ignored)")
            result.append(dets)
        return result

    def close(self):
        try:
            self.command("QUIT", "RAW-QUIT", 0, 0, timeout=5)
        except Exception:
            pass
        self._conn.close()


class ReplaySource:
    """One recorded live_priority session: its raw lines per look and its events (answers, names, 'o' keys)."""

    def __init__(self, path, session=-1):
        sessions, cur = [], None
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.rstrip("\n")
                if line.startswith("==== ") and " started " in line:
                    # live_priority sessions, and the OR dashboard's (one per brain, same format)
                    cur = [] if ("live_priority" in line or "or_dashboard brain" in line) else None
                    if cur is not None:
                        sessions.append(cur)
                    continue
                if cur is not None:
                    cur.append(line)
        if not sessions:
            raise ValueError("no live_priority session in %s" % path)
        lines = sessions[session]
        self.looks, self.events = {}, {}
        for line in lines:
            m = A.RAW_RE.search(line.strip())
            if m:
                self.looks.setdefault(int(m.group(1)), {}).setdefault(int(m.group(2)), []).append(line.strip())
                continue
            m = EV_RE.match(line.strip())
            if m:
                self.events.setdefault(int(m.group(1)), []).append((m.group(2), m.group(3)))
        out("Replaying session %d of %d from %s: %d looks" % (
            (session % len(sessions)) + 1, len(sessions), path, len(self.looks)))

    def shots(self, k, look_no, tag="RAW", first=0):
        if look_no not in self.looks:
            raise EOFError
        result = []
        for s in sorted(self.looks[look_no]):
            out("LOOK %d - shot %d (recorded)" % (look_no, s + 1))
            dets = []
            for line in self.looks[look_no][s]:
                out(line)
                rest = A.RAW_RE.search(line).group(3)
                if rest.startswith("ITEM"):
                    d = A.parse_item(rest, len(dets))
                    if d is not None:
                        dets.append(d)
            result.append(dets)
        return result

    def event(self, look_no, kind):
        vals = [v for k, v in self.events.get(look_no, []) if k == kind]
        return vals[-1] if vals else None

    def close(self):
        pass


# --------------------------------------------------------------------------------------------- snapshots
tools_json = P.tools_json


def apply_tools(lib, data, names=None):
    """A recorded tools snapshot. A camera type the snapshot does not have yet (an old log, from before the
    names and estimated sizes existed) is taken from today's tools.json."""
    GRIPPER.update(data.get("gripper", {}))
    lib.specs = {int(k): ToolSpec(int(k), v) for k, v in data.get("tools", {}).items()}
    for typ, spec in (names or {}).items():
        if typ not in lib.specs or lib.specs[typ].name == "type%d" % typ:
            lib.specs[typ] = ToolSpec(typ, spec)


def current_names():
    """Today's tools.json: {type: spec dict} (names and estimated sizes)."""
    try:
        with open(os.path.join(HERE, "tools.json"), "r", encoding="utf-8") as f:
            return {int(k): v for k, v in json.load(f).get("tools", {}).items() if v.get("name")}
    except (OSError, ValueError, KeyError):
        return {}


def current_heights():
    try:
        with open(os.path.join(HERE, "brain_memory.json"), "r", encoding="utf-8") as f:
            return {int(k): list(v) for k, v in json.load(f).get("z", {}).items()}
    except (OSError, ValueError, KeyError):
        return {}


def log_event(look_no, kind, value):
    log_only("EV look=%d %s=%s" % (look_no, kind, value))


# ---------------------------------------------------------------------------------------------- printing
# The data comes from priority.py (shared with the OR dashboard); here it is only printed.
def name(brain, tid):
    return P.label(brain, tid)


def print_items(brain, shots, look_no):
    out("\nPARSED ITEMS (per camera shot, in the camera's order)")
    out("  shot idx  type  name          x mm     y mm    z mm    yaw  dist mm  zone  reach")
    rows = P.items(brain, shots)
    for s, dets in enumerate(shots):
        if not dets:
            out("  %4d   -  (nothing detected)" % (s + 1))
        for r in (r for r in rows if r["shot"] == s + 1):
            out("  %4d %3d  %4d  %-11s %8.1f %8.1f %7.1f %6.1f %8.1f  %-4s  %s" % (
                r["shot"], r["idx"], r["type"], r["name"][:11], r["x"], r["y"], r["z"], r["yaw"], r["dist"],
                r["zone"], r["reach"]))
    fused = P.fused(brain, shots)
    out("FUSED (all %d shots merged into tools)" % len(shots))
    for d in fused:
        out("  type %d %-11s x=%7.1f y=%7.1f z=%5.1f yaw=%5.1f  seen in %d/%d shots%s" % (
            d["type"], d["name"][:11], d["x"], d["y"], d["z"], d["yaw"], d["hits"], d["shots"],
            "" if d["last"] else "  (missed in the last shot)"))
    return fused


def name_new_types(brain, fused, asked, look_no):
    """First time a camera type number shows up: ask what it is, save it in tools.json."""
    for d in fused:
        spec = brain.lib.get(d["type"])
        if spec.name != "type%d" % d["type"] or d["type"] in asked:
            continue
        asked.add(d["type"])
        nm = A.ask("NEW camera type %d (at x=%.0f y=%.0f). What is it? e.g. scissors / stick / round box"
                   % (d["type"], d["x"], d["y"]), "type%d" % d["type"])
        if nm and nm != "type%d" % d["type"]:
            spec.name = nm
            brain.lib.save()
            log_event(look_no, "tools", json.dumps(tools_json(brain.lib)))
            out("  saved: camera type %d = '%s' -> %s" % (d["type"], nm, brain.lib.path))


def print_world(brain, rep):
    W = P.world(brain, rep)
    out("\nWORLD STATE (stable ids)")
    out("  id   type  name          state                   x mm    y mm   z mm   rise   yaw  seen")
    for t in W["tracks"]:
        rise = "%+5.1f" % t["rise"] if t["rise"] is not None else "    ?"
        out("  #%-3d %4d  %-11s  %-22s %7.1f %7.1f %6.1f  %s %5.0f  %d/%d%s" % (
            t["id"], t["type"], t["name"][:11], ", ".join(t["states"]) or "-", t["x"], t["y"], t["z"], rise,
            t["yaw"], t["hits"], t["shots"], "" if t["taught"] else "  (no size: treated as a circle)"))
    for lst in W["lists"]:
        out("  %s: %s" % (lst["label"], lst["text"]))
    out("RELATIONS")
    for pr in W["pairs"]:
        clues = ", ".join("%s %+.2f" % kv for kv in pr["clues"].items())
        out("  %s   (clues for %s on %s: %s)%s" % (pr["text"], name(brain, pr["a"]), name(brain, pr["b"]),
                                                  clues or "none", "" if pr["sure"] else "   <- NOT SURE who is on top"))
        if pr["lock"] > 0.0:
            out("  %s / %s interlocked: %.0f%%" % (name(brain, pr["a"]), name(brain, pr["b"]), 100 * pr["lock"]))
    for f in W["fingers"]:
        out("  %s: a finger would hit %s" % (name(brain, f["id"]), name(brain, f["other"])))
    for g in W["grips"]:
        out("  %s: round, freest grip angle %.0f deg" % (name(brain, g["id"]), g["deg"]))
    if not W["pairs"] and not W["fingers"] and not W["grips"]:
        out("  no tools touching")


def print_ranking(brain, rep):
    """Every tool, best first, with its expected cost, action type and one-line reason. Returns LOW CONFIDENCE text."""
    R = P.ranking(brain, rep)
    out("\nRANKING (expected total cost to clear the tray if this tool goes first; 1 = one easy step)")
    if R["status"] != "act":
        out("  nothing to rank (%s)" % R["status"])
        return ""
    for r in R["rows"]:
        also = ", ".join("%s %.2f" % (a["action"], a["cost"]) for a in r["also"])
        out("  %d. %-16s cost %5.2f  action: %-11s works %3.0f%%  - %s%s" % (
            r["rank"], r["label"], r["cost"], r["action"], 100 * r["p"], r["why"], ("   (also: %s)" % also) if also else ""))
    for u in R["unranked"]:
        out("  -  %-16s not ranked: %s" % (u["label"], u["why"]))
    if R["tie"]:
        out("  " + R["tie"]["text"])
    return R["low"]


def print_next(brain, rep, low):
    text = P.next_step(brain, rep)["text"]
    bar = "=" * max(60, len(text) + 4)
    out("\n" + bar)
    out("  " + text + ("      [%s]" % low if low else ""))
    if rep.action.kind != "look":
        out("  reason: " + P.plain_reason(brain, rep)[0])
    out(bar)


def print_count(brain, rep):
    out(P.count_line(brain, rep))
    for line in brain.summary():
        out("  " + line)


def check_answer(brain, said, rep, pending_checks):
    """Compare what the person said they removed with what the camera saw. Returns the notes for the history."""
    notes = [n["text"] for n in P.check_answer(brain, said, rep, pending_checks)]
    out("\nCHECK (what you said vs what the camera sees)")
    for n in notes or ["(nothing to check)"]:
        out("  " + n)
    return notes


def print_history(history):
    out("\nHISTORY")
    out("  look  you removed before it    camera: removed              recommended next")
    for h in history:
        out("  %4d  %-24s %-28s %s" % (h["look"], h["said"], h["removed"] or "-", h["next"]))
        for n in h["notes"]:
            if not n.startswith("CHECK OK"):
                out("        ! " + n)


# ------------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Live removal priority (camera only, tools removed by hand).")
    ap.add_argument("--shots", type=int, default=3, help="camera shots per look (default 3, up to 6)")
    ap.add_argument("--port", type=int, default=A.LISTEN_PORT)
    ap.add_argument("--robot-ip", default=None)
    ap.add_argument("--caps", default="pick,extract,push",
                    help="action types the planner may consider (it is only a ranking: you remove by hand)")
    ap.add_argument("--replay", default="", help="re-run a recorded session instead of using the robot")
    ap.add_argument("--session", type=int, default=-1, help="with --replay: which session in the file (default last)")
    a = ap.parse_args()
    replay = bool(a.replay)

    if not replay:
        A.LOG = open(os.path.join(HERE, "brain_log_%s.txt" % datetime.date.today().strftime("%Y%m%d")), "a",
                     encoding="utf-8")
    out("==== live_priority started %s ====" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    out("SAFETY: only PING / LOCATE / QUIT are ever sent. LOCATE moves the arm to the camera capture pose")
    out("        (3 times per look, up to 6). No MOVE, no POINT, no gripper. You remove every tool by hand.")
    ip = a.robot_ip or A.read_env(os.path.join(HERE, ".env")).get("ROBOT_IP", A.ROBOT_IP)
    caps = tuple(c.strip() for c in a.caps.split(",") if c.strip())
    brain = Brain(tools_path=None if replay else os.path.join(HERE, "tools.json"),
                  memory_path=None if replay else os.path.join(HERE, "brain_memory.json"),
                  caps=caps, mode="human")
    history, asked, pending_checks = [], set(), set()
    rep, src = None, None
    try:
        if replay:
            src = ReplaySource(a.replay, a.session)
            for kind, val in src.events.get(0, []):
                if kind == "tools":
                    apply_tools(brain.lib, json.loads(val), current_names())
                elif kind == "memory":
                    m = json.loads(val)
                    brain.mem.counts = {k: list(v) for k, v in m.get("counts", {}).items()}
                    brain.mem.z = {int(k): list(v) for k, v in m.get("z", {}).items()}
                    for typ, zs in current_heights().items():       # resting heights an old log did not have
                        brain.mem.z.setdefault(typ, zs)
        else:
            log_event(0, "tools", json.dumps(tools_json(brain.lib)))
            log_event(0, "memory", json.dumps({"counts": brain.mem.counts,
                                               "z": {str(k): v for k, v in brain.mem.z.items()}}))
            out("\n" + REMINDER)
            src = SafeLink(ip, a.port)
            src.ping()
        while True:
            if replay:
                key = ""
            else:
                out("\n" + REMINDER)
                key = input("[Enter]=look  o A B=A lies on B  m=memory  p=(disabled)  q=quit > ").strip().lower()
                log_only("> " + key)
            if key == "q":
                break
            if key == "p":
                out("disabled: gripper/pointing not allowed now")
                continue
            if key == "m":
                A.show_memory(brain)
                continue
            if key.startswith("o"):
                ids = [int(v) for v in re.findall(r"\d+", key)]
                if rep is not None and len(ids) == 2 and brain.tell_on_top(ids[0], ids[1]):
                    log_event(brain.look, "tell", "%d,%d" % tuple(ids))
                    out("Noted: #%d lies on #%d. Plan again:" % tuple(ids))
                    rep2 = brain.replan()
                    print_next(brain, rep2, print_ranking(brain, rep2))
                    rep.action, rep.plan, rep.rel = rep2.action, rep2.plan, rep2.rel
                    LAST["suggestion"] = rep.action
                    brain.mem.save()
                else:
                    out("Type it like:  o 2 1   (meaning #2 lies on #1). Both must be on the tray and touching.")
                continue
            if key == "t":
                if A.robot_ready(ip):
                    out(REMINDER)
                    A.teach(src, brain, a.shots, brain.look + 1)
                    log_event(brain.look, "tools", json.dumps(tools_json(brain.lib)))
                continue
            if key:
                out("unknown key %r" % key)
                continue

            # ---- Enter: what did the person take since the last look?
            if not replay and not A.robot_ready(ip):
                continue
            if replay and brain.look + 1 not in src.looks:
                out("(end of the recording)")
                break
            said, said_txt = None, "-"
            if rep is not None:
                sug = rep.action.track_id if rep.action.kind in ("pick", "extract", "push", "human") else None
                default = "#%d" % sug if sug else "none"
                live_ids = [t.id for t in rep.tracks]
                while True:
                    ans = (src.event(brain.look, "removed") or default) if replay else \
                        A.ask("Which tool did you remove? (#id, or 'none')", default)
                    ans = ans.strip().lower()
                    if ans in ("none", "0", "-"):
                        break
                    m = re.findall(r"\d+", ans)
                    if m and int(m[0]) in live_ids:
                        said = int(m[0])
                        break
                    out("  not a tool on the tray: %r. On the tray: %s" % (ans, " ".join("#%d" % i for i in live_ids)))
                    if replay:
                        break
                if not replay:
                    log_event(brain.look, "removed", "#%d" % said if said else "none")
                said_txt = name(brain, said) if said else "nothing"
                out("  -> committed: you removed %s" % said_txt)
                t = brain.world.tracks.get(said) if said else None
                brain.commit(Action("human", said, xy=(t.x, t.y), name=brain.lib.name(t.type)) if t
                             else Action("look"))

            # ---- look
            look_no = brain.look + 1
            try:
                shots = src.shots(a.shots, look_no)
            except EOFError:
                out("(end of the recording)")
                break
            while not replay and brain.want_more(shots):
                shots += src.shots(1, look_no, first=len(shots))
            fused = print_items(brain, shots, look_no)
            if not replay:
                name_new_types(brain, fused, asked, look_no - 1)
            rep = brain.observe(shots)
            out("\nBRAIN REPORT")
            for line in rep.lines:
                if not line.startswith(("NEXT ->", "TIE between", "COUNT", "       ")):
                    out(line)
            print_world(brain, rep)
            notes = check_answer(brain, said, rep, pending_checks) if look_no > 1 else []
            low = print_ranking(brain, rep)
            print_next(brain, rep, low)
            print_count(brain, rep)
            LAST["suggestion"] = rep.action if rep.action.kind in ("pick", "extract", "push", "human") else None
            history.append({"look": look_no, "said": said_txt, "notes": notes,
                            "removed": ", ".join(name(brain, t) for t in rep.diff.removed),
                            "next": "remove %s" % name(brain, rep.action.track_id) if LAST["suggestion"] else rep.action.kind})
            brain.mem.save()
            if replay:                                   # what the person told the brain after this look
                for kind, val in src.events.get(look_no, []):
                    if kind == "tools":
                        apply_tools(brain.lib, json.loads(val), current_names())
                    elif kind == "tell":
                        top, bot = [int(v) for v in val.split(",")]
                        if brain.tell_on_top(top, bot):
                            out("Noted (recorded): #%d lies on #%d. Plan again:" % (top, bot))
                            rep2 = brain.replan()
                            print_next(brain, rep2, print_ranking(brain, rep2))
                            rep.action, rep.plan, rep.rel = rep2.action, rep2.plan, rep2.rel
            if rep.action.kind == "done":
                break
    except KeyboardInterrupt:
        out("Ctrl+C")
    except SafetyViolation as e:
        out("[STOP] %s" % e)
    except PortBusy as e:
        out("[STOP] %s" % e)
    except (ConnectionError, TimeoutError, OSError) as e:
        out("[FAIL] link lost: %s - check the tablet (error? protective stop?)" % e)
    finally:
        out("\nFINAL")
        for line in brain.summary():
            out("  " + line)
        print_history(history)
        if src is not None:
            src.close()
        out("==== live_priority stopped ====")
        if A.LOG:
            A.LOG.close()
            A.LOG = None


if __name__ == "__main__":
    main()
