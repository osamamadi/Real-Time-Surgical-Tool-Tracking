"""cycle.py - one instrument at a time, from HOME and back to HOME (fixed capture-pose mode, the default):

    PICK -> HOME -> check it left the table -> PLACEAT its destination -> HOME -> check it arrived there

Without a destination for that tool: PICK -> HOME -> check, then the person clicks where to put it (PLACEAT -> HOME -> check).
In the tray (from the TRAY pose, robot script v12): PICK or PLACEAT, then a look. The robot comes back to TRAY by itself, also after a miss.
Every motion goes through ArmMove (all its checks, STOP, dry run). Any reply that is not OK, any failed check and STOP end the cycle:
nothing is retried and nothing more moves. The next instrument is detected again from HOME.

Destinations: data/calib/destinations.json  {"tweezers": [{"x_mm": -300, "y_mm": 150, "axis_deg": 90}], ...}  one or more slots per
class; x, y = where the GRASP point goes; axis_deg = the direction the tool should lie in (base frame, 0 = +x; for ring tools from the ring
end to the tip). axis_deg needs gripper rotation; without it the tool is put down the way it was picked.

For autonomous sorting later: order_jobs() and AutoSorter run the same cycle tool after tool. Not reachable from the page.
"""
import json
import math
import threading
import time

import numpy as np

from . import grasp as G
from . import grasp_orientation as O
from . import plain as P

DEST_CLEAR_MM = 30.0          # a destination with a tool this close counts as full
SPOT_PX = 8                   # "still there": a tool of that class covering the grasp pixel (within this)
ARRIVE_MM = 25.0              # "arrived": a tool of that class covering the destination within this
AXIS_TOL_DEG = 15.0           # ... lying within this of the wanted direction
CLOSED_EMPTY = 225            # gripper position at or beyond this holds nothing (the robot's own MISS limit)
VIEW_TIMEOUT_S = 8.0          # a fresh detection from HOME must arrive within this
STEP_TIMEOUT_S = 960.0        # longer than robot_link's own cap: a safety net only


# ------------------------------------------------------------------------------------------------ destinations
def load_destinations(path, classes):
    """-> ({class: [{"x_mm", "y_mm", "axis_deg" or None}]}, error text or ""). Missing file = no destinations."""
    if not path:
        return {}, ""
    try:
        with open(path, "r", encoding="utf-8") as f:
            doc = json.load(f)
    except FileNotFoundError:
        return {}, ""
    except (OSError, ValueError):
        return {}, "destinations.json is unreadable: no destinations"
    out, bad = {}, []
    for cls, slots in (doc if isinstance(doc, dict) else {}).items():
        good = []
        for s in slots if isinstance(slots, list) else [slots]:
            try:
                x, y = float(s["x_mm"]), float(s["y_mm"])
                a = s.get("axis_deg")
                if not (math.isfinite(x) and math.isfinite(y)) or cls not in classes:
                    raise ValueError
                good.append({"x_mm": x, "y_mm": y, "axis_deg": None if a is None else float(a)})
            except (KeyError, TypeError, ValueError):
                bad.append(cls)
        if good:
            out[cls] = good
    return out, ("destinations.json: ignored entries for %s" % ", ".join(sorted(set(bad)))) if bad else ""


def _disk(shape, u, v, r):
    h, w = shape
    yy, xx = np.ogrid[:h, :w]
    return (xx - u) ** 2 + (yy - v) ** 2 <= r * r


def covers(det, u, v, radius_px):
    m = getattr(det, "mask", None)
    return m is not None and bool((m & _disk(m.shape, u, v, radius_px)).any())


def _px(xy_mm, T, intr, z):
    p = G.pixel_of([xy_mm[0], xy_mm[1], z], T, intr)
    return float(p[0]), float(p[1])


def _ppm(u, v, T, intr, z):
    a = G.table_points([u, u + 10.0], [v, v], T, intr, z)
    return 10.0 / float(np.linalg.norm(a[1, :2] - a[0, :2]))


def slot_in_view(slot, T, intr, z, margin=10):
    u, v = _px((slot["x_mm"], slot["y_mm"]), T, intr, z)
    return margin <= u < int(intr.get("width") or 640) - margin and margin <= v < int(intr.get("height") or 480) - margin


def free_slot(slots, dets, T, intr, z):
    """The first slot with no detected tool within DEST_CLEAR_MM of it, else None."""
    for s in slots:
        u, v = _px((s["x_mm"], s["y_mm"]), T, intr, z)
        r = DEST_CLEAR_MM * _ppm(u, v, T, intr, z)
        if not any(covers(d, u, v, r) for d in dets):
            return s
    return None


def place_turns(pick_turn, tool_deg, heading_deg, want_deg, limit=270):
    """The gripper turns for the put-down that leave the tool at want_deg, the best first (the arm takes the first it can do).
    The tool moves with the gripper: its direction changes by (put-down turn - pick turn). heading_deg (ring tools: ring end -> tip,
    0..360): the SAME end points the same way every time, so the only other choice is the long way round. Without it the tool is a line:
    either way round will do."""
    if heading_deg is not None:
        d = int(round((pick_turn + want_deg - heading_deg + 180.0) % 360.0 - 180.0))
        d = 180 if d == -180 else d
        other = d - 360 if d > 0 else d + 360
    else:
        d = int(round(O.wrap90(pick_turn + want_deg - tool_deg)))
        other = d - 180 if d > 0 else d + 180
    return [t for t in (d, other) if abs(t) <= limit]


def final_axis(tool_deg, pick_turn, put_turn):
    """Where the tool's long axis points after the put-down (deg, 0..180)."""
    return (tool_deg + put_turn - pick_turn) % 180.0


def still_there(dets, cls, pixel):
    return any(d.class_name == cls and covers(d, pixel[0], pixel[1], SPOT_PX) for d in dets)


def found_at(dets, cls, xy_mm, T, intr, z):
    u, v = _px(xy_mm, T, intr, z)
    r = ARRIVE_MM * _ppm(u, v, T, intr, z)
    return next((d for d in dets if d.class_name == cls and covers(d, u, v, r)), None)


# ------------------------------------------------------------------------------------------------ one cycle
_STEP_TEXT = {"pick": "Picking %s...", "home": "Going home...", "tray": "Going to the tray...", "dip": "Testing the descent...",
              "verify_tray_pick": "Checking the grasp...", "verify_tray_place": "Checking the tray...", "verify_pick": "Checking the grasp...", "place": "Placing %s...",
              "verify_place": "Checking the destination..."}


class Cycle:
    """Runs one job's steps on the ArmMove that made it. job: {"name", "steps", "pick": (command, info) | None, "place": {...} | None,
    "pick_pixel", "view": {"T", "intr", "table_z_mm"}}. In a dry run every step is instant and nothing is checked by eye."""

    def __init__(self, arm):
        self.arm = arm
        self.step, self.name, self.result = "", None, None
        self._thread = None
        self._stops = 0

    def aborted(self):
        return self.arm.stops != self._stops

    def running(self):
        return bool(self.step)

    def status_text(self):
        t = _STEP_TEXT.get(self.step, "Working...")
        return t % P.tool(self.name) if "%s" in t else t

    def start(self, job, stops):
        """Called with arm.lock held (from ArmMove.go). stops: the STOP count when the person confirmed."""
        self._stops = stops
        self.name, self.result, self.step = job["name"], None, job["steps"][0]
        if self.arm.dry_run:
            self._run(job)
            return
        self._thread = threading.Thread(target=self._run, args=(job,), daemon=True, name="sort-cycle")
        self._thread.start()

    def _run(self, job):
        ok, text, kind = True, "", P.OK
        try:
            for step in job["steps"]:
                if self.aborted():
                    ok, text, kind = False, "Stopped", P.WARN
                    break
                self.step = step
                ok, text, kind = getattr(self, "_" + step)(job)
                self.arm._event("cycle_step", step=step, ok=ok, result=text or None)
                if not ok:
                    break
        except Exception as e:                                     # noqa: BLE001 - never leave the page "busy" forever
            ok, text, kind = False, "Something went wrong - see the log", P.BAD
            self.arm._event("cycle_error", error="%s: %s" % (type(e).__name__, e))
        finally:
            self.step = ""
        self.result = {"ok": ok, "text": text, "name": job["name"]}
        if text:
            self.arm._say(text, kind)
        self.arm._event("cycle", ok=ok, result=text, cls=job["name"])

    # ---- motion steps
    def _send(self, word, command, info):
        arm = self.arm
        try:
            with arm.lock:
                if arm.moving or arm.gripping:
                    return False, "The robot is busy", P.WARN
                if self.aborted():
                    return False, "Stopped", P.WARN
                arm._start(word, command, info)
                if self.aborted() and arm.stop_ch is not None:     # STOP arrived while the command was going out: say it again
                    arm.stop_ch.send("STOP")
        except ValueError:                                      # not ready: ArmMove has already put the reason on the status line
            return False, "", P.BAD
        end = time.time() + STEP_TIMEOUT_S
        while arm.moving is not None and time.time() < end:
            time.sleep(0.02)
        last = arm.last or {}
        if self.aborted():
            return False, "Stopped", P.WARN
        if not last.get("ok"):
            return False, P.reply(word, last.get("reply", ""), job_name(info, self.name))[0], P.BAD
        return True, "", P.OK

    def _pick(self, job):
        command, info = job["pick"]
        ok, text, kind = self._send("PICK", command, info)
        if ok:
            return ok, text, kind
        last = self.arm.last or {}
        if (last.get("miss") or "caught_more" in last.get("reply", "")) and not self.aborted():
            if not job.get("tray"):                             # nothing is held: back to HOME, then stop here (in the tray it stands at TRAY)
                self.step = "home"
                self._send("HOME", "HOME", {})
            return False, "Missed - nothing in the gripper" if last.get("miss") else "Caught more than one", P.WARN
        return ok, text, kind

    def _home(self, job):
        return self._send("HOME", "HOME", {})

    def _place(self, job):
        p = job["place"]
        return self._send("PLACEAT", p["command"], p["info"])

    def _tray(self, job):
        return self._send("VIEW", "VIEW#3#", {})

    def _dip(self, job):
        command, info = job["dip"]
        return self._send("TDIP", command, info)

    def _verify_tray_pick(self, job):
        if self.arm.dry_run:
            return True, "would pick the %s from the tray" % P.tool(job["name"]), P.OK
        pos = self.arm.gripper_view().get("pos")
        if pos is not None and pos >= CLOSED_EMPTY:
            return False, "The gripper is empty - the %s slipped out" % P.tool(job["name"]), P.BAD
        dets = self._fresh_tools()
        if dets is None:
            return False, "Could not check the grasp - no picture from the tray", P.BAD
        if still_there(dets, job["name"], job["pick_pixel"]):
            return False, "Grasp not confirmed - the %s is still in the tray" % P.tool(job["name"]), P.BAD
        return True, "Holding %s - click a free spot" % P.tool(job["name"]), P.OK

    def _verify_tray_place(self, job):
        if self.arm.dry_run:
            return True, "would place the %s in the tray" % P.tool(job["name"]), P.OK
        p, v = job["place"], job["view"]
        dets = self._fresh_tools()
        if dets is None:
            return False, "Put down, but not checked - no picture from the tray", P.WARN
        if found_at(dets, job["name"], (p["x_mm"], p["y_mm"]), v["T"], v["intr"], v["table_z_mm"]) is None:
            return False, "Put down, but not seen there - check the tray", P.WARN
        return True, "Placed %s in the tray" % P.tool(job["name"]), P.OK

    # ---- checks by eye, from HOME
    def _fresh_tools(self):
        """Detections of a picture taken AFTER the arm came to rest, or None."""
        end = time.time() + VIEW_TIMEOUT_S
        while time.time() < end and not self.aborted():
            dets = self.arm.fresh_tools()
            if dets is not None:
                return dets
            time.sleep(0.05)
        return None

    def _verify_pick(self, job):
        if self.arm.dry_run:
            return True, "" if job["place"] else "would pick the %s" % P.tool(job["name"]), P.OK
        pos = self.arm.gripper_view().get("pos")
        if pos is not None and pos >= CLOSED_EMPTY:
            return False, "The gripper is empty - the %s slipped out" % P.tool(job["name"]), P.BAD
        dets = self._fresh_tools()
        if dets is None:
            return False, "Could not check the grasp - no picture from HOME", P.BAD
        if still_there(dets, job["name"], job["pick_pixel"]):
            return False, "Grasp not confirmed - the %s is still on the table" % P.tool(job["name"]), P.BAD
        return True, "" if job["place"] else P.holding(job["name"]), P.OK

    def _verify_place(self, job):
        p, v = job["place"], job["view"]
        if self.arm.dry_run:
            return True, "would %s the %s" % ("sort" if p.get("sorted") else "place", P.tool(job["name"])), P.OK
        dets = self._fresh_tools()
        if dets is None:
            return False, "Could not check the destination - no picture from HOME", P.BAD
        d = found_at(dets, job["name"], (p["x_mm"], p["y_mm"]), v["T"], v["intr"], v["table_z_mm"])
        if d is None:
            return False, "Put down, but not seen at the destination - check it", P.WARN
        if p.get("axis_deg") is not None:
            ax = O.tool_axis(d.mask, v["T"], v["intr"], v["table_z_mm"])
            if ax["reliable"] and abs(O.wrap90(ax["angle_deg"] - p["axis_deg"])) > AXIS_TOL_DEG:
                return False, "Put down at an angle - check the %s" % P.tool(job["name"]), P.WARN
        return True, "%s %s" % ("Sorted" if p.get("sorted") else "Placed", P.tool(job["name"])), P.OK


def job_name(info, fallback):
    return (info or {}).get("class") or (info or {}).get("name") or fallback


# ------------------------------------------------------------------------------------------------ later: autonomous sorting
def order_jobs(dets, destinations):
    """The instruments that have a destination, the easiest first: those not touching another one, then the surest detection."""
    out = []
    for d in dets:
        if d.class_name not in destinations or getattr(d, "mask", None) is None:
            continue
        grown = d.mask.copy()
        for _ in range(4):                                       # 4 px: "touching"
            grown[1:] |= grown[:-1].copy()
            grown[:-1] |= grown[1:].copy()
            grown[:, 1:] |= grown[:, :-1].copy()
            grown[:, :-1] |= grown[:, 1:].copy()
        touching = any(o is not d and getattr(o, "mask", None) is not None and bool((grown & o.mask).any()) for o in dets)
        out.append((touching, -float(d.score), d))
    return [d for _t, _s, d in sorted(out, key=lambda x: (x[0], x[1]))]


class AutoSorter:
    """Sort what is on the table, one cycle per instrument, re-detecting from HOME between them; stops at the first failure.
    For the future autonomous mode: nothing in the page or the command line starts it."""

    def __init__(self, arm, wait=time.sleep):
        self.arm, self.wait = arm, wait

    def run(self, max_jobs=12):
        """-> [(class, result text)] of the cycles that ran."""
        done, tried = [], set()
        while len(done) < max_jobs:
            dets = self.arm.cycle._fresh_tools()
            if dets is None:
                break
            plan = None
            slots = self.arm.destinations()[0]
            view = self.arm.capture_view()
            for d in order_jobs(dets, slots):
                if view and any(covers(d, *_px((s["x_mm"], s["y_mm"]), view["T"], view["intr"], view["table_z_mm"]), ARRIVE_MM)
                                for s in slots[d.class_name]):
                    continue                                        # already at its destination
                ys, xs = d.mask.nonzero()
                key = (d.class_name, int(xs.mean() / 20), int(ys.mean() / 20))
                if key in tried:
                    continue
                tried.add(key)
                i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))         # a pixel ON the tool
                try:
                    p = self.arm.plan(float(xs[i]), float(ys[i]), source="auto")
                except ValueError:
                    continue
                if p["allowed"] and p.get("place"):
                    plan = p
                    break
            if plan is None:
                break
            self.wait(self.arm.countdown_s + 0.02)
            self.arm.go(plan["token"])
            while self.arm.cycle.running():
                self.wait(0.05)
            r = self.arm.cycle.result or {"ok": False, "text": "?"}
            done.append((plan["name"], r["text"]))
            if not r["ok"]:
                break
        return done
