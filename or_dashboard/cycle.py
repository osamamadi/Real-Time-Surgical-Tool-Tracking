"""cycle.py - one instrument at a time, from HOME and back to HOME (fixed capture-pose mode, the default):

    PICK -> HOME -> check it left the table -> PLACEAT its destination -> HOME -> check it arrived there

Without a destination for that tool: PICK -> HOME -> check, then the person clicks where to put it (PLACEAT -> HOME -> check).
Script v12, when the arm can go there in one move: PICK -> check the grip by the finger width -> TRAY, no HOME. The table is then looked at the next
time the arm stands at HOME ("pending"): a wrong result is a clear warning then.
Direction "Tray -> Table" (the page's default since 29 Dec 2026): in the tray PICK -> look -> HOME by itself, holding; a click on the table: PLACEAT ->
HOME -> look -> back to TRAY by itself. A tool on the table can be picked too: PICK -> HOME -> look; put down on the table it stays at HOME, or the
person presses Tray and puts it in the tray. A miss, a failed look, any error or STOP ends it where it is; nothing goes on by itself.
The gripper's width is read again on arrival and before every put-down: empty = "slipped": open, back, ready for the next click.
Table -> tray: after the put-down HOME by itself (Auto decides for itself). In the tray (from the TRAY pose, robot script v12): PICK or PLACEAT, then a look. The robot comes back to TRAY by itself, also after a miss.
Every motion goes through ArmMove (all its checks, STOP, dry run). Any reply that is not OK, any failed check and STOP end the cycle:
nothing is retried and nothing more moves. The next instrument is detected again from HOME.

Destinations: data/calib/destinations.json  {"tweezers": [{"x_mm": -300, "y_mm": 150, "axis_deg": 90}], ...}  one or more slots per
class; x, y = where the GRASP point goes; axis_deg = the direction the tool should lie in (base frame, 0 = +x; for ring tools from the ring
end to the tip). axis_deg needs gripper rotation; without it the tool is put down the way it was picked.

Auto (auto_mode.py) runs these same cycles tool after tool.
"""
import json
import math
import re
import threading
import time

import cv2
import numpy as np

from . import grasp as G
from . import grasp_height as GH
from . import grasp_orientation as O
from . import plain as P

DEST_CLEAR_MM = 30.0          # a destination with a tool this close counts as full
SPOT_PX = 8                   # "still there": a tool of that class covering the grasp pixel (within this)
ARRIVE_MM = 25.0              # "arrived": a tool of that class covering the destination within this
AXIS_TOL_DEG = 15.0           # ... lying within this of the wanted direction
SAME_MM = 25.0                # the same tool in two pictures: its middle moved at most this (a nudge), or half of its old place is still covered
NUDGED_MM = 8.0               # ... from here on the log says so
HIDDEN_GROW_MM = 12.0         # room around what the held tool hides
SEEN_SHARE = 0.8              # a tool with less than this of its old place in view is not judged
GONE_LOOK_S = 2.0             # another tool counts as gone only when every look within this misses it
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


def _middle(mask, T, intr, z):
    ys, xs = mask.nonzero()
    return G.table_points(float(xs.mean()), float(ys.mean()), T, intr, z)[0][:2]


def _iou(a, b):
    return float((a & b).sum()) / max(1.0, float((a | b).sum()))


def hidden_zone(hides, shape, T, intr, z):
    """Where the held tool may be in a picture (its outline `hides`, px, grown): a bool mask."""
    zone = np.zeros(shape, np.uint8)
    cv2.fillPoly(zone, [np.int32(np.round(np.clip(hides, -4000, 4000)))], 1)
    u, v = np.clip(np.mean(hides, 0), 0, [shape[1] - 1, shape[0] - 1])
    grow = 2 * int(math.ceil(2.0 * HIDDEN_GROW_MM * _ppm(float(u), float(v), T, intr, z))) + 1      # (held up, it looks about twice as big)
    return cv2.dilate(zone, np.ones((grow, grow), np.uint8)).astype(bool)


def compare(before, dets, view, pixel=None):
    """The picture after a pick against the one before it. before: [{"class", "mask", "clicked"}]; view: "T", "intr", "table_z_mm", "hides" (the
    pixels the held tool may cover now). Each old tool gets at most one tool of its class seen now, the nearest pairs first; another class right
    on its place counts too (the detector changes its mind sometimes). -> {"clicked": True if the clicked tool still lies there, "gone": the
    indices of the OTHER tools that are not there any more, "unseen": those hidden behind the held tool, "nudged": [(class, mm)]}."""
    T, intr, z = view["T"], view["intr"], view["table_z_mm"]
    now = [d for d in dets if getattr(d, "mask", None) is not None and d.mask.any()]
    before = [dict(b, i=i) for i, b in enumerate(before) if b["mask"].any()]
    zone = None
    if view.get("hides") and before:
        zone = hidden_zone(view["hides"], before[0]["mask"].shape, T, intr, z)
        now = [d for d in now if (d.mask & zone).sum() < 0.6 * d.mask.sum() or any(_iou(d.mask, b["mask"]) >= 0.5 for b in before)]      # not the held tool itself
    spots = [_middle(d.mask, T, intr, z) for d in now]
    pairs = []
    for b in before:
        at = _middle(b["mask"], T, intr, z)
        for j, d in enumerate(now):
            mm = float(np.linalg.norm(at - spots[j]))
            if d.class_name == b["class"] and (mm <= SAME_MM or (b["mask"] & d.mask).sum() >= 0.5 * b["mask"].sum()):
                pairs.append((mm, b["i"], j))
    match, used = {}, set()
    for mm, i, j in sorted(pairs):
        if i not in match and j not in used:
            match[i] = (j, mm)
            used.add(j)
    out = {"clicked": False, "gone": [], "unseen": [], "nudged": []}
    for b in before:
        j, mm = match.get(b["i"], (None, 0.0))
        if j is None:                                              # called something else now, but right there
            j = next((k for k, d in enumerate(now) if k not in used and _iou(d.mask, b["mask"]) >= 0.5), None)
            used.add(j)
        if b["clicked"]:
            out["clicked"] = j is not None and (_iou(now[j].mask, b["mask"]) >= 0.3 or (pixel is not None and covers(now[j], pixel[0], pixel[1], SPOT_PX)))
        elif j is None:
            hidden = zone is not None and (b["mask"] & ~zone).sum() < SEEN_SHARE * b["mask"].sum()
            out["unseen" if hidden else "gone"].append(b["i"])
        elif mm > NUDGED_MM:
            out["nudged"].append((b["class"], round(mm)))
    return out


def found_at(dets, cls, xy_mm, T, intr, z):
    u, v = _px(xy_mm, T, intr, z)
    r = ARRIVE_MM * _ppm(u, v, T, intr, z)
    return next((d for d in dets if d.class_name == cls and covers(d, u, v, r)), None)


# ------------------------------------------------------------------------------------------------ one cycle
_STEP_TEXT = {"pick": "Picking %s...", "home": "Going home...", "tray": "Going to the tray...", "dip": "Testing the descent...", "check_grip": "Checking the grasp...", "check_table": "Checking the table...",
              "verify_tray_pick": "Checking the grasp...", "verify_tray_place": "Checking the tray...", "verify_pick": "Checking the grasp...", "place": "Placing %s...", "check_held": "Checking the grasp...", "back_home": "Going home...",
              "verify_place": "Checking the destination..."}


_CODE = {"check_grip": "unclear_hold", "check_held": "unclear_hold", "back_home": "robot_error", "verify_tray_pick": "unclear_hold", "verify_pick": "unclear_hold", "verify_tray_place": "not_seen",
         "verify_place": "not_seen", "check_table": "table_check"}      # any other step: robot_error


class Cycle:
    """Runs one job's steps on the ArmMove that made it. job: {"name", "steps", "pick": (command, info) | None, "place": {...} | None,
    "pick_pixel", "view": {"T", "intr", "table_z_mm"}}. In a dry run every step is instant and nothing is checked by eye."""

    def __init__(self, arm):
        self.arm = arm
        self.step, self.name, self.result = "", None, None
        self.code = None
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
        self.code = None                                        # why a step failed, for Auto (docs/AUTO_CONTRACT.md, section 4)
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
            self.code = "robot_error"
        failed = self.step
        code = "ok" if ok else "stopped" if self.aborted() else self.code or _CODE.get(failed, "robot_error")
        self.result = {"ok": ok, "text": text, "name": job["name"], "code": code}      # (before `step`: running() is over only when it is there)
        self.step = ""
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
        last = self.arm.last or {}
        self._next_height(info, ok, last)
        if ok:
            return ok, text, kind
        if "contact" in last.get("reply", "") and not self.arm.held and not self.aborted():
            self.code = "contact"                               # nothing held; the arm stands 20 mm above the spot, HOME comes next
        if (last.get("miss") or "caught_more" in last.get("reply", "")) and not self.aborted():
            self.code = "miss" if last.get("miss") else "caught_more"
            if not job.get("tray"):                             # nothing is held: back to HOME, then stop here (in the tray it stands at TRAY)
                self.step = "home"
                if not self._home(job)[0]:
                    self.code = "robot_error"
            if job.get("out"):
                return False, ("Missed" if last.get("miss") else "Caught more than one") + " - click a tool again", P.WARN
            return False, "Missed - nothing in the gripper" if last.get("miss") else "Caught more than one", P.WARN
        return self._touched(job, ok, text, kind)

    def _next_height(self, info, ok, last):
        """After "caught more" or a contact the next automatic try of this tool goes 2 mm higher, ONCE: if that fails too, back to the usual height."""
        name, dz, reply, add = info.get("class"), info.get("dz_mm"), last.get("reply", ""), info.get("floor_add_mm") or 0
        dz = None if dz is None else dz - add                       # (the rules' height; what the cloth is higher there comes on top again)
        raised = self.arm.raise_next.pop(name, None)
        if not ok and dz is not None and ("caught_more" in reply or "contact" in reply) and (raised is None or dz < raised):
            self.arm.raise_next[name] = max(GH.for_class(name), dz) + GH.raise_for(name)
            self.arm._event("next_height", cls=name, dz_mm=self.arm.raise_next[name], after=reply[:40])
        elif not ok and last.get("miss"):
            self._lower_next(name, dz, add, "missed")

    def _lower_next(self, name, dz, add=0, after="slipped"):
        """After a miss or a tool that slipped out its next automatic try goes 1 mm lower, never under GH.MIN_MM (there it stays; add: the part of the height that is the cloth's). Table and tray alike."""
        if dz is not None:
            self.arm.raise_next[name] = max(GH.MIN_MM - add, dz - GH.LOWER_MM)
            self.arm._event("next_height", cls=name, dz_mm=self.arm.raise_next[name], after=after)

    def _touched(self, job, ok, text, kind):
        """After a contact in the tray the arm stays just above it, NOT at TRAY."""
        if not ok and not self.aborted() and job.get("tray") and "contact" in (self.arm.last or {}).get("reply", ""):
            return False, "Touched something in the tray - press Home", P.BAD
        return ok, text, kind

    def _check_grip(self, job):
        """Script v12, on the way straight to TRAY: is something, and only one thing, between the fingers? By their width; the picture of the
        table is kept for the next time at HOME."""
        if self.arm.dry_run:
            return True, "", P.OK
        bad = self._width(job, "home")
        if bad:
            return bad
        if self._auto():
            self.arm.pending = None                                 # (Auto compares the table itself, on the same pictures it chooses the next tool with)
            return True, "", P.OK
        if self.arm.pending:
            self.arm._event("table_not_checked", cls=self.arm.pending["name"])
        self.arm.pending = {"name": job["name"], "pick_pixel": job["pick_pixel"], "view": job["view"], "held": self.arm.held_info, "placed": False}
        return True, "", P.OK

    def _auto(self):
        """Auto runs: a picture that shows something unexpected is written down, never a reason to stop (the user, 30 Dec 2026)."""
        return getattr(self.arm, "forced_direction", None) is not None

    # ---- the tool slipped out: proven by the width only (closed all the way). Anything else that is unclear stays a stop.
    def _empty(self, pos=None):
        now = self.arm.grip_now()
        return any(p is not None and p >= CLOSED_EMPTY for p in (pos, now))

    def _width(self, job, back):
        """Is one tool really held? By the width the fingers closed to: the same check after every pick, on the table and in the tray.
        -> None (yes), else what the step answers. back: where a tool that slipped out sends the arm (_slipped)."""
        found = re.search(r"\bpos=(\d+)", (self.arm.last or {}).get("reply", "")) if (self.arm.last or {}).get("cmd") == "PICK" else None
        pos = int(found.group(1)) if found else (self.arm._held() or {}).get("pos")
        pos, m = self.arm.gripper_view().get("pos") if pos is None else pos, job["pick"][1].get("m") or 0
        if job["pick"][0].count("#") < 7:                           # (an older script's PICK carries no lowest width: the robot did not judge it either)
            m = 0
        if pos is None:                                             # (Auto: the robot said OK; the width is read again before the put-down)
            return None if self._auto() else (False, "Could not check the grasp - press Home", P.BAD)
        if self._empty(pos):
            return self._slipped(job, back)
        if pos < m:
            return False, "Caught more than one - press Home", P.BAD
        return None

    def _slipped(self, job, back):
        """Nothing between the fingers: open them and go back to where the next tool comes from ("home", "tray"; None: it stands there)."""
        arm, name = self.arm, P.tool(job["name"])
        if self.aborted():
            return False, "Stopped", P.WARN
        self.code = "slipped"
        held = arm._held() or {}
        add = held.get("floor_add_mm") or 0
        self._lower_next(job["name"], None if held.get("dz") is None else held["dz"] - add, add)
        arm.pending = None                                          # (its picture of the table before the pick says nothing any more)
        arm._event("slipped", cls=job["name"], step=self.step, pos=arm.grip_now())
        try:
            opened = arm.gripper("RELEASE", in_cycle=True).get("done", True)
        except ValueError:                                          # ArmError
            opened = False
        if not opened:
            self.code = "robot_error"
            return False, "The %s slipped out, and the gripper did not open - press Home" % name, P.BAD
        if back:
            self.step = back
            ok, text, kind = self._home(job) if back == "home" else self._tray(job)
            if not ok:
                self.code = "stopped" if self.aborted() else "robot_error"
                return False, text or "The %s slipped out - press Home" % name, kind
        return False, "The %s slipped out - click a tool again" % name, P.WARN

    def _check_held(self, job):
        """On arrival (TRAY, or HOME on the way to the table): is it still between the fingers?"""
        if self.arm.dry_run or not self._empty():
            return True, "", P.OK
        return self._slipped(job, "tray" if job.get("tray") else "home")

    def _back_home(self, job):
        """Put down in the tray: HOME by itself, and the look at the table that is still open."""
        for step in (self._home, self._check_table):
            r = step(job)
            if not r[0]:
                if step == self._check_table:
                    self.code = self.code or "table_check"
                return r
        return True, "Placed %s in the tray" % P.tool(job["name"]), P.OK

    def forget(self, pixel):
        """A tool picked from the table on purpose: an older table picture that is still to be checked must not miss it."""
        old = self.arm.pending
        if old and old["view"].get("before"):
            u, v = int(round(pixel[0])), int(round(pixel[1]))
            keep = [b for b in old["view"]["before"] if b["clicked"] or not (0 <= v < b["mask"].shape[0] and 0 <= u < b["mask"].shape[1] and b["mask"][v, u])]
            old["view"] = dict(old["view"], before=keep)

    def _check_table(self, job):
        """At HOME: the look at the table that was put off when a pick went straight to TRAY."""
        old, arm = self.arm.pending, self.arm
        if not old or arm.dry_run:
            return True, "", P.OK
        own = arm.holding() and arm.held_info is old["held"]
        if arm.holding() and not own:
            return True, "", P.OK                                   # another tool hangs in the picture: next time
        r = self._look(dict(old, view=old["view"] if own else dict(old["view"], hides=None)))
        if r is None and self._auto():
            arm.pending = None
            return True, "", P.OK
        if r is None:
            self.code = "no_picture"
            return False, "Could not check the table - no picture from HOME", P.WARN
        arm.pending = None
        clicked, gone = r
        if self._auto():                                            # (_look() has written it down; the next look says what lies there)
            return True, "", P.OK
        if clicked and not old["placed"]:
            return False, "Check the table - the %s is still there" % P.tool(old["name"]), P.BAD
        if gone:
            return False, "Check the tray - the %s is missing from the table too" % P.tool(gone[0]), P.BAD
        return True, "", P.OK

    def _home(self, job):
        turn = None if job.get("warned") or self.arm.dry_run else self.arm.home_turn()
        if turn is not None and abs(turn) > 180.0:                  # never by surprise: the Home button warns first (plan and go refuse such a job already)
            return False, "Press Home first", P.WARN
        return self._send("HOME", "HOME", {"full_turn": True} if job.get("warned") else {})

    def _place(self, job):
        p = job["place"]
        if not self.arm.dry_run and self._empty():                  # never down with empty fingers
            from_tray = self.arm._held().get("from_tray")
            here = bool(from_tray) == bool(job.get("tray"))          # it stands where the next tool comes from
            return self._slipped(job, None if here else "tray" if from_tray else "home")
        if not job.get("tray") and self.arm.pending:
            self.arm.pending["placed"] = True                       # back on the table: the older picture may show it again
        ok, text, kind = self._send("PLACEAT", p["command"], p["info"])
        if not ok and "contact" in (self.arm.last or {}).get("reply", "") and self.arm.held and not self.aborted():
            return self._put_down_touched(job)
        return self._touched(job, ok, text, kind)

    def _put_down_touched(self, job):
        """The put-down touched something: the robot stopped, went 20 mm up and still holds the tool. Auto goes back to where it looked from (HOME;
        TRAY over HOME) and may try ONE other spot (auto_mode.py). By hand nothing goes on by itself."""
        if not self._auto():
            return False, "Touched something, still holding the %s - press Home, then click another spot" % P.tool(job["name"]), P.BAD
        for step, go in [("home", self._home)] + ([("tray", self._tray)] if job.get("tray") else []):
            self.step = step
            ok, text, kind = go(job)
            if not ok:
                self.code = "stopped" if self.aborted() else "robot_error"
                if text == "Press Home first":                      # (HOME would turn the wrist more than half a turn: never by itself)
                    text = "Touched something, still holding the %s - press Home, the wrist has to turn far" % P.tool(job["name"])
                return False, text or "Touched something - press Home", kind
        if self._empty():
            return self._slipped(job, None if bool((self.arm._held() or {}).get("from_tray")) == bool(job.get("tray")) else "home" if job.get("tray") else "tray")
        self.code = "place_contact"
        return False, "Touched something - still holding the %s" % P.tool(job["name"]), P.WARN

    def _tray(self, job):
        ok, text, kind = self._send("VIEW", "VIEW#3#", {})
        if not ok and job.get("straight") and not self.aborted():     # refused after all: it stays where it is, holding
            return False, "Holding - press Home", P.BAD
        return ok, text, kind

    def _dip(self, job):
        command, info = job["dip"]
        return self._touched(job, *self._send("TDIP", command, info))

    def _verify_tray_pick(self, job):
        if self.arm.dry_run:
            return True, "would pick the %s from the tray" % P.tool(job["name"]), P.OK
        bad = self._width(job, None) or self._only_that_one(job, "the tray", "in the tray")
        if bad:
            return bad
        return True, "Holding %s - click a free spot" % P.tool(job["name"]), P.OK

    def _verify_tray_place(self, job):
        if self.arm.dry_run:
            return True, "would place the %s in the tray" % P.tool(job["name"]), P.OK
        p, v = job["place"], job["view"]
        dets = self._fresh_tools()
        if dets is None:
            self.code = "no_picture"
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

    def _look(self, job):
        """The tools now against those before the pick. -> (the clicked one still lies there, [the classes of the OTHERS that are gone]), None = no picture.
        Another tool counts as gone only when every look within GONE_LOOK_S misses it."""
        before, gone, seen, end = job["view"].get("before"), None, None, time.time() + GONE_LOOK_S
        while True:
            dets = self._fresh_tools()
            if dets is None:
                return None
            if not before:                                      # (nothing to compare with)
                return still_there(dets, job["name"], job["pick_pixel"]), []
            seen = compare(before, dets, job["view"], job["pick_pixel"])
            gone = set(seen["gone"]) if gone is None else gone & set(seen["gone"])
            if seen["clicked"] or not gone or time.time() >= end or self.aborted():
                break
            time.sleep(0.1)
        names = lambda ix: [before[i]["class"] for i in sorted(ix)]                                     # noqa: E731
        self.arm._event("only_that_one", ok=not gone and not seen["clicked"], still_there=seen["clicked"], gone=names(gone), not_judged=names(seen["unseen"]), nudged=seen["nudged"])
        return seen["clicked"], names(gone)

    def _only_that_one(self, job, view, where):
        """Is the clicked tool gone, and ONLY that one? -> None if so, else (False, sentence, kind)."""
        r = self._look(job)
        if self._auto():
            return None                                             # the fingers hold something (their width); what the picture says is written down
        if r is None:
            return False, "Could not check the grasp - no picture from %s" % view, P.BAD
        if r[0]:
            return False, "Grasp not confirmed - the %s is still %s" % (P.tool(job["name"]), where), P.BAD
        if r[1]:
            return False, "Caught more than one - check the gripper", P.BAD
        return None

    def _verify_pick(self, job):
        if self.arm.dry_run:
            return True, "" if job["place"] else "would pick the %s" % P.tool(job["name"]), P.OK
        bad = self._width(job, None) or self._only_that_one(job, "HOME", "on the table")
        if bad:
            return bad
        return True, "" if job["place"] else P.holding(job["name"]), P.OK

    def _verify_place(self, job):
        p, v = job["place"], job["view"]
        if self.arm.dry_run:
            return True, "would %s the %s" % ("sort" if p.get("sorted") else "place", P.tool(job["name"])), P.OK
        dets = self._fresh_tools()
        if dets is None:
            self.code = "no_picture"
            return False, "Could not check the destination - no picture from HOME", P.BAD
        d = found_at(dets, job["name"], (p["x_mm"], p["y_mm"]), v["T"], v["intr"], v["table_z_mm"])
        if d is None:
            return False, "Put down, but not seen at the destination - check it", P.WARN
        if p.get("axis_deg") is not None:
            ax = O.tool_axis(d.mask, v["T"], v["intr"], v["table_z_mm"])
            if ax["reliable"] and abs(O.wrap90(ax["angle_deg"] - p["axis_deg"])) > AXIS_TOL_DEG:
                return False, "Put down at an angle - check the %s" % P.tool(job["name"]), P.WARN
        late = self._check_table(job)                               # (an older pick that went straight to TRAY)
        if not late[0]:
            self.code = self.code or "table_check"
            return late
        return True, "%s %s" % ("Sorted" if p.get("sorted") else "Placed", P.tool(job["name"])), P.OK


def job_name(info, fallback):
    return (info or {}).get("class") or (info or {}).get("name") or fallback
