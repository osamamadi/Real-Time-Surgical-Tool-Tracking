"""auto_mode.py - Auto: the computer tidies the tools by itself, one after the other (docs/AUTO_CONTRACT.md). THIS MOVES THE ARM, but only through
ArmMove's plan() / go() / home() / tray(): the same plan, checks and commands as a click on the Manual page. Nothing moves before start().

    table -> tray (default):  look from HOME -> choose -> pick -> TRAY -> its slot -> look -> HOME -> look again ... until the table is empty
    tray -> table:            the same the other way round, from TRAY

  - every choice is made on fresh pictures; an old plan or old detections are never used
  - table and tray, both directions: ONE set of rules. The tray differs only where its walls, its floor or the TRAY pose need it
  - a failed try (nothing is held after it) is remembered as what was REALLY sent: grasp point, height, turn. The same command is never sent again since
    Start, until the tool has clearly moved. After a miss or a slip: 1 mm lower and another point; after "caught more" or a contact: higher
  - two failures in a row on a tool (VISIT_TRIES): another tool, and back to this one later. Tools that lie too close get their careful try before that.
    After each success every waiting tool gets a new chance. A whole round without a success: pause, and say which tools and why. So it ends:
    every success takes one tool away, and between two successes each tool has at most MAX_VISITS visits (and MAX_PICKS is a last limit)
  - a put-down that touched something, the tool still held: one more try at another free spot, then stop
  - STOP (from any page), a robot error, a lost link, an unclear hold, a wrong table check, a HOME that needs a full wrist turn, an error in here:
    everything stops, nothing is tried again
  - state() only reads what the worker thread left; stop() waits for nobody
"""
import json
import math
import os
import shutil
import threading
import time
import traceback

import cv2
import numpy as np

from . import arm_move as AM
from . import blade_grip as BG
from . import stick_grip as SG
from . import grasp as G
from . import grasp_height as GH
from . import pick_order as PO
from . import table_zone as TZ
from . import plain as P
from . import tray as TR
from . import tray_path as TP
from . import refused_pictures
from .auto_memory import Memory

TO_TRAY, TO_TABLE = AM.TO_TRAY, AM.TO_TABLE
COUNTDOWN_S = 3.0
LOOKS = 3                    # frames of a careful look: a tool counts when most of them show it
WRONG_KIND_S = 1.5           # so long a plan that is not the wanted one is asked for again
NEW_FRAME_S = 1.2            # wait this long for the next detection
NO_PICTURE_S = 4.0           # no detection of a still picture for this long = no picture ...
PATIENCE_S = 60.0            # ... and so long Auto keeps looking before it gives up (the camera is dead)
LOST_LOOKS = 3               # at the end: this many more looks for a tool that was not seen any more
SAME_SCENE_MM = 5.0          # a refused tool and all tools around it moved less than this: the answer would be the same
QUIET_CHANGE = 6.0           # mean colour difference in the slot, before / after, above what the rest of the picture shows: something lies there now
VISIT_TRIES = 2              # real picks per visit to a tool
MAX_PICKS = 100              # a run never sends more picks than this
SHIFT_MM = 12.0              # the other grasp points
BLADE_SHIFT = 5.0            # ... on the blades of scissors, scissors_large (blade_grip.py): percent of the length from the start at 62 %
MAX_VISITS = 6               # to one tool between two successes, refused ones too
SAME_TRY_MM, SAME_TURN_DEG = 5.0, 10.0      # two commands this close together, at the same height, are the same try
AWAY_MM = 40.0               # after a put-down that touched something: the other spot is at least this far away
FAILED = {"miss": "Missed", "caught_more": "Caught more than one", "contact": "Touched something", "slipped": "Slipped out"}      # nothing is held after these: tried again
SAME_MM, NUDGED_MM = 20.0, 60.0      # the same tool in two looks: unmoved / nudged by a failed try
TOUCH_PX = 4
ON_TOP_MM = PO.LEVEL_MM      # this much higher than the tool it touches: it lies on top
ARRIVED_MM = 30.0
GRID_MM = 10.0
SPOTS = 30                   # free spots that are really planned
STOP_ANSWER_S = 0.9
OPEN_MORE = 14               # gripper positions: "open" after a put-down = at most this much more closed than it was told to open
NEED_START = " Then press Start."
NO_ROOM = {"tray": "No room in the tray for it", "table": "No room on the table for it"}


class _End(Exception):
    """The run is over (or paused): phase, sentence, kind."""

    def __init__(self, phase, text, kind=P.WARN):
        super().__init__(text)
        self.phase, self.text, self.kind = phase, text, kind


class _Tool:
    """One tool that has to be moved, followed from picture to picture."""

    def __init__(self, cls, xy):
        self.cls, self.xy, self.where = cls, xy, "there"      # "there" (seen at the source), "lost" (not seen any more), "unsure" (put down, not seen)
        self.det = None
        self.tries, self.waiting = 0, False
        self.visits, self.missed = 0, 0                       # visits and failed tries since the last success of any tool
        self.failed = []                                      # the tries that failed since Start, as they were really sent: way, at, xy, dz, turn, moved, code
        self.careful = False                                  # refused because another tool is too close: the next visit is the careful try
        self.refused_scene = None                             # the tools around it when the arm said no to it
        self.laps = {}                                        # seconds per step
        self.contacts = 0                                     # touched something on the way down: tried once more, then left
        self.other_way = False                                # the other way round was tried (or cannot be planned)
        self.reason, self.neighbour, self.seconds = "", None, 0.0

    def here(self):
        """The failed tries that still count: the tool has not clearly moved since."""
        return [f for f in self.failed if math.dist(f["xy"], self.xy) <= SAME_MM]


def _turn_off(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _real(p, tool):
    """What a plan really sends (the place asked for may have been moved: a neighbour, the shape of the tool)."""
    return {"at": (float(p["x_mm"]), float(p["y_mm"])), "xy": tuple(float(v) for v in tool.xy), "dz": p.get("dz_mm"), "add": p.get("floor_add_mm") or 0, "turn": p.get("rot_deg") or 0, "moved": abs(p.get("moved_along_mm") or 0.0)}


def _same_grip(a, b):
    """The same grasp point and turn? In the robot's frame, or on the tool when it was nudged a little."""
    on = lambda t: (t["at"][0] - t["xy"][0], t["at"][1] - t["xy"][1])                               # noqa: E731
    return _turn_off(a["turn"], b["turn"]) <= SAME_TURN_DEG and min(math.dist(a["at"], b["at"]), math.dist(on(a), on(b))) <= SAME_TRY_MM


def _same_try(a, b):
    return a["dz"] == b["dz"] and _same_grip(a, b)


def _say(name):
    return P.tool(name)


def _way_text(way):
    shift, other, up = way                                     # (shift: mm, or percent on the blades)
    parts = (["the other way round"] if other else []) + (["another place on the tool"] if shift else []) + (["%d mm %s" % (abs(up), "higher" if up > 0 else "lower")] if up else [])
    return ", ".join(parts) or "the usual place"


def _not_ready(why):
    return AM.MIXED if AM.MIXED in why else P.not_ready(why)


def _cap(text):
    return text[:1].upper() + text[1:]


def _low(text):
    return text[:1].lower() + text[1:]


def _list(names):
    names = [_say(n) for n in names]
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]


def _dense(poly, step=3.0):
    p, out = np.asarray(poly, float), []
    for a, b in zip(p, np.roll(p, -1, 0)):
        out.append(a + (b - a) * np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / step) + 1))[:-1, None])
    return np.concatenate(out)


class _Floor:
    """What lies where, 1 mm per cell in the base frame: how much room has an outline there?"""
    X0, Y0, W, H = -900, -700, 1800, 1400

    def __init__(self, outlines):
        img = np.ones((self.H, self.W), np.uint8)
        for o in outlines:
            cv2.fillPoly(img, [np.int32(np.round(np.asarray(o, float) - [self.X0, self.Y0]))], 0)
        self.dist = cv2.distanceTransform(img, cv2.DIST_L2, 5) if (img == 0).any() else np.full((self.H, self.W), 1e3, np.float32)

    def room(self, pts):
        i = np.int32(np.round(np.asarray(pts, float) - [self.X0, self.Y0]))
        if i.min() < 0 or i[:, 0].max() >= self.W or i[:, 1].max() >= self.H:
            return -1.0
        return float(self.dist[i[:, 1], i[:, 0]].min())


def _fill(poly, step=5.0):
    """Points on and inside a polygon's convex hull."""
    p = cv2.convexHull(np.float32(poly)).reshape(-1, 2)
    c = p.mean(0)
    return np.concatenate([_dense(c + (p - c) * k, step) for k in (1.0, 0.75, 0.5, 0.25)])


def _axes(up):
    """(along the straight tool, across it) as base directions."""
    a = math.radians(up)
    d = np.array([math.cos(a), math.sin(a)])
    return d, np.array([-d[1], d[0]])


# ------------------------------------------------------------------------------------------------ the slots
def load_slots(path):
    """data/calib/tray_slots.json -> the document, or ValueError with a plain sentence. hold_mm (the grasp point from the middle) and opening_mm
    (how far the fingers open there) are written by tools/tray_layout.py and are optional."""
    try:
        with open(path, encoding="utf-8") as f:
            doc = json.load(f)
        slots = {}
        for cls, s in doc["slots"].items():
            o = np.array(s["outline_mm"], float)
            if o.ndim != 2 or o.shape[1] != 2 or len(o) < 3 or not np.isfinite(o).all() or not math.isfinite(float(s["x_mm"]) + float(s["y_mm"])):
                raise ValueError
            slots[cls] = dict(s, x_mm=float(s["x_mm"]), y_mm=float(s["y_mm"]))
        order = [c for c in doc.get("order") or [] if c in slots]
        return dict(doc, slots=slots, order=order + [c for c in slots if c not in order])
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        raise ValueError("The places in the tray are not set up (tray_slots.json)")


def hands_of(slot, up):
    """The strip the open fingers need over a slot, as polygons in the base frame (two when the tool may lie either end up)."""
    if not slot.get("hold_mm") or not slot.get("opening_mm"):
        return []
    d, n = _axes(up)
    half, mid, hold = slot["opening_mm"] / 2.0 + 10.0, np.array([slot["x_mm"], slot["y_mm"]]), np.asarray(slot["hold_mm"], float)
    return [[mid + s * hold + p * n + q * d for p, q in ((-half, -11.0), (half, -11.0), (half, 11.0), (-half, 11.0))] for s in ((1.0, -1.0) if slot.get("either_end") else (1.0,))]


def needs_of(slot, up):
    """Points on everything a tool in that slot needs: its outline and the open fingers, relative to its middle."""
    return np.concatenate([_fill(q) for q in [slot["outline_mm"]] + hands_of(slot, up)]) - [slot["x_mm"], slot["y_mm"]]


def moved_slot(slot, xy):
    move = np.array(xy, float) - [slot["x_mm"], slot["y_mm"]]
    return dict(slot, x_mm=round(float(xy[0]), 1), y_mm=round(float(xy[1]), 1), outline_mm=[[round(float(v), 1) for v in p] for p in np.asarray(slot["outline_mm"], float) + move])


class AutoMode:
    def __init__(self, arm, tools, slots_path, log=print, clock=time.time, on_event=None, block=lambda: "", memory_path=None, missed_dir=None):
        """on_event: (event, **facts), like ArmMove._event. memory_path: auto_memory.jsonl (None: only in the program)."""
        self.missed_dir = missed_dir                       # pictures of tools the model does not see in the tray (data/reports/tray_missed)
        self.memory = Memory(memory_path, clock, AM.C.now_iso, log)
        self.arm, self.tools, self.slots_path = arm, tools, slots_path
        self.log, self.clock, self.on_event, self.block = log, clock, on_event, block
        self.countdown_s = COUNTDOWN_S
        self._mu = threading.Lock()                       # start / handover / save_layout / set_direction: one at a time. stop(), pause() and state() never take it
        self._thread = None
        self.direction = TO_TRAY
        self._phase, self._stops, self._base, self._pause = "idle", 0, None, False
        self._until = 0.0
        self._slots_cache = (None, None, "")
        self._px_cache = (None, [])
        self._clear()

    def _clear(self):
        self.jobs, self.done, self.already = [], [], []            # what is left, what is done, what lay at the destination before
        self.step, self.now, self.why, self.message, self.current = None, "", "", None, None
        self.seconds, self._t0, self._job_t0 = 0.0, None, None
        self._to_seen = None                                       # the last look at the destination: [(class, outline)]
        self._outside, self._picks = [], 0
        self._placed, self._first, self._next, self._prepared, self._lost_looks, self._errors = [], None, None, None, 0, 0
        self._lap_t = None
        self.arm.known_in_tray = []

    # ------------------------------------------------------------------ small facts
    def _event(self, event, **kw):
        self.log("auto: %s %s" % (event, json.dumps(kw, default=str)))
        if self.on_event is not None:
            try:
                self.on_event(event, **kw)
            except Exception as e:                                 # noqa: BLE001
                self.log("auto: on_event failed (%s)" % e)

    def running(self):
        """Countdown, running or pausing (also the moment after a STOP until the worker is out)."""
        return self._phase in ("countdown", "running", "pausing")

    def _counter(self):
        return self._stops, self.arm.stops

    def _stopped(self):
        return self._base is not None and self._counter() != self._base

    def _slots(self):
        """-> (document or None, error). Re-read when the file changes."""
        try:
            st = os.stat(self.slots_path)
            key = (st.st_mtime_ns, st.st_size)
        except OSError:
            key = None
        if key is None or self._slots_cache[0] != key:
            try:
                self._slots_cache = (key, load_slots(self.slots_path), "")
            except ValueError as e:
                self._slots_cache = (key, None, str(e))
        return self._slots_cache[1], self._slots_cache[2]

    def _setup(self):
        """Why Auto cannot work at all with this set-up (the slots file aside), or ""."""
        arm = self.arm
        if arm.dry_run:
            return "Dry run - Auto needs the app started for real moves"
        if not arm.sequences:
            return "Auto works only from the HOME position (any-pose mode is on)"
        if arm.limits()[0] is None:
            return "Not calibrated - see the log"
        if TR.footprint(arm._tray_file()) is None or TR.area() is None:
            return "The place of the tray is not saved"
        return ""

    def _why_no_start(self):
        arm = self.arm
        if self.running():
            return "Auto is running already"
        why = self._setup() or self._slots()[1] or self.block()
        if why:
            return why
        if arm.busy():
            return "The arm is moving - wait"
        if arm.holding():
            return "The gripper holds the %s - %sput it down in Manual first" % (_say(arm.held_name), "press Continue by hand and " if arm.owner == "auto" else "")
        why = arm.not_ready("PICK", True)
        if why:
            return _not_ready(why)
        if not arm.has_tray() or not arm.can_carry():
            return "The robot needs the new script - redeploy"
        if arm.destinations()[0]:
            return "destinations.json sends tools to other places - remove it for Auto"
        if not arm.cam.status()["have_pose"]:
            return "No robot position - check the robot"
        return ""

    @staticmethod
    def _answer(error="", message=""):
        return {"ok": not error, "error": error, "message": message}

    # ------------------------------------------------------------------ the buttons
    def start(self):
        base = self._counter()                                     # a STOP from here on wins, also over the checks below
        if not self._mu.acquire(blocking=False):
            return self._answer("Wait a moment")
        try:
            why = self._why_no_start()
            if why:
                return self._answer(why)
            if self._thread is not None and self._thread.is_alive():
                return self._answer("Auto is still stopping - wait")
            if self._counter() != base:
                self.message = {"text": "Stopped", "kind": P.WARN}
                self._phase = "stopped"
                return self._answer("Stopped")
            if self._phase == "done":
                self._clear()
            for t in self.jobs:                                    # everything gets a new chance
                t.waiting, t.failed, t.contacts, t.refused_scene, t.visits, t.missed, t.careful, t.other_way = False, [], 0, None, 0, 0, False, False
            if not self.jobs and not self.done:
                for cls, xy in self.memory.lost(self._src()):                 # a restart in the middle: these were not found
                    j = _Tool(cls, np.array(xy, float))
                    j.where, j.reason = "lost", "Lost - look for it"
                    self.jobs = self.jobs + [j]
            self._picks, self._pause, self.message, self._base = 0, False, None, base
            self._first, self._prepared, self._lost_looks, self._errors = None, None, 0, 0
            self.arm.owner = "auto"
            self._until = self.clock() + self.countdown_s
            self._phase = "countdown"                              # (a STOP in this very moment: _base says so to state() and to the worker's first check)
            self._event("start", direction=self.direction)
            self._thread = threading.Thread(target=self._run, daemon=True, name="auto-mode")
            self._thread.start()
            return self._answer(message="Starting in %.0f seconds" % self.countdown_s)
        finally:
            self._mu.release()

    def pause(self):
        if not self.running() or self._stopped():
            return self._answer("Auto is not running")
        self._pause = True
        t = self.current
        return self._answer(message="Pausing" if self._phase == "countdown" or t is None else "Pausing - finishing the %s first" % _say(t.cls))

    def stop(self, why="button"):
        """STOP, at once and always, whatever Auto is doing. ok False = the word did not leave this PC."""
        self._stops += 1                                           # (seen by the worker even if the channel below is slow)
        got = []

        def send():
            try:
                got.append(self.arm.stop())
            except Exception as e:                                 # noqa: BLE001
                got.append({"sent": False, "error": "STOP could not be sent (%s). USE THE E-STOP ON THE TABLET." % e})
        try:
            t = threading.Thread(target=send, daemon=True, name="auto-stop")
            t.start()
            t.join(STOP_ANSWER_S)
        except RuntimeError:                                       # no thread to be had: then right here
            send()
        r = got[0] if got else {"sent": False, "error": "STOP is not confirmed. USE THE E-STOP ON THE TABLET."}
        self.log("auto: stop (%s) sent=%s" % (why, r["sent"]))
        return self._answer("" if r["sent"] else r.get("error") or "STOP could not be sent. USE THE E-STOP ON THE TABLET.", "Stopped" if r["sent"] else "")

    def handover(self):
        """"Continue by hand": Manual owns the arm (and what it holds) from now on."""
        with self._mu:
            if self.running():
                return self._answer("Auto is running - press Pause or STOP first")
            if self.arm.busy():
                return self._answer("The arm is moving - wait")
            self.arm.forced_direction = None
            self.arm.owner = "manual"
            held = self.arm.holding()
            self.message = {"text": "Manual has the arm now" + (" - put the %s down there" % _say(self.arm.held_name) if held else ""), "kind": P.OK}
            self._event("handover", holding=held)
            return self._answer(message=self.message["text"])

    def set_direction(self, direction):
        with self._mu:
            if direction not in (TO_TRAY, TO_TABLE):
                return self._answer("Unknown direction")
            if self.running():
                return self._answer("Auto is running - press Pause or STOP first")
            if self.arm.holding():
                return self._answer("Put the tool down first")
            if direction != self.direction:
                self.direction = direction
                self._clear()
                self._phase = "idle"
            return self._answer(message="Tray to table" if direction == TO_TABLE else "Table to tray")

    def close(self):
        if self.running():
            self.stop("closing")
        t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(3.0)

    # ------------------------------------------------------------------ the worker
    def _run(self):
        phase, text, kind = "stopped", "Something went wrong in Auto - see the log. Look at the arm, then press Start.", P.BAD
        try:
            cancelled = "Cancelled - press Start when you are ready"
            while self.clock() < self._until:
                self._gate(cancelled)
                time.sleep(0.03)
            self._gate(cancelled)
            self._t0 = self.clock()
            self._phase = "running"
            self.arm.forced_direction = self.direction
            self._loop()
        except _End as e:
            phase, text, kind = e.phase, e.text, e.kind
        except Exception as e:                                     # noqa: BLE001 - an error in here must never leave the arm moving
            self._event("error", error="%s: %s" % (type(e).__name__, e), where=traceback.format_exc()[-900:])
            try:
                self.arm.stop()
            except Exception as e2:                                # noqa: BLE001
                self.log("auto: STOP after an error failed too (%s)" % e2)
        finally:
            self._leave(phase, text, kind)

    def _leave(self, phase, text, kind):
        end = time.monotonic() + 30.0                              # a stopped move ends by itself; the direction belongs to it until then
        while self.arm.busy() and time.monotonic() < end:
            time.sleep(0.05)
        self.arm.forced_direction = None
        self.arm.raise_next = {}                                   # (a height for Auto's next try is nothing for the next click in Manual)
        if self._t0 is not None:
            self.seconds, self._t0 = self.seconds + self.clock() - self._t0, None
        t, holding = self.current, self.arm.holding()
        if t is not None:
            t.seconds, self._job_t0 = self._job_seconds(), None
            if holding and t in self.jobs:
                t.where, t.reason = "unsure", "Still in the gripper when Auto stopped"
        if holding:
            text += " The gripper still holds the %s - press Continue by hand to put it down in Manual." % _say(self.arm.held_name)
            phase = "stopped"
        self.current, self.step, self.now, self.why = None, None, "", ""
        self.message = {"text": text, "kind": kind}
        self.memory.add(end=phase)
        self._event("end", phase=phase, text=text, done=[d["class"] for d in self.done], left=[(j.cls, j.where, j.reason) for j in self.jobs])
        self._phase = phase                                        # last: running() is over only when everything else is there

    def _check(self):
        """Raises when the run has to end NOW: STOP from any page, the robot or its STOP channel gone."""
        if self._stopped():
            raise _End("stopped", "Stopped.", P.WARN)
        if self._phase != "countdown":
            why = self.arm.not_ready("PICK", True)
            if why:
                raise _End("stopped", _not_ready(why) + ".", P.BAD)

    def _gate(self, text="Paused - press Start to go on"):
        """_check() plus Pause: only where nothing is held and nothing moves."""
        self._check()
        if self._pause:
            self.arm.cancel()
            raise _End("paused", text, P.OK)

    def _tell(self, step, now, why=None):
        self.step, self.now = step, now
        if why is not None:
            self.why = why

    def _src(self):
        return "tray" if self.direction == TO_TABLE else "table"

    def _dst(self):
        return "table" if self.direction == TO_TABLE else "tray"

    # ---- moves (all of them end standing still)
    def _lap(self, name):
        """The time since the last call belongs to this step of the current tool."""
        now, t = self.clock(), self.current
        if t is not None and self._lap_t is not None:
            t.laps[name] = round(t.laps.get(name, 0.0) + now - self._lap_t, 1)
        self._lap_t = now

    def _idle(self, during=None):
        """Until the arm has finished. during(): called now and then meanwhile, for what can be thought out before it arrives."""
        end = None
        while self.arm.busy():
            if during is not None:
                during()
            if self._stopped():
                end = end or time.monotonic() + 30.0
                if time.monotonic() > end:
                    break
            time.sleep(0.03)
        self._check()

    def _reached(self, test, sentence):
        end = time.monotonic() + 6.0
        while not test():
            self._check()
            if time.monotonic() > end:
                raise _End("stopped", sentence, P.BAD)
            time.sleep(0.05)

    def _at_home(self):
        st = self.arm.cam.status()
        return bool(st["still"] and st["have_pose"] and st.get("at_pose", True) and not self.arm.at_tray())

    def _send(self, call):
        """call() starts a move. A STOP that slipped in between the check and the start is said again."""
        self._check()
        try:
            r = call()
        except ValueError as e:                                    # ArmError: nothing was sent
            self._check()
            self._event("refused", why=str(e))
            raise _End("stopped", "The arm did not start: %s." % self._plain(), P.BAD)
        if self._stopped():
            self.arm.stop()
        return r

    def _plain(self):
        """The page's sentence for what ArmMove just said."""
        m = self.arm.msg
        return m[0] if m and m[0] and P.clean(m[0]) else "see the log"

    def _go_home(self):
        self._tell("going_home", "Going home")
        for _ in range(3):
            r = self._send(self.arm.home)
            if r.get("warning"):
                self.arm.cancel()
                raise _End("stopped", "Going home needs a full turn of the wrist - press Home in Manual and watch the cables." + NEED_START, P.WARN)
            self._idle()
            if r.get("cycle"):
                got = self.arm.cycle.result or {"ok": False, "code": "robot_error", "text": ""}
                if not got["ok"] and got.get("code") not in ("no_picture", "table_check"):      # (it is at HOME; what the picture showed is in the log)
                    raise self._bad(got)
            elif not (self.arm.last or {}).get("ok"):
                raise _End("stopped", "Going home failed: %s." % self._plain() + NEED_START, P.BAD)
            self._reached(self._at_home, "The arm did not arrive at HOME - check it, then press Start.")
            return

    def _go_tray(self):
        if not self._at_home():
            self._go_home()
        self._tell("going_home", "Going to the tray")
        self._send(self.arm.tray)
        self._idle()
        if not (self.arm.last or {}).get("ok"):
            raise _End("stopped", "Going to the tray failed: %s." % self._plain() + NEED_START, P.BAD)
        self._reached(self.arm.at_tray, "The arm did not arrive at the tray - check it, then press Start.")

    def _go_source(self):
        if self._src() == "tray":
            if not self.arm.at_tray():
                self._go_tray()
        elif not self._at_home() or abs(self.arm.home_turn() or 0.0) > 180.0 or self.arm.pending:
            self._go_home()                                        # (pending: the table check of the last pick is done by HOME)

    @staticmethod
    def _bad(got):
        """The end of the run for a failed cycle that is not tried again."""
        text, code = (got.get("text") or "The robot stopped").rstrip("."), got.get("code")
        if code == "stopped":
            return _End("stopped", "Stopped.", P.WARN)
        return _End("stopped", text + ("." if code == "unclear_hold" else ". Look at the arm and the tools, then press Start."), P.BAD)

    # ---- looking
    def _frames(self, n):
        """n lists of detections, each from a new picture taken after the arm came to rest. Fewer when no newer one comes; [] = no picture."""
        out, last, again, end = [], None, 0.0, time.monotonic() + NO_PICTURE_S
        while len(out) < n:
            self._check()
            raw = self.arm.fresh_tools()
            if raw is not None and (last is None or len(raw) != len(last) or any(a is not b for a, b in zip(raw, last)) or (not raw and time.monotonic() > again)):
                last, again = list(raw), time.monotonic() + 0.3
                out.append(list(self.tools()))
                end = time.monotonic() + NEW_FRAME_S
                continue
            if time.monotonic() > end:
                if not out:
                    st = self.arm.cam.status()
                    self._event("no_picture", still=st.get("still"), at_pose=st.get("at_pose", True), reason=st.get("reason"))
                break
            time.sleep(0.02)
        return out

    def _seen(self, dets):
        """Detections -> [{"class", "xy", "outline", "det"}], one per thing (the detector sometimes gives one tool two names), without the held one."""
        if self.arm.holding():
            dets = self._without_held(dets)
        good, g = [], self._geometry()
        for d in sorted((d for d in dets if getattr(d, "mask", None) is not None and d.mask.any()), key=lambda d: -d.score):
            if any(float((d.mask & o["det"].mask).sum()) > 0.5 * float((d.mask | o["det"].mask).sum()) for o in good):
                continue
            o = self.arm.outline_of(d)
            if o is not None:
                good.append({"class": d.class_name, "xy": np.array(o["xy_mm"], float), "outline": self._contour(d, g) or o["outline_mm"], "det": d})
        return good

    @staticmethod
    def _contour(det, g):
        """The real outline on the floor (outline_of() gives its convex hull: beside a blade that would hide free room)."""
        if g is None:
            return None
        cnt = max(cv2.findContours(np.uint8(det.mask), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea).reshape(-1, 2).astype(float)
        return None if len(cnt) < 3 else G.table_points(cnt[:, 0], cnt[:, 1], g["T"], g["intr"], g["z"])[:, :2].tolist()

    def _without_held(self, dets):
        g = self._geometry()
        if g is None:
            return dets
        turn = 0 if not self.arm.at_tray() else int(round(TP.turn_deg([math.radians(v) for v in self.arm.joints_now()], g["lim"]["ref_rotvec"])))
        return self.arm._not_the_held_one(dets, g["frame"], g["T"], g["intr"], g["lim"], self.arm._held(), turn)

    def _geometry(self):
        """The current view: {"lim" (its plane = the floor looked at), "frame", "T", "intr", "z"} or None."""
        arm = self.arm
        lim, f = arm.limits()[0], arm.cam.newest()
        if lim is None or f is None or getattr(f, "flange", None) is None:
            return None
        z = lim["table_z_mm"] + (TR.LIES_MM if arm.at_tray() else 0.0)
        return {"lim": dict(lim, table_z_mm=z), "frame": f, "T": arm._true_view(lim, f, f.flange @ lim["T_fc"]), "intr": dict(f.intr), "z": z}

    def _table_up(self, g):
        """Which way a straight tool's tip points on the TABLE (base frame, deg): as plan() puts it down there."""
        lim = self.arm.limits()[0]
        return TR.up_deg(lim["T"], g["intr"], g["z"], TR.angle_of_tray(self.arm._tray_file()) if lim.get("zone") else None)

    def _tray_up(self):
        """... and in the TRAY (known without being there)."""
        return self.arm._tray_up(self.arm.limits()[0], [math.radians(v) for v in self.arm.tray_deg()])

    def _on_table(self, xy):
        """Inside the area the arm may work in on the table?"""
        return not AM.check_xy(float(xy[0]), float(xy[1]), self.arm.limits()[0])

    def _look(self, n=LOOKS):
        """What lies here now: the things most of n pictures show (det None: not in the newest one). None: no picture."""
        frames = [self._seen(d) for d in self._frames(n)]
        if not frames:
            return None
        edge, tray, found = TR.footprint(self.arm._tray_file()), self.arm.at_tray(), []
        for i, seen in enumerate(reversed(frames)):
            for s in seen:
                if TR.in_tray(s["xy"][0], s["xy"][1], edge, 0.0) != tray:
                    continue                                       # (from HOME the tray is not looked at, and the other way round)
                old = next((f for f in found if f["class"] == s["class"] and np.linalg.norm(f["xy"] - s["xy"]) <= SAME_MM and f["last"] != i), None)
                if old is not None:
                    old["n"], old["last"] = old["n"] + 1, i
                else:
                    found.append(dict(s, n=1, last=i, det=s["det"] if i == 0 else None))
        found = [f for f in found if f["n"] >= len(frames) // 2 + 1]
        if not tray:
            near = [any(self._on_table(p) for p in [f["xy"]] + list(f["outline"])) for f in found]      # (partly inside: plan() decides)
            self._outside = [f["class"] for f, ok in zip(found, near) if not ok]
            found = [f for f, ok in zip(found, near) if ok]
        return found

    def _look_source(self, n=LOOKS):
        """A look at where the tools come from; follows every tool by class and place."""
        self._tell("looking", "Looking at the %s" % self._src())
        end = time.monotonic() + PATIENCE_S
        while True:
            seen = self._look(n)
            if seen is not None:
                self._follow(seen)
                return
            self._gate()
            self._tell("looking", "Waiting for a picture of the %s" % self._src())
            if time.monotonic() > end:
                raise _End("paused", "No picture of the %s for a minute - check the camera, then press Start." % self._src(), P.WARN)

    def _look_source_fast(self):
        """One fresh picture; a careful look only when it does not show what the last one did."""
        before = {j: (np.array(j.xy), j.where) for j in self.jobs}
        self._look_source(1)
        if not before or any(j not in before for j in self.jobs) or any(w == "there" and j.where != "there" for j, (_xy, w) in before.items() if j in self.jobs):
            self._look_source(LOOKS)

    def _follow(self, seen):
        jobs, pairs, used = list(self.jobs), [], []
        for j in jobs:
            j.det = None
            for s in seen:
                mm = float(np.linalg.norm(j.xy - s["xy"]))
                if j.cls == s["class"] and mm <= NUDGED_MM:
                    pairs.append((0, mm, j, s))
                elif j.cls != s["class"] and mm <= SAME_MM * 0.75:
                    pairs.append((1, mm, j, s))                    # called something else now, but right there
        taken = lambda s: any(s is b for _a, b in used)                                             # noqa: E731
        known = lambda j: any(j is a for a, _b in used)                                             # noqa: E731
        for _how, _mm, j, s in sorted(pairs, key=lambda p: p[:2]):
            if not known(j) and not taken(s):
                used.append((j, s))
        for j in jobs:                                             # the only one of its class is the same tool, wherever it lies now
            mine = [s for s in seen if s["class"] == j.cls and not taken(s)]
            if not known(j) and len(mine) == 1 and sum(k.cls == j.cls for k in jobs) == 1:
                used.append((j, mine[0]))
        for j, s in used:
            j.cls, j.xy, j.det, j.where = s["class"], s["xy"], s["det"], "there"
        for j in jobs:
            if not known(j) and j.where == "there":
                j.where, j.reason = "lost", "Not seen %s any more" % self._where(self._src())
        for s in seen:
            if not taken(s):
                j = _Tool(s["class"], s["xy"])
                j.det = s["det"]
                self.jobs = self.jobs + [j]

    def _look_destination(self, n=2):
        """A look at where the tools go: what lay there already, and tools we were not sure about. None: no picture."""
        seen = self._look(n)
        if seen is None:
            return None
        self._to_seen = [(s["class"], s["outline"]) for s in seen]
        for cls, outline, xy in self._placed:                      # put down here: its place stays taken, seen or not
            if not any(s["class"] == cls or np.linalg.norm(s["xy"] - xy) <= ARRIVED_MM for s in seen):
                self._to_seen.append((cls, outline))
        held = self.arm.held_name if self.arm.holding() else None
        classes = [s["class"] for s in seen if s["class"] != held]
        for j in list(self.jobs):
            if j.where in ("unsure", "lost") and j.cls in classes and j is not self.current:
                self._finish_tool(j, "seen there on a later look")
        mine = [d["class"] for d in self.done]
        self.already = sorted(set(self.already) | {c for c in classes if c not in mine and not any(j.cls == c for j in self.jobs)})
        return seen

    # ---- choosing
    def _cover(self, tool, others):
        """-> (rank, sentence): 0 free, 1 on top of another, 2 touching one, 3 under one."""
        m = tool.det.mask
        near = cv2.dilate(np.uint8(m), np.ones((2 * TOUCH_PX + 1, 2 * TOUCH_PX + 1), np.uint8)) > 0
        rank, text = 0, "Lies free, nothing on top of it"
        for o in others:
            if o.det is None or not (near & o.det.mask).any():
                continue
            a, b = self._height(m & ~o.det.mask), self._height(o.det.mask & ~m)
            higher = 0.0 if a is None or b is None else a - b
            if higher < -ON_TOP_MM:
                r, t = 3, "Lies under the %s, but the fingers have room" % _say(o.cls)
            elif higher > ON_TOP_MM:
                r, t = 1, "Lies on top of the %s, so it goes first" % _say(o.cls)
            else:
                r, t = 2, "Touches the %s, but the fingers have room" % _say(o.cls)
            if r > rank:
                rank, text = r, t
        return rank, text

    def _height(self, mask):
        g = self._geometry()
        depth = None if g is None else getattr(g["frame"], "depth_mm", None)
        return None if depth is None else PO.height_mm(mask, depth, g["T"], g["intr"], g["z"])

    def _choose(self):
        """The next tool: untried ones, then the careful try on those that lie too close, then those that failed (the fewest visits first); free before
        covered, then the order of the slots. None: nobody has a chance left in this round."""
        self._tell("choosing", "Choosing the next tool")
        order, first = (self._slots()[0] or {}).get("order", []), self._first
        self._first = None                                         # (once: when it fails too, it waits like the others)
        there, rows = [j for j in self.jobs if j.where == "there"], []
        for j in there:
            if j.waiting:
                continue
            rank, text = self._cover(j, [o for o in there if o is not j]) if j.det is not None else (4, "The last one left to try")
            stage = 2 if j.failed else 1 if j.careful or j.reason else 0
            if stage:
                text = "Another chance: the other tools were looked at first"
            if j.cls == first:
                text = "Lies close to another one, so it goes first"
            rows.append(((j.cls != first, stage, j.visits if stage else 0, rank, order.index(j.cls) if j.cls in order else 99, len(rows)), text, j))
        if not rows:
            return None
        _key, self.why, tool = min(rows, key=lambda r: r[0])
        return tool

    def _scene(self, tool):
        """The tools around this one: when they all lie where they lay, a refusal would be the same again."""
        return sorted((j.cls, float(j.xy[0]), float(j.xy[1])) for j in self.jobs if j.where == "there" and np.linalg.norm(j.xy - tool.xy) < 200.0)

    def _same_scene(self, tool):
        old, now = tool.refused_scene, self._scene(tool)
        return old is not None and len(old) == len(now) and all(a[0] == b[0] and math.hypot(a[1] - b[1], a[2] - b[2]) <= SAME_SCENE_MM for a, b in zip(old, now))

    @staticmethod
    def _pixel_on(det, others):
        """A pixel on the tool and on no other one, near its middle."""
        m = det.mask.copy()
        for o in others:
            if o is not det:
                m &= ~o.mask
        inner = cv2.erode(np.uint8(m), np.ones((3, 3), np.uint8)) > 0
        m = inner if inner.any() else m if m.any() else det.mask
        ys, xs = m.nonzero()
        i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))
        return float(xs[i]), float(ys[i])

    def _plan(self, u, v, cls, **kw):
        """arm.plan() for exactly this: picking that tool, or (holding it) putting it down. -> (plan or None, why not). Refused, or the picture was not good
        enough: never a reason to stop. A plan for anything else (the detector missed the tool for a moment: an empty move; or another tool lies under
        that pixel) is thrown away and never sent."""
        want, end = "place" if self.arm.holding() else "pick", time.monotonic() + WRONG_KIND_S
        while True:
            p, no = self._plan_once(u, v, **kw)
            if p is None or (p.get("kind") == want and (want == "place" or p.get("class") == cls)):
                return p, no
            self.arm.cancel()
            self._event("not_that_plan", want=want, cls=cls, got=p.get("kind"), got_cls=p.get("class"), command=p.get("command"))
            if time.monotonic() > end:
                return None, {"sentence": "Not seen clearly enough", "neighbour": None}
            time.sleep(0.15)

    def _plan_once(self, u, v, **kw):
        self._check()
        try:
            p = self.arm.plan(u, v, source="auto", announced=self.arm.clock() - 60.0, **kw)      # (no countdown: the 3 s after Start were the warning)
        except ValueError as e:                                    # ArmError
            self._check()
            self.log("auto: no plan (%s)" % e)
            return None, {"sentence": self._plain(), "neighbour": None}
        if p["allowed"]:
            return p, None
        return None, {"sentence": self._plain(), "neighbour": p.get("neighbour")}

    def _confirm(self, p, gate):
        """After plan()'s own countdown: go(). False: the arm refused to start it (nothing moved)."""
        while self.arm.clock() < p["not_before"]:
            gate()
            time.sleep(0.03)
        gate()
        try:
            self.arm.go(p["token"])
        except ValueError as e:                                    # ArmError: moved, expired, replaced ...
            self._check()
            self.log("auto: go refused (%s)" % e)
            return False
        return True

    def _room_known(self, cls):
        """False only when the last look at the tray shows no place at all for that tool."""
        if self._to_seen is None or self._dst() == "table" or cls not in self._slots()[0]["slots"]:
            return True
        return self._own_free(cls, self._to_seen, 0.5) or next(self._tray_spots(cls, self._to_seen), None) is not None

    # ---- one tool
    def _visit(self, tool):
        """Up to VISIT_TRIES real picks. True: the tool is at its place."""
        tool.visits += 1
        self.current, self._job_t0 = tool, self.clock()
        try:
            if self._room_known(tool.cls):
                return self._try(tool)
            tool.reason, tool.neighbour, tool.waiting = NO_ROOM[self._dst()], None, True
            return False
        finally:
            if self.current is tool and not self.arm.holding():
                tool.seconds, self._job_t0, self.current = self._job_seconds(), None, None

    def _ways(self, tool, later=()):
        """The ways to try now, the best first: (mm along the tool - percent on the blades -, the other way round, mm above the usual height). First what worked
        most often for this type; what failed at this very place lately comes last. After a miss / a slip: 1 mm lower and another point (at the lowest
        height only another point or the other way round), never higher again. After "caught more" / a contact: the same grip higher, then another one there.
        later: ways whose real point was the last one again."""
        usual, blade = GH.for_class(tool.cls), BG.is_blade_tool(tool.cls)
        step, grip = (BLADE_SHIFT, "blade") if blade else (SHIFT_MM, SG.GRIP if SG.is_stick(tool.cls) else None)
        step = -step if tool.cls == "stick" else step                # (towards its thick end first: towards the thin one it slipped, 30 Dec 2026)
        points, high = (0.0, step, -step), GH.raise_for(tool.cls)
        low = GH.MIN_MM - usual - ((tool.failed[-1].get("add") or 0) if tool.failed else 0)      # (add: plan() puts what the tray's cloth is higher there on top)
        worked, failed = self.memory.worked(tool.cls, usual, grip), self.memory.failed_here(tool.cls, tool.xy, usual, grip)
        count = lambda w: worked.get(w, 0) if w == (0.0, False, 0) or worked.get(w, 0) >= 2 else 0                  # noqa: E731  (once may be luck)
        here = tool.here()
        tried = {f["way"] for f in here if f["moved"] <= SAME_TRY_MM}
        if not here:
            ways = [(p, o, u) for u in dict.fromkeys((0, max(low, -GH.LOWER_MM), high)) for o in (False, True) for p in points]
            ways += [] if blade else [w for w, n in worked.items() if n >= 2 and w not in ways and w[2] >= low]      # (another height that worked twice)
            fell = tool.failed[-1] if tool.failed and tool.failed[-1]["code"] in ("miss", "slipped") else None      # it slipped and lies somewhere else now: lower all the same
            deep = None if fell is None else max(low, fell["way"][2] - GH.LOWER_MM)
            return sorted(ways, key=lambda w: (fell is not None and w[2] != deep, w in later, fell is not None and w[:2] == fell["way"][:2], w in failed, -count(w), ways.index(w)))
        last = here[-1]
        up, raised = last["way"][2], last["code"] in ("caught_more", "contact")
        target = max(up, high) if raised else max(low, up - GH.LOWER_MM)
        turn = True if len(here) >= VISIT_TRIES and not tool.other_way else last["way"][1]                         # (the second visit begins the other way round)
        ways = [(p, o, u) for u in ([target] if raised else range(target, low - 1, -1)) for o in (False, True) for p in points]
        same = lambda w: w[:2] == last["way"][:2]                                                                    # noqa: E731
        key = (lambda w: (not same(w),)) if target > up else (lambda w: (w[1] != turn, same(w)))
        return sorted((w for w in ways if w not in tried), key=lambda w: (target - w[2], w in later) + key(w) + (w in failed, -count(w), ways.index(w)))

    def _try(self, tool):
        chosen, real, looked, told, refused, later = self.why, 0, True, None, set(), set()
        careful, tool.careful = tool.careful, False
        unseen = 0
        while real < VISIT_TRIES and self._picks < MAX_PICKS:
            way = next((w for w in self._ways(tool, later) if w not in refused), None)
            if way is None:
                break
            shift, other, up = way
            self._gate()
            if not looked:
                self._look_source(1 if real == 0 else LOOKS)
                if tool.where != "there":
                    return False                                   # gone: the next round says more
            looked = True
            if tool.det is None:                                   # an uncertain picture: a few new ones
                told, unseen, looked = told or {"sentence": "Not seen clearly enough", "neighbour": None}, unseen + 1, False
                if unseen >= LOOKS:
                    break
                continue
            at = self._pixel_on(tool.det, [j.det for j in self.jobs if j.det is not None])
            kw, here = {"dz_mm": GH.for_class(tool.cls) + up}, tool.here()
            if shift and BG.is_blade_tool(tool.cls):
                kw["blade_at"] = BG.START + shift / 100.0
            elif shift:
                kw["shift_mm"] = shift
            if careful:
                kw["careful"] = True
            if other:
                turn = next((f["turn"] for f in reversed(here) if not f["way"][1]), None)
                if turn is None:                                   # (what the usual way would be: only planned, not sent)
                    usual, no = self._plan(*at, tool.cls, **({"careful": True} if careful else {}))
                    if usual is None:
                        told = told or no
                        refused.add(way)
                        continue
                    turn = usual.get("rot_deg") or 0
                kw["avoid"] = [turn]
            self._tell("picking", "Picking the %s" % _say(tool.cls), "Close to another one: trying carefully, with less room" if careful else
                       "Try %d: %s" % (tool.tries + 1, _way_text(way)) if here else
                       chosen if way == (0.0, False, 0) else chosen + ". It worked best this way before: " + _way_text(way))
            p, no = self._plan(*at, tool.cls, **kw)
            self._lap("plan")
            tool.other_way = tool.other_way or other
            if p is None and no["neighbour"]:                      # another tool is in the way, whatever way round: no second plan on this picture
                told = no
                if not careful:                                    # the others first, then the careful try on this one
                    tool.careful = True
                    near = next((j for j in self.jobs if j.cls == no["neighbour"] and j is not tool and j.where == "there" and not j.waiting and not j.reason), None)
                    if near is not None and not self._same_scene(near):
                        self._first = near.cls                     # take that one first
                break
            if p is None:
                told = told or no
                refused.add(way)
                if no["sentence"] == "Not seen clearly enough":
                    unseen, looked = unseen + 1, False
                    if unseen >= LOOKS:
                        break
                    refused.discard(way)
                continue
            sent = dict(_real(p, tool), way=way)
            if any(_same_try(sent, f) for f in here):              # whatever was asked for: this very command failed already
                self.arm.cancel()
                refused.add(way)
                continue
            again = _same_grip(sent, here[-1]) and here[-1]["code"] in ("miss", "slipped") if here else any(
                _same_try(sent, f) for f in self.memory.failed_tries(tool.cls, tool.xy))
            if again and way not in later:                         # the fingers would come down on the same point again: the other ways first
                self.arm.cancel()
                later.add(way)
                continue
            if not self._confirm(p, self._gate):
                refused.add(way)
                looked = False
                continue
            self._picks += 1
            before = [round(float(v), 1) for v in tool.xy]
            self._prepared = None
            self._idle(lambda: self._prepare(tool))
            self._lap("pick and carry")
            got = self.arm.cycle.result or {"ok": False, "code": "robot_error", "text": ""}
            code, after = got.get("code") or ("ok" if got["ok"] else "robot_error"), None
            self._event("pick", cls=tool.cls, shift_mm=shift, other_way=other, higher_mm=up, careful=careful, code=code, turn=p.get("rot_deg"),
                        x_mm=p["x_mm"], y_mm=p["y_mm"], dz_mm=p.get("dz_mm"), moved_along_mm=p.get("moved_along_mm"))
            try:
                if code == "ok":
                    code = "not finished"
                    code = self._put(tool)                         # "ok", "slipped" (noticed before it went down), or "back": no room, it lies where it came from
                    if code in ("ok", "back"):
                        after = {"where": self._where(self._dst() if code == "ok" else self._src())}
                        return code == "ok"
                if code not in FAILED:
                    raise self._bad(got)
                if self.arm.holding():
                    raise _End("stopped", "Not clear what the gripper holds.", P.BAD)
                real += 1
                tool.tries, tool.missed = tool.tries + 1, tool.missed + 1
                tool.failed.append(dict(sent, code=code))
                refused, later = set(), set()                      # (the tool may lie a little differently now)
                tool.reason, tool.neighbour = "%s (%s)" % (FAILED[code], "1 try" if tool.tries == 1 else "%d tries" % tool.tries), None
                if code == "contact":                              # it stands 20 mm above the spot, empty: back first
                    tool.contacts += 1
                    self._go_home()
                after = self._after(tool, before, code)
            finally:
                grip = (p.get("blade") or {}).get("frac")
                self.memory.add(tool=tool.cls, before=before, angle_deg=(p.get("orient") or {}).get("tool_deg"), turn_deg=p.get("rot_deg"), height_mm=None if p.get("dz_mm") is None else p["dz_mm"] - (p.get("floor_add_mm") or 0), floor_add_mm=p.get("floor_add_mm") or 0,
                                grasp_mm=[p["x_mm"], p["y_mm"]], way=list(way), moved_mm=p.get("moved_along_mm"), result=code, after=after,
                                **{"from": self._src()}, **({"grip": "blade", "at": grip} if grip is not None else {"grip": SG.GRIP} if p.get("stick") else {}))
            if tool.where != "there" or tool not in self.jobs:
                return False
            if tool.contacts > 1:                                  # once more was enough: this tool is left for the person
                tool.waiting = True
                return False
        if real == 0:
            told = told or {"sentence": tool.reason or "Every way was tried", "neighbour": None}
            tool.reason, tool.neighbour = told["sentence"], told["neighbour"]
            tool.refused_scene = self._scene(tool)
        else:
            tool.careful = tool.careful or careful                 # (still too close for the normal room: careful again next time)
        # never given up before its careful try and the other way round had their turn
        tool.waiting = tool.visits >= MAX_VISITS or (not tool.careful if real == 0 else tool.other_way and tool.missed >= 2 * VISIT_TRIES)
        return False

    @staticmethod
    def _where(place):
        return "in the tray" if place == "tray" else "on the table"

    def _prepare(self, tool):
        """While the arm carries the tool: where it will go. Confirmed at TRAY with a fresh picture."""
        if self._prepared is None and self._dst() == "tray" and self.arm.cycle.step in ("check_grip", "tray", "check_held", "home"):
            slot = self._slots()[0]["slots"].get(tool.cls)
            free = slot is not None and (self._to_seen is None or self._own_free(tool.cls, self._to_seen))
            if free:
                self._prepared = ((slot["x_mm"], slot["y_mm"]), "own slot")
            else:
                at = next(self._tray_spots(tool.cls, self._to_seen or []), None)
                self._prepared = (at, "nearest free spot (its slot was taken)") if at is not None else False

    def _after(self, tool, before, code):
        """Where the tool lies after a failed try, compared with before; its NEW place is used from now on."""
        self._go_source()
        self._look_source()
        name = _say(tool.cls)
        if tool.where == "there":
            mm = float(np.linalg.norm(tool.xy - before))
            out = {"where": "same place" if mm <= SAME_MM else "moved", "xy_mm": [round(float(v), 1) for v in tool.xy]}
            tool.reason += ", lies at the same place" if mm <= SAME_MM else ", moved %.0f mm" % mm
        elif tool.cls in self._outside:
            out = {"where": "moved"}
            tool.reason = "It fell outside the work area - move it closer"
        else:
            out = {"where": "not seen anywhere"}
            if code == "slipped":                                  # it was in the air: perhaps it fell where it was going
                seen = self._look_over_there()
                if any(s["class"] == tool.cls for s in seen or []):
                    there = self._where(self._dst())
                    out = {"where": there}
                    self._finish_tool(tool, "it slipped and lies %s, but not in its place" % there)
                self._go_source()
            if out["where"] == "not seen anywhere":
                tool.where, tool.reason = "lost", "Lost - look for it"
        self._event("after", cls=tool.cls, code=code, before=before, **out)
        self._tell("looking", "The %s: %s, %s" % (name, FAILED[code].lower(), out["where"]))
        return out

    def _look_over_there(self):
        """A look at where the tools go, with empty fingers."""
        self._go_tray() if self._dst() == "tray" else self._go_home()
        self._tell("looking", "Looking at the %s" % self._dst())
        for _ in range(3):
            seen = self._look_destination(LOOKS)
            if seen is not None:
                return seen
            self._gate()
        return None

    def _job_seconds(self):
        t = self.current
        return 0.0 if t is None else t.seconds + (self.clock() - self._job_t0 if self._job_t0 is not None else 0.0)

    def _finish_tool(self, tool, note):
        seconds = self._job_seconds() if tool is self.current else tool.seconds
        self.done = self.done + [{"class": tool.cls, "name": _say(tool.cls), "seconds": round(seconds, 1), "note": note}]
        self.jobs = [j for j in self.jobs if j is not tool]
        for j in self.jobs:
            j.waiting, j.visits, j.missed = j.contacts > 1, 0, 0      # things have changed: everybody gets a new chance
        self._first = None
        self._event("tool_done", cls=tool.cls, seconds=round(seconds, 1), steps=dict(tool.laps), note=note)

    # ---- putting it down
    def _put(self, tool):
        """Holding: into its slot (or the nearest free spot). The gripper held it on arrival, the robot put it down and the gripper is open = it is done,
        whether the model sees it there or not. It touched something and still holds the tool: ONE more try at another free spot.
        -> "ok", "slipped" or "back" (no room anywhere: it lies where it came from again)."""
        arm, tray, touched = self.arm, self._dst() == "tray", []
        if not arm.holding() or arm.held_name != tool.cls:
            raise _End("stopped", "Not clear what the gripper holds.", P.BAD)
        while True:
            self._reached(arm.at_tray if tray else self._at_home, "The arm is not where the tool goes down - check it.")
            self._tell("placing", "Looking for %s for the %s" % ("another place" if touched else "a place", _say(tool.cls)))
            end = time.monotonic() + PATIENCE_S
            while self._look_destination(1) is None:
                if time.monotonic() > end:
                    raise _End("stopped", "No picture of the %s for a minute." % self._dst(), P.BAD)
            self._lap("look at the %s" % self._dst())
            p, note, at, before = self._lay(tool, self._places(tool.cls, tray, touched), tray)
            if p is None and not touched:
                return self._put_back(tool)
            if p is None:
                raise _End("stopped", "Touched something while putting the %s down, and there is no other free spot." % _say(tool.cls), P.BAD)
            self._lap("plan the put-down")
            self._tell("placing", "Putting the %s %s" % (_say(tool.cls), "in its place" if note == "own slot" else "in a free spot"))
            shape = None if tray else self._held_shapes(self._table_up(self._geometry()))
            self._idle(self._think_ahead)
            self._lap("put down")
            got = arm.cycle.result or {"ok": False, "code": "robot_error", "text": ""}
            code = got.get("code") or ("ok" if got["ok"] else "robot_error")
            self._event("place", cls=tool.cls, code=code, note=note, x_mm=p["x_mm"], y_mm=p["y_mm"])
            if code != "place_contact" or not arm.holding():
                break
            self._touched_down(tool, touched, at)
        if code == "slipped" and not arm.holding():               # read again before going down, or lost at a contact: the fingers were empty
            return "slipped"
        if arm.holding() or code not in ("ok", "not_seen", "no_picture", "table_check"):
            raise self._bad(got)
        pos = arm.grip_now()
        if pos is not None and pos > (p.get("g") or 0) + OPEN_MORE:
            raise _End("stopped", "The gripper did not open over the %s." % _say(tool.cls), P.BAD)
        if "Not sure where the handles" in (p.get("cut_note") or ""):
            note += " - check which way the handles lie"
        slot = self._slots()[0]["slots"].get(tool.cls)
        if tray and slot is not None:                              # its place stays taken, seen or not
            self._placed.append((tool.cls, np.array(moved_slot(slot, at)["outline_mm"], float), np.array(at, float)))
            arm.known_in_tray = [(c, o) for c, o, _xy in self._placed]
        elif not tray:
            hull = cv2.convexHull(np.float32(np.concatenate(shape))).reshape(-1, 2) + np.array(at, float)
            self._placed.append((tool.cls, hull, (hull.min(0) + hull.max(0)) / 2.0))
        if tray and code != "ok":
            self._keep_missed(tool.cls, p, at)
        if code != "ok" and not (tray and self._changed(before, self._color(), (p.get("draw") or {}).get("held"))):      # (after a put-down on the table the arm looks elsewhere)
            note += " - not confirmed by camera"
        self._finish_tool(tool, note)
        return "ok"

    def _lay(self, tool, places, tray):
        """The first of these places that plan() allows, and the put-down there is started. -> (plan or None, note, place, the picture before)."""
        tried = 0
        for at, note in places:
            self._check()
            px = self.arm.slot_pixel(at) if tray else self._pixel_of(at)
            if px is None:
                continue
            p, no = self._plan(*px, tool.cls)
            tried += 1
            before = self._color()
            if p is not None and self._confirm(p, self._check):
                return p, note, at, before
            self.log("auto: no put-down at %s: %s" % (np.round(at), no))
            if tried >= SPOTS + LOOKS:
                break
        return None, "", None, None

    def _touched_down(self, tool, touched, at):
        """The put-down touched something, the tool is still held, the arm is back where it looked from. The second time it is over."""
        touched.append(at)
        self._prepared = None
        if len(touched) > 1:
            raise _End("stopped", "Touched something twice while putting the %s down." % _say(tool.cls), P.BAD)

    @staticmethod
    def _away(xy, touched):
        return all(math.dist(xy, t) >= AWAY_MM for t in touched)

    def _places(self, cls, tray, touched=()):
        if self._prepared:                                         # thought out on the way here; plan() looks at it with the fresh picture
            yield self._prepared
        yield from self._tray_places(cls, touched) if tray else self._table_places(cls, touched)

    def _put_back(self, tool):
        """No room where it should go after all: back to where it came from, and on with the others."""
        src, dst, touched = self._src(), self._dst(), []
        self._event("no_room", cls=tool.cls)
        self._go_tray() if src == "tray" else self._go_home()
        self._tell("placing", "No room %s: putting the %s back" % (self._where(dst), _say(tool.cls)))
        keep = self._to_seen
        try:
            while True:
                seen, end = None, time.monotonic() + PATIENCE_S
                while seen is None and time.monotonic() < end:
                    seen = self._look(1)
                self._to_seen = [(s["class"], s["outline"]) for s in seen or []]
                p, _note, at, _before = self._lay(tool, self._back_places(tool.cls, src, touched), src == "tray")
                if p is None:
                    raise _End("stopped", "No free place anywhere for the %s." % _say(tool.cls), P.WARN)
                self._idle()
                got = self.arm.cycle.result or {"ok": False, "code": "robot_error", "text": ""}
                if got.get("code") != "place_contact" or not self.arm.holding():
                    break
                self._touched_down(tool, touched, at)
            if self.arm.holding() or got.get("code") not in ("ok", "not_seen", "no_picture", "table_check", "slipped"):
                raise self._bad(got)
            tool.xy, tool.reason, tool.neighbour, tool.waiting = np.array(at, float), NO_ROOM[dst], None, True
            return "back"
        finally:
            self._to_seen = keep

    def _back_places(self, cls, src, touched):
        if src == "table":
            yield from self._table_places(cls, touched)
        elif cls in self._slots()[0]["slots"]:
            slot = self._slots()[0]["slots"][cls]
            own = (slot["x_mm"], slot["y_mm"])
            if self._away(own, touched) and self._own_free(cls, self._to_seen):
                yield own, "own slot"
            for xy in self._tray_spots(cls, self._to_seen, touched):
                yield xy, "free spot"

    def _think_ahead(self):
        """While the arm puts this one down: which tool comes next, from the last look at the table."""
        if self._next is None:
            rest = [j for j in self.jobs if j is not self.current and j.where == "there" and j.det is not None and j.contacts < 2]
            others = {j: [o for o in rest if o is not j] for j in rest}
            order = (self._slots()[0] or {}).get("order", [])
            self._next = min(rest, key=lambda j: (bool(j.reason), self._cover(j, others[j])[0], order.index(j.cls) if j.cls in order else 99)).cls if rest else ""
            if self._next:
                self.why = "Next: the %s" % _say(self._next)

    # ---- the camera without the model
    def _color(self):
        f = self.arm.cam.newest()
        c = getattr(f, "color", None)
        return None if c is None else c.copy()

    @staticmethod
    def _changed(before, after, outline_px):
        """Did the picture change inside this outline, more than around it?"""
        if before is None or after is None or not outline_px or before.shape != after.shape:
            return False
        m = np.zeros(before.shape[:2], np.uint8)
        cv2.fillPoly(m, [np.int32(np.round(outline_px))], 1)
        far = cv2.dilate(m, np.ones((41, 41), np.uint8)) == 0
        if m.sum() < 50 or far.sum() < 1000:
            return False
        d = np.abs(cv2.GaussianBlur(before, (5, 5), 0).astype(np.int16) - cv2.GaussianBlur(after, (5, 5), 0)).max(axis=2)
        return float(np.percentile(d[m > 0], 80)) > float(np.percentile(d[far], 80)) + QUIET_CHANGE

    def _keep_missed(self, cls, p, at):
        """The model did not see a tool that was just put there: the picture is kept for training."""
        if self.missed_dir:
            refused_pictures.save(self._color(), self.tools(), None, p.get("pixel"), "the model misses the %s in the tray" % cls, "Put down, but not seen there", folder=self.missed_dir,
                                  extra={"class": cls, "outline_px": (p.get("draw") or {}).get("held"), "at_mm": [round(float(v), 1) for v in at]})

    def _own_free(self, cls, seen, mm=2.0):
        slot = self._slots()[0]["slots"][cls]
        return _Floor([o for _c, o in seen]).room(needs_of(slot, self._tray_up()) + [slot["x_mm"], slot["y_mm"]]) >= mm

    def _tray_places(self, cls, touched=()):
        """((x, y), note): its own slot first (a few fresh pictures when it looks free), then the free spots, the nearest first."""
        slot = self._slots()[0]["slots"].get(cls)
        if slot is None:
            return
        for _ in range(LOOKS):
            if not self._away((slot["x_mm"], slot["y_mm"]), touched) or not self._own_free(cls, self._to_seen, -3.0):       # clearly taken, seen or known from before (a neighbour a little off: plan() decides)
                break
            yield (slot["x_mm"], slot["y_mm"]), "own slot"
            if not self._own_free(cls, self._to_seen) or self._look_destination(1) is None:
                break
        for xy in self._tray_spots(cls, self._to_seen, touched):
            yield xy, "nearest free spot (%s)" % ("it touched something at the first one" if touched else "its slot was taken")

    def _tray_spots(self, cls, seen, touched=()):
        """Free middles for a straight tool, the nearest to its slot first; spots that leave the slots of the tools still to come free go before the others."""
        slots, a = self._slots()[0]["slots"], TR.area()
        need, home = needs_of(slots[cls], self._tray_up()), np.array([slots[cls]["x_mm"], slots[cls]["y_mm"]])
        coming = [slots[j.cls]["outline_mm"] for j in self.jobs if j.cls != cls and j.cls in slots]
        there, later, rows = _Floor([o for _c, o in seen]), _Floor(coming), []
        lo, hi = np.array([a["x_lo"], a["y_lo"]]), np.array([a["x_hi"], a["y_hi"]])
        for x in np.arange(lo[0], hi[0], GRID_MM):
            for y in np.arange(lo[1], hi[1], GRID_MM):
                p = need + [x, y]
                if (p.min(0) < lo).any() or (p.max(0) > hi).any() or not self._away((x, y), touched):
                    continue
                room = there.room(p)
                if room >= 3.0:
                    rows.append((bool(coming) and later.room(p) < 3.0, room < 6.0, float(np.hypot(x - home[0], y - home[1])), (float(x), float(y))))
        for r in sorted(rows)[:SPOTS]:
            yield r[3]

    # ---- the table as the destination
    def _held_shapes(self, up):
        """The held tool put down straight, as outlines around the grasp point: one, or both ends up."""
        held, name = self.arm._held(), self.arm.held_name
        shape, heading = held.get("shape") or [[-15, -15], [15, -15], [15, 15], [-15, 15]], held.get("heading_deg")
        by = 0.0 if heading is None else up - heading
        return [np.array(TR.turned(shape, (0.0, 0.0), by + k)) for k in ((0.0, 180.0) if TR.either_end(name) and name != "round box" else (0.0,))]

    def _pixel_of(self, xy):
        g = self._geometry()
        if g is None:
            return None
        u, v = G.pixel_of([xy[0], xy[1], g["z"]], g["T"], g["intr"])
        return float(u), float(v)

    def _table_places(self, cls, touched=()):
        """((x, y) of the grasp point, note): where the held tool lies straight, off the tray, in the camera's view and with room to be picked up
        again. They fill the table from one side, so that all six fit. Only a proposal: plan() has the last word."""
        g = self._geometry()
        if g is None:
            return
        up, box = self._table_up(g), g["lim"]["box_mm"]
        d, n = _axes(up)
        slot = (self._slots()[0] or {"slots": {}})["slots"].get(cls) or {}
        half = float(slot.get("opening_mm") or 60.0) / 2.0 + 10.0
        body = np.concatenate([_fill(s) for s in self._held_shapes(up)])
        hand = _fill([p * n + q * d for p, q in ((-half, -14.0), (half, -14.0), (half, 14.0), (-half, 14.0))])
        others, tray = _Floor([o for _c, o in self._to_seen or []]), _Floor([TR.footprint(self.arm._tray_file())])
        crop = self.arm.crop_of(g["frame"]) if self.arm.crop_of else None
        x0, y0, x1, y1 = crop or (0, 0, int(g["intr"].get("width") or 640), int(g["intr"].get("height") or 480))
        hull, rows = cv2.convexHull(np.float32(body)).reshape(-1, 2), []
        zone, far = g["lim"].get("zone"), self.arm._reach_out([hull], (0.0, 0.0))
        for x in np.arange(box["x_lo"] + 5.0, box["x_hi"] - 4.0, GRID_MM):
            for y in np.arange(box["y_lo"] + 5.0, box["y_hi"] - 4.0, GRID_MM):
                at = np.array([x, y])
                if not self._on_table(at) or not self._away(at, touched) or tray.room(body + at) < 20.0 or tray.room(hand + at) < 32.0:
                    continue
                if zone and TZ.clear_of([hull + at, hand + at], at, far, zone, self.arm.tcp_err_mm)[0]:
                    continue                                       # the table's edge, the metal part beside it: plan() would refuse
                a, b = others.room(body + at), others.room(hand + at)
                if a < 4.0 or b < 3.0:
                    continue
                px = np.array([G.pixel_of([p[0], p[1], g["z"]], g["T"], g["intr"]) for p in hull + at])
                if px[:, 0].min() < x0 + 8 or px[:, 1].min() < y0 + 8 or px[:, 0].max() > x1 - 8 or px[:, 1].max() > y1 - 8:
                    continue
                tight = a < 14.0                                   # (14: the fingers beside it, when it or its neighbour is taken again)
                rows.append((tight, round(float(at @ n) / GRID_MM), -float(at @ d), (float(x), float(y))))
        for r in sorted(rows)[:SPOTS]:
            yield r[3], "free spot (it touched something at the first one)" if touched else "free spot"

    # ---- the whole run
    def _loop(self):
        if self.arm.holding():
            raise _End("stopped", "The gripper is not empty.", P.WARN)
        if self.arm.at_tray() if self._dst() == "tray" else self._at_home():      # it stands at the destination already: see what lies there
            self._tell("looking", "Looking at the %s" % self._dst())
            self._look_destination(LOOKS)
        while True:
            try:
                self._round()
            except _End:
                raise
            except Exception as e:                                 # noqa: BLE001 - a mistake in here: look again, unless the arm moves or holds something
                self._errors += 1
                self._event("error", error="%s: %s" % (type(e).__name__, e), where=traceback.format_exc()[-900:])
                if self._errors > 3 or self.arm.busy() or self.arm.holding():
                    raise
                self.current = None

    def _round(self):
        """One tool: look, choose, pick, put down."""
        self._gate()
        self._lap_t = self.clock()
        self._go_source()
        self._gate()
        home = self.clock()
        self._look_source_fast()
        there = [j for j in self.jobs if j.where == "there"]
        if not there:
            lost = [j for j in self.jobs if j.where == "lost"]
            if lost and self._lost_looks < LOST_LOOKS:             # perhaps the model only missed it: a few more looks, a moment apart
                self._lost_looks += 1
                self._tell("looking", "Looking for the %s again" % _list([j.cls for j in lost]))
                time.sleep(0.5)
                return
            raise self._finished()
        if self._picks >= MAX_PICKS:
            raise _End("paused", "Tried %d times - look at the tools, then press Start" % self._picks, P.WARN)
        for j in there:
            if not self._same_scene(j):
                j.careful = j.careful and bool(j.failed)           # things have moved: the normal way first
            elif not j.careful:
                j.waiting = True                                   # nothing around it has moved since the arm said no
        tool = self._choose()
        if tool is None:
            raise _End("paused", self._stuck(), P.WARN)
        self._next = None
        self._lost_looks = 0
        tool.laps["home and look"] = round(tool.laps.get("home and look", 0.0) + self.clock() - self._lap_t, 1)
        self._lap_t = self.clock()
        self._event("chosen", cls=tool.cls, why=self.why, look_s=round(self.clock() - home, 2))
        self._visit(tool)

    def _finished(self):
        where = self._where(self._dst())
        done, total = len(self.done) + len(self.already), self._total()
        have = {d["class"] for d in self.done} | set(self.already) | {j.cls for j in self.jobs}
        out = [c for c in dict.fromkeys(self._outside) if c not in have]
        if not total and not out:
            return _End("done", "Nothing to do - the %s is empty" % self._src(), P.OK)
        parts = ["the %s (%s)" % (_say(j.cls), _low(j.reason or "not seen any more")) for j in self.jobs]
        parts += ["the %s (outside the work area - move it closer and press Start)" % _say(c) for c in out]
        text = "%s%d of %d %s" % ("" if parts else "Done - ", done, total + len(out), where)
        return _End("done", text + (". Missing: " + ", ".join(parts) if parts else ""), P.WARN if parts else P.OK)

    def _stuck(self):
        n = len(self.done) + len(self.already)
        return ("%d of %d %s. " % (n, self._total(), self._where(self._dst())) if n else "") + self._stuck_why()

    def _stuck_why(self):
        """A whole round brought nothing: which tools, why, and what to do."""
        full = [j.cls for j in self.jobs if j.where == "there" and j.reason == NO_ROOM[self._dst()]]
        if full and len(full) == sum(j.where == "there" for j in self.jobs):
            return "No room %s for the %s - make room there and press Start" % (self._where(self._dst()), _list(full))
        pairs, said, others = [], set(), []
        lost = [j for j in self.jobs if j.where == "lost"]
        look = ". The %s: %s" % (_list([j.cls for j in lost]), "lost - look for it" if len(lost) == 1 else "lost - look for them") if lost else ""
        for j in (j for j in self.jobs if j.where == "there"):
            if not j.neighbour:
                others.append("the %s: %s" % (_say(j.cls), _low(j.reason)))
            elif frozenset((j.cls, j.neighbour)) not in said:
                said.add(frozenset((j.cls, j.neighbour)))
                pairs.append("%s and %s are too close" % (_say(j.cls), _say(j.neighbour)))
        if pairs and not others:
            return _cap("; ".join(pairs)) + " - separate them and press Start" + look
        if pairs:
            return _cap("; ".join(pairs + others)) + " - move them apart and press Start" + look
        return "Cannot take " + "; ".join(others) + " - move %s and press Start" % ("it" if len(others) == 1 else "them") + look

    def _total(self):
        return len(self.done) + len(self.already) + len(self.jobs)

    # ------------------------------------------------------------------ "Save this layout"
    def _why_no_save(self):
        arm = self.arm
        if self.running():
            return "Auto is running"
        why = self._setup() or self.block()
        if why:
            return why
        if arm.busy():
            return "The arm is moving - wait"
        if arm.holding():
            return "Put the tool down first"
        return "" if arm.at_tray() else "Press Tray in Manual first"

    def save_layout(self):
        """The tools that lie in the tray now: their places become the slots."""
        with self._mu:
            why = self._why_no_save()
            if why:
                return self._answer(why)
            base, self._base = self._base, None                    # (an old STOP does not count here: nothing moves)
            try:
                return self._save(self._look(LOOKS))
            except _End as e:
                return self._answer(e.text)
            except (ValueError, OSError) as e:
                self._event("layout_error", error=str(e))
                return self._answer("The layout could not be saved - see the log")
            finally:
                self._base = base

    def _save(self, seen):
        if not seen:
            return self._answer("No picture of the tray - try again" if seen is None else "No tools seen in the tray")
        classes = [s["class"] for s in seen]
        twice = [c for c in dict.fromkeys(classes) if classes.count(c) > 1]
        if twice:
            return self._answer("More than one %s seen in the tray - only one of each" % _list(twice))
        old, up, new, a = self._slots()[0] or {"slots": {}, "order": []}, self._tray_up(), {}, TR.area()
        lo, hi = np.array([a["x_lo"], a["y_lo"]]), np.array([a["x_hi"], a["y_hi"]])
        for s in seen:
            c, xy = s["class"], tuple(round(float(v), 1) for v in s["xy"])
            if c in old["slots"]:                                  # its straight outline is known: only the place is new
                new[c] = moved_slot(old["slots"][c], xy)
            else:
                heading = (self.arm.outline_of(s["det"]) or {}).get("heading_deg") if s["det"] is not None else None
                pts = np.array(TR.turned(np.asarray(s["outline"], float) - s["xy"], (0.0, 0.0), 0.0 if heading is None else up - heading))
                pts = pts - (pts.min(0) + pts.max(0)) / 2.0 + xy
                new[c] = {"x_mm": xy[0], "y_mm": xy[1], "outline_mm": [[round(float(v), 1) for v in p] for p in pts]}
            ok, sentence = self.arm.slot_ok(c, xy)
            if not ok:
                return self._answer("Not saved - the arm cannot put the %s there: %s" % (_say(c), _low(sentence)))
        for c, slot in new.items():                                # straight, with open fingers: nothing in the way?
            need = needs_of(slot, up) + [slot["x_mm"], slot["y_mm"]]
            if (need.min(0) < lo).any() or (need.max(0) > hi).any():
                return self._answer("Not saved - the %s is too near the wall of the tray for the fingers" % _say(c))
            for o, other in new.items():
                if o != c and _Floor([other["outline_mm"]]).room(need) < 2.0:
                    return self._answer("Not saved - %s and %s are too close for the fingers, move them apart" % (_say(c), _say(o)))
        moved, gone = [], []
        rest = [c for c in old["order"] if c not in new]           # not in the tray now: the old place if it still has room ...
        for keep in (True, False):                                 # ... and only when all of those stand, the nearest place for the others
            for c in [c for c in rest if c not in new]:
                xy = self._place_beside(c, old["slots"][c], new, up, keep)
                if xy is not None:
                    new[c] = moved_slot(old["slots"][c], xy)
                    if not keep:
                        moved.append(c)
                elif not keep:
                    gone.append(c)
        if gone:
            return self._answer("Not saved - no room left for the %s, move the tools closer together" % _list(gone))
        order = [c for c in old["order"] if c in new] + [c for c in new if c not in old["order"]]
        self._write({"saved": time.strftime("%Y-%m-%dT%H:%M:%S"), "source": "saved on the page", "order": order, "slots": new})
        text = "Saved the places of %d tool%s" % (len(classes), "" if len(classes) == 1 else "s")
        if moved:
            text += ". New place for the %s (the old one is taken)" % _list(moved)
        self._event("layout", classes=classes, moved=moved)
        return self._answer(message=text)

    def _write(self, doc):
        """The old file is copied beside it first; the new one appears in one step."""
        if os.path.exists(self.slots_path):
            stem, ext = os.path.splitext(self.slots_path)
            back, k = "%s_backup_%s%s" % (stem, time.strftime("%Y%m%d-%H%M%S"), ext), 1
            while os.path.exists(back):
                k += 1
                back = "%s_backup_%s-%d%s" % (stem, time.strftime("%Y%m%d-%H%M%S"), k, ext)
            shutil.copy2(self.slots_path, back)
        tmp = self.slots_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=1)
        load_slots(tmp)
        os.replace(tmp, self.slots_path)

    def _place_beside(self, cls, slot, new, up, own):
        """A place for a slot next to the ones in `new`, both ways clear of each other: its own one, or the nearest other one. None: none."""
        a, need, home = TR.area(), needs_of(slot, up), (slot["x_mm"], slot["y_mm"])
        body = _fill(slot["outline_mm"]) - home
        there, hands = _Floor([s["outline_mm"] for s in new.values()]), _Floor([h for s in new.values() for h in hands_of(s, up)])
        lo, hi = np.array([a["x_lo"], a["y_lo"]]), np.array([a["x_hi"], a["y_hi"]])
        grid = [(float(x), float(y)) for x in np.arange(lo[0], hi[0], 5.0) for y in np.arange(lo[1], hi[1], 5.0)]
        for xy in [home] if own else sorted(grid, key=lambda p: math.hypot(p[0] - home[0], p[1] - home[1])):
            p = need + xy
            if (p.min(0) >= lo).all() and (p.max(0) <= hi).all() and there.room(p) >= 3.0 and hands.room(body + xy) >= 2.0 and self.arm.slot_ok(cls, xy)[0]:
                return xy
        return None

    # ------------------------------------------------------------------ what the page shows
    def _live_step(self):
        """(step, now), from the cycle's own step while the arm works."""
        c, t, holding = self.arm.cycle.step, self.current, self.arm.holding()
        name = _say(t.cls if t is not None else self.arm.held_name)
        if c == "pick":
            return "picking", "Picking the %s" % name
        if c in ("home", "tray"):
            to = "home" if c == "home" else "to the tray"
            return ("carrying", "Carrying the %s %s" % (name, to)) if holding else ("going_home", "Going %s" % to)
        if c == "place":
            return "placing", "Putting the %s down" % name
        if c:
            return "checking", "Checking the table" if c == "check_table" else "Checking the %s" % name
        return self.step, self.now

    def _slots_px(self):
        """The slots drawn into the TRAY picture; [] away from TRAY."""
        doc = self._slots()[0]
        g = self._geometry() if doc is not None and self.arm.at_tray() else None
        if g is None or self.arm.cam.moved_since(g["frame"]):
            return []
        key = (self._slots_cache[0], tuple(np.round(np.ravel(g["T"]), 1)))
        if self._px_cache[0] != key:
            rows = []
            for c in doc["order"]:
                s = doc["slots"][c]
                rows.append({"class": c, "name": _say(c), "outline_px": TR.pixels(s["outline_mm"], g["T"], g["intr"], g["z"]),
                             "at_px": TR.pixels([[s["x_mm"], s["y_mm"]]], g["T"], g["intr"], g["z"])[0]})
            self._px_cache = (key, rows)
        return self._px_cache[1]

    def state(self):
        never, phase, on = self._setup() or self._slots()[1], self._phase, self.running()
        stopped = on and self._stopped()
        if stopped:
            phase = "stopped"
        elif on and self._pause:
            phase = "pausing"
        why_start, why_save = self._why_no_start(), self._why_no_save()
        step, now = self._live_step() if phase in ("running", "pausing") else (None, "")
        done, jobs, t, message, t0 = self.done, self.jobs, self.current, self.message, self._t0
        if stopped:
            message = {"text": "Stopped", "kind": P.WARN}
        elif phase == "countdown":
            message = {"text": "Starting - keep your hands away", "kind": P.BUSY}
        elif on:
            message = {"text": ("Pausing after this tool - " + _low(now) if phase == "pausing" else now) or "Working", "kind": P.BUSY}
        elif message is None:
            message = {"text": why_start, "kind": P.WARN} if why_start else {"text": "Press Start", "kind": P.OK}
        n = len(done) + len(self.already)
        return {"available": not never, "why_not": never, "state": phase, "direction": self.direction, "countdown_s": self.countdown_s,
                "remaining_s": round(max(0.0, self._until - self.clock()), 2) if phase == "countdown" else 0.0, "step": step, "now": now, "why": self.why if on else "",
                "message": message, "progress": {"done": n, "total": n + len(jobs), "where": _cap(self._dst())},
                "tool": None if t is None or not on else {"class": t.cls, "name": _say(t.cls), "try": t.tries + 1, "seconds": round(self._job_seconds(), 1)},
                "done": list(done), "skipped": [{"class": j.cls, "name": _say(j.cls), "reason": j.reason, "tries": j.tries,
                                                    "state": "lost" if j.where == "lost" else "later" if on and j.contacts < 2 else "skipped"} for j in jobs if j.reason and j is not t],
                "missing": [j.cls for j in jobs], "seconds": round(self.seconds + (self.clock() - t0 if t0 is not None else 0.0), 1),
                "can": {"start": not why_start, "pause": phase in ("countdown", "running"), "save_layout": not why_save,
                        "handover": not on and self.arm.owner == "auto" and bool(self.arm.holding()), "switch": not on and not self.arm.holding()},
                "save_layout_why": why_save, "slots": self._slots_px()}
