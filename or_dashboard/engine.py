"""The run, always live: the robot keeps looking; a tray starts, is counted, ends and is confirmed by itself.

One background thread takes the looks. The web server only reads snapshots and passes on answers.
Everything that touches the brain happens under one lock.

Phases
    waiting    no tools seen. The robot keeps looking; the first look that sees a tool for sure starts a run.
               The kit list can be edited.
    start      the start count: looks until what is on the tray stays the same, compared with the kit list
    running    tools are taken out; every look updates the count
    end        the tray is empty: the end count waits for a person to confirm it. Looks go on: a tool seen
               again sends the run back to "running". Confirm saves the run and goes back to "waiting".

Simulator and replay: looks happen by themselves every look_every seconds.

REAL ROBOT (manual = True): NO look ever happens by itself. A person's hand may be in the tray, and every LOCATE
moves the arm to its camera pose. A look starts only after a button press ("Look" or "Removed") and a
COUNTDOWN-second "Hands out of the tray" countdown that can be cancelled. One press = one look (the start count:
its looks back to back; one extra look only when the brain itself asks to look again). look_once() refuses to
run on the real robot outside a press. RobotSource re-reads the robot state before every LOCATE.

The brain is told what left the tray ONLY by the person ("Removed", or a "Please check" answer). The engine
never commits the brain's own suggestion. The count shown (Out) is the brain's own count of removals.
"""
import collections
import datetime
import json
import math
import re
import threading
import time
from collections import Counter

import priority as P                      # tray_brain/priority.py: next tool and why, shared with live_priority
from brain import Action

from . import count as C
from . import words
from .checks import Checks
from .sources import ArmInterrupted, LookFailed, NotReady
from brain.tools import world_shape

DEFAULT_TRAY = {"cx": -350.0, "cy": 0.0, "w": 300.0, "h": 220.0, "rotate": 0}
START_LOOKS = 2        # the start count needs this many looks in a row that agree ...
START_EXTRA = 2        # ... and waits up to this many more while something on the tray is not confirmed yet
START_MAX = 8          # never more start looks than this (tools still being put down: the count is taken anyway)
STALE_AFTER = 10.0     # seconds without new camera data: the screen shows the data is old
SAVED_SHOW = 6.0       # seconds the "Saved" acknowledgement stays in the snapshot
COUNTDOWN = 3.0        # seconds of "Hands out of the tray" before a press starts the arm (real robot)
MAX_PRESS_LOOKS = START_MAX + 1

# Arm guide: the same limits as tray_brain/robot_v3/setup.script (mm). The PC checks first and says why on screen;
# the robot checks again and refuses on its own.
ARM = {"hover_z": 100.0, "hover_min": 50.0, "tool_clear": 50.0, "min_r": 200.0, "max_r": 400.0,
       "box": 450.0, "z_max": 500.0, "reach": 440.0, "shoulder_z": 152.0, "match_mm": 15.0}
ARM_VERSIONS = ("v3-armguide", "v4-monitor", "v5-snap")

ROBOT = {"live": "Live", "stopped": "Stopped", "offline": "No robot", "safety": "Safety stop"}
SHORT_Q = {"lost": "Still on the tray?", "unseen": "Still on the tray?", "double": "Did it leave too?",
           "glimpse": "Is it on the tray?"}
ANSWER_LABEL = {"present": "Still there", "removed": "Taken out", "nothing": "Nothing there"}
KIT_STATUS = {"On tray": "on_tray", "Next": "next", "Moved out": "out", "Check": "check", "Missing": "missing",
              "Not counted yet": "pending"}


def robot_status(st):
    """The source's state -> live / stopped / offline / safety (the screen shows ROBOT[status])."""
    if st.get("ready"):
        return "live"
    word = st.get("word", "")
    if word == "Safety stop":
        return "safety"
    if word == "Not connected":
        return "offline"
    return "stopped"


class Engine:
    def __init__(self, source, store, make_brain, look_every=2.0, shots=3, start_looks=START_LOOKS,
                 stale_after=STALE_AFTER, manual=None, names_path=None, calib=None, countdown=COUNTDOWN):
        self.lock = threading.RLock()
        self.manual = (source.kind == "robot") if manual is None else manual
        self.countdown = countdown
        self.names_path = names_path      # tray_brain/tools.json: the one camera type -> name mapping
        self.names = self._read_names()
        self.calib = calib
        self.press_state = None           # {"kind": look | removed, "track", "due"} while the countdown runs
        self.pressing = False             # a press is taking its looks
        self.pose_ok = False              # the arm is at the camera pose (last LOCATE ok, program playing since)
        self.pose_gen = None
        self.mode = "hand"                # "hand": a person takes the tools; "arm": the arm shows where (Arm guide)
        self.arm = None                   # {"step": "above" | "interrupted", "track", "name", "gen", "why"}
        self.arm_where = None             # while the arm moves: "Arm -> above stick" / "Arm -> camera pose"
        self.pic_fresh = False            # the last look brought a real picture
        self.source, self.store, self.make_brain = source, store, make_brain
        self.look_every, self.shots_per_look = look_every, shots
        self.start_looks, self.stale_after = start_looks, stale_after
        self.kit = [dict(it, name=self.names.get(it["type"], it["name"])) for it in store.active_kit(C.DEFAULT_KIT)]
        tray = dict(DEFAULT_TRAY)
        tray.update(store.setting("tray", {}) or {})
        if source.tray_outline():                       # the simulator knows exactly where its tray is
            tray.update(source.tray_outline())
        self.tray = tray
        self.phase = "waiting"
        self.run_id = None
        self.probe = None             # the brain used while waiting: becomes the run's brain when tools are seen
        self.want_look = False
        self.busy = False
        self.last_look_end = 0.0
        self.last_data = None         # (wall time, monotonic time) of the last camera answer
        self.saved = None             # the last Confirm, shown briefly
        self.message = ""
        self.stop = threading.Event()
        self.thread = None
        self.camera = None            # camera.CameraFeed when a camera picture is available (robot mode)
        self._reset_run_state()

    def _reset_run_state(self):
        self.brain = None
        self.rep = None
        self.last_shots = []
        self.checks = Checks()
        self.ledger = []              # one entry per tool that left: {"track", "type", "how", "look"}
        self.start = None
        self.events = collections.deque(maxlen=200)
        self.open_ids = set()
        self.asked = set()            # checks already shown once in the log (a blinking tool must not flood it)
        self.started_at = self.ended_at = None
        self.start_looks_done = 0
        self.start_prev, self.start_stable = None, 0
        self.said, self.said_look = None, None   # what the person said they removed, and after which look
        self.answer_notes = []                    # CHECK OK / DISAGREE for the last "Removed"
        self.pending_checks = set()
        self.history = []

    def _new_brain(self):
        b = self.make_brain()
        b.expected = {it["type"]: it["count"] for it in self.kit}
        for typ, name in self.names.items():      # the one name mapping (tools.json)
            b.lib.get(typ).name = name
        # one brain = one replayable session, in live_priority's log format
        log = self.source.log
        log.add("==== or_dashboard brain started %s ====" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
        log.add("EV look=0 tools=%s" % json.dumps(P.tools_json(b.lib)))
        log.add("EV look=0 memory=%s" % json.dumps(P.memory_json(b.mem)))
        return b

    def _read_names(self):
        if not self.names_path:
            return {}
        try:
            with open(self.names_path, "r", encoding="utf-8") as f:
                tools = json.load(f).get("tools", {})
            return {int(k): v["name"] for k, v in tools.items() if v.get("name") and v["name"] != "type%s" % k}
        except (OSError, ValueError, KeyError):
            return {}

    # ------------------------------------------------------------- thread
    def run_forever(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name="looks")
        self.thread.start()

    def shutdown(self):
        self.stop.set()
        if self.thread:
            self.thread.join(5)

    def _loop(self):
        while not self.stop.is_set():
            self._watch_pose()
            p = self._press_due()
            if p is not None:
                self._do_press(p)
            elif self._due():
                self.look_once()
            else:
                time.sleep(0.05)

    def _due(self):
        """Simulator / replay: always looking while ready. Real robot: never by itself (see press())."""
        if self.manual:
            return False
        with self.lock:
            if self.busy:
                return False
            if not self.want_look and time.monotonic() - self.last_look_end < self.look_every:
                return False
        return bool(self.source.state().get("ready"))

    # ------------------------------------------------------------- presses (real robot)
    def press(self, kind, track_id=None):
        """A button: "look" or "removed" (track_id = the tool the person took, None = nothing).
        Starts the countdown; the looks begin when it ends, unless cancel() comes first."""
        with self.lock:
            if self.busy or self.pressing or self.press_state is not None:
                return False, "Busy."
            if kind not in ("look", "removed", "hover", "picked", "home"):
                return False, "Unknown button."
            st = self.source.state()
            if not st.get("ready"):
                return False, "Robot not ready: %s." % ROBOT[robot_status(st)]
            step = (self.arm or {}).get("step")
            if step == "interrupted" and kind != "look":
                return False, "The last arm move was interrupted. Press Look first."
            if step == "above" and kind not in ("picked", "home"):
                return False, "The arm is above a tool: press Picked or Back first."
            if kind in ("hover", "picked", "home") and self.mode != "arm":
                return False, "Only in Arm guide mode."
            if kind in ("picked", "home") and step != "above":
                return False, "The arm is not above a tool."
            if kind == "hover":
                ok, why, cmd = self._hover_check()
                if not ok:
                    self.message = why
                    return False, why
                self.press_state = {"kind": kind, "track": self.rep.action.track_id, "cmd": cmd,
                                    "due": time.monotonic() + self.countdown,
                                    "where": "Arm -> above %s" % self.name_of(self.brain.world.tracks[
                                        self.rep.action.track_id].type)}
                return True, ""
            if kind in ("picked", "home"):
                self.press_state = {"kind": kind, "track": self.arm["track"], "where": "Arm -> camera pose",
                                    "due": time.monotonic() + self.countdown}
                return True, ""
            if kind == "removed":
                if self.brain is None or self.phase not in ("running", "end", "start"):
                    return False, "Nothing to remove yet."
                if track_id is not None:
                    t = self.brain.world.tracks.get(track_id)
                    if t is None or t.status not in ("present", "unseen"):
                        return False, "That tool is not on the tray."
            self.press_state = {"kind": kind, "track": track_id, "due": time.monotonic() + self.countdown,
                                "where": "Arm -> camera pose"}
            return True, ""

    def cancel(self):
        with self.lock:
            if self.press_state is None:
                return False, "Nothing to cancel."
            self.press_state = None
            return True, ""

    def _press_due(self):
        with self.lock:
            p = self.press_state
            if p is not None and time.monotonic() >= p["due"] and not self.busy:
                return p
        return None

    def _do_press(self, p):
        with self.lock:
            if self.press_state is not p:
                return False
            self.press_state = None
            self.pressing = True
            if p["kind"] == "removed":
                self._confirm_removed(p["track"])
        try:
            if p["kind"] == "hover":
                return self._arm_move(p["cmd"], p["where"], p["track"])
            if p["kind"] == "look" and (self.arm or {}).get("step") == "interrupted" and                     getattr(self.source, "version", None) in ("v4-monitor", "v5-snap"):
                if not self._arm_move("HOME", "Arm -> camera pose", None):   # v4: HOME lifts straight up first
                    return False
            if p["kind"] in ("picked", "home"):
                with self.lock:
                    if p["kind"] == "picked":           # the person took the tool from under the arm
                        self._confirm_removed(p["track"])
                if not self._arm_move("HOME", "Arm -> camera pose", None):
                    return False
            n, extra = 0, 0
            while n < MAX_PRESS_LOOKS:
                ok = self.look_once()
                n += 1
                if not ok:
                    return False
                with self.lock:
                    if self.phase == "start":
                        continue                    # the start count: its looks back to back
                    if self.phase != "waiting" and self.rep is not None and self.rep.action.kind == "look" \
                            and not extra:
                        extra = 1                   # the brain asks for one more look (e.g. "is it empty?")
                        continue
                break
            return True
        finally:
            with self.lock:
                self.pressing = False

    # ------------------------------------------------------------- arm guide (real robot, v3 script only)
    def set_mode(self, mode):
        with self.lock:
            if mode not in ("hand", "arm"):
                return False, "Unknown mode."
            if self.busy or self.pressing or self.press_state is not None or self.arm is not None:
                return False, "Finish the current step first."
            if mode == "arm":
                if not self.manual:
                    return False, "Arm guide works with the real robot only."
                if getattr(self.source, "version", None) not in ARM_VERSIONS:
                    return False, "The robot script does not support Arm guide yet (deploy stage 1)."
            self.mode = mode
            self._event("mode", "Mode: %s" % ("Arm guide" if mode == "arm" else "Hand only"))
            return True, ""

    def _hover_check(self):
        """Everything the PC can check before HOVER: (ok, reason in plain words, command)."""
        src, brain, rep = self.source, self.brain, self.rep
        if getattr(src, "version", None) not in ARM_VERSIONS:
            return False, "The robot script does not support Arm guide yet.", None
        if brain is None or rep is None or rep.action.kind not in words.PICK_KINDS or rep.action.track_id is None:
            return False, "No next tool. Press Look.", None
        t = brain.world.tracks.get(rep.action.track_id)
        name = self.name_of(t.type) if t is not None else "tool"
        if t is None or t.status != "present" or t.tentative or t.index is None:
            return False, "The %s was not seen in the last picture. Press Look." % name, None
        if t.hits < t.shots:                      # phantom guard: only a tool seen in EVERY shot of the look
            return False, "The %s was not seen in every shot (%d/%d). Press Look." % (name, t.hits, t.shots), None
        if getattr(src, "look_id", None) is None or not self.pose_ok:
            return False, "Press Look first (the arm must be at the camera pose).", None
        items = getattr(src, "last_items", [])
        if t.index >= len(items):
            return False, "The robot's last list does not have the %s. Press Look." % name, None
        d = items[t.index]
        if d.type != t.type or math.hypot(d.x - t.x, d.y - t.y) > ARM["match_mm"]:
            return False, "The robot's item %d is not the %s. Press Look." % (t.index + 1, name), None
        hz = max(ARM["hover_z"], d.z + ARM["tool_clear"], ARM["hover_min"])
        r = math.hypot(d.x, d.y)
        if abs(d.x) > ARM["box"] or abs(d.y) > ARM["box"]:
            return False, "The %s is outside the robot's box. No motion." % name, None
        if r > ARM["max_r"]:
            return False, "The %s is %.0f mm from the robot base (limit %.0f). No motion." % (name, r, ARM["max_r"]), None
        if r < ARM["min_r"]:
            return False, "The %s is too close to the robot base (%.0f mm, min %.0f). No motion." % (
                name, r, ARM["min_r"]), None
        if hz > ARM["z_max"] or math.sqrt(d.x ** 2 + d.y ** 2 + (hz - ARM["shoulder_z"]) ** 2) > ARM["reach"]:
            return False, "The %s is out of reach. No motion." % name, None
        return True, "", "HOVER#%d#L%d#" % (t.index + 1, src.look_id)

    def _arm_move(self, cmd, where, track):
        """One arm command. Interrupted -> the arm position is unknown: every arm step is locked until Look."""
        with self.lock:
            self.busy, self.arm_where = True, where
            self.pose_ok = False
        try:
            final = self.source.arm(cmd)
        except ArmInterrupted as e:
            with self.lock:
                self.arm = {"step": "interrupted", "track": track, "why": str(e), "gen": None}
                self.message = "Interrupted (%s). Arm position unknown. Press Look." % e
                self._event("arm_interrupted", self.message)
            return False
        except (NotReady, LookFailed) as e:
            with self.lock:
                self.message = "No motion: %s." % e
            return False
        finally:
            with self.lock:
                self.busy, self.arm_where, self.last_look_end = False, None, time.monotonic()
        with self.lock:
            if not final.startswith("OK"):
                self.message = "The robot refused: %s. No motion." % final
                self._event("arm_refused", self.message)
                return False
            if cmd == "HOME":
                self.arm = None
                self.pose_ok, self.pose_gen = True, getattr(self.source, "gen", None)
            else:
                t = self.brain.world.tracks.get(track)
                self.arm = {"step": "above", "track": track, "name": self.name_of(t.type) if t else "tool",
                            "gen": getattr(self.source, "gen", None), "why": ""}
            self._event("arm", "%s: %s" % (where, final))
            return True

    def _confirm_removed(self, tid):
        """The person says which tool they took. The ONLY way a removal reaches the brain (plus check answers)."""
        brain = self.brain
        if brain is None:
            return
        t = brain.world.tracks.get(tid) if tid is not None else None
        if t is not None:
            brain.commit(Action("human", tid, xy=(t.x, t.y), name=self.name_of(t.type)))
        else:
            brain.commit(Action("look"))
        self.said, self.said_look = (tid if t is not None else None), brain.look
        self.source.log.add("EV look=%d removed=%s" % (brain.look, "#%d" % tid if t is not None else "none"))
        self._event("removed_said", "Staff: removed %s" % (self._label(tid) if t is not None else "nothing"),
                    brain.look)

    def _watch_pose(self):
        """The arm can only be trusted at the camera pose while the program plays on the same connection.
        An arm standing above a tool when the program stops or reconnects: interrupted, locked until Look."""
        st = self.source.state()
        if self.arm is not None and self.arm["step"] == "above" and not self.busy and (
                not st.get("ready") or getattr(self.source, "gen", None) != self.arm["gen"]):
            with self.lock:
                self.arm = dict(self.arm, step="interrupted", why="robot %s" % st.get("word", "").lower())
                self.message = "Interrupted while the arm stood above the %s. Press Look." % self.arm["name"]
        if not self.pose_ok:
            return
        if not st.get("ready") or getattr(self.source, "gen", None) != self.pose_gen:
            with self.lock:
                self.pose_ok = False

    def look_once(self):
        """One look: k camera shots (more if they disagree), then the brain, the count and the checks."""
        with self.lock:
            if self.busy:
                return False
            if self.manual and not self.pressing:
                self.message = "Not looking: on the real robot a look needs a button press."
                return False
            if self.phase == "waiting":
                if self.probe is None:
                    self.probe = self._new_brain()
                brain = self.probe
            else:
                brain = self.brain
            self.busy, self.want_look = True, False
            run, look_no = self.run_id, brain.look + 1
        src = self.source
        with self.lock:
            self.pose_ok = False             # the arm is (going) to the camera pose now
        try:
            if src.fixed_looks:                  # a recording gives a whole look at once
                shots = src.shots(self.shots_per_look, look_no)
                self._got_data()
            else:                                # one shot at a time: the robot state is checked before each
                shots = []
                for _ in range(self.shots_per_look):
                    shots += src.shots(1, look_no, first=len(shots))
                    self._got_data()
                while True:
                    with self.lock:
                        more = brain.want_more(shots)
                    if not more:
                        break
                    shots += src.shots(1, look_no, first=len(shots))
                    self._got_data()
        except NotReady as e:
            with self.lock:
                self.message = "Not looking: %s." % e
                self.busy, self.last_look_end = False, time.monotonic()
            return False
        except LookFailed as e:
            with self.lock:
                self.message = "Look cancelled: %s. Nothing was counted from it." % e
                self._event("look_failed", self.message)
                self.busy, self.last_look_end = False, time.monotonic()
            return False
        if self.camera is not None and src.kind == "robot":
            self.pic_fresh = self.camera.grab()   # the picture of THIS look (Eyes keeps it ~1 s after LOCATE)
        with self.lock:
            try:
                self.message = ""
                if self.arm is not None and self.arm["step"] == "interrupted":
                    self.arm = None          # a clean look from the camera pose: arm steps are allowed again
                if src.kind == "robot":
                    self.pose_ok, self.pose_gen = True, getattr(src, "gen", None)
                if self.phase == "waiting" and brain is self.probe:
                    self._waiting_look(brain, shots)
                elif run is not None and run == self.run_id and brain is self.brain:
                    self._process(shots)
                    taken = src.after_look(self.phase, self.rep, [c["id"] for c in self.open_checks()])
                    if taken is not None and self.brain is not None:      # simulated nurse pressed "Removed"
                        self._confirm_removed(self._nearest_track(taken))
                if hasattr(src, "recorded_answer") and self.brain is not None and self.brain is brain:
                    ans = src.recorded_answer()                         # a recording: what the person said then
                    if ans is not None:
                        self._confirm_removed(int(ans[1:]) if ans.startswith("#") else None)
            finally:
                self.busy, self.last_look_end = False, time.monotonic()
        return True

    def _nearest_track(self, xy, limit=45.0):
        best = None
        for t in self.brain.world.live():
            d = math.hypot(t.x - xy[0], t.y - xy[1])
            if d < limit and (best is None or d < best[0]):
                best = (d, t.id)
        return best[1] if best else None

    def _got_data(self):
        with self.lock:
            self.last_data = (time.time(), time.monotonic())

    # ------------------------------------------------------------- the count
    def name_of(self, typ):
        return self.names.get(typ) or C.kit_name(self.kit, typ)

    def where(self, x, y):
        return words.where(x, y, self.tray)

    def on_tray(self):
        if self.brain is None:
            return Counter()
        return Counter(t.type for t in self.brain.world.live() if not t.tentative)

    def moved(self):
        """What left the tray: the brain's own count (the ledger only says how each one was counted)."""
        if self.brain is None:
            return Counter()
        return Counter({t: n for t, n in self.brain.removed.items() if n > 0})

    def count_consistent(self):
        return Counter(e["type"] for e in self.ledger) == self.moved()

    def how(self):
        out = {}
        for e in self.ledger:
            out.setdefault(e["type"], {"robot": 0, "staff": 0})[e["how"]] += 1
        return out

    def open_checks(self):
        if self.brain is None or self.phase == "waiting":
            return []
        return self.checks.open(self.brain, self.name_of, self.where)

    def _label(self, tid):
        return "%s (#%d)" % (self.name_of(self.brain.world.tracks[tid].type), tid)

    def _waiting_look(self, brain, shots):
        """A look while waiting: a tool seen for sure starts a new run (this look is its first start look)."""
        rep = brain.observe(shots)          # nothing is committed: only "Removed" tells the brain what left
        self.rep, self.last_shots = rep, shots
        if any(not t.tentative for t in brain.world.live()):
            self.probe = None
            self._reset_run_state()
            self.brain = brain
            self.run_id = self.store.start_run("", self.source.kind, self.kit)
            self.phase = "start"
            self.started_at = time.time()
            self._event("run_started", "Tools seen on the tray: new run")
            self._digest(rep, shots)
        elif not any(shots):
            self.probe = None             # an empty tray: start from a clean brain next time

    def _process(self, shots):
        rep = self.brain.observe(shots)     # nothing is committed: only "Removed" tells the brain what left
        self._digest(rep, shots)

    def _digest(self, rep, shots):
        brain = self.brain
        self.rep, self.last_shots = rep, shots
        diff = rep.diff
        look = brain.look
        for tid in self.checks.accept_removals(brain, rep):
            t = brain.world.tracks[tid]
            self.ledger.append({"track": tid, "type": t.type, "how": "robot", "look": look})
            if tid in diff.late:
                self._event("moved_out", "%s: now sure it left the tray" % self._label(tid), look)
            else:
                self._event("moved_out", "%s moved out" % self._label(tid), look)
        for tid in diff.back:
            for k in range(len(self.ledger) - 1, -1, -1):
                if self.ledger[k]["track"] == tid:
                    del self.ledger[k]
                    break
            self._event("back", "%s is still on the tray after all" % self._label(tid), look)
        if look > 1 and self.phase != "start":
            for tid in diff.appeared:
                t = brain.world.tracks.get(tid)
                if t is not None and not t.tentative:
                    self._event("appeared", "New on the tray: %s (it was hidden, or just put down)" % self._label(tid), look)
        for tid in diff.found:
            self._event("found", "%s found again (it had only been moved)" % self._label(tid), look)
        for tid in diff.lost:
            if not brain.world.tracks[tid].tentative:
                self._event("lost", "Lost sight of %s" % self._label(tid), look)
        self.checks.after_look(brain, rep)
        self._sync_checks()
        if self.said_look is not None and self.said_look == look - 1:
            self.answer_notes = P.check_answer(brain, self.said, rep, self.pending_checks, self.name_of)
            for n in self.answer_notes:
                if n["level"] == "disagree":
                    self._event("disagree", n["text"], look)
            self.said_look = None
        elif self.pending_checks and diff.late:
            self.answer_notes = P.check_answer(brain, None, rep, self.pending_checks, self.name_of)
        nxt = P.next_step(brain, rep, self.name_of)
        self.history.append({"look": look, "said": self._label(self.said) if self.said in brain.world.tracks else "-",
                             "removed": [self._label(t) for t in diff.removed], "next": nxt["text"]})
        self.said = None

        if self.phase == "start":
            self.start_looks_done += 1
            on = self.on_tray()
            self.start_stable = self.start_stable + 1 if on == self.start_prev else 1
            self.start_prev = on
            unsure = any(t.tentative or t.status != "present" for t in brain.world.live())
            stable = self.start_stable >= self.start_looks
            if (stable and (not unsure or self.start_looks_done >= self.start_looks + START_EXTRA)) or \
                    self.start_looks_done >= START_MAX:
                self.start = C.start_count(self.kit, on)
                text = "Start count: " + self.start["text"] + (". " + self.start["detail"] if self.start["detail"] else "")
                self._event("start_count", text, look, data=self.start)
                self.store.set_run(self.run_id, start_count_json=_json(self.start))
                self.phase = "running"
        elif self.phase == "running" and rep.action.kind == "done":
            self.phase = "end"
            self.ended_at = time.time()
            self._event("tray_empty", "The tray is empty. End count ready: please check and confirm.", look)
            self.store.set_run(self.run_id, ended_at=_iso(self.ended_at), status="awaiting_confirm")
        elif self.phase == "end" and any(not t.tentative and t.status == "present" for t in brain.world.live()):
            self._back_to_running("A tool is on the tray again: counting goes on")

    def _back_to_running(self, text):
        self.brain.empty_looks = 0
        self.phase = "running"
        self.ended_at = None
        self.store.set_run(self.run_id, status="counting")
        self._event("recount", text)

    def _sync_checks(self):
        now_open = {c["id"]: c for c in self.open_checks()}
        for cid, c in now_open.items():
            if cid not in self.open_ids:
                first = cid not in self.asked
                self.asked.add(cid)
                self._event("check", "Please check: " + c["question"], data={"check": cid, "kind": c["kind"]},
                            show=first)
        for cid in self.open_ids - set(now_open):
            self._event("check_settled", "Check settled", data={"check": cid}, show=False)
        self.open_ids = set(now_open)

    def _event(self, kind, text, look=None, data=None, show=True):
        at = time.time()
        if show:
            self.events.append({"at": at, "kind": kind, "text": text, "look": look})
        if self.run_id is not None:
            self.store.event(self.run_id, kind, text, look=look, data=data, at=_iso(at))

    def end_count(self):
        return C.end_count(self.kit, self.start, self.moved(), self.how(), self.open_checks(), self.on_tray())

    # ------------------------------------------------------------- answers and confirm
    def look_now(self):
        """Engineer page "Look now". Real robot: the same as the Look button (countdown first)."""
        if self.manual:
            return self.press("look")
        with self.lock:
            self.want_look = True
            return True, ""

    def answer(self, check_id, ans):
        with self.lock:
            c = next((c for c in self.open_checks() if c["id"] == check_id), None)
            if c is None:
                return False, "Already answered."
            if ans not in c["answers"]:
                return False, "Unknown answer."
            typ, note = self.checks.answer(self.brain, c, ans)
            if typ is not None:
                self.ledger.append({"track": c["track_id"], "type": typ, "how": "staff", "look": self.brain.look})
            who = "%s (#%d)" % (c["name"], c["track_id"]) if c["track_id"] else c["name"]
            self._event("staff_answer", "Staff: %s %s" % (who, note), data={"check": check_id, "answer": ans})
            self.open_ids.discard(check_id)
            self._sync_checks()
            return True, ""

    def confirm(self, who, force=False, note=""):
        """Saves the end count, then back to waiting for the next tray."""
        with self.lock:
            if self.phase != "end":
                return False, "Nothing to confirm yet."
            who = (who or "").strip()[:60]
            if not who:
                return False, "Initials, please."
            end = self.end_count()
            if not end["ok"] and not force:
                return False, "problems"
            at = self.store.save_final(self.run_id, end["rows"], who, end["ok"], (note or "")[:500])
            self._event("confirmed", "Count confirmed by %s%s" % (who, "" if end["ok"] else ", with problems noted"),
                        data={"rows": end["rows"], "problems": end["problems"]})
            self.saved = {"by": who, "ok": end["ok"], "at": at, "mono": time.monotonic(), "run_id": self.run_id}
            self._to_waiting()
            return True, ""

    def _to_waiting(self):
        self._reset_run_state()
        self.phase, self.run_id, self.probe = "waiting", None, None
        self.source.new_tray()        # the simulator brings the next tray; a real robot: nothing happens

    def recount(self):
        """Engineer page: look at an 'empty' tray again before confirming."""
        with self.lock:
            if self.phase != "end":
                return False, "Count again is only possible at the end of a run."
            self._back_to_running("Count again: looking at the tray again")
            if self.manual:
                return True, "Press Look for the next look."
            self.want_look = True
            return True, ""

    def abandon(self):
        with self.lock:
            if self.run_id is not None:
                self._event("abandoned", "Run abandoned from the engineer page (no count saved)")
                self.store.set_run(self.run_id, status="abandoned", ended_at=_iso(time.time()))
            self._to_waiting()
            return True, ""

    def set_kit(self, items):
        kit, err = C.clean_kit(items)
        if err:
            return False, err
        with self.lock:
            if self.phase != "waiting":
                return False, "The kit list can only be changed between runs."
            if self.names_path:                  # names live in tools.json, the one mapping for both programs
                from brain.tools import ToolLibrary
                lib = ToolLibrary(self.names_path)
                for it in kit:
                    lib.get(it["type"]).name = it["name"]
                lib.save()
                self.names = self._read_names()
            self.store.save_kit(kit)
            self.kit = kit
            self.probe = None
            return True, ""

    # ------------------------------------------------------------- hidden "t" on the engineer page
    def shapes(self):
        if not self.names_path:
            return None
        from brain.tools import ToolLibrary
        return {str(t): s.to_dict() for t, s in sorted(ToolLibrary(self.names_path).specs.items())}

    def set_shape(self, typ, d):
        """Change a tool's sizes in tools.json (only between runs). Never needed: the sizes are estimated."""
        with self.lock:
            if not self.names_path:
                return False, "Not in this mode."
            if self.phase != "waiting":
                return False, "Only between runs."
            from brain.tools import ToolLibrary
            try:
                typ = int(typ)
                lib = ToolLibrary(self.names_path)
                spec = lib.get(typ).to_dict()
                kind = str(d.get("kind", spec["kind"]))
                if kind not in ("straight", "ring_handle", "round"):
                    return False, "kind: straight, ring_handle or round."
                spec["kind"] = kind
                for k in ("length", "width", "diameter", "ring_d"):
                    if d.get(k) not in (None, ""):
                        v = float(d[k])
                        if not 2.0 <= v <= 500.0:
                            return False, "%s must be 2..500 mm." % k
                        spec[k] = v
            except (TypeError, ValueError):
                return False, "Numbers, please."
            spec["calibrated"], spec["estimated"] = True, False
            from brain.tools import ToolSpec
            lib.specs[typ] = ToolSpec(typ, spec)
            lib.save()
            self.probe = None
            return True, ""

    # ------------------------------------------------------------- calibration (engineer page)
    def calib_point(self, track_id, u, v, image):
        with self.lock:
            if self.calib is None:
                return False, "No camera picture in this mode."
            if self._picture(self.source.state())["state"] != "live":
                return False, "The arm must be at the camera pose (press Look first)."
            b = self.brain or self.probe
            t = b.world.tracks.get(track_id) if b is not None else None
            if t is None or t.status != "present":
                return False, "Pick a tool seen in the last look."
            n = self.calib.add(t.x, t.y, u, v, image)
            return True, "%d point%s" % (n, "" if n == 1 else "s")

    def calib_save(self):
        with self.lock:
            if self.calib is None or len(self.calib.pending) < 3:
                return False, "At least 3 points."
            try:
                err = self.calib.save(self.source.state().get("detail", ""))
            except ValueError as e:
                return False, str(e)
            return True, "saved, worst point off by %.1f px" % err

    def calib_clear(self):
        with self.lock:
            if self.calib is not None:
                self.calib.clear()
            return True, ""

    def set_tray(self, tray):
        with self.lock:
            try:
                t = {k: float(tray[k]) for k in ("cx", "cy", "w", "h")}
                t["rotate"] = int(tray.get("rotate", 0)) % 360
            except (KeyError, TypeError, ValueError):
                return False, "Tray outline needs numbers for cx, cy, w, h."
            if t["w"] <= 10 or t["h"] <= 10 or t["rotate"] % 90:
                return False, "Width and height must be over 10 mm; rotation 0, 90, 180 or 270."
            self.tray = t
            self.store.set_setting("tray", t)
            return True, ""

    # ------------------------------------------------------------- snapshots
    def freshness(self):
        """(age in seconds or None, stale, clock time of the last camera data or None)."""
        with self.lock:
            if self.last_data is None:
                return None, True, None
            wall, mono = self.last_data
            age = time.monotonic() - mono
            # real robot: no look happens without a press, so old data is normal between presses (the age is
            # shown); the screen is "stale" only when the robot is not ready to look
            stale = (not self.source.state().get("ready")) if self.manual else age > self.stale_after
            return round(age, 1), stale, datetime.datetime.fromtimestamp(wall).strftime("%H:%M:%S")

    def snapshot(self):
        """Everything the live OR screen shows: numbers, names and states, no sentences."""
        with self.lock:
            st = self.source.state()
            status = robot_status(st)
            age, stale, updated = self.freshness()
            brain, rep, phase = self.brain, self.rep, self.phase
            checks = self.open_checks()
            on, moved = self.on_tray(), self.moved()
            next_name, next_type = None, None
            if phase == "running" and rep is not None and rep.action.kind in words.PICK_KINDS \
                    and rep.action.track_id is not None and rep.action.track_id in brain.world.tracks:
                next_type = brain.world.tracks[rep.action.track_id].type
                next_name = self.name_of(next_type)
            count = None
            if phase == "start":
                count = {"on_tray": sum(on.values()), "out": 0, "kit": C.kit_total(self.kit), "state": "counting"}
            elif phase in ("running", "end"):
                live = C.live_count(self.kit, on, moved, len(checks))
                state = "missing" if not live["adds_up"] else ("check" if checks else "ok")
                count = {"on_tray": live["on_tray"], "out": live["moved_out"], "kit": live["in_kit"], "state": state}
            started = phase in ("running", "end")
            rows = C.kit_rows(self.kit, on, moved, next_type, {c["type"] for c in checks}, started) \
                if phase != "waiting" else [dict(name=it["name"], count=it["count"], status="Not counted yet")
                                            for it in self.kit]
            end = None
            if phase == "end":
                e = self.end_count()
                how = self.how()
                end = {"counted": e["counted"], "total": e["total"], "ok": e["ok"], "problems": len(e["problems"]),
                       "rows": [{"name": r["name"], "in_kit": r["in_kit"], "counted": r["counted"],
                                 "how": _how(how.get(r["type"], {})), "ok": r["ok"]} for r in e["rows"]]}
            saved = None
            if self.saved and time.monotonic() - self.saved["mono"] < SAVED_SHOW:
                saved = {"by": self.saved["by"], "ok": self.saved["ok"],
                         "ago": round(time.monotonic() - self.saved["mono"], 1)}
            out = {
                "phase": phase,
                "robot": {"status": status, "word": ROBOT[status]},
                "looking": self.busy,
                "age": age, "stale": stale, "updated": updated,
                "image": self.camera.page_url() if self.camera else None,   # null = black panel
                "count": count,
                "next": next_name,
                "kit": [{"name": r["name"], "count": r["count"], "status": KIT_STATUS.get(r["status"], "check")}
                        for r in rows],
                "checks": [{"id": c["id"], "name": c["name"], "question": SHORT_Q.get(c["kind"], "Still on the tray?"),
                            "answers": [{"id": a, "label": ANSWER_LABEL.get(a, a)} for a in c["answers"]]}
                           for c in checks],
                "end": end,
                "saved": saved,
            }
            out.update(self._live_view(st))
            return out

    # ------------------------------------------------------------- live screen: map, why, buttons
    def _picture(self, st):
        """The ONE status chip: ready | taking | moving | pose | nopic | never | stopped | safety | norobot."""
        status = robot_status(st) if self.source.kind == "robot" else "live"
        has = self.camera is not None and self.camera.page_url() is not None
        taken = self.camera.taken if self.camera is not None else None
        if status == "safety":
            s, w = "safety", "Safety stop"
        elif status == "offline":
            s, w = "norobot", "No robot"
        elif status == "stopped":
            s, w = "stopped", "Robot stopped"
        elif self.busy and self.arm_where and self.arm_where != "Arm -> camera pose":
            s, w = "moving", self.arm_where
        elif self.busy:
            s, w = "taking", "Taking a picture"
        elif self.arm is not None:
            s, w = "pose", "Not at camera pose"
        elif self.camera is not None and not has:
            s, w = "never", "No picture"
        elif self.camera is not None and not self.pic_fresh:
            s, w = "nopic", "No picture"        # the last real picture stays on screen, dimmed, with its time
        else:
            s, w = "ready", "Ready"
        return {"state": s, "word": w, "taken": taken, "has": has}

    def _named(self, text):
        """'lies on #2 96%' -> 'lies on scissors 96%': few words, names only, on the live screen."""
        w = self.brain.world
        return re.sub(r"#(\d+)", lambda m: self.name_of(w.tracks[int(m.group(1))].type)
                      if int(m.group(1)) in w.tracks else m.group(0), text or "")

    def _live_view(self, st):
        """Everything the live screen needs about the next tool: map, why panel, buttons, countdown."""
        brain, rep = self.brain, self.rep
        pic = self._picture(st)
        press = None
        if self.press_state is not None:
            left = max(0.0, self.press_state["due"] - time.monotonic())
            press = {"kind": self.press_state["kind"], "left": round(left, 1),
                     "n": int(math.ceil(left)) if left > 0 else 0, "where": self.press_state.get("where")}
        arm = None
        if self.arm is not None:
            arm = {"step": self.arm["step"], "name": self.arm.get("name"), "why": self.arm.get("why", "")}
        out = {"manual": self.manual, "press": press, "arm_moving": self.busy and self.source.kind == "robot",
               "mode": self.mode, "arm": arm, "where": self.arm_where,
               "arm_ready": getattr(self.source, "version", None) in ARM_VERSIONS,
               "notice": self.message if self.manual else "",
               "picture": pic, "map": None, "why": None, "choices": [], "default": None, "overlay": None,
               "can_press": bool(st.get("ready")) and not self.busy and not self.pressing and press is None}
        if brain is None or rep is None or self.phase == "waiting":
            return out
        rank = P.ranking(brain, rep, self.name_of)
        nxt = P.next_step(brain, rep, self.name_of)
        order = P.planned_order(rep)
        next_id = nxt["id"] if nxt["kind"] == "remove" else None
        tools = []
        for t in sorted(brain.world.tracks.values(), key=lambda t: t.id):
            if t.tentative or (t.status == "gone" and t.removed_step is None):
                continue
            v = self._tool_view(t, "free")
            v["state"] = P.tool_state(brain, rep, t.id, next_id)
            v["order"] = order.get(t.id)
            spec = brain.lib.get(t.type)          # the brain's own outline: what the map draws
            v["caps"] = [[round(c[0], 1), round(c[1], 1), round(c[2], 1), round(c[3], 1), round(c[4], 1)]
                         for c in world_shape(spec, t.x, t.y, t.yaw).caps] if spec.calibrated else []
            tools.append(v)
        H = self.calib.H if self.calib is not None and self.calib.valid else None
        out["map"] = {"tray": self.tray, "tray_saved": bool(self.store.setting("tray", None)), "tools": tools,
                      "next": next_id, "look": brain.look, "H": H}
        text, unsure = P.plain_reason(brain, rep, self.name_of, self.answer_notes)
        out["why"] = {"next": {"kind": nxt["kind"], "id": next_id, "name": nxt.get("name")},
                      "reason": text, "unsure": unsure}
        out["choices"] = [{"id": t.id, "name": self.name_of(t.type)} for t in brain.world.live() if not t.tentative]
        out["default"] = next_id
        if self.calib is not None and self.calib.valid and pic["has"] and pic["state"] in ("ready", "taking"):
            out["overlay"] = {"H": self.calib.H, "image": self.calib.image}
        return out

    def _tool_view(self, t, style):
        spec = self.brain.lib.get(t.type)
        kind = spec.kind if spec.calibrated else "unknown"
        return {"id": t.id, "type": t.type, "name": self.name_of(t.type),
                "x": round(t.x, 1), "y": round(t.y, 1),
                "angle": round((t.yaw + spec.axis_deg) % 360.0, 1) if spec.calibrated else None,
                "kind": kind, "length": spec.length, "width": spec.width, "diameter": spec.diameter,
                "ring": spec.ring_gap + spec.ring_d if spec.kind == "ring_handle" else 0.0,
                "style": style, "style_word": words.STYLE_WORDS[style]}

    def engineer(self):
        """The numbers: raw detections, tracks, beliefs, the plan with percentages, the robot log."""
        runs = self.store.runs(10)               # read before taking the engine lock: the disk may be slow
        with self.lock:
            st = self.source.state()
            brain, rep = self.brain or self.probe, self.rep
            age, stale, updated = self.freshness()
            checks = self.open_checks()
            out = {"phase": self.phase, "source": self.source.kind, "robot": st, "look_every": self.look_every,
                   "message": self.message, "busy": self.busy, "age": age, "stale": stale, "updated": updated,
                   "tray": self.tray, "run_id": self.run_id,
                   "image": self.camera.page_url() if self.camera else None, "tools": [],
                   "marks": [{"id": c["id"], "x": c["x"], "y": c["y"], "name": c["name"]} for c in checks
                             if c["kind"] == "glimpse"],
                   "checks": [{"id": c["id"], "kind": c["kind"], "question": c["question"]} for c in checks],
                   "next": words.next_tool(brain, rep, self.name_of, "running" if self.phase == "end" else self.phase)
                   if brain is not None and self.phase != "waiting" else None,
                   "log": self.source.log.tail(200), "log_file": self.source.log.path,
                   "events": [{"time": datetime.datetime.fromtimestamp(e["at"]).strftime("%H:%M:%S"),
                               "kind": e["kind"], "text": e["text"], "look": e["look"]} for e in self.events][::-1],
                   "runs": runs, "kit": self.kit, "manual": self.manual,
                   "picture": self._picture(st),
                   "calib": self.calib.view() if self.calib is not None else None,
                   "shapes": self.shapes(),
                   "map": self._live_view(st).get("map"),
                   "calib_tracks": [{"id": t.id, "name": self.name_of(t.type), "x": round(t.x, 1), "y": round(t.y, 1)}
                                    for t in (self.brain or self.probe).world.live() if not t.tentative]
                   if (self.brain or self.probe) is not None else []}
            if brain is None:
                return out
            w = brain.world
            check_tracks = {c["track_id"] for c in checks if c["track_id"] is not None}
            out["tools"] = [self._tool_view(t, words.tool_style(brain, rep, t.id, check_tracks))
                            for t in w.live() if not t.tentative] if self.brain is not None else []
            out["look"] = brain.look
            out["shots"] = [[{"type": d.type, "x": round(d.x, 1), "y": round(d.y, 1), "z": round(d.z, 2),
                              "yaw": round(d.yaw, 1), "reach": d.reach} for d in shot] for shot in self.last_shots]
            out["tracks"] = [{"id": t.id, "type": t.type, "name": self.name_of(t.type), "status": t.status,
                              "x": round(t.x, 1), "y": round(t.y, 1), "z": round(t.z, 2), "yaw": round(t.yaw, 1),
                              "seen": "%d/%d" % (t.hits, max(t.shots, 1)), "misses": t.misses,
                              "tentative": t.tentative, "maybe_taken": t.maybe_taken, "reach": t.reach,
                              "taught": brain.lib.get(t.type).calibrated}
                             for t in sorted(w.tracks.values(), key=lambda t: t.id)]
            out["removed_brain"] = {str(k): v for k, v in brain.removed.items() if v}
            out["ledger"] = self.ledger
            out["unaccounted"] = list(brain.unaccounted)
            out["glimpsed"] = [{"type": g[0], "x": round(g[1], 1), "y": round(g[2], 1)} for g in brain.glimpsed]
            if rep is not None and rep.rel is not None:
                rel, plan = rep.rel, rep.plan
                pairs = []
                for i in range(rel.n):
                    for j in range(i + 1, rel.n):
                        if rel.overlap[i][j]:
                            pairs.append({"a": rel.ids[i], "b": rel.ids[j], "a_on_b": round(rel.pab[i][j], 3),
                                          "b_on_a": round(rel.pab[j][i], 3), "interlocked": round(rel.plock[i][j], 3),
                                          "cues": {k: round(v, 2) for k, v in rel.cues.get((i, j), {}).items()}})
                out["pairs"] = pairs
                if plan is not None:
                    out["plan"] = {"status": plan.status, "minimum": plan.minimum,
                                   "expected": round(plan.expected, 2) if plan.expected is not None else None,
                                   "steps": [{"kind": s.kind, "id": rel.ids[s.i],
                                              "name": self.name_of(w.tracks[rel.ids[s.i]].type),
                                              "p": round(s.p, 3), "why": brain._names(s.why, rel)} for s in plan.steps]}
                out["action"] = {"kind": rep.action.kind, "id": rep.action.track_id, "p": round(rep.action.p, 3),
                                 "why": rep.action.why}
                out["report"] = rep.text()
            out["summary"] = brain.summary()
            if rep is not None and rep.rel is not None:
                out["priority"] = {"items": P.items(brain, self.last_shots, self.name_of),
                                   "fused": P.fused(brain, self.last_shots, self.name_of),
                                   "world": P.world(brain, rep, self.name_of),
                                   "ranking": P.ranking(brain, rep, self.name_of),
                                   "next": P.next_step(brain, rep, self.name_of),
                                   "plain": P.plain_reason(brain, rep, self.name_of, self.answer_notes),
                                   "notes": self.answer_notes, "history": self.history[-30:],
                                   "count_line": P.count_line(brain, rep, self.name_of),
                                   "count_consistent": self.count_consistent()}
            return out


def _how(h):
    r, s = h.get("robot", 0), h.get("staff", 0)
    return "both" if r and s else ("robot" if r else ("staff" if s else "none"))


def _iso(ts):
    return datetime.datetime.fromtimestamp(ts).isoformat(timespec="seconds")


def _json(v):
    import json
    return json.dumps(v)
