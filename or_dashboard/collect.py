"""/collect: "Collect data" - many varied training pictures, fast, no file handling (standard library only).

Start: 3 s "Hands out" countdown, then ONE LOCATE (the arm may go to its camera pose, like the main screen).
Every look after that is a WATCH (the robot refuses it if the arm is not at the camera pose: nothing moves).
Per scene: a card says what to arrange -> READY (or Space) -> 3 s "Hands out" -> 3 WATCH looks -> beep -> saved
-> the next card. 9 tools (collect_plan.py): STEP 0 first (collect_profile.py: an empty tray, then every tool alone, measured:
outline, footprint in the crop, contrast; saved in dataset/tool_profiles.json), then balanced cards: a category + a random
subset of tools, always the one that fills the biggest gap (coverage counted over ALL days), laid out so it FITS in the crop.
Same robot link, robot_guard and status checks as the main screen; the main screen and /collect never look at the
same time (each refuses Start while the other one is running).

Saved in tray_brain/vision/dataset/raw/<YYYYMMDD>/scene_<nnn>_<category>/ (a NEW folder for every day):
    shot_1.jpg .. shot_3.jpg   + shot_k.json (Eyes items if any, time, card, truth, "picture": "clean", "clean_check")
    scene.json                 the card, the truth (which tools, which is on top), the shots
The shot .json has the capture.py format ("scene", "truth"), so vision/sam_test.py reads the truth directly.

FRAME + CROP: the Eyes picture shows only the yellow search frame (4 corner dots) and the corner numbers 1-4: accepted.
The frame is detected ONCE, from the first picture of the session, and saved in dataset/raw/<day>/frame.json and
SESSION_NOTES.md (corners + crop rectangle). Every shot is saved TWICE: shot_k.jpg = the original and shot_k_crop.jpg =
the rectangle just inside the frame = the TRAINING picture (a live YOLO must cut the same rectangle). Every later
picture must show the frame at the same place, else collecting stops ("frame moved").

CLEAN GUARD (or_dashboard/clean_guard.py): the strict check (white outlines, #n labels, red / green axes, any yellow) runs
ONLY inside the crop, on the first picture and on every shot. ANY sign = the scene is NOT saved, a red "Picture not
clean" shows with the picture, collecting stops. Eyes finds nothing (ERR WATCH no_object is a valid look): the "same
scene as before" warning compares the crops (tile difference), the Eyes list only when both scenes have one.
robot/versions/v5 (SNAP): the SNAP picture is the shot, the drawn WATCH picture is not saved.
"""
import csv
import datetime
import json
import math
import os
import random
import shutil
import threading
import time

from . import REPO, clean_guard, collect_plan as P, collect_profile as PR
from .sources import SNAP_VERSIONS, LookFailed, NotAtPose, NotReady

VISION = os.path.join(REPO, "tray_brain", "vision")

RAW = os.path.join(REPO, "tray_brain", "vision", "dataset", "raw")
COUNTDOWN = 3.0
SHOTS = 3
PIC_TRIES = 3              # fetches of the camera picture after a look before it counts as "no picture"
PIC_PAUSE = 1.0            # s between those fetches (a stalled Eyes image server is not hammered)
SAME_MM = 5.0              # every Eyes item within this of the last scene's: "looks like the last scene"
MOVED_TILES = 1            # a tile = 24 px: more tiles changed between shot 1 and shot 3 = something moved (a rolling ball)
TYPES = P.TYPES            # tools.json / the Eyes task numbering: stick 1, scissors 2, round box 3, then 4..9
CATEGORIES = P.CATEGORIES
SCENE_WORD = P.SCENE_WORD
DEFAULT_CROP = (55, 36, 798, 439)      # only until the first picture has shown the real frame
SHORT = {"stick": "STICK", "scissors": "SCISSORS", "round box": "BOX", "scissors_large": "FORCEPS",
         "scissors_small": "MINI-SCISSORS", "tweezers": "TWEEZERS", "gauze_ball": "BALL", "dressing_pack": "DRESSING",
         "sterile_wrap_blue": "WRAP"}
NOTES = {"gauze_ball": "The gauze ball can roll: wedge it, or wait until it stops, before READY.",
         "dressing_pack": "Wrapped dressing: lay it with the face shown (A or B) UP.",
         "sterile_wrap_blue": "The blue wrap may cover ONE tool only, never more."}


def _title(spec):
    t = spec.tools
    sh = [SHORT[x] for x in t]
    rel = spec.relations
    c = spec.category
    if c == "empty":
        return "EMPTY TRAY"
    if c == "alone":
        return "%s ALONE" % sh[0]
    if c == "apart":
        return "ALL APART"
    if c == "touching":
        return "TOUCHING PAIRS" if len([r for r in rel if r["kind"] == "touching"]) > 1 else "TOUCHING PAIR"
    if c == "on_top":
        r = rel[0]
        return "%s ON %s" % (SHORT[r["a"]], SHORT[r["b"]])
    if c == "stacked":
        return "STACK OF THREE"
    if c == "through":
        return "%s THROUGH RING" % SHORT[rel[0]["a"]]
    return "CLUTTERED TRAY"


def _lines(spec):
    """The plain-words list on the card: what to put where. [{"k", "text"}]"""
    def nm(t):
        return P.label(t) + (" (face %s up)" % spec.faces[t] if t == "dressing_pack" and t in spec.faces else "")
    c, rel, tools = spec.category, spec.relations, spec.tools
    out = []
    if c == "empty":
        return [{"k": "tray", "text": "nothing on the tray"}]
    if c == "alone":
        return [{"k": "alone", "text": nm(tools[0])}]
    lv = spec.layers()
    ons = [r for r in rel if r["kind"] == "on"]
    if ons:
        chain = sorted({t for r in ons for t in (r["a"], r["b"])}, key=lambda x: -lv[x])
        for t in chain:
            word = "%d \u00b7 %s" % (lv[t] + 1, "top" if t == chain[0] else ("bottom" if t == chain[-1] else "middle"))
            if len(chain) == 2:
                word = "on top" if t == chain[0] else "underneath"
            out.append({"k": word, "text": nm(t)})
    for r in rel:
        if r["kind"] == "through":
            out.append({"k": "through the ring", "text": "%s \u2192 %s" % (nm(r["a"]), nm(r["b"]))})
    for r in rel:
        if r["kind"] == "touching":
            out.append({"k": "touching", "text": "%s + %s" % (nm(r["a"]), nm(r["b"]))})
    used = {t for r in rel for t in (r["a"], r["b"])}
    free = [t for t in tools if t not in used]
    if free:
        out.append({"k": "apart", "text": ", ".join(nm(t) for t in free)})
    return out


def _now():
    return datetime.datetime.now()


class Collector:
    def __init__(self, source, camera_of, monitor=None, root=RAW, countdown=COUNTDOWN, shots=SHOTS, gap=0.3,
                 rng=None, guard=clean_guard, pic_pause=PIC_PAUSE, profiles_path=None, plan_sync=False, plan_enabled=True):
        self.source, self.camera_of, self.monitor, self.guard = source, camera_of, monitor, guard
        self.pic_pause, self.pic_error = pic_pause, ""
        self.root, self.countdown, self.n_shots, self.gap = root, countdown, shots, gap
        self.rng = rng or random.Random()
        self.lock = threading.RLock()
        self.stop_ev = threading.Event()
        self.thread = None
        self.profiles = PR.Profiles(profiles_path or os.path.join(os.path.dirname(os.path.abspath(root)), PR.FILE))
        self.targets = dict(P.DEFAULT_TARGETS)             # per tool: seen / top / under / alone, and the empty trays
        self.targets.update({k: int(v) for k, v in (self.profiles.targets.get("tools") or {}).items() if k in self.targets})
        self.cat_min = dict(P.CAT_MIN)                     # minimum scenes per multi-tool category
        self.cat_min.update({k: int(v) for k, v in (self.profiles.targets.get("categories") or {}).items()
                             if k in self.cat_min})
        self.cov = P.Coverage.scan(root)                   # counters from EVERY day's scenes
        self.plan_enabled = plan_enabled                   # tests that do not need the fit study switch it off
        self.plan_sync = plan_sync                         # tests: compute the fit study / estimate right now
        self.fit_info, self.fit_warns, self.est = {}, [], None
        self._plan_key, self._plan_busy = None, False
        self.confirm = None                                # step 0: the measured tool waiting for "Looks right / Retake"
        self.confirm_jpeg = None
        self.moved_note = ""
        self.state = "stopped"        # stopped | countdown | locate | ready | paused | scene_countdown | shooting | same | confirm0
        self.due = None
        self.message = ""
        self.card = None
        self.shot_no = 0
        self.pending = None           # shots of a scene that looks like the last one: keep / discard
        self.same_why = ""            # "picture" (pixel difference) | "eyes" (the Eyes lists agree)
        self.not_clean = None         # the last shot that failed the clean guard: {"shot", "found", "reason", "signs"}
        self.reject_jpeg = None       # that picture (shown on the page, never written to the dataset)
        self.rejected_n = 0
        self.frame = None             # the search frame of this session (from the first picture): corners + image size
        self.zones = []               # round zones around its corner dots (the corner numbers are ignored there)
        self.rect = None              # its crop rectangle [x0, y0, x1, y1]
        self.saved_n = 0              # scenes saved this session (the page beeps when it changes)
        self.save_error = False
        self.session_start = None
        self.last_pic = None          # (scene dir, shot) of the newest saved picture
        self.day = _now().strftime("%Y%m%d")
        self.scenes = []              # this day's scenes on disk: [{"dir", "n", "category", "shots", "clean"}]
        self._scan()

    # ------------------------------------------------------------------ disk
    @property
    def day_dir(self):
        return os.path.join(self.root, self.day)

    def _scan(self):
        self.scenes = []
        if not os.path.isdir(self.day_dir):
            return
        for d in sorted(os.listdir(self.day_dir)):
            p = os.path.join(self.day_dir, d, "scene.json")
            if d.startswith("scene_") and os.path.exists(p):
                try:
                    with open(p, "r", encoding="utf-8") as f:
                        s = json.load(f)
                except (OSError, ValueError):
                    continue
                self.scenes.append({"dir": d, "n": s.get("n", 0), "category": s.get("category"),
                                    "shots": len(s.get("shots", [])),
                                    "clean": sum(1 for x in s.get("shots", []) if x.get("picture") == "clean"),
                                    "eyes": s.get("first_eyes", []), "sig": None,
                                    "rolls": any(P.TOOLS[t]["rolls"] for t in (s.get("card") or {}).get("tools", [])
                                                 if t in P.TOOLS)})

    def counts(self):
        """Scenes per category over ALL days (the old 3-tool scenes count too)."""
        return dict(self.cov.cats)

    # ------------------------------------------------------------------ cards
    def area(self):
        """Where tools may lie: the crop (the training picture) minus a margin, or the work area set in tool_profiles.json."""
        wa = self.profiles.work_area
        if wa:
            return wa
        r = self.rect or DEFAULT_CROP
        m = P.WORK_MARGIN
        return (r[0] + m, r[1] + m, r[2] - m, r[3] - m)

    def _caps(self):
        return {k: v["max"] for k, v in self.fit_info.items()}

    def next_card(self):
        """The next card: step 0 first (every tool alone), then the category furthest below its minimum, with the subset
        that fills the biggest gap and a layout that FITS in the crop. None = every target is reached."""
        n0 = self.profiles.next_step0() if PR.available() else None
        if n0:
            return self._step0_card(n0)
        caps = dict(self._caps())
        for attempt in range(3):                             # a hard category costs time: at most 3 tries, ~0.6 s each
            cat = P.choose_category(self.cov, self.targets, self.cat_min, self.rng, caps)
            if cat is None:
                return None
            spec, sketch = None, None
            dl = time.monotonic() + 0.6
            if cat == "empty":
                spec, sketch = P.Spec("empty", []), []
            elif cat == "alone":
                spec = P.alone_spec(self.cov, self.targets, self.rng)
                if spec:
                    sketch = P.layout(spec, self.area(), self.profiles, self.rng, deadline=dl)
            else:
                cands = P.candidates(cat, self.cov, self.targets, self.rng, 120, max_size=caps.get(cat))
                for sp in cands[:40]:
                    sketch = P.layout(sp, self.area(), self.profiles, self.rng, deadline=dl)
                    if sketch is not None:
                        spec = sp
                        break
            if spec is not None and sketch is not None:
                card = self._card(spec, sketch)
                if not P.check_card(card):
                    return card
            caps[cat] = 0                                   # nothing of this category fits right now: try the next one
        sp = P.make_spec("apart", self.rng, None, 2)         # never leave the person without a card: two tools apart
        sk = P.layout(sp, self.area(), self.profiles, self.rng, tries=80) if sp else None
        return self._card(sp, sk) if sk is not None else None

    def _card(self, spec, sketch):
        spec.background = P.pick_background(spec.tools, self.cov, self.profiles.levels())
        rel = spec.relations
        ontop = [r for r in rel if r["kind"] in ("on", "through")]
        one = ontop[0] if len(ontop) == 1 else None
        notes = [NOTES[t] for t in spec.tools if t in NOTES]
        if spec.background == "dark":
            notes.insert(0, "Put the DARK MATTE SHEET on the tray first (white / shiny tools show up better on it).")
        card = {"category": spec.category, "label": P.CAT_LABEL[spec.category], "title": _title(spec), "hint": "",
                "tools": list(spec.tools), "relations": rel, "layers": spec.layers(), "faces": dict(spec.faces),
                "background": spec.background, "lines": _lines(spec), "notes": notes,
                # the old single-pair fields (the labelling chain of the 3-tool dataset reads these)
                "top": one["a"] if one else None, "under": one["b"] if one else None,
                "relation": P.RELATION_WORD[spec.category], "sketch": sketch}
        return card

    def _step0_card(self, n0):
        tool, face, bg = n0
        total, done = self.profiles.step0_total(), self.profiles.step0_done_n()
        dark = bg == "dark"
        if tool == "ref":
            title = "EMPTY DARK SHEET" if dark else "EMPTY TRAY"
            lines = [{"k": "tray", "text": "nothing on the " + ("dark matte sheet" if dark else "tray")}]
            tools, sketch = [], []
        else:
            title = "STEP 0: %s%s" % (SHORT[tool], " ON DARK" if dark else "")
            nm = P.label(tool) + (" (face %s up)" % face if face else "")
            lines = [{"k": "alone", "text": nm + ", flat, in the middle"}]
            a = self.area()
            tools = [tool]
            sketch = [{"tool": tool, "u": round((a[0] + a[2]) / 2.0, 1), "v": round((a[1] + a[3]) / 2.0, 1),
                       "angle": 0.0, "layer": 0}]
            if face:
                sketch[0]["face"] = face
        notes = ["Nothing else on the tray."] + ([NOTES[tool]] if tool in NOTES else [])
        if dark:
            notes.insert(0, "Dark matte sheet on the tray (cover the whole yellow frame).")
        return {"category": "step0", "label": "Step 0 \u00b7 %d of %d" % (done + 1, total), "title": title, "hint": "",
                "tools": tools, "relations": [], "layers": {t: 0 for t in tools}, "faces": {tool: face} if face else {},
                "background": "dark" if dark else "light", "lines": lines, "notes": notes, "top": None, "under": None,
                "relation": "alone", "sketch": sketch,
                "step0": {"tool": None if tool == "ref" else tool, "face": face, "bg": bg, "ref": tool == "ref",
                          "n": done + 1, "of": total}}

    # ------------------------------------------------------------------ actions (the page)
    def busy_elsewhere(self):
        m = self.monitor
        return m is not None and (m.phase != "stopped" or m.press is not None)

    @property
    def active(self):
        return self.state != "stopped"

    def start(self):
        with self.lock:
            if self.active:
                return False, "Already collecting."
            if self.busy_elsewhere():
                return False, "The main screen is watching: press STOP there first."
            if not self.source.state().get("ready"):
                return False, "Robot not ready."
            ok, why = self.guard.available()
            if not ok:
                return False, why                     # no clean check = no collecting (never save unchecked pictures)
            self.day = _now().strftime("%Y%m%d")
            self._scan()
            self.cov = P.Coverage.scan(self.root)
            self.card = None                              # the first look shows the frame; the first card follows it
            self.pending, self.message, self.session_start = None, "", time.time()
            self.confirm, self.confirm_jpeg = None, None
            self.not_clean, self.reject_jpeg, self.save_error = None, None, False
            self.frame, self.rect = None, None        # found again from the first picture of this session
            self.state, self.due = "countdown", time.monotonic() + self.countdown
            self.source.log.add("==== collect started %s ====" % _now().strftime("%Y-%m-%d %H:%M:%S"))
            return True, ""

    def stop(self, why=""):
        with self.lock:
            if not self.active:
                return False, "Not collecting."
            self.state, self.due, self.pending = "stopped", None, None
            self.message = why
            self.source.log.add("==== collect stopped %s ====" % (why or "STOP"))
            return True, ""

    def ready(self):
        with self.lock:
            if self.state != "ready":
                return False, {"paused": "Paused: press Resume.", "stopped": "Press Start first."}.get(
                    self.state, "Busy - wait for the current scene.")
            if self.card is None:
                return False, "All targets reached. Raise a target or press STOP."
            bad = P.check_card(self.card)
            if bad:                                       # never shoot a card that breaks a rule
                self.message = "Card refused (%s): another card was made." % bad
                self.card = self.next_card()
                return False, self.message
            self.state, self.due, self.message = "scene_countdown", time.monotonic() + self.countdown, ""
            return True, ""

    def skip(self):
        with self.lock:
            if self.state not in ("ready", "paused"):
                return False, "Not now."
            if self.card and self.card["category"] == "step0":
                return False, "Step 0 cannot be skipped: the sketch and the fit rules need every tool measured."
            old = self.card
            for _ in range(10):                      # another card (another category if it can)
                self.card = self.next_card()
                if self.card is None or old is None or self.card["title"] != old["title"]:
                    break
            return True, ""

    def pause(self):
        with self.lock:
            if self.state == "ready":
                self.state = "paused"
                return True, ""
            if self.state == "paused":
                self.state = "ready"
                return True, ""
            return False, "Pause only between scenes."

    def undo(self):
        with self.lock:
            if self.state in ("scene_countdown", "shooting"):
                return False, "Wait for the current scene."
            if not self.scenes:
                return False, "Nothing to undo today."
            if self.state == "confirm0":
                return False, "Answer the step-0 question first (Looks right / Retake)."
            last = self.scenes[-1]
            path = os.path.join(self.day_dir, last["dir"])
            if os.path.isdir(path) and os.path.dirname(os.path.abspath(path)) == os.path.abspath(self.day_dir):
                shutil.rmtree(path, ignore_errors=True)
            self.scenes.pop()
            if last["category"] == "step0":
                self.profiles.forget_scene(self.day, last["dir"])
            self.cov = P.Coverage.scan(self.root)
            self._refresh_plan()
            try:
                self._index_write([r for r in self._index_rows() if len(r) > 2 and r[2] != last["dir"]])
            except OSError:
                pass
            self.last_pic = None
            self.message = "Scene %d deleted." % last["n"]
            if self.state == "ready":
                self.card = self.next_card()
            return True, ""

    def keep_same(self, keep):
        """The last scene looked the same: keep these shots anyway, or throw them away. Step 0: "Looks right" / "Retake"."""
        with self.lock:
            if self.state not in ("same", "confirm0") or self.pending is None:
                return False, "Nothing to decide."
            p, self.pending = self.pending, None
            was0 = self.state == "confirm0"
            self.state = "ready"
            self.confirm, self.confirm_jpeg = None, None
            if keep:
                if self._save(p) and was0:
                    self._commit_step0(p)
                if self.state == "ready":
                    self.card = self.next_card()
            else:
                self.message = ("Not saved: put the tool in the middle again and press READY." if was0
                                else "Not saved: rearrange and press READY.")
            return True, ""

    def set_target(self, cat, n):
        """cat = seen | top | under | alone | empty (per tool) or a multi-tool category key (minimum scenes)."""
        with self.lock:
            if cat not in self.targets and cat not in self.cat_min:
                return False, "No such target."
            try:
                n = int(n)
            except (TypeError, ValueError):
                return False, "A number, please."
            n = max(0, min(500, n))
            (self.targets if cat in self.targets else self.cat_min)[cat] = n
            try:
                self.profiles.set_targets(self.targets, self.cat_min)
            except OSError:
                pass
            self._refresh_plan()
            if self.state in ("ready", "paused") and (self.card is None or self.card["category"] != "step0"):
                self.card = self.next_card()
            return True, ""

    # ------------------------------------------------------------------ the plan: fit study + estimate (background)
    def _refresh_plan(self):
        """Fit study (which categories fit in the crop with the measured footprints) and the estimate of what is left.
        Slow-ish: runs in a thread (tests: plan_sync=True runs it now)."""
        if not self.plan_enabled or (self._plan_busy and not self.plan_sync):
            return
        key = (self.area(), json.dumps(self.profiles.data.get("tools", {}), sort_keys=True)[:4000].__hash__())
        area, redo_fit = self.area(), key != self._plan_key

        def job():
            try:
                while not self.plan_sync and self.state in ("scene_countdown", "shooting", "locate"):
                    time.sleep(0.2)                       # never compete with a look: the camera picture lasts ~1 s
                info, warns = (P.fit_study(area, self.profiles, random.Random(5)) if redo_fit
                               else (self.fit_info, self.fit_warns))
                est = P.estimate(self.cov.copy(), dict(self.targets), dict(self.cat_min),
                                 {k: v["max"] for k, v in info.items()}, random.Random(3), self._rates())
                self.fit_info, self.fit_warns, self.est, self._plan_key = info, warns, est, key
            finally:
                self._plan_busy = False
        self._plan_busy = True
        if self.plan_sync:
            job()
        else:
            self._plan_thread = threading.Thread(target=job, daemon=True, name="collect-plan")
            self._plan_thread.start()

    def wait_plan(self, timeout=60.0):
        """Tests / scripts: wait until the background fit study + estimate has finished."""
        t = getattr(self, "_plan_thread", None)
        if t is not None:
            t.join(timeout)

    def _rates(self):
        """Seconds per scene: the defaults, scaled by the real pace of today's scenes once there are enough."""
        base = {"alone": 40, "multi": 70}
        times = []
        for r in self._index_rows():
            try:
                times.append(datetime.datetime.fromisoformat(r[0]).timestamp())
            except (ValueError, IndexError):
                pass
        gaps = [b - a for a, b in zip(times, times[1:]) if 5 <= b - a <= 300]
        if len(gaps) >= 8:
            f = max(0.6, min(2.5, sorted(gaps)[len(gaps) // 2] / 55.0))
            base = {k: v * f for k, v in base.items()}
        return base

    # ------------------------------------------------------------------ the loop
    def run_forever(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name="collect")
        self.thread.start()

    def shutdown(self):
        self.stop_ev.set()
        if self.thread:
            self.thread.join(5)

    def _loop(self):
        while not self.stop_ev.is_set():
            self.step()
            time.sleep(0.05)

    def step(self):
        with self.lock:
            st, due = self.state, self.due
        if st == "countdown" and time.monotonic() >= due:
            return self._first_look()
        if st == "scene_countdown" and time.monotonic() >= due:
            return self._scene()
        return False

    def _look(self, watch):
        """One look (LOCATE or WATCH, through the source and its robot_guard) + its camera picture."""
        dets = self.source.shots(1, 0, watch=watch)[0]
        return dets, self._picture("LOCATE" if not watch else "WATCH")

    def _picture(self, what):
        """The camera picture right after a look: up to PIC_TRIES fetches, PIC_PAUSE apart. Each miss is written to the log
        file WITH the reason (timed out / refused / placeholder ...). None if none came (the reason is in pic_error)."""
        cam = self.camera_of()
        self.pic_error = ""
        if cam is None:
            self.pic_error = "no camera configured"
            return None
        for t in range(1, PIC_TRIES + 1):
            if cam.grab():
                if t > 1:
                    self.source.log.add("COLLECT camera: picture came on try %d/%d after %s" % (t, PIC_TRIES, what))
                return cam.latest()[0]
            self.pic_error = getattr(cam, "last_error", "") or "no real frame came"
            self.source.log.add("COLLECT camera: no picture after %s, try %d/%d: %s" % (what, t, PIC_TRIES, self.pic_error))
            if t < PIC_TRIES:
                if self.state == "stopped":
                    break
                time.sleep(self.pic_pause)
        return None

    def _take(self):
        """One shot: a WATCH and its picture. No picture after the fetch retries: the frame may have expired, so ONE new
        WATCH (the arm does not move) and its fetches. (dets, jpeg or None)"""
        for attempt in (1, 2):
            dets, jpeg = self._look(watch=True)
            if self._snap_version():                     # v5: the SNAP picture is the shot (no drawing on it)
                jpeg = self._snap()
            if jpeg:
                return dets, jpeg
            if attempt == 1:
                self.source.log.add("COLLECT camera: still no picture, looking once more")
        return dets, None

    def _fail(self, e):
        if isinstance(e, NotAtPose):
            self.stop("Arm moved away from the camera pose: press Start (LOCATE) again.")
        elif isinstance(e, NotReady):
            self.stop("Robot not ready: %s" % e)
        else:
            with self.lock:
                self.state, self.message = "ready", "Look failed (%s): press READY again." % e

    def _first_look(self):
        with self.lock:
            self.state = "locate"
        try:
            dets, jpeg = self._look(watch=False)         # LOCATE: the arm may go to its camera pose
            if self._snap_version():
                jpeg = self._snap()
        except (NotAtPose, NotReady, LookFailed) as e:
            self._fail(e)
            return False
        if jpeg is None:                                 # no picture at all: say so now, before tools are arranged
            self.stop("No camera picture after the first look (%d fetches): %s. Check the Eyes image server "
                      "(192.168.1.1:4444), then press Start." % (PIC_TRIES, self.pic_error))
            return False
        if not self._guard(jpeg, 0, len(dets)):          # the first picture is the check that Eyes draws nothing
            return False
        self._refresh_plan()                             # the frame is known now: what fits, what is left
        card = self.next_card()
        with self.lock:
            if self.state == "locate":
                self.card, self.state = card, "ready"
        return True

    def _snap_version(self):
        return getattr(self.source, "version", None) in SNAP_VERSIONS

    def _snap(self):
        """robot/versions/v5: the SNAP picture (Eyes task "clean") is the picture; None if the camera gave none."""
        self.source.snap()
        return self._picture("SNAP")

    def _guard(self, jpeg, k, n_items):
        """The frame + the clean guard. True = good. Not clean: red message, the picture kept for the page only, collecting
        stops."""
        v = self._verdict(jpeg, n_items)
        if v["clean"]:
            return True
        with self.lock:
            self.not_clean = {"shot": k, "found": v["found"], "reason": v["reason"], "signs": v["signs"]}
            self.reject_jpeg = jpeg
            self.rejected_n += 1
            self.save_error = True
            self.state, self.due, self.pending = "stopped", None, None
            self.message = ("Picture not clean (%s). Nothing was saved from this scene. Fix the picture (Eyes task / "
                            "camera pose), then press Start." % v["reason"])
            self.source.log.add("COLLECT picture NOT clean (%s) %s - scene not saved, collecting stopped" % (
                v["reason"], v["signs"]))
        return False

    def _verdict(self, jpeg, n_items):
        g = self.guard

        def bad(found, reason):
            return {"clean": False, "found": [found], "reason": reason, "signs": {}}
        if not g.readable(jpeg):
            return bad("unreadable", "the picture cannot be read")
        f = g.find_frame(jpeg)
        if self.rect is None:                                  # the first picture: find the frame once
            if f is None:
                return bad("no frame", "the yellow search frame (4 corner dots) is not found: no crop possible")
            err = self._set_frame(f)
            if err:
                return bad("frame differs", err)
        elif not g.frames_match(f, self.frame):
            return bad("frame moved", "the yellow search frame is not where it was in the first picture "
                                      "(the arm or the Eyes view changed)")
        return g.check(jpeg, self.rect, self.zones, n_items)

    def _set_frame(self, f):
        """Keep the frame of this session; save it in <day>/frame.json + SESSION_NOTES.md (once per day). "" or an error."""
        path = os.path.join(self.day_dir, "frame.json")
        try:
            if os.path.exists(path):
                with open(path, "r", encoding="utf-8") as fh:
                    old = json.load(fh)
                if not self.guard.frames_match(old, f):
                    return ("this frame differs from today's saved frame.json: today's crops would not match. Check the "
                            "camera pose (or move today's folder away to start a new frame)")
                f = old
            else:
                os.makedirs(self.day_dir, exist_ok=True)
                rect = self.guard.crop_rect(f)
                rec = {"corners_TL_TR_BR_BL": f["corners"], "image": f["image"], "crop_rect_x0_y0_x1_y1": rect,
                       "margin_px": self.guard.CROP_MARGIN, "detected": _now().isoformat(timespec="seconds"),
                       "note": "training picture = the original cut to crop_rect; a live YOLO must cut the same rectangle"}
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump(dict(rec, corners=f["corners"]), fh, indent=1)
                with open(os.path.join(self.day_dir, "SESSION_NOTES.md"), "a", encoding="utf-8") as fh:
                    fh.write("\n## Search frame (detected %s from the first picture)\n"
                             "- corners TL, TR, BR, BL (px): %s\n- picture size: %s\n"
                             "- crop just inside the frame (margin %d px): x0 %d, y0 %d, x1 %d, y1 %d  (%d x %d px)\n"
                             "- every shot is saved as shot_k.jpg (original) + shot_k_crop.jpg (training picture)\n" % (
                                 rec["detected"], f["corners"], f["image"], self.guard.CROP_MARGIN, rect[0], rect[1],
                                 rect[2], rect[3], rect[2] - rect[0], rect[3] - rect[1]))
        except (OSError, ValueError, KeyError) as e:
            return "cannot save the frame: %s" % e
        self.frame, self.rect = f, self.guard.crop_rect(f)
        self.zones = self.guard.corner_zones(f)
        return ""

    def _scene(self):
        with self.lock:
            card = self.card
            self.state, self.shot_no = "shooting", 0
        shots = []
        try:
            for k in range(self.n_shots):
                with self.lock:
                    if self.state != "shooting":
                        return False                     # STOP pressed
                    self.shot_no = k + 1
                dets, jpeg = self._take()
                if jpeg is None:                         # never keep a scene with a missing picture
                    with self.lock:
                        if self.state == "shooting":
                            self.state, self.message = "ready", (
                                "No camera picture came for picture %d of 3 (tried %d fetches + 1 new look): %s. "
                                "Scene NOT saved. Check the Eyes image server (192.168.1.1:4444), then press READY." % (
                                    k + 1, PIC_TRIES, self.pic_error))
                            self.source.log.add("COLLECT scene not saved: no camera picture (%s)" % self.pic_error)
                    return False
                if not self._guard(jpeg, k + 1, len(dets)):
                    return False                         # not clean: this scene is thrown away, collecting stopped
                shots.append({"eyes": dets, "jpeg": jpeg, "time": _now(),
                              "answer": getattr(self.source, "last_final", None),
                              "crop": self.guard.crop(jpeg, self.rect)})
                if k + 1 < self.n_shots:
                    time.sleep(self.gap)
        except (NotAtPose, NotReady, LookFailed) as e:
            self._fail(e)
            return False
        with self.lock:
            if self.state != "shooting":
                return False
            p = {"card": card, "shots": shots, "moved": self._moved(shots, any(P.TOOLS[t]["rolls"] for t in card["tools"]))}
            if card["category"] == "step0":
                return self._step0_done(p)
            why = self._same_as_last(shots, card)
            if why:
                self.pending, self.state, self.same_why = p, "same", why
                return False
            if self._save(p):
                self.state = "ready"
                self.card = self.next_card()
            return True

    def _moved(self, shots, rolls=False):
        """How many 24-px tiles differ between the first and the last picture of a scene (0 = nothing moved). A gauze ball
        that rolls a little shows here; it never stops or discards the scene."""
        sig = self.guard.signature([s["crop"] for s in (shots[0], shots[-1])]) if len(shots) > 1 else None
        if not sig or len(sig) < 2:
            return 0
        return (self.guard.changed_tiles_rolling if rolls else self.guard.changed_tiles)([sig[0]], [sig[1]])

    def _ref_crops(self, bg):
        """The three crops of today's (or an earlier day's) empty-tray reference for this background, from disk."""
        r = self.profiles.ref(bg)
        if not r:
            return []
        out = []
        for k in range(1, self.n_shots + 1):
            try:
                with open(os.path.join(self.root, r["day"], r["scene"], "shot_%d_crop.jpg" % k), "rb") as f:
                    out.append(f.read())
            except OSError:
                pass
        return out

    def _step0_done(self, p):
        """Step 0: an empty-tray reference is saved at once; a tool is MEASURED and the person confirms the outline."""
        card = p["card"]
        st = card["step0"]
        if st["ref"]:
            if self._save(p):
                self._commit_step0(p)
                self.state = "ready"
                self.card = self.next_card()
            return True
        crops = [s["crop"] for s in p["shots"]]
        refs = self._ref_crops(st["bg"])
        if not refs:
            self.state, self.message = "ready", ("The empty-%s picture of step 0 is missing on disk: Undo scenes back to it "
                                                 "or press Redo step 0." % ("dark sheet" if st["bg"] == "dark" else "tray"))
            return False
        res, ov = PR.measure(refs, crops, SHORT[st["tool"]])
        p["measure"] = res
        self.pending, self.state, self.confirm, self.confirm_jpeg = p, "confirm0", {
            "tool": st["tool"], "face": st["face"], "bg": st["bg"], "ok": bool(res.get("ok")),
            "reason": res.get("reason", ""), "length": res.get("length"), "width": res.get("width"),
            "level": (res.get("contrast") or {}).get("level"), "dE": (res.get("contrast") or {}).get("dE"),
            "glare": (res.get("contrast") or {}).get("glare")}, ov
        return False

    def _commit_step0(self, p):
        st = p["card"]["step0"]
        name = self.scenes[-1]["dir"]
        try:
            if st["ref"]:
                self.profiles.set_ref(st["bg"], self.day, name, self.rect, self.frame["image"] if self.frame else None)
            else:
                self.profiles.set_entry(st["tool"], st["face"], st["bg"], p["measure"], self.day, name, self.rect,
                                        self.frame["image"] if self.frame else None)
        except OSError as e:
            self.state, self.message = "stopped", "SAVE FAILED (profiles): %s - collecting stopped." % e
            self.save_error = True
            return
        self._refresh_plan()

    def _same_as_last(self, shots, card=None):
        """"" (not the same) | "eyes" | "picture": does this scene look like the last saved one?
        Both scenes have an Eyes list: the tools are in the same places (within SAME_MM). Otherwise (Eyes sees nothing
        now): the pictures themselves, by tile difference (clean_guard.same_picture)."""
        if not self.scenes:
            return ""
        last = self.scenes[-1]
        eyes, old = shots[0]["eyes"], last.get("eyes") or []
        if eyes and old:
            if len(old) != len(eyes):
                return ""
            left = list(old)
            for d in eyes:
                m = next((e for e in left if e["type"] == d.type and math.hypot(e["x"] - d.x, e["y"] - d.y) <= SAME_MM),
                         None)
                if m is None:
                    return ""
                left.remove(m)
            return "eyes"
        now = self.guard.signature([s["crop"] for s in shots])
        rolling = bool(last.get("rolls")) or any(P.TOOLS[t]["rolls"] for t in (card or {}).get("tools", []))
        same, _ = self.guard.same_picture(self._sig_of(last), now, rolling=rolling)
        return "picture" if same else ""

    def _sig_of(self, scene):
        """The tile signature of a saved scene (kept in memory; read back from its pictures after a restart)."""
        if scene.get("sig") is None:
            jpegs = []
            for k in range(1, self.n_shots + 1):
                try:
                    with open(os.path.join(self.day_dir, scene["dir"], "shot_%d_crop.jpg" % k), "rb") as f:
                        jpegs.append(f.read())
                except OSError:
                    pass
            scene["sig"] = self.guard.signature(jpegs)
        return scene["sig"]

    def _save(self, p):
        """Write the scene, then check every file is really on disk (size > 0) and add it to index.csv.
        Any failure: a red message and collecting stops (nothing more is lost). Returns True if saved."""
        try:
            name, recs = self._write(p)
            d = os.path.join(self.day_dir, name)
            need = ["scene.json"] + [r["image"] for r in recs] + [r["image"][:-4] + ".json" for r in recs]
            need += [r["crop"] for r in recs]
            bad = [f for f in need if not os.path.isfile(os.path.join(d, f)) or os.path.getsize(os.path.join(d, f)) <= 0]
            if bad:
                raise OSError("missing or empty on disk: %s" % ", ".join(bad))
            self._index_add(name, p["card"], recs)
        except (OSError, ValueError, TypeError) as e:
            self.state, self.pending = "stopped", None
            self.message = "SAVE FAILED: %s - collecting stopped. Check the disk / folder %s" % (e, self.day_dir)
            self.save_error = True
            self.source.log.add("COLLECT save failed: %s" % e)
            return False
        n = self.scenes[-1]["n"]
        self.save_error = False
        self.message = "Saved \u2713 scene %d (%d pictures)" % (n, len(recs))
        self._refresh_plan()
        if p.get("moved", 0) > MOVED_TILES:
            self.message += " - something moved a little between the pictures (kept anyway)"
        return True

    INDEX_HEAD = ["saved", "scene", "folder", "category", "card", "tools", "top", "under", "pictures", "clean",
                  "eyes_items_first_shot", "relations", "dressing_face", "background", "moved_tiles"]

    def _index_rows(self):
        path = os.path.join(self.day_dir, "index.csv")
        if not os.path.exists(path):
            return []
        with open(path, "r", newline="", encoding="utf-8") as f:
            return list(csv.reader(f))[1:]

    def _index_write(self, rows):
        path = os.path.join(self.day_dir, "index.csv")
        tmp = path + ".tmp"
        with open(tmp, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(self.INDEX_HEAD)
            w.writerows([r + [""] * (len(self.INDEX_HEAD) - len(r)) for r in rows])
        os.replace(tmp, path)

    def _index_add(self, name, card, recs):
        s = self.scenes[-1]
        rows = self._index_rows()
        rels = "; ".join("%s %s %s" % (r["a"], r["kind"], r["b"]) for r in card.get("relations", []))
        rows.append([_now().isoformat(timespec="seconds"), s["n"], name, card["category"], card["title"],
                     " + ".join(card["tools"]), card["top"] or "", card["under"] or "", len(recs),
                     sum(1 for r in recs if r["picture"] == "clean"), len(s["eyes"]), rels,
                     (card.get("faces") or {}).get("dressing_pack", ""), card.get("background", "light"),
                     s.get("moved", "")])
        self._index_write(rows)

    def _write(self, p):
        card, shots = p["card"], p["shots"]
        n = max([s["n"] for s in self.scenes] + [0]) + 1
        name = "scene_%03d_%s" % (n, card["category"])
        d = os.path.join(self.day_dir, name)
        bad = P.check_card(card)
        if bad:
            raise ValueError("card refused: %s" % bad)
        os.makedirs(d, exist_ok=True)
        tops = sorted({r["a"] for r in card["relations"] if r["kind"] in ("on", "through")},
                      key=lambda t: -card["layers"][t])
        unders = sorted({r["b"] for r in card["relations"] if r["kind"] in ("on", "through")})
        truth = {"on_tray": [dict({"type": TYPES[t], "yolo": P.TOOLS[t]["yolo"], "tool": t},
                                  **({"face": card["faces"][t]} if t in card["faces"] else {})) for t in card["tools"]],
                 "top": TYPES[card["top"]] if card["top"] else None,
                 "top_tool": card["top"], "under_tool": card["under"], "relation": card["relation"],
                 # 9-tool truth: every relation, the level of every tool (0 = on the tray), the dressing face, the sheet
                 "relations": [dict(r) for r in card["relations"]], "layers": dict(card["layers"]),
                 "tops": tops, "unders": unders, "faces": dict(card["faces"]),
                 "dressing_face": card["faces"].get("dressing_pack"), "background": card.get("background", "light"),
                 "stack_order": sorted(card["layers"], key=lambda t: card["layers"][t]) if any(card["layers"].values()) else [],
                 "moved_tiles": p.get("moved", 0)}
        if card.get("step0"):
            truth["step0"] = {k: v for k, v in card["step0"].items() if k in ("tool", "face", "bg", "ref")}
        recs = []
        method = "eyes_snap" if self._snap_version() else "eyes_task_clean"
        for k, s in enumerate(shots, 1):
            if not s["jpeg"]:
                continue
            check = self.guard.check(s["jpeg"], self.rect, self.zones, len(s["eyes"]))   # again, just before writing
            if not check["clean"] or not s.get("crop"):
                raise ValueError("picture %d is not clean (%s)" % (k, check["reason"] or "no crop"))
            img, cimg = "shot_%d.jpg" % k, "shot_%d_crop.jpg" % k
            with open(os.path.join(d, img), "wb") as f:
                f.write(s["jpeg"])                              # the original (with the frame)
            with open(os.path.join(d, cimg), "wb") as f:
                f.write(s["crop"])                              # the training picture
            eyes = [{"type": e.type, "x": round(e.x, 1), "y": round(e.y, 1), "z": round(e.z, 2), "yaw": round(e.yaw, 1)}
                    for e in s["eyes"]]
            meta = {"time": s["time"].isoformat(timespec="seconds"), "image": img,
                    "scene": SCENE_WORD.get(card["relation"], "apart"),
                    "category": card["category"], "card": card["title"], "hint": card["hint"], "truth": truth,
                    "picture": "clean", "picture_tag_from": "pixels", "clean_method": method,
                    "robot_answer": s.get("answer"), "robot_items": len(eyes),
                    "clean_check": dict(check["signs"], version=self.guard.VERSION,
                                        where="inside the crop (corner numbers ignored)", mode=check["mode"],
                                        decided_by=check["decided_by"]),
                    "crop": {"file": cimg, "rect_x0_y0_x1_y1": list(self.rect), "margin_px": self.guard.CROP_MARGIN,
                             "frame_corners_TL_TR_BR_BL": self.frame["corners"]},
                    "training_picture": cimg,
                    "eyes": {"items": eyes}}
            with open(os.path.join(d, "shot_%d.json" % k), "w", encoding="utf-8") as f:
                json.dump(meta, f, indent=1)
            recs.append({"image": img, "crop": cimg, "picture": "clean", "eyes_n": len(eyes)})
        first = [{"type": e.type, "x": round(e.x, 1), "y": round(e.y, 1)} for e in shots[0]["eyes"]]
        with open(os.path.join(d, "scene.json"), "w", encoding="utf-8") as f:
            json.dump({"n": n, "category": card["category"], "card": card, "truth": truth, "shots": recs,
                       "first_eyes": first, "moved_tiles": p.get("moved", 0),
                       "saved": _now().isoformat(timespec="seconds")}, f, indent=1)
        self.scenes.append({"dir": name, "n": n, "category": card["category"], "shots": len(recs),
                            "clean": sum(1 for r in recs if r["picture"] == "clean"), "eyes": first,
                            "moved": p.get("moved", 0), "rolls": any(P.TOOLS[t]["rolls"] for t in card["tools"]), "sig": self.guard.signature([s["crop"] for s in shots])})
        self.cov.add_scene({"n": n, "category": card["category"], "card": card, "truth": truth})
        self.last_pic = (name, recs[-1]["image"]) if recs else None
        self.saved_n += 1
        self.source.log.add("COLLECT scene %d %s shots=%d" % (n, card["title"], len(recs)))
        return name, recs

    # ------------------------------------------------------------------ the page
    def picture(self, scene_dir, shot):
        """Bytes of a saved picture of today (thumbnail strip / big picture), or the last rejected one (in memory only:
        scene "_rejected")."""
        if scene_dir == "_rejected":
            return self.reject_jpeg
        if scene_dir == "_outline":
            return self.confirm_jpeg
        if "/" in scene_dir or "\\" in scene_dir or ".." in scene_dir or not shot.startswith("shot_") \
                or not shot.endswith(".jpg") or "/" in shot or "\\" in shot:
            return None
        p = os.path.join(self.day_dir, scene_dir, shot)
        try:
            with open(p, "rb") as f:
                return f.read()
        except OSError:
            return None

    def redo_step0(self):
        """Measure every tool again (the old profiles are kept next to the file)."""
        with self.lock:
            if self.state in ("scene_countdown", "shooting", "confirm0", "same"):
                return False, "Wait for the current scene."
            self.profiles.reset()
            self._plan_key = None
            self.fit_info, self.fit_warns = {}, []
            if self.state in ("ready", "paused"):
                self.card = self.next_card()
            self._refresh_plan()
            return True, ""

    def _warnings(self):
        w = list(self.fit_warns)
        if self.profiles.stale(self.rect):
            w.insert(0, "The tool profiles were measured with another camera view (crop %s, today %s): press Redo step 0." % (
                self.profiles.data.get("crop_rect"), list(self.rect)))
        for t, (lv, share) in self.profiles.levels().items():
            e = self.profiles.entry(t, None if not P.TOOLS[t]["faces"] else "A")
            if lv in P.LOW_LEVELS and e:
                w.append("%s: %s contrast on the normal tray (dE %s)%s: %d%% of its scenes will use the dark matte sheet." % (
                    P.label(t), lv.replace("_", " "), (e.get("contrast") or {}).get("dE"),
                    ", shiny wrapper (glare)" if ((e.get("contrast") or {}).get("glare") or 0) > 0.08 else "",
                    round(100 * share)))
        for t in P.ORDER:
            for f in (P.TOOLS[t]["faces"] or (None,)):
                e = self.profiles.entry(t, f)
                if e and e.get("failed"):
                    w.append("%s%s: step 0 could not find it (%s): default size used, dark sheet planned." % (
                        P.label(t), " " + f if f else "", e.get("reason", "")))
                elif e and e.get("reaches_edge"):
                    w.append("%s: touched the edge of the crop in step 0 (size may be too small)." % P.label(t))
        return w

    def _silhouettes(self, card):
        out = {}
        if not card:
            return out
        for it in card.get("sketch") or []:
            t = it.get("tool")
            if not t:
                continue
            e = self.profiles.entry(t, it.get("face"))
            if e and e.get("polygon"):
                out[t] = e["polygon"]
        return out

    def _cat_rows(self, c):
        rows = [{"key": k, "label": P.CAT_LABEL[k], "n": c.get(k, 0), "target": self.cat_min[k]} for k in P.MULTI]
        need = sum(m for _, _, m in self.cov.need_alone(self.targets))
        rows.append({"key": "alone", "label": "One alone", "n": c.get("alone", 0), "target": c.get("alone", 0) + need,
                     "fixed": True})
        rows.append({"key": "empty", "label": "Empty tray", "n": self.cov.empty, "target": self.targets["empty"],
                     "fixed": True})
        return rows

    def _estimate_view(self):
        e = self.est
        if not e:
            return None
        mins = e["minutes"] + max(0, self.profiles.step0_total() - self.profiles.step0_done_n())   # ~1 min per step-0 card
        return {"scenes": e["scenes"], "pictures": e["pictures"], "minutes": mins, "sessions": max(1, int(math.ceil(mins / 80.0))),
                "per_category": e["per_category"]}

    def snapshot(self):
        with self.lock:
            c = self.counts()
            left = max(0.0, self.due - time.monotonic()) if self.due and self.state in ("countdown", "scene_countdown") else 0
            pics = sum(s["shots"] for s in self.scenes)
            clean = sum(s["clean"] for s in self.scenes)
            cam = self.camera_of()
            big = None
            if self.not_clean and self.reject_jpeg:
                big = "/collect/pic?scene=_rejected&shot=shot_1.jpg&n=%d" % self.rejected_n
            elif self.last_pic:
                big = "/collect/pic?scene=%s&shot=%s" % self.last_pic
            elif cam is not None and cam.page_url():
                big = cam.page_url()
            st = self.source.state()
            return {
                "state": self.state, "message": self.message, "robot": {"ready": bool(st.get("ready")),
                                                                         "word": st.get("word", "")},
                "busy_elsewhere": self.busy_elsewhere(), "same_why": self.same_why,
                "not_clean": self.not_clean, "rejected_n": self.rejected_n,
                "frame": {"corners": self.frame["corners"], "crop": self.rect} if self.frame else None,
                "card": self.card, "countdown": {"n": int(math.ceil(left)), "left": round(left, 1)}
                if self.state in ("countdown", "scene_countdown") else None,
                "shot": {"k": self.shot_no, "of": self.n_shots} if self.state == "shooting" else None,
                "categories": self._cat_rows(c),
                "targets": dict(self.targets), "coverage": self.cov.snapshot(self.targets),
                "silhouettes": self._silhouettes(self.card), "warnings": self._warnings(),
                "estimate": self._estimate_view(),
                "step0": {"done": self.profiles.step0_done_n(), "total": self.profiles.step0_total(),
                          "complete": self.profiles.next_step0() is None},
                "levels": {t: {"level": lv, "dark_share": sh} for t, (lv, sh) in self.profiles.levels().items()},
                "confirm": dict(self.confirm, url="/collect/pic?scene=_outline&shot=shot_1.jpg&n=%d" % self.saved_n)
                if self.confirm else None,
                "area": list(self.area()),
                "scenes": len(self.scenes), "pictures": pics, "clean": clean,
                "clean_pct": round(100.0 * clean / pics) if pics else None,
                "saved_n": self.saved_n, "picture": big,
                "strip": [{"n": s["n"], "category": s["category"],
                           "url": "/collect/pic?scene=%s&shot=shot_1.jpg" % s["dir"]} for s in self.scenes[-8:]][::-1],
                "day": self.day, "folder": self.day_dir,
                "command": "cd tray_brain\\vision && .venv\\Scripts\\python sam_test.py dataset\\raw\\%s "
                           "--dtype bf16 --size 672" % self.day,
                "backup": "Compress-Archive -Path '%s' -DestinationPath \"$env:USERPROFILE\\Desktop\\collect_%s.zip\" "
                          "-Force" % (self.day_dir, self.day),
                "save_error": self.save_error,
                "can_start": not self.active and not self.busy_elsewhere() and bool(st.get("ready")),
            }
