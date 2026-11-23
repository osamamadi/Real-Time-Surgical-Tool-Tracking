"""/collect: "Collect data" - many varied training pictures, fast, no file handling (standard library only).

Start: 3 s "Hands out" countdown, then ONE LOCATE (the arm may go to its camera pose, like the main screen).
Every look after that is a WATCH (the robot refuses it if the arm is not at the camera pose: nothing moves).
Per scene: a card says what to arrange -> READY (or Space) -> 3 s "Hands out" -> 3 WATCH looks -> beep -> saved
-> the next card (always from the category furthest below its target, with a random angle / place).
Same robot link, robot_guard and status checks as the main screen; the main screen and /collect never look at the
same time (each refuses Start while the other one is running).

Saved in tray_brain/vision/dataset/raw/<YYYYMMDD>/scene_<nnn>_<category>/:
    shot_1.jpg .. shot_3.jpg   + shot_k.json (Eyes items, time, card, truth, "picture": clean / eyes_drawing)
    scene.json                 the card, the truth (which tools, which is on top), the shots
The shot .json has the capture.py format ("scene", "truth"), so vision/sam_test.py reads the truth directly.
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

from . import REPO
from .sources import SNAP_VERSIONS, LookFailed, NotAtPose, NotReady

VISION = os.path.join(REPO, "tray_brain", "vision")

RAW = os.path.join(REPO, "tray_brain", "vision", "dataset", "raw")
COUNTDOWN = 3.0
SHOTS = 3
SAME_MM = 5.0              # every Eyes item within this of the last scene's: "looks like the last scene"
TYPES = {"stick": 1, "scissors": 2, "round box": 3}     # tools.json / the Eyes task numbering
ANGLES = ("straight up the tray", "turned ~45°", "across the tray (~90°)", "turned ~135°")
PLACES = ("in the middle of the tray", "in the left half", "in the right half", "near the top edge",
          "near the bottom edge")

# category key, label, target, cards: (title, tools on the tray, top, under, relation)
CATEGORIES = [
    ("on_top", "On top", 15, [
        ("BOX ON SCISSORS", ("round box", "scissors"), "round box", "scissors", "on"),
        ("BOX ON STICK", ("round box", "stick"), "round box", "stick", "on"),
        ("STICK ON SCISSORS", ("stick", "scissors"), "stick", "scissors", "on"),
        ("SCISSORS ON STICK", ("scissors", "stick"), "scissors", "stick", "on"),
        ("STICK ON BOX", ("stick", "round box"), "stick", "round box", "on")]),
    ("through", "Through a ring", 15, [
        ("STICK THROUGH RING", ("stick", "scissors"), "stick", "scissors", "through")]),
    ("touching", "Touching", 15, [
        ("SCISSORS TOUCH STICK", ("scissors", "stick"), None, None, "touching"),
        ("BOX TOUCHES SCISSORS", ("round box", "scissors"), None, None, "touching"),
        ("BOX TOUCHES STICK", ("round box", "stick"), None, None, "touching")]),
    ("apart", "All apart", 15, [
        ("ALL APART", ("scissors", "stick", "round box"), None, None, "apart")]),
    ("alone", "One alone", 15, [
        ("SCISSORS ALONE", ("scissors",), None, None, "alone"),
        ("STICK ALONE", ("stick",), None, None, "alone"),
        ("BOX ALONE", ("round box",), None, None, "alone")]),
    ("empty", "Empty tray", 5, [
        ("EMPTY TRAY", (), None, None, "empty")]),
]
SCENE_WORD = {"on": "overlap", "through": "overlap", "touching": "touching", "apart": "apart", "alone": "apart",
              "empty": "apart"}


# ------------------------------------------------------------------ the sketch (camera-picture pixels, 853 x 480)
PX_MM = 1.45                        # camera_calib: ~1.45 px per mm at the tray
HALF = {"stick": 75 * PX_MM, "scissors": 70 * PX_MM, "round box": 27.5 * PX_MM}     # half length / radius, px
SIDE = {"stick": 7.0, "scissors": 36.0, "round box": 27.5 * PX_MM}  # the rings make the scissors wide                   # half width across, px
AREA = (200.0, 125.0, 600.0, 355.0)  # where tools are placed on the picture (u0, v0, u1, v1): the tray, not the bag


def _pt(u, v, ang, d, side=0.0):
    a = math.radians(ang)
    return u + d * math.cos(a) - side * math.sin(a), v - d * math.sin(a) - side * math.cos(a)


def _inside(t):
    m = HALF[t["tool"]]
    return all(AREA[0] - 20 <= x <= AREA[2] + 20 and AREA[1] - 40 <= y <= AREA[3] + 40
               for x, y in (_pt(t["u"], t["v"], t["angle"], m), _pt(t["u"], t["v"], t["angle"], -m)))


def layout(rel, tools, top, under, rng):
    """Where to put each tool: [{"tool", "u", "v", "angle" (picture degrees, counter-clockwise; scissors: rings ->
    tip), "layer" (higher = on top)}], in the camera picture's own pixels and orientation."""
    for _ in range(200):
        ang = rng.choice((0.0, 45.0, 90.0, 135.0)) + rng.uniform(-12, 12)
        u = rng.uniform(AREA[0] + 60, AREA[2] - 60)
        v = rng.uniform(AREA[1] + 50, AREA[3] - 50)
        out = []
        if rel == "on":
            out = [{"tool": under, "u": u, "v": v, "angle": ang, "layer": 0}]
            cu, cv = _pt(u, v, ang, -15) if under == "scissors" else (u, v)    # across the scissors' shanks
            out.append({"tool": top, "u": cu, "v": cv, "angle": ang + rng.choice((-1, 1)) * rng.uniform(50, 90),
                        "layer": 1})
        elif rel == "through":                            # the stick through one finger ring
            ring = _pt(u, v, ang, -HALF["scissors"] + 25, rng.choice((-16, 16)))
            out = [{"tool": "scissors", "u": u, "v": v, "angle": ang, "layer": 0},
                   {"tool": "stick", "u": ring[0], "v": ring[1],
                    "angle": ang + rng.choice((-1, 1)) * rng.uniform(60, 85), "layer": 1}]
        elif rel == "touching":
            a_, b_ = tools[0], tools[1]
            gap = SIDE[a_] + SIDE[b_] + 1.0
            bu, bv = _pt(u, v, ang, rng.uniform(-30, 30), gap * rng.choice((-1, 1)))
            out = [{"tool": a_, "u": u, "v": v, "angle": ang, "layer": 0},
                   {"tool": b_, "u": bu, "v": bv, "angle": ang + rng.uniform(-8, 8), "layer": 0}]
        elif rel == "alone":
            out = [{"tool": tools[0], "u": u, "v": v, "angle": ang, "layer": 0}]
        placed = {t["tool"] for t in out}
        ok = True
        for t in [t for t in tools if t not in placed]:   # "all apart", or the third tool apart
            for _ in range(60):
                p = {"tool": t, "u": rng.uniform(AREA[0], AREA[2]), "v": rng.uniform(AREA[1], AREA[3]),
                     "angle": rng.choice((0.0, 45.0, 90.0, 135.0)) + rng.uniform(-12, 12), "layer": 0}
                if _inside(p) and all(math.hypot(p["u"] - q["u"], p["v"] - q["v"]) > HALF[t] + HALF[q["tool"]] + 25
                                      for q in out):
                    out.append(p)
                    break
            else:
                ok = False
        if ok and all(_inside(t) for t in out):
            for t in out:
                t["u"], t["v"], t["angle"] = round(t["u"], 1), round(t["v"], 1), round(t["angle"] % 360.0, 1)
            return out
    return [{"tool": t, "u": 300.0 + 150 * i, "v": 250.0, "angle": 90.0, "layer": 0} for i, t in enumerate(tools)]


def _now():
    return datetime.datetime.now()


class Collector:
    def __init__(self, source, camera_of, monitor=None, root=RAW, countdown=COUNTDOWN, shots=SHOTS, gap=0.3,
                 rng=None):
        self.source, self.camera_of, self.monitor = source, camera_of, monitor
        self.root, self.countdown, self.n_shots, self.gap = root, countdown, shots, gap
        self.rng = rng or random.Random()
        self.lock = threading.RLock()
        self.stop_ev = threading.Event()
        self.thread = None
        self.targets = {k: t for k, _, t, _ in CATEGORIES}
        self.state = "stopped"        # stopped | countdown | locate | ready | paused | scene_countdown | shooting | same
        self.due = None
        self.message = ""
        self.card = None
        self.shot_no = 0
        self.pending = None           # shots of a scene that looks like the last one: keep / discard
        self.saved_n = 0              # scenes saved this session (the page beeps when it changes)
        self.save_error = False
        self.auto_clean = True        # background software clean-up of each saved scene (tests turn it off)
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
                                    "eyes": s.get("first_eyes", [])})

    def counts(self):
        c = {k: 0 for k, _, _, _ in CATEGORIES}
        for s in self.scenes:
            if s["category"] in c:
                c[s["category"]] += 1
        return c

    # ------------------------------------------------------------------ cards
    def next_card(self):
        c = self.counts()
        open_cats = [(c[k] / max(1, self.targets[k]), i, k) for i, (k, _, _, _) in enumerate(CATEGORIES)
                     if c[k] < self.targets[k]]
        if not open_cats:
            return None
        low = min(r for r, _, _ in open_cats)
        k = self.rng.choice([k for r, _, k in open_cats if r == low])
        cat = next(x for x in CATEGORIES if x[0] == k)
        title, tools, top, under, rel = self.rng.choice(cat[3])
        tools = list(tools)
        others = [t for t in TYPES if t not in tools]
        if others and rel not in ("alone", "empty") and self.rng.random() < 0.5:
            tools.append(others[0])                       # the third tool apart, somewhere else on the tray
        sketch = layout(rel, tools, top, under, self.rng) if tools else []
        return {"category": k, "label": cat[1], "title": title, "hint": "", "tools": tools,
                "top": top, "under": under, "relation": rel, "sketch": sketch}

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
            self.day = _now().strftime("%Y%m%d")
            self._scan()
            self.card = self.next_card()
            self.pending, self.message, self.session_start = None, "", time.time()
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
            self.state, self.due, self.message = "scene_countdown", time.monotonic() + self.countdown, ""
            return True, ""

    def skip(self):
        with self.lock:
            if self.state not in ("ready", "paused"):
                return False, "Not now."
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
            last = self.scenes[-1]
            path = os.path.join(self.day_dir, last["dir"])
            if os.path.isdir(path) and os.path.dirname(os.path.abspath(path)) == os.path.abspath(self.day_dir):
                shutil.rmtree(path, ignore_errors=True)
            self.scenes.pop()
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
        """The last scene looked the same: keep these shots anyway, or throw them away."""
        with self.lock:
            if self.state != "same" or self.pending is None:
                return False, "Nothing to decide."
            p, self.pending = self.pending, None
            self.state = "ready"
            if keep:
                self._save(p)
            else:
                self.message = "Not saved: rearrange and press READY."
            return True, ""

    def set_target(self, cat, n):
        with self.lock:
            if cat not in self.targets:
                return False, "No such category."
            try:
                n = int(n)
            except (TypeError, ValueError):
                return False, "A number, please."
            self.targets[cat] = max(0, min(500, n))
            if self.state in ("ready", "paused") and (self.card is None or self.counts()[self.card["category"]]
                                                       >= self.targets[self.card["category"]]):
                self.card = self.next_card()
            return True, ""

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
        cam = self.camera_of()
        jpeg = cam.latest()[0] if cam is not None and cam.grab() else None
        return dets, jpeg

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
            self._look(watch=False)                      # LOCATE: the arm may go to its camera pose
        except (NotAtPose, NotReady, LookFailed) as e:
            self._fail(e)
            return False
        with self.lock:
            if self.state == "locate":
                self.state = "ready"
        return True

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
                dets, jpeg = self._look(watch=True)
                clean = None
                if getattr(self.source, "version", None) in SNAP_VERSIONS:      # v5: the same scene, no drawing
                    self.source.snap()
                    cam = self.camera_of()
                    clean = cam.latest()[0] if cam is not None and cam.grab() else None
                shots.append({"eyes": dets, "jpeg": jpeg, "clean": clean, "time": _now()})
                if k + 1 < self.n_shots:
                    time.sleep(self.gap)
        except (NotAtPose, NotReady, LookFailed) as e:
            self._fail(e)
            return False
        with self.lock:
            if self.state != "shooting":
                return False
            if not any(s["jpeg"] for s in shots):
                self.state, self.message = "ready", "No camera picture came: not saved. Press READY again."
                return False
            p = {"card": card, "shots": shots}
            if self._same_as_last(shots[0]["eyes"]):
                self.pending, self.state = p, "same"
                return False
            if self._save(p):
                self.state = "ready"
            return True

    def _same_as_last(self, eyes):
        if not self.scenes or not eyes:
            return False
        last = self.scenes[-1].get("eyes") or []
        if len(last) != len(eyes):
            return False
        left = list(last)
        for d in eyes:
            m = next((e for e in left if e["type"] == d.type and math.hypot(e["x"] - d.x, e["y"] - d.y) <= SAME_MM), None)
            if m is None:
                return False
            left.remove(m)
        return True

    def _save(self, p):
        """Write the scene, then check every file is really on disk (size > 0) and add it to index.csv.
        Any failure: a red message and collecting stops (nothing more is lost). Returns True if saved."""
        try:
            name, recs = self._write(p)
            d = os.path.join(self.day_dir, name)
            need = ["scene.json"] + [r["image"] for r in recs] + [r["image"][:-4] + ".json" for r in recs]
            need += [r["clean"] for r in recs if r.get("clean")]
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
        if not all(r.get("clean") for r in recs):
            self._clean_later(os.path.join(self.day_dir, name))
        self.message = "Saved \u2713 scene %d (%d pictures)" % (n, len(recs))
        self.card = self.next_card()
        return True

    def _clean_later(self, scene_dir):
        """Software clean-up (tray_brain/vision/eyes_clean.py, its own venv) in the background: never waits, and a
        failure only leaves the *_clean.jpg missing (the end-of-day command makes them again)."""
        py = os.path.join(VISION, ".venv", "Scripts", "python.exe")
        if not os.path.exists(py):
            py = os.path.join(VISION, ".venv", "bin", "python")
        if not os.path.exists(py) or not self.auto_clean:
            return
        try:
            import subprocess
            subprocess.Popen([py, os.path.join(VISION, "eyes_clean.py"), scene_dir], cwd=VISION,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0))
        except OSError:
            pass

    INDEX_HEAD = ["saved", "scene", "folder", "category", "card", "tools", "top", "under", "pictures", "clean",
                  "eyes_items_first_shot"]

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
            w.writerows(rows)
        os.replace(tmp, path)

    def _index_add(self, name, card, recs):
        s = self.scenes[-1]
        rows = self._index_rows()
        rows.append([_now().isoformat(timespec="seconds"), s["n"], name, card["category"], card["title"],
                     " + ".join(card["tools"]), card["top"] or "", card["under"] or "", len(recs),
                     sum(1 for r in recs if r["picture"] == "clean"), len(s["eyes"])])
        self._index_write(rows)

    def _write(self, p):
        card, shots = p["card"], p["shots"]
        n = max([s["n"] for s in self.scenes] + [0]) + 1
        name = "scene_%03d_%s" % (n, card["category"])
        d = os.path.join(self.day_dir, name)
        os.makedirs(d, exist_ok=True)
        truth = {"on_tray": [{"type": TYPES[t], "tool": t} for t in card["tools"]],
                 "top": TYPES[card["top"]] if card["top"] else None,
                 "top_tool": card["top"], "under_tool": card["under"], "relation": card["relation"]}
        recs = []
        for k, s in enumerate(shots, 1):
            if not s["jpeg"]:
                continue
            img = "shot_%d.jpg" % k
            with open(os.path.join(d, img), "wb") as f:
                f.write(s["jpeg"])
            if s.get("clean"):
                with open(os.path.join(d, "shot_%d_clean.jpg" % k), "wb") as f:
                    f.write(s["clean"])
            eyes = [{"type": e.type, "x": round(e.x, 1), "y": round(e.y, 1), "z": round(e.z, 2), "yaw": round(e.yaw, 1)}
                    for e in s["eyes"]]
            meta = {"time": s["time"].isoformat(timespec="seconds"), "image": img, "scene": SCENE_WORD[card["relation"]],
                    "category": card["category"], "card": card["title"], "hint": card["hint"], "truth": truth,
                    "picture": "eyes_drawing" if eyes else "clean", "picture_tag_from": "eyes_list",
                    "clean_file": "shot_%d_clean.jpg" % k if s.get("clean") else None,
                    "clean_method": "eyes_snap" if s.get("clean") else "inpaint (pending)",
                    "eyes": {"items": eyes}}
            with open(os.path.join(d, "shot_%d.json" % k), "w", encoding="utf-8") as f:
                json.dump(meta, f, indent=1)
            recs.append({"image": img, "picture": meta["picture"], "eyes_n": len(eyes),
                         "clean": "shot_%d_clean.jpg" % k if s.get("clean") else None})
        first = [{"type": e.type, "x": round(e.x, 1), "y": round(e.y, 1)} for e in shots[0]["eyes"]]
        with open(os.path.join(d, "scene.json"), "w", encoding="utf-8") as f:
            json.dump({"n": n, "category": card["category"], "card": card, "truth": truth, "shots": recs,
                       "first_eyes": first, "saved": _now().isoformat(timespec="seconds")}, f, indent=1)
        self.scenes.append({"dir": name, "n": n, "category": card["category"], "shots": len(recs),
                            "clean": sum(1 for r in recs if r["picture"] == "clean"), "eyes": first})
        self.last_pic = (name, recs[-1]["image"]) if recs else None
        self.saved_n += 1
        self.source.log.add("COLLECT scene %d %s shots=%d" % (n, card["title"], len(recs)))
        return name, recs

    # ------------------------------------------------------------------ the page
    def picture(self, scene_dir, shot):
        """Bytes of a saved picture of today (thumbnail strip / big picture)."""
        if "/" in scene_dir or "\\" in scene_dir or ".." in scene_dir or not shot.startswith("shot_") \
                or not shot.endswith(".jpg") or "/" in shot or "\\" in shot:
            return None
        p = os.path.join(self.day_dir, scene_dir, shot)
        try:
            with open(p, "rb") as f:
                return f.read()
        except OSError:
            return None

    def snapshot(self):
        with self.lock:
            c = self.counts()
            left = max(0.0, self.due - time.monotonic()) if self.due and self.state in ("countdown", "scene_countdown") else 0
            pics = sum(s["shots"] for s in self.scenes)
            clean = sum(s["clean"] for s in self.scenes)
            cam = self.camera_of()
            big = None
            if self.last_pic:
                big = "/collect/pic?scene=%s&shot=%s" % self.last_pic
            elif cam is not None and cam.page_url():
                big = cam.page_url()
            st = self.source.state()
            return {
                "state": self.state, "message": self.message, "robot": {"ready": bool(st.get("ready")),
                                                                         "word": st.get("word", "")},
                "busy_elsewhere": self.busy_elsewhere(),
                "card": self.card, "countdown": {"n": int(math.ceil(left)), "left": round(left, 1)}
                if self.state in ("countdown", "scene_countdown") else None,
                "shot": {"k": self.shot_no, "of": self.n_shots} if self.state == "shooting" else None,
                "categories": [{"key": k, "label": lab, "n": c[k], "target": self.targets[k]}
                               for k, lab, _, _ in CATEGORIES],
                "scenes": len(self.scenes), "pictures": pics, "clean": clean,
                "clean_pct": round(100.0 * clean / pics) if pics else None,
                "saved_n": self.saved_n, "picture": big,
                "strip": [{"n": s["n"], "category": s["category"],
                           "url": "/collect/pic?scene=%s&shot=shot_1.jpg" % s["dir"]} for s in self.scenes[-8:]][::-1],
                "day": self.day, "folder": self.day_dir,
                "command": "cd tray_brain\\vision && .venv\\Scripts\\python eyes_clean.py dataset\\raw\\%s && "
                           ".venv\\Scripts\\python sam_test.py dataset\\raw\\%s --dtype bf16 --size 672"
                           % (self.day, self.day),
                "backup": "Compress-Archive -Path '%s' -DestinationPath \"$env:USERPROFILE\\Desktop\\collect_%s.zip\" "
                          "-Force" % (self.day_dir, self.day),
                "save_error": self.save_error,
                "can_start": not self.active and not self.busy_elsewhere() and bool(st.get("ready")),
            }
