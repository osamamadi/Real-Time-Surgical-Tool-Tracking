"""/collect "Overlap" mode: pictures of tools lying on top of / across / inside each other, to label by hand and retrain the model.

The arm never moves here. A picture is taken only while the arm stands at the saved capture pose (the PoseGate of /calib: every joint
within 0.1 deg and still), so every shot is the same view as the training crop.

    scene card   only the list of tools to put on the table (2 - 6 of the 6 classes). How they overlap is up to the person.
    shots        3 per scene (Capture), then the next card comes by itself; Next scene / Skip give a new card at any time.
    saved per shot  <root>/<day>/scene_<nnn>_shot_<k>/
                      color.png          full 640x480 frame (BGR)
                      depth_mm.png       uint16 millimetres, aligned to colour, 0 = no reading
                      intrinsics.json    camera intrinsics + depth scale (as in raw_usb)
                      shot.json          scene id, shot, tools on the card, time, robot joints, crop, model
                      prelabels.json     the model's guesses (polygons, class, score): "prelabel - not ground truth"
    The card is NEVER a label: shot.json says so, and the export (labelling/make_overlap_pack.py) loads only prelabels.json.

pick_set() chooses the next tool set: size 2 / 3-4 / 5-6 in a 40 / 35 / 25 % mix, and the tools so that every class and every pair
of classes comes up about equally often (the least-covered pair first). Counts are read back from the day's folder, so a restart
continues where it stopped.
"""
import datetime
import itertools
import json
import os
import random
import threading
import time

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")   # = detector.CLASSES
COLORS = {"stick": "#ff9f28", "scissors": "#f04646", "round box": "#3cc83c", "scissors_large": "#ff7a1e",
          "scissors_small": "#c83cc8", "tweezers": "#28dcdc"}              # = labelling/make_usb_pack.py
SHOTS_PER_SCENE = 3
# share of the scenes per set size: 2 tools 40 %, 3-4 tools 35 %, 5-6 tools 25 %
SIZE_SHARE = {2: 0.40, 3: 0.175, 4: 0.175, 5: 0.125, 6: 0.125}
FRESH_WAIT_S = 3.0                    # after Capture: wait this long for a frame taken AFTER the press
NOTE_PRELABEL = "prelabel - not ground truth"
NOTE_CARD = "the card lists the tools that were asked for; it is NOT a label"
PAIRS = [frozenset(p) for p in itertools.combinations(CLASSES, 2)]


def _now():
    return datetime.datetime.now()


class Coverage:
    """How often each class, each pair of classes and each set size has been photographed (one count per scene)."""

    def __init__(self):
        self.cls = {c: 0 for c in CLASSES}
        self.pair = {p: 0 for p in PAIRS}
        self.size = {k: 0 for k in SIZE_SHARE}
        self.scenes = 0

    def add(self, tools):
        tools = sorted(set(tools))
        self.scenes += 1
        for t in tools:
            if t in self.cls:
                self.cls[t] += 1
        for p in itertools.combinations(tools, 2):
            fp = frozenset(p)
            if fp in self.pair:
                self.pair[fp] += 1
        if len(tools) in self.size:
            self.size[len(tools)] += 1

    def to_json(self):
        vals = list(self.pair.values())
        return {"classes": dict(self.cls), "sizes": {str(k): v for k, v in self.size.items()},
                "pairs_covered": sum(1 for v in vals if v > 0), "pairs_total": len(vals),
                "pair_min": min(vals), "pair_max": max(vals),
                "missing": ["%s + %s" % tuple(sorted(p)) for p, v in self.pair.items() if v == 0][:8]}


def pick_set(cov, rng, avoid=()):
    """The next tool set -> sorted list of class names. Size from the 40/35/25 mix, tools from the least-covered classes / pairs.
    `avoid`: tool sets (frozensets) not to give again (the card just shown / skipped)."""
    avoid = {frozenset(a) for a in avoid}
    total = sum(cov.size.values())
    last = None
    for attempt in range(30):
        noise = 0.0 if attempt == 0 else min(3.0, 0.3 * attempt)         # first try: strictly the least covered; then looser
        # the size that is furthest below its share (a little noise so the order is not fixed)
        k = max(SIZE_SHARE, key=lambda s: SIZE_SHARE[s] * (total + 1) - cov.size[s] + rng.random() * 0.2)
        chosen = []
        while len(chosen) < k:
            rest = [c for c in CLASSES if c not in chosen]
            chosen.append(min(rest, key=lambda c: (sum(cov.pair[frozenset((c, x))] for x in chosen) + noise * rng.random() * 3,
                                                   cov.cls[c], rng.random())))
        last = sorted(chosen)
        if frozenset(last) not in avoid:
            return last
    return last if last is not None else sorted(rng.sample(CLASSES, 2))


def scan_day(day_dir):
    """What is already saved in a day folder -> (Coverage, {scene number: [tools]}, number of shots, newest shot dir name or None)."""
    cov, scenes, shots, newest = Coverage(), {}, 0, None
    if os.path.isdir(day_dir):
        for d in sorted(os.listdir(day_dir)):
            f = os.path.join(day_dir, d, "shot.json")
            if not (d.startswith("scene_") and os.path.isfile(f)):
                continue
            try:
                with open(f, "r", encoding="utf-8") as fh:
                    j = json.load(fh)
                n, tools = int(j["scene"]), list(j["tools_on_card"])
            except (OSError, ValueError, KeyError, TypeError):
                continue
            shots += 1
            newest = d
            if n not in scenes:
                scenes[n] = tools
                cov.add(tools)
    return cov, scenes, shots, newest


class Unavailable:
    """Stands in when the arm pose gate is off: the page says why."""

    def __init__(self, why):
        self.why = why

    def snapshot(self):
        return {"available": False, "why": self.why}

    def capture(self):
        return False, self.why

    next_scene = skip = export = capture
    last_jpeg = staticmethod(lambda: None)


class OverlapCollector:
    """gate: the PoseGate (newest / wait_new / pose_status / .arm.latest / .capture). get_detector() -> the current detector.
    other_active() -> True while the standard /collect is collecting (then this mode stays out of the way)."""

    def __init__(self, gate, get_detector, root, other_active=lambda: False, rng=None, clock=time.time, log=print,
                 exporter=None, day=None):
        self.gate, self.get_detector, self.root = gate, get_detector, root
        self.other_active, self.rng, self.clock, self.log = other_active, rng or random.Random(), clock, log
        self.exporter = exporter
        self.day = day or _now().strftime("%Y%m%d")
        self.day_dir = os.path.join(root, self.day)
        self.lock = threading.RLock()
        self._busy = threading.Lock()                       # one Capture at a time
        self.message = ""
        self.skipped = []                                   # tool sets the person skipped: not given again this session
        self.cov, self.scenes, self.shots, newest = scan_day(self.day_dir)
        self._last = newest
        self._last_jpeg = None
        self.card = None
        self._new_card()

    # ------------------------------------------------------------------ cards
    def _next_number(self):
        return max(list(self.scenes) + [0]) + 1

    def _new_card(self, avoid=()):
        tools = pick_set(self.cov, self.rng, list(avoid) + self.skipped[-12:])
        self.card = {"scene": self._next_number(), "tools": tools, "shot": 1}

    def next_scene(self):
        """N: a new card now (what was saved of this scene stays)."""
        with self.lock:
            self._new_card(avoid=[self.card["tools"]])
            self.message = "New card."
            return True, ""

    def skip(self):
        """S: this tool set is not wanted: a new card, and this set is not drawn again in this session."""
        with self.lock:
            self.skipped.append(frozenset(self.card["tools"]))
            self._new_card(avoid=[self.card["tools"]])
            self.message = "Skipped."
            return True, ""

    # ------------------------------------------------------------------ capture
    def _fresh_frame(self, t_press):
        """A frame taken AFTER the button press (the person's hand has left the view), at the capture pose."""
        end = self.clock() + FRESH_WAIT_S
        seq = 0
        while self.clock() < end:
            f = self.gate.wait_new(seq, timeout=max(0.05, min(0.5, end - self.clock())))
            if f is None:
                continue
            seq = f.seq
            if f.t >= t_press:
                return f
        return None

    def capture(self):
        if self.other_active():
            return False, "The standard collection is running: press STOP there first."
        if not self._busy.acquire(blocking=False):
            return False, "A picture is being taken."
        try:
            with self.lock:
                card = dict(self.card)
            st = self.gate.pose_status()
            if not st.get("at_pose"):
                return False, "The arm is not at the capture pose: %s." % (st.get("reason") or "unknown")
            t_press = self.clock()
            f = self._fresh_frame(t_press)
            if f is None:
                return False, "No new picture at the capture pose within %.0f s." % FRESH_WAIT_S
            q, _t = self.gate.arm.latest()
            st = self.gate.pose_status()
            if not st.get("at_pose"):
                return False, "The arm left the capture pose: %s." % (st.get("reason") or "unknown")
            try:
                name = self._write(card, f, q, st)
            except (OSError, ValueError) as e:
                self.message = "SAVE FAILED: %s" % e
                self.log("OVERLAP save failed: %s" % e)
                return False, self.message
            with self.lock:
                self.shots += 1
                if card["scene"] not in self.scenes:
                    self.scenes[card["scene"]] = list(card["tools"])
                    self.cov.add(card["tools"])
                self._last = name
                if card["shot"] >= SHOTS_PER_SCENE:
                    self._new_card(avoid=[card["tools"]])
                    self.message = "Saved %s - scene done, new card." % name
                else:
                    self.card["shot"] = card["shot"] + 1
                    self.message = "Saved %s." % name
            self.log("OVERLAP %s" % name)
            return True, ""
        finally:
            self._busy.release()

    def _predict(self, f):
        """The model's guesses on this frame -> (prelabels dict). Never raises: a failure is written into the file."""
        det = self.get_detector()
        out = {"note": NOTE_PRELABEL, "model": None, "instances": [], "error": ""}
        try:
            info = det.info()
            out["model"] = {"name": info.get("name"), "weights": info.get("weights"), "conf": info.get("conf"),
                            "crop_x0_y0_x1_y1": info.get("crop")}
            if not info.get("loaded", True):
                out["error"] = info.get("error") or "no model loaded"
            else:
                for d in det.detect(f.color):
                    out["instances"].append({"class": d.class_name, "class_id": d.class_id, "score": round(float(d.score), 3),
                                             "box_x0_y0_x1_y1": [round(float(v), 1) for v in d.box], "polygon": d.polygon})
        except Exception as e:                                                   # noqa: BLE001 - the picture is still worth saving
            out["error"] = "model failed: %s" % (str(e).splitlines()[0][:150] if str(e) else e.__class__.__name__)
        return out

    def _write(self, card, f, q, st):
        import cv2
        pre = self._predict(f)
        crop = (pre["model"] or {}).get("crop_x0_y0_x1_y1")
        name = "scene_%03d_shot_%d" % (card["scene"], card["shot"])
        d = os.path.join(self.day_dir, name)
        os.makedirs(d, exist_ok=True)
        t = datetime.datetime.fromtimestamp(f.t).isoformat(timespec="milliseconds")
        if not cv2.imwrite(os.path.join(d, "color.png"), f.color):
            raise OSError("cannot write color.png")
        if f.depth_mm is not None and not cv2.imwrite(os.path.join(d, "depth_mm.png"), f.depth_mm):
            raise OSError("cannot write depth_mm.png")
        with open(os.path.join(d, "intrinsics.json"), "w", encoding="utf-8") as fh:
            json.dump(dict(f.intr, time=t, frame_seq=f.seq,
                           depth_png="depth_mm.png: uint16 millimetres, aligned to color.png, 0 = no reading"), fh, indent=1)
        pre.update(scene=card["scene"], shot=card["shot"], image="color.png", image_size=[f.color.shape[1], f.color.shape[0]],
                   polygon_coordinates="pixels of the FULL color.png")
        with open(os.path.join(d, "prelabels.json"), "w", encoding="utf-8") as fh:
            json.dump(pre, fh, indent=1)
        meta = {"kind": "overlap_shot", "scene": card["scene"], "shot": card["shot"], "shots_per_scene": SHOTS_PER_SCENE,
                "tools_on_card": list(card["tools"]), "card_note": NOTE_CARD, "time": t,
                "robot": {"joints_deg": None if q is None else [round(v, 4) for v in q],
                          "capture_pose_deg": st.get("capture_deg"), "max_diff_deg": st.get("max_diff_deg"),
                          "note": "the arm stood at the saved capture pose (pose gate); it did not move"},
                "crop": {"rect_x0_y0_x1_y1": crop, "image": [f.color.shape[1], f.color.shape[0]],
                         "note": "the training crop of the current model; color.png is the FULL frame"},
                "files": {"color": "color.png", "depth": "depth_mm.png" if f.depth_mm is not None else None,
                          "intrinsics": "intrinsics.json", "prelabels": "prelabels.json (%s)" % NOTE_PRELABEL},
                "prelabel_error": pre["error"] or None}
        with open(os.path.join(d, "shot.json"), "w", encoding="utf-8") as fh:
            json.dump(meta, fh, indent=1)
        need = ["color.png", "intrinsics.json", "prelabels.json", "shot.json"] + (["depth_mm.png"] if f.depth_mm is not None else [])
        bad = [n for n in need if not os.path.isfile(os.path.join(d, n)) or os.path.getsize(os.path.join(d, n)) <= 0]
        if bad:
            raise OSError("missing or empty on disk: %s" % ", ".join(bad))
        small = cv2.resize(f.color, (320, int(320 * f.color.shape[0] / f.color.shape[1])))
        self._last_jpeg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        return name

    # ------------------------------------------------------------------ the page
    def last_jpeg(self):
        """Thumbnail of the last shot taken (after a restart: of the last one on disk)."""
        with self.lock:
            if self._last_jpeg is None and self._last:
                import cv2
                img = cv2.imread(os.path.join(self.day_dir, self._last, "color.png"))
                if img is not None:
                    img = cv2.resize(img, (320, int(320 * img.shape[0] / img.shape[1])))
                    self._last_jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            return self._last_jpeg

    def export(self):
        """Write the labelling pack of this session's folder (labelling/make_overlap_pack.py) -> (ok, error / path)."""
        with self.lock:
            if not self.shots:
                return False, "No shots yet."
        try:
            exporter = self.exporter
            if exporter is None:
                from labelling import make_overlap_pack as exporter
            path, n = exporter.pack(self.day_dir)
        except (OSError, ValueError, ImportError) as e:
            return False, "Export failed: %s" % e
        with self.lock:
            self.message = "Exported %d pictures -> %s" % (n, path)
        return True, self.message

    def snapshot(self):
        with self.lock:
            card = dict(self.card)
            st = self.gate.pose_status()
            return {"available": True, "why": "", "day": self.day, "folder": self.day_dir, "message": self.message,
                    "busy_elsewhere": bool(self.other_active()),
                    "pose": {"at_pose": bool(st.get("at_pose")), "reason": st.get("reason") or "",
                             "max_diff_deg": st.get("max_diff_deg")},
                    "card": {"scene": card["scene"], "shot": card["shot"], "shots": SHOTS_PER_SCENE,
                             "tools": [{"tool": t, "color": COLORS[t]} for t in card["tools"]]},
                    "scenes": len(self.scenes), "shots": self.shots, "has_last": self._last is not None,
                    "last": self._last, "coverage": self.cov.to_json()}
