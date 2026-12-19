"""/collect with the USB camera on this PC (--source usb): no robot, no Eyes, no clean check.

Same cards, step 0, balanced sampler, truth, Undo, index.csv, same-scene check as collect.py (UsbCollector is a Collector).
What is different:
  * every shot is read from the live stream (a short pause between the 3 shots) and saved as
        <day>/scene_<nnn>_<category>/shot_<k>/color.png      BGR, lossless
                                               depth_mm.png   uint16 millimetres, ALIGNED to colour, 0 = no reading
                                               intrinsics.json colour (= aligned depth) intrinsics, depth scale, camera, filters, crop
                                               shot.json       time, card, truth, crop, moved ...
  * the TRAY AREA = a rectangle you drag on the live picture the first time; saved in <root>/crop.json and reused. The cards
    must fit in it (the same fit rules as before); the same-scene check and step 0 look only inside it.
  * the camera-moved warning: the first empty-tray picture of step 0 is kept in <root>/camera_reference/; at every start the
    live picture is compared with it (shift in px, height above the table, tilt).
  * the dataset folder is NEW (dataset/raw_usb); the old Eyes data is marked as another camera (CAMERA.json in its folders).
"""
import datetime
import json
import os
import time

import numpy as np

from . import collect_plan as P
from .camera import usb_camera as U
from .collect import MOVED_TILES, SCENE_WORD, Collector, _now

MIN_CROP = (120, 90)             # px: a smaller rectangle cannot hold a tool
SETTLE_S = 0.3                   # READY / Start -> the first picture: just long enough for the hand to leave the view
SHOT_GAP_S = 0.3                 # between the 3 shots of a scene (live stream)
SHIFT_PX = 2.0                   # the picture moved more than this against the saved empty-tray picture: warn
HEIGHT_MM = 10.0
TILT_DEG = 1.0
CAMERA_NOTE = ("Intel RealSense D415 on this PC (USB): colour + depth aligned to colour, filters threshold / spatial / temporal, "
               "no hole filling. NOT the OnRobot Eyes of dataset/raw (2D only, through the robot): another camera, another "
               "view, never mix the two in one training set without saying so.")


def mark_eyes_dataset(raw_dir):
    """Write CAMERA.json into every day folder of the old Eyes dataset that has none (a different camera)."""
    n = 0
    if not os.path.isdir(raw_dir):
        return n
    for d in sorted(os.listdir(raw_dir)):
        p = os.path.join(raw_dir, d)
        f = os.path.join(p, "CAMERA.json")
        if os.path.isdir(p) and not os.path.exists(f):
            with open(f, "w", encoding="utf-8") as fh:
                json.dump({"camera": "OnRobot Eyes (picture over the robot's network, 2D only, no depth)",
                           "different_from": "dataset/raw_usb (Intel RealSense D415 on the PC, colour + depth)",
                           "marked": _now().isoformat(timespec="seconds")}, fh, indent=1)
            n += 1
    return n


class UsbCollector(Collector):
    def __init__(self, cam, log, monitor=None, root=None, profiles_path=None, **kw):
        source = U.UsbSource(cam, log)
        kw.setdefault("countdown", SETTLE_S)          # no "Hands out" countdown with the USB camera: READY = a short settle
        kw.setdefault("gap", SHOT_GAP_S)
        super().__init__(source, lambda: cam, monitor=monitor, root=root, profiles_path=profiles_path, **kw)
        self.cam = cam
        self.crop_path = os.path.join(self.root, "crop.json")
        self.ref_dir = os.path.join(self.root, "camera_reference")
        self.moved_warning = ""
        self.last_seq = 0
        self.image = None                                   # [w, h] of the camera picture
        self._load_crop()

    # ------------------------------------------------------------------ the crop (the tray area)
    def _load_crop(self):
        try:
            with open(self.crop_path, "r", encoding="utf-8") as f:
                c = json.load(f)
            r = [int(v) for v in c["rect"]]
            if len(r) == 4 and r[2] - r[0] >= MIN_CROP[0] and r[3] - r[1] >= MIN_CROP[1]:
                self._apply_crop(r, c.get("image"))
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def _apply_crop(self, r, image):
        self.rect = list(r)
        self.image = list(image) if image else self.image
        x0, y0, x1, y1 = r
        self.frame = {"corners": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], "image": self.image or [640, 480]}
        self.zones = []

    def set_crop(self, x0, y0, x1, y1):
        """The tray area, in camera-picture pixels. Saved; used from now on in every session."""
        with self.lock:
            f = self.cam.newest()
            if f is None:
                return False, "No camera picture yet."
            h, w = f.color.shape[:2]
            try:
                r = [int(round(float(v))) for v in (x0, y0, x1, y1)]
            except (TypeError, ValueError):
                return False, "Four numbers, please."
            r = [max(0, min(w, r[0])), max(0, min(h, r[1])), max(0, min(w, r[2])), max(0, min(h, r[3]))]
            r = [min(r[0], r[2]), min(r[1], r[3]), max(r[0], r[2]), max(r[1], r[3])]
            if r[2] - r[0] < MIN_CROP[0] or r[3] - r[1] < MIN_CROP[1]:
                return False, "The rectangle is too small (at least %d x %d px)." % MIN_CROP
            if self.state not in ("need_crop", "ready", "paused", "stopped"):
                return False, "Wait for the current scene."
            try:
                os.makedirs(self.root, exist_ok=True)
                with open(self.crop_path, "w", encoding="utf-8") as fh:
                    json.dump({"rect": r, "image": [w, h], "saved": _now().isoformat(timespec="seconds"),
                               "note": "the tray area on the camera picture (x0, y0, x1, y1)"}, fh, indent=1)
            except OSError as e:
                return False, "Cannot save the crop: %s" % e
            was = self.state
            self._apply_crop(r, [w, h])
            self.message = "Tray area saved."
            if was == "need_crop":
                self._after_first_picture(f)
            elif was in ("ready", "paused"):
                self.card = self.next_card()
            self._refresh_plan()
            return True, ""

    def redo_crop(self):
        with self.lock:
            if self.state in ("scene_countdown", "shooting", "confirm0", "same", "countdown", "locate"):
                return False, "Wait for the current scene."
            self.rect, self.frame = None, None
            if self.state in ("ready", "paused"):
                self.state, self.card, self.message = "need_crop", None, "Draw the tray area on the picture."
            return True, ""

    # ------------------------------------------------------------------ start / first look
    def start(self):
        with self.lock:
            if self.active:
                return False, "Already collecting."
            if self.busy_elsewhere():
                return False, "The main screen is watching: press STOP there first."
            if not self.source.state().get("ready"):
                return False, "The USB camera is not streaming."
            self.day = _now().strftime("%Y%m%d")
            self._scan()
            self.cov = P.Coverage.scan(self.root)
            self.card, self.pending, self.message, self.session_start = None, None, "", time.time()
            self.confirm, self.confirm_jpeg = None, None
            self.not_clean, self.reject_jpeg, self.save_error = None, None, False
            self.moved_warning = ""
            self._write_camera_note()
            self.state, self.due = "countdown", time.monotonic() + self.countdown
            self.source.log.add("==== collect (USB camera) started %s ====" % _now().strftime("%Y-%m-%d %H:%M:%S"))
            return True, ""

    def _write_camera_note(self):
        try:
            os.makedirs(self.root, exist_ok=True)
            d = self.cam.describe()
            with open(os.path.join(self.root, "CAMERA.json"), "w", encoding="utf-8") as f:
                json.dump({"camera": d["camera"], "serial": d["serial"], "firmware": d["firmware"], "usb": d["usb"],
                           "color_profile": d["color"], "depth_profile": d["depth"], "filters": d["filters"],
                           "note": CAMERA_NOTE, "written": _now().isoformat(timespec="seconds")}, f, indent=1)
        except OSError:
            pass

    def ready(self):
        with self.lock:
            if self.state == "need_crop":
                return False, "Draw the tray area on the picture first."
        return super().ready()

    def _first_look(self):
        """No robot: the first look is a live picture. No saved crop yet -> the page asks for the tray area."""
        with self.lock:
            self.state = "locate"
        f = self.cam.wait_new(self.last_seq, 4.0)
        if f is None:
            self.stop("No picture from the USB camera (%s). Check the cable, then press Start." % (self.cam.error or "no frame"))
            return False
        self.last_seq = f.seq
        self.image = [f.color.shape[1], f.color.shape[0]]
        if self.rect is None:
            with self.lock:
                self.state, self.message = "need_crop", "Drag a rectangle around the tray area on the picture."
            return False
        if self.image != (self.frame or {}).get("image"):
            self._apply_crop(self.rect, self.image)
        self._after_first_picture(f)
        return True

    def _after_first_picture(self, f):
        self._check_camera_moved(f)
        self._refresh_plan()
        card = self.next_card()
        with self.lock:
            if self.state in ("locate", "need_crop"):
                self.card, self.state = card, "ready"

    # ------------------------------------------------------------------ the camera moved?
    def _reference(self):
        try:
            import cv2
            with open(os.path.join(self.ref_dir, "reference.json"), "r", encoding="utf-8") as f:
                ref = json.load(f)
            img = cv2.imread(os.path.join(self.ref_dir, "color.png"))
            return ref, img
        except (OSError, ValueError):
            return None, None

    def _save_reference(self, fr):
        """The empty-tray picture of step 0 = what later sessions are compared with."""
        import cv2
        try:
            os.makedirs(self.ref_dir, exist_ok=True)
            cv2.imwrite(os.path.join(self.ref_dir, "color.png"), fr.color)
            if fr.depth_mm is not None:
                cv2.imwrite(os.path.join(self.ref_dir, "depth_mm.png"), fr.depth_mm)
            pl = U.plane_fit(fr.depth_mm, fr.intr) if fr.depth_mm is not None else None
            with open(os.path.join(self.ref_dir, "reference.json"), "w", encoding="utf-8") as f:
                json.dump({"saved": _now().isoformat(timespec="seconds"), "day": self.day, "plane": pl,
                           "image": [fr.color.shape[1], fr.color.shape[0]], "crop": self.rect}, f, indent=1)
        except OSError:
            pass

    def _check_camera_moved(self, f):
        """Compare the live picture with the saved empty-tray picture: shift (px), height above the table, tilt."""
        ref, img = self._reference()
        self.moved_warning = ""
        if ref is None or img is None or img.shape != f.color.shape:
            return
        dx, dy, resp = U.camera_shift(img, f.color, ignore=self.rect)
        why = []
        if resp >= 0.05 and (dx * dx + dy * dy) ** 0.5 >= SHIFT_PX:
            why.append("the picture moved %.1f px sideways and %.1f px up/down" % (dx, dy))
        old = ref.get("plane")
        new = U.plane_fit(f.depth_mm, f.intr) if f.depth_mm is not None else None
        if old and new:
            if abs(new["height_mm"] - old["height_mm"]) > HEIGHT_MM:
                why.append("the height above the table changed from %.0f to %.0f mm" % (old["height_mm"], new["height_mm"]))
            if abs(new["tilt_deg"] - old["tilt_deg"]) > TILT_DEG:
                why.append("the tilt changed from %.1f to %.1f deg" % (old["tilt_deg"], new["tilt_deg"]))
        if why:
            self.moved_warning = ("The camera moved since the saved empty-tray picture (%s, %s): " % (
                ref.get("saved", "?")[:10], "; ".join(why)) + "the crop, the step-0 sizes and the old pictures may not match. "
                "Put it back, or press Redo step 0 (and Redo crop).")
            self.source.log.add("COLLECT camera moved: " + "; ".join(why))

    def _warnings(self):
        w = super()._warnings()
        if self.moved_warning:
            w.insert(0, self.moved_warning)
        if self.cam.fps and self.cam.fps < 5:
            w.append("The camera delivers only %.1f pictures per second." % self.cam.fps)
        if not self.cam.describe()["has_depth"]:
            w.insert(0, "NO DEPTH: the camera streams colour only. Pictures are saved without depth.")
        return w

    # ------------------------------------------------------------------ shots
    def _shot(self, f):
        import cv2
        x0, y0, x1, y1 = self.rect
        crop = f.color[y0:y1, x0:x1]
        png = cv2.imencode(".png", crop)[1].tobytes()
        return {"eyes": [], "jpeg": None, "time": _now(), "answer": None, "crop": png, "frame": f}

    def _guard(self, jpeg, k, n_items):                      # the clean check is off: no Eyes drawing on this camera
        return True

    def _scene(self):
        with self.lock:
            card = self.card
            self.state, self.shot_no = "shooting", 0
        shots = []
        for k in range(self.n_shots):
            with self.lock:
                if self.state != "shooting":
                    return False                             # STOP pressed
                self.shot_no = k + 1
            f = self.cam.wait_new(self.last_seq, 3.0)
            if f is None:
                with self.lock:
                    if self.state == "shooting":
                        self.state, self.message = "ready", (
                            "No camera picture came for picture %d of %d (%s). Scene NOT saved. Check the cable, then press "
                            "READY." % (k + 1, self.n_shots, self.cam.error or "no frame"))
                        self.source.log.add("COLLECT scene not saved: no camera picture")
                return False
            self.last_seq = f.seq
            shots.append(self._shot(f))
            if k + 1 < self.n_shots:
                time.sleep(self.gap)                         # a short pause between the shots
        with self.lock:
            if self.state != "shooting":
                return False
            p = {"card": card, "shots": shots, "moved": self._moved(shots)}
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

    def _ref_crops(self, bg):
        """The crops of the empty-tray (or empty dark sheet) pictures of step 0, from disk."""
        import cv2
        r = self.profiles.ref(bg)
        if not r:
            return []
        out = []
        x0, y0, x1, y1 = self.rect
        for k in range(1, self.n_shots + 1):
            img = cv2.imread(os.path.join(self.root, r["day"], r["scene"], "shot_%d" % k, "color.png"))
            if img is not None:
                out.append(cv2.imencode(".png", img[y0:y1, x0:x1])[1].tobytes())
        return out

    def _commit_step0(self, p):
        super()._commit_step0(p)
        st = p["card"]["step0"]
        if st["ref"] and st["bg"] == "light":
            self._save_reference(p["shots"][len(p["shots"]) // 2]["frame"])
            self.moved_warning = ""

    def _sig_of(self, scene):
        import cv2
        if scene.get("sig") is None:
            pngs = []
            x0, y0, x1, y1 = self.rect
            for k in range(1, self.n_shots + 1):
                img = cv2.imread(os.path.join(self.day_dir, scene["dir"], "shot_%d" % k, "color.png"))
                if img is not None:
                    pngs.append(cv2.imencode(".png", img[y0:y1, x0:x1])[1].tobytes())
            scene["sig"] = self.guard.signature(pngs)
        return scene["sig"]

    # ------------------------------------------------------------------ saving
    def _write(self, p):
        import cv2
        card, shots = p["card"], p["shots"]
        n = max([s["n"] for s in self.scenes] + [0]) + 1
        name = "scene_%03d_%s" % (n, card["category"])
        d = os.path.join(self.day_dir, name)
        bad = P.check_card(card)
        if bad:
            raise ValueError("card refused: %s" % bad)
        os.makedirs(d, exist_ok=True)
        truth = self._truth(card, p)
        recs = []
        for k, s in enumerate(shots, 1):
            f = s["frame"]
            sd = os.path.join(d, "shot_%d" % k)
            os.makedirs(sd, exist_ok=True)
            if not cv2.imwrite(os.path.join(sd, "color.png"), f.color):
                raise OSError("cannot write color.png")
            if f.depth_mm is not None and not cv2.imwrite(os.path.join(sd, "depth_mm.png"), f.depth_mm):
                raise OSError("cannot write depth_mm.png")
            t = s["time"].isoformat(timespec="milliseconds")
            valid = float((f.depth_mm > 0).mean()) if f.depth_mm is not None else None
            intr = dict(f.intr, time=t, frame_seq=f.seq, crop_rect_x0_y0_x1_y1=list(self.rect),
                        depth_valid_share=round(valid, 3) if valid is not None else None,
                        depth_png="depth_mm.png: uint16 millimetres, aligned to color.png, 0 = no reading")
            with open(os.path.join(sd, "intrinsics.json"), "w", encoding="utf-8") as fh:
                json.dump(intr, fh, indent=1)
            meta = {"time": t, "shot": k, "scene": SCENE_WORD.get(card["relation"], "apart"), "category": card["category"],
                    "card": card["title"], "truth": truth, "camera": "realsense_d415_usb", "color": "color.png",
                    "depth": "depth_mm.png" if f.depth_mm is not None else None, "intrinsics": "intrinsics.json",
                    "crop": {"rect_x0_y0_x1_y1": list(self.rect), "image": self.image}, "background": card.get("background"),
                    "moved_tiles": p.get("moved", 0)}
            with open(os.path.join(sd, "shot.json"), "w", encoding="utf-8") as fh:
                json.dump(meta, fh, indent=1)
            recs.append({"image": "shot_%d/color.png" % k, "depth": "shot_%d/depth_mm.png" % k,
                         "meta": "shot_%d/shot.json" % k, "intrinsics": "shot_%d/intrinsics.json" % k,
                         "picture": "usb", "eyes_n": 0})
        with open(os.path.join(d, "scene.json"), "w", encoding="utf-8") as fh:
            json.dump({"n": n, "category": card["category"], "card": card, "truth": truth, "shots": recs, "first_eyes": [],
                       "camera": "realsense_d415_usb", "moved_tiles": p.get("moved", 0),
                       "saved": _now().isoformat(timespec="seconds")}, fh, indent=1)
        self.scenes.append({"dir": name, "n": n, "category": card["category"], "shots": len(recs), "clean": 0, "eyes": [],
                            "moved": p.get("moved", 0),
                            "sig": self.guard.signature([s["crop"] for s in shots])})
        self.cov.add_scene({"n": n, "category": card["category"], "card": card, "truth": truth})
        self.saved_n += 1
        self.source.log.add("COLLECT scene %d %s shots=%d" % (n, card["title"], len(recs)))
        return name, recs

    def _save(self, p):
        try:
            name, recs = self._write(p)
            d = os.path.join(self.day_dir, name)
            need = ["scene.json"]
            for r in recs:
                need += [r["image"], r["meta"], r["intrinsics"]] + ([r["depth"]] if self.cam.describe()["has_depth"] else [])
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
        self.save_error = False
        self.message = "Saved ✓ scene %d (%d pictures, colour + depth)" % (self.scenes[-1]["n"], len(recs))
        self._refresh_plan()
        if p.get("moved", 0) > MOVED_TILES:
            self.message += " - something moved a little between the pictures (kept anyway)"
        return True

    def picture(self, scene_dir, shot):
        """The strip thumbnails: colour.png of a saved scene as a small jpeg; "_outline" = the step-0 outline picture."""
        import cv2
        if scene_dir == "_outline":
            return self.confirm_jpeg
        if "/" in scene_dir or "\\" in scene_dir or ".." in scene_dir or not shot.startswith("shot_") or "/" in shot \
                or "\\" in shot:
            return None
        k = shot[len("shot_"):].split(".")[0]
        if not k.isdigit():
            return None
        img = cv2.imread(os.path.join(self.day_dir, scene_dir, "shot_%s" % k, "color.png"))
        if img is None:
            return None
        img = cv2.resize(img, (320, int(320 * img.shape[0] / img.shape[1])))
        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

    # ------------------------------------------------------------------ the page
    def snapshot(self):
        out = super().snapshot()
        with self.lock:
            f = self.cam.newest()
            out["picture"] = "/usb/color.jpg?n=%d" % (f.seq if f else 0)          # the live picture
            out["clean_pct"] = None                                                 # the clean check is off
            out["usb"] = {"fps": self.cam.fps, "need_crop": self.state == "need_crop", "crop": self.rect,
                          "image": self.image or ([f.color.shape[1], f.color.shape[0]] if f else None),
                          "depth": self.cam.describe()["has_depth"], "moved": bool(self.moved_warning)}
            if self.frame:
                out["frame"] = {"corners": self.frame["corners"], "crop": self.rect, "image": self.frame["image"]}
        return out
