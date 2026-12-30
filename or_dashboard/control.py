"""The main page (/): 3 status items (Robot, Camera, Model), the live colour picture with the detected tools, and the
tool count "On the table". Nothing on this page can move the robot or the gripper.

ControlApp is what the web server talks to (`engine.control`). It reads the camera, the detector, the robot link and the
gripper probe and turns them into one JSON state for the page:

    GET  /api/control/state       status items, detections that pass their threshold, counts, thresholds, model menu
    GET  /control/stream.mjpg     the live colour picture (Motion-JPEG)
    GET  /control/frame.jpg       one picture
    POST /api/control/model       {"name": "x.pt"}  load another weights file of the weights folder (background)
    POST /api/control/thresholds  {"values": {class: score}} or {"reset": true}

The two POSTs only change what THIS PC detects and shows (from this PC only, not from other screens). There is no robot
action here.
"""
import json
import os
import threading
import time

from . import pick_order as PO
from .tools import tray_view as TV
import cv2
from . import plain as P
from .detector import ClassNamesError, count_tools, list_weights
from .thresholds import Thresholds

MAX_BODY = 4096
MODEL_ERROR_S = 20.0                     # a refused model's message shows this long
STALE_S = 0.6                            # masks older than this (vs the newest frame) are drawn faded
LOCAL_ONLY = ("127.0.0.1", "::1", "::ffff:127.0.0.1")

GRIPPER_MAX = 255


def load_calibration(path):
    """The camera -> robot calibration (stage 3 writes it). -> (ok, info dict). Missing / unreadable = not calibrated."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            c = json.load(f)
        T = c["T_base_cam"]
        if len(T) != 4 or any(len(r) != 4 for r in T):
            raise ValueError("T_base_cam is not 4x4")
        return True, {"saved": c.get("saved"), "points": c.get("n_points"), "rms_mm": c.get("rms_mm"),
                      "max_mm": c.get("max_mm"), "tcp": c.get("tcp_name")}
    except (OSError, ValueError, KeyError, TypeError):
        return False, {}


def resolve_calibration(primary, legacy=None):
    """ONE source of truth for the camera -> robot calibration: `primary` (data/calib/hand_eye.json, written by /calib).
    If it is missing or unreadable, the OLD file `legacy` (camera_to_robot_usb.json) is used and `warning` says so.
    -> {"ok", "source": "hand_eye" | "legacy" | None, "file", "warning", "info"}. Nothing at all = no warning (not calibrated yet)."""
    name = os.path.basename(primary) if primary else "hand_eye.json"
    if primary:
        ok, info = load_calibration(primary)
        if ok:
            return {"ok": True, "source": "hand_eye", "file": name, "warning": "", "info": info}
    why = ""
    if primary and os.path.exists(primary):
        why = "%s is unreadable" % name
    elif legacy and os.path.exists(legacy):
        why = "%s is missing" % name
    if legacy:
        ok, info = load_calibration(legacy)
        if ok:
            old = os.path.basename(legacy)
            return {"ok": True, "source": "legacy", "file": old, "info": info,
                    "warning": "Calibration: %s - using the OLD file %s (no tilt check, no flange pose). Fit again on /calib to write %s." % (why, old, name)}
    return {"ok": False, "source": None, "file": None, "info": {}, "warning": ("Calibration: %s and there is no usable old file." % why) if why else ""}


class Busy:
    """What /collect asks before it starts (`monitor.phase` / `.press`): 'stopped' = nothing else is using the arm."""
    press = None

    def __init__(self, blocked=lambda: ""):
        self.blocked = blocked

    @property
    def phase(self):
        return self.blocked() or "stopped"


def _item(name, ok, value=None):
    return {"name": name, "ok": ok, "value": value}


class ControlApp:
    kind = "control"
    camera = None                      # server.py: the old Eyes picture route stays off

    def __init__(self, camera, loop, detector, robot=None, gripper=None, calib_path=None, usb=None, collector=None,
                 replay=False, log=print, weights_dir=None, loader=None, thresholds=None, calib_legacy_path=None, live=None):
        self.cam, self.loop, self.detector = camera, loop, detector
        self.live = live if live is not None else camera        # the picture on the page (also while the arm moves); `camera`: still pictures only
        self.closers = []                                       # other things with close(): the still gate, the robot pose stream
        self.robot, self.gripper = robot, gripper
        self.calib_path = calib_path             # data/calib/hand_eye.json: the one calibration the page reads
        self.calib_legacy_path = calib_legacy_path       # the old camera_to_robot_usb.json: only a fallback, always with a warning
        self._cal_cache = (None, None)
        self.usb, self.collector = usb, collector
        self.calib = None                        # CalibApp (the /calib page), set by __main__ when the pose gate is on
        self.arm_move = None                     # ArmMove (click-to-move on this page), set by __main__ when the pose gate is on
        self.replay = replay
        self.log = log
        self.auto = None                         # AutoMode (/auto), set by __main__ together with arm_move
        self.busy = Busy(lambda: self.mode_block("collect"))
        self.control = self
        self.started = time.time()
        self._sj = ("", 0.0)
        self.weights_dir = weights_dir
        self.loader = loader                     # path -> detector (raises ClassNamesError for wrong names)
        self.thresholds = thresholds if thresholds is not None else Thresholds(None)
        self._mlock = threading.Lock()
        self._loading, self._model_error, self._model_error_t = None, "", 0.0

    # ------------------------------------------------------------------ status items (top bar: Robot, Camera, Model)
    def _gripper_items(self):
        g = self.gripper.state() if self.gripper is not None else {"known": False, "why": "not checked (robot link off)"}
        if not g.get("known"):
            why = g.get("why") or "unknown"
            return [_item("Gripper activated", None, "unknown"), _item("Gripper fault", None, "unknown"),
                    _item("Gripper position", None, why)]
        act, flt, pos = g["activated"], g["fault"], g["position"]
        return [_item("Gripper activated", act, "yes" if act else "no - activate it on the tablet"),
                _item("Gripper fault", flt == 0, "none" if flt == 0 else "code %d" % flt),
                _item("Gripper position", True, "%d of %d (0 open, 255 closed)" % (pos, GRIPPER_MAX))]

    def _chip_robot(self):
        """ONE item for robot + gripper (same IP). Green = the robot link is up; the gripper facts are in the details."""
        if self.robot is None:
            return {"key": "robot", "title": "Robot", "ok": None, "text": "off",
                    "items": [_item("Robot link", None, "off (started with --no-robot)")] + self._gripper_items()}
        r = self.robot.state()
        if r["port_error"]:
            return {"key": "robot", "title": "Robot", "ok": False, "text": "port busy", "detail": r["port_error"],
                    "items": [_item("Link on port %d" % r["port"], False, r["port_error"])] + self._gripper_items()}
        linked, playing = bool(r["linked"]), r["playing"]
        items = [_item("Link on port %d" % r["port"], linked, "robot connected" if linked else "waiting for the robot"),
                 _item("Program playing", playing, r["program_state"] or "robot not reachable on %s:29999" % r["ip"]),
                 _item("Script version", bool(r["script"]), r["script"] or "unknown")]
        if r["safety"] and "NORMAL" not in r["safety"].upper():
            items.append(_item("Safety", False, r["safety"]))
        warn = linked and (playing is False or not r["script"] or bool(r["safety"] and "NORMAL" not in r["safety"].upper()))
        return {"key": "robot", "title": "Robot", "ok": linked, "warn": warn,
                "text": "link up" if linked else "no link", "detail": r["detail"], "items": items + self._gripper_items()}

    def _chip_camera(self):
        alive = bool(self.cam.alive())
        d = self.cam.describe()
        f = self.cam.newest()
        usb = str(d.get("usb") or "?")
        size = "%dx%d" % (f.color.shape[1], f.color.shape[0]) if f is not None else "-"
        items = [_item("Connected", alive, d.get("camera") if alive else (self.cam.error or "not streaming")),
                 _item("Frame rate", alive and self.cam.fps >= 15, "%.1f fps" % self.cam.fps),
                 _item("Depth", bool(d.get("has_depth")), "aligned to colour" if d.get("has_depth") else "colour only"),
                 _item("Picture", f is not None, size)]
        if not self.replay:
            usb3 = usb.startswith("3")
            items.insert(1, _item("USB", usb3 if alive else None,
                                  ("USB " + usb + ("" if usb3 else " - slow link, 640x480 at 30 fps is what works")) if alive else "-"))
        return {"key": "camera", "title": "Camera", "ok": alive, "text": ("%.0f fps" % self.cam.fps) if alive else "no camera",
                "dev": bool(self.replay), "items": items,
                "detail": "developer replay of saved pictures (--camera replay)" if self.replay else ""}

    def _chip_model(self):
        i = self.detector.info()
        m = self.models_json()
        if not i["loaded"]:
            return {"key": "model", "title": "Model", "ok": False, "text": "no model", "detail": i["error"], "models": m,
                    "items": [_item("Weights loaded", False, i["error"])]}
        bench = i.get("bench_ms")
        live = self.loop.result().get("ms") or None
        crop = i.get("crop")
        items = [_item("Weights", True, i["name"]), _item("Classes", True, ", ".join(i["classes"]) or "-"),
                 _item("Crop before detection", None if crop is None else True,
                       ("x0,y0,x1,y1 = %s (%dx%d)" % (crop, crop[2] - crop[0], crop[3] - crop[1])) if crop else "none (full picture)"),
                 _item("Model time (CPU)", None if bench is None else bench <= 300,
                       "-" if bench is None else "%d ms, average of %d frames, imgsz %d" % (bench, i.get("bench_frames", 20), i.get("imgsz", 640))),
                 _item("Live loop time", None, "-" if not live else "%d ms per frame" % live),
                 _item("Model runs at", None, "conf %s (the per-tool thresholds decide what is shown)" % i.get("conf", "-"))]
        return {"key": "model", "title": "Model", "ok": True, "warn": bool(i["warning"]), "text": i["name"],
                "detail": i["warning"], "items": items, "models": m}

    # ------------------------------------------------------------------ model menu (any *.pt in the weights folder)
    def models_json(self):
        with self._mlock:
            return {"folder": self.weights_dir, "files": list_weights(self.weights_dir) if self.weights_dir else [],
                    "current": self._current_rel() if self.detector.info().get("loaded") else None,
                    "loading": self._loading,
                    "error": self._model_error if time.time() - self._model_error_t < MODEL_ERROR_S else ""}

    def _current_rel(self):
        """The loaded weights as the menu names them (relative to the weights folder, e.g. "v2/surgical_v2_best.pt")."""
        w = getattr(self.detector, "weights", None) or getattr(self.detector, "name", None)
        if w and self.weights_dir and os.path.isabs(str(w)):
            rel = os.path.relpath(str(w), self.weights_dir).replace(os.sep, "/")
            if not rel.startswith(".."):
                return rel
        return getattr(self.detector, "name", None)

    def set_model(self, name):
        """Load `name` (a file in the weights folder) in the background; the video and the old model keep running until
        the new one is ready. A model without the 6 exact class names is refused and the old one stays."""
        files = list_weights(self.weights_dir) if self.weights_dir else []
        if not isinstance(name, str) or name not in files:
            return False, "not a .pt file in %s" % self.weights_dir
        with self._mlock:
            if self._loading:
                return False, "still loading %s" % self._loading
            self._loading, self._model_error = name, ""
        threading.Thread(target=self._load_model, args=(name,), daemon=True, name="model-load").start()
        return True, ""

    def _load_model(self, name):
        err = ""
        try:
            new = self.loader(os.path.join(self.weights_dir, name))
        except ClassNamesError as e:
            new, err = None, "Refused %s: %s" % (name, str(e).split(" has ", 1)[-1])
        except Exception as e:                                       # noqa: BLE001 - missing file, broken weights ...
            new, err = None, "Could not load %s: %s" % (name, (str(e).splitlines() or [e.__class__.__name__])[0][:200])
        with self._mlock:
            if new is not None:
                self.detector = new
                self.loop.detector = new
            self._loading, self._model_error, self._model_error_t = None, err, time.time()
        self.log("model: %s" % (err or "now " + name))

    # ------------------------------------------------------------------ state
    def visible(self, det):
        """The detections that pass their class threshold, and their count."""
        shown = [d for d in det.get("detections") or [] if self.thresholds.passes(d["class"], d["score"])]
        inside = self._tray_only()
        if inside is not None:
            shown = [d for d in shown if inside(((d["box"][0] + d["box"][2]) / 2.0, (d["box"][1] + d["box"][3]) / 2.0))]
        return shown, count_tools(shown, self.detector.info().get("known"))

    def _tray_only(self):
        """At the TRAY pose only what lies inside the tray counts: -> (point -> bool), or None elsewhere."""
        arm = self.arm_move
        if arm is None or not hasattr(arm, "at_tray") or not arm.at_tray():
            return None
        f = arm.cam.newest()
        if f is None:
            return None
        cnt = TV.tray_outline(f.color)
        return lambda p: cnt is not None and cv2.pointPolygonTest(cnt, (float(p[0]), float(p[1])), False) >= 0

    def shown_tools(self):
        """The newest detections that pass their threshold, WITH their masks (click-to-pick needs them; never sent to the page)."""
        if self.loop is None or not hasattr(self.loop, "detections"):
            return []
        dets, seq = self.loop.detections()
        if self._other_view(seq):
            return []                                            # detections from before the arm moved: another view
        return [d for d in dets if self.thresholds.passes(d.class_name, d.score)]

    def current_tools(self):
        """For the grasp / destination checks: EVERY detection (not only those above the display sliders), and None until the detector
        has processed a picture taken since the arm last came to rest."""
        if self.loop is None or not hasattr(self.loop, "detections"):
            return None
        dets, seq = self.loop.detections()
        if not seq or self._other_view(seq):
            return None
        return list(dets)

    def _moving(self):
        return hasattr(self.cam, "status") and not self.cam.status()["still"]

    def _other_view(self, det_seq):
        """True if the arm moves now (or, fixed mode, is not at the capture pose), or the detections are from before its latest movement."""
        away = hasattr(self.cam, "status") and not self.cam.status().get("at_pose", True)
        passed = getattr(self.cam, "passed_newest", lambda: True)()
        return self._moving() or away or not passed or (bool(det_seq) and det_seq < getattr(self.cam, "still_since_seq", 0))

    def overlay(self, f, det):
        """How the masks relate to the newest frame: lag_s = newest frame time - the detected frame's time.
        stale = lag over STALE_S (draw faded); cleared = replay showed a NEW picture since the detection (draw none)."""
        if f is None or not det.get("seq"):
            return {"lag_s": None, "stale": False, "cleared": False}
        lag = max(0.0, f.t - det["t"])
        pic = getattr(self.cam, "picture_seq", None)
        cleared = bool(self.replay and pic is not None and det["seq"] < pic)
        return {"lag_s": round(lag, 2), "stale": lag > STALE_S, "cleared": cleared}

    def calibration(self):
        """resolve_calibration() of the two files, re-read only when one of them changed on disk."""
        def stamp(p):
            try:
                st = os.stat(p)
                return (st.st_mtime_ns, st.st_size)
            except (OSError, TypeError):
                return None
        key = (self.calib_path, self.calib_legacy_path, stamp(self.calib_path), stamp(self.calib_legacy_path))
        if self._cal_cache[0] != key:
            self._cal_cache = (key, resolve_calibration(self.calib_path, self.calib_legacy_path))
        return self._cal_cache[1]

    def state(self):
        f = self.live.newest()
        det = self.loop.result()
        now = time.time()
        shown, counts = self.visible(det)
        det = dict(det, detections=shown, counts=counts)
        ov = self.overlay(f, det)
        if self._other_view(det.get("seq")):
            ov = dict(ov, cleared=True)                         # no boxes from another view; the count stays ("updating")
        arm = self.arm_move.state() if self.arm_move is not None else {"enabled": False}
        view = arm.get("view") or {"moving": self._moving(), "warning": "", "have_pose": False}
        return {"time": now, "replay": self.replay,
                "chips": [self._chip_robot(), self._chip_camera(), self._chip_model()],
                "frame": {"seq": f.seq if f else 0, "age_s": round(now - f.t, 2) if f else None,
                          "width": f.color.shape[1] if f else 0, "height": f.color.shape[0] if f else 0},
                "fps": round(self.cam.fps, 1) if self.cam.alive() else 0,
                "detections": det, "counts": counts, "total": sum(c["n"] for c in counts),
                "detections_age_s": round(now - det["t"], 2) if det["t"] else None,
                "view": view,
                "overlay": ov, "updating": ov["stale"] or ov["cleared"],
                "thresholds": self.thresholds.to_json(), "motion": False, "calibration": self.calibration(),
                "take_first": self.take_first(), "arm_move": arm}

    def take_first(self):
        """The tool to take first (the highest one, pick_order.py), or None. Advice only; recomputed once per detection."""
        arm = self.arm_move
        if arm is None or self.loop is None or not hasattr(self.loop, "detections") or not hasattr(arm.cam, "status"):
            return None
        if not arm.cam.status().get("still"):
            return None
        seq = self.loop.detections()[1]
        key, last = getattr(self, "_first", (None, None))
        if key == seq:
            return last
        view, frame, tools = arm.capture_view(), arm.cam.newest(), self.shown_tools()
        got = None
        if view is not None and frame is not None and tools:
            got = PO.first(tools, getattr(frame, "depth_mm", None), view["T"], view["intr"], view["table_z_mm"], last)
        if got is not None:
            got["name"] = P.tool(got["class"])
        self._first = (seq, got)
        return got

    # ------------------------------------------------------------------ pictures
    def jpeg(self, quality=80):
        import cv2
        f = self.live.newest()
        return cv2.imencode(".jpg", f.color, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes() if f is not None else None

    def _stream(self, h, max_fps=15.0):
        h.send_response(200)
        h.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        h.send_header("Cache-Control", "no-store")
        h.send_header("X-Content-Type-Options", "nosniff")
        h.end_headers()
        import cv2
        seq, last = 0, 0.0
        try:
            while True:
                f = self.live.wait_new(seq, timeout=1.0)
                if f is None:
                    if not self.live.alive():
                        return
                    f = self.live.newest()                # nothing new: repeat the last
                    if f is None or time.time() - last < 1.0:      # picture once a second, so the page never sees a dead stream
                        continue
                else:
                    seq = f.seq
                    if time.time() - last < 1.0 / max_fps:
                        continue
                last = time.time()
                jpeg = cv2.imencode(".jpg", f.color, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
                h.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                h.wfile.write(jpeg)
                h.wfile.write(b"\r\n")
                h.wfile.flush()
        except (BrokenPipeError, ConnectionError, OSError):
            pass                                                   # the page was closed

    # ------------------------------------------------------------------ who may move the arm (docs/AUTO_CONTRACT.md, section 2)
    def mode_block(self, mode):
        """Why `mode` ("manual", "auto", "calib", "collect") may not use the arm now, or "". STOP never asks."""
        arm, auto = self.arm_move, self.auto
        if auto is not None and mode != "auto" and auto.running():
            return "Auto is running - press Pause or STOP on the Auto page first"
        if arm is None or not hasattr(arm, "owner") or mode == arm.owner:
            return ""
        if arm.busy():
            return "The arm is moving - wait"
        if arm.holding():
            tool = P.tool(arm.held_name)
            if arm.owner == "auto":
                return "Auto stopped with the %s in the gripper - open Auto and press Continue by hand" % tool
            return "The gripper holds the %s - put it down in Manual first" % tool
        return ""

    def menu(self):
        """GET /api/menu/state"""
        rows = []
        for key, title, href in (("manual", "Manual", "/manual"), ("auto", "Auto", "/auto"), ("collect", "Collect", "/collect"), ("calib", "Calibration", "/calib")):
            why = self.mode_block(key)
            if not why and key == "auto" and self.auto is None or not why and key == "manual" and self.arm_move is None:
                why = "Needs the camera and the robot position"
            elif not why and key == "collect" and self.collector is None:
                why = "Needs the camera"
            elif not why and key == "calib" and self.calib is None:
                why = "Needs the camera and a saved HOME position"
            rows.append({"key": key, "title": title, "href": href, "ok": not why, "why": why})
        arm, busy = self.arm_move, ""
        if self.auto is not None and self.auto.running():
            busy = "Auto is running"
        elif arm is not None and arm.busy():
            busy = "The arm is moving"
        elif arm is not None and arm.holding():
            busy = "The gripper holds the %s" % P.tool(arm.held_name)
        return {"modes": rows, "busy": busy, "robot": self._chip_robot()["text"]}

    def _auto_post(self, h, act, body):
        a = self.auto
        if a is None:
            return h._json({"ok": False, "error": "Auto needs the camera and the robot position", "message": ""})
        acts = {"start": a.start, "pause": a.pause, "stop": a.stop, "handover": a.handover, "save_layout": a.save_layout,
                "direction": lambda: a.set_direction(str(body.get("direction")))}
        return h._json(acts[act]()) if act in acts else h._send(404, "not found", "text/plain")

    # ------------------------------------------------------------------ web server hooks
    def http_get(self, h, path, query):
        if path == "/api/control/state":
            return h._json(self.state())
        if path == "/api/menu/state":
            return h._json(self.menu())
        if path == "/api/auto/state":
            return h._json({"available": False, "why_not": "Auto needs the camera and the robot position"} if self.auto is None else self.auto.state())
        if path.startswith("/api/calib/"):
            if self.calib is None:
                return h._json({"enabled": False, "reason": "needs the pose gate: save a capture pose first (python -m or_dashboard.tools.capture_pose save)"})
            return self.calib.http_get(h, path)
        if path.startswith("/api/arm/"):
            if self.arm_move is None:
                return h._json({"enabled": False, "reason": "click-to-move needs the pose gate (a saved capture pose)"})
            return self.arm_move.http_get(h, path)
        if path == "/control/frame.jpg":
            jpeg = self.jpeg()
            return h._send(200, jpeg, "image/jpeg") if jpeg else h._send(503, "no picture yet", "text/plain")
        if path == "/control/stream.mjpg":
            return self._stream(h)
        return h._send(404, "not found", "text/plain")

    def http_post(self, h, path):
        """The model menu and the thresholds (nothing here reaches the robot), and /api/calib/* (calib.py: reads the robot; only the
        confirmed GRIP / RELEASE buttons reach the gripper; the arm never moves)."""
        calib = path.startswith("/api/calib/")
        arm, auto = path.startswith("/api/arm/"), path.startswith("/api/auto/")
        if not calib and not arm and not auto and path not in ("/api/control/model", "/api/control/thresholds"):
            return h._send(404, "not found", "text/plain")
        if h.client_address[0] not in LOCAL_ONLY:
            return h._json({"ok": False, "error": "change this on the dashboard PC"}, 403)
        try:
            n = int(h.headers.get("Content-Length") or 0)
        except ValueError:
            n = 0
        if n > MAX_BODY:
            return h._json({"ok": False, "error": "request too large"}, 413)
        try:
            body = json.loads(h.rfile.read(n) or b"{}") if n else {}
        except ValueError:
            return h._json({"ok": False, "error": "bad request"}, 400)
        if not isinstance(body, dict):
            return h._json({"ok": False, "error": "bad request"}, 400)
        if auto:
            return self._auto_post(h, path[len("/api/auto/"):], body)
        if arm:
            why = "" if path in ("/api/arm/stop", "/api/arm/cancel") else self.mode_block("manual")
            if why:
                return h._json({"ok": False, "error": why, "status": {"text": why, "kind": "warn"}})
            if self.arm_move is not None and path not in ("/api/arm/stop", "/api/arm/cancel"):
                self.arm_move.owner = "manual"
            if self.arm_move is None:
                return h._json({"ok": False, "error": "click-to-move needs the pose gate (a saved capture pose)"})
            return self.arm_move.http_post(h, path, body)
        if calib:
            if self.calib is None:
                return h._json({"ok": False, "error": "the calibration needs the pose gate (no capture pose saved)"})
            why = self.mode_block("calib") if path == "/api/calib/gripper" else ""
            if why:
                return h._json({"ok": False, "error": why})
            return self.calib.http_post(h, path, body)
        if path == "/api/control/model":
            if self.loader is None or not self.weights_dir:
                return h._json({"ok": False, "error": "model menu not available in this mode"})
            ok, err = self.set_model(body.get("name"))
            return h._json({"ok": ok, "error": err, "models": self.models_json()})
        ok, err = self.thresholds.reset() if body.get("reset") else self.thresholds.set(body.get("values"))
        return h._json({"ok": ok, "error": err, "thresholds": self.thresholds.to_json()})

    # ------------------------------------------------------------------ lifecycle
    def shutdown(self):
        for part in [self.auto, self.loop, self.gripper, self.robot, getattr(getattr(self, "arm_move", None), "stop_ch", None)] + self.closers:
            try:
                if part is not None:
                    part.close()
            except Exception:                                      # noqa: BLE001
                pass
