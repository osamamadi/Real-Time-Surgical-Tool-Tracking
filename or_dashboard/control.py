"""The control page (/): status chips + the live colour picture with the detected tools. STAGE 1: nothing moves.

ControlApp is what the web server talks to (`engine.control`). It reads the camera, the detector, the robot link and the
gripper probe and turns them into one JSON state for the page:

    GET /api/control/state      chips, detections, frame age
    GET /control/stream.mjpg    the live colour picture (Motion-JPEG)
    GET /control/frame.jpg      one picture

There is no POST action in stage 1. The page cannot send anything to the robot.
"""
import json
import os
import threading
import time

from .detector import TEMPORARY_WEIGHTS, count_tools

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


class Busy:
    """What /collect asks before it starts (`monitor.phase` / `.press`): 'stopped' = nothing else is using the arm."""
    phase = "stopped"
    press = None


def _item(name, ok, value=None):
    return {"name": name, "ok": ok, "value": value}


class ControlApp:
    kind = "control"
    camera = None                      # server.py: the old Eyes picture route stays off

    def __init__(self, camera, loop, detector, robot=None, gripper=None, calib_path=None, usb=None, collector=None,
                 replay=False, log=print):
        self.cam, self.loop, self.detector = camera, loop, detector
        self.robot, self.gripper = robot, gripper
        self.calib_path = calib_path
        self.usb, self.collector = usb, collector
        self.replay = replay
        self.log = log
        self.busy = Busy()
        self.control = self
        self.started = time.time()
        self._sj = ("", 0.0)

    # ------------------------------------------------------------------ chips
    def _chip_robot(self):
        if self.robot is None:
            return {"key": "robot", "title": "Robot", "ok": None, "text": "off", "items": [_item("Robot link", None, "started with --no-robot")]}
        r = self.robot.state()
        if r["port_error"]:
            return {"key": "robot", "title": "Robot", "ok": False, "text": "port busy", "detail": r["port_error"],
                    "items": [_item("Link on port %d" % r["port"], False, r["port_error"])]}
        playing = r["playing"]
        ok = bool(r["linked"] and playing and r["script"])
        items = [_item("Link on port %d" % r["port"], r["linked"], "robot connected" if r["linked"] else "waiting for the robot"),
                 _item("Program playing", playing, r["program_state"] or "robot not reachable on %s:29999" % r["ip"]),
                 _item("Script version", bool(r["script"]), r["script"] or "unknown")]
        if r["safety"] and "NORMAL" not in r["safety"].upper():
            items.append(_item("Safety", False, r["safety"]))
        text = "yes" if ok else ("no program" if playing is False else "no")
        return {"key": "robot", "title": "Robot", "ok": ok, "text": text, "sub": r["script"] or "", "detail": r["detail"], "items": items}

    def _chip_gripper(self):
        g = self.gripper.state() if self.gripper is not None else {"known": False, "why": "not checked"}
        if not g.get("known"):
            return {"key": "gripper", "title": "Gripper", "ok": None, "text": "unknown", "sub": "Robotiq",
                    "items": [_item("Activated", None, "unknown"), _item("Fault", None, "unknown"), _item("Position", None, "unknown")],
                    "detail": g.get("why", "")}
        act, flt, pos = g["activated"], g["fault"], g["position"]
        ok = bool(act and flt == 0)
        return {"key": "gripper", "title": "Gripper", "ok": ok, "text": "yes" if ok else ("fault" if flt else "not activated"),
                "sub": "Robotiq, position %d of %d" % (pos, GRIPPER_MAX),
                "items": [_item("Activated", act, "yes" if act else "no - activate it on the tablet"),
                          _item("Fault", flt == 0, "none" if flt == 0 else "code %d" % flt),
                          _item("Position", True, "%d of %d (0 open, 255 closed)" % (pos, GRIPPER_MAX))]}

    def _chip_camera(self):
        alive = bool(self.cam.alive())
        d = self.cam.describe()
        f = self.cam.newest()
        usb = str(d.get("usb") or "?")
        usb3 = usb.startswith("3")
        size = "%dx%d" % (f.color.shape[1], f.color.shape[0]) if f is not None else "-"
        items = [_item("Connected", alive, d.get("camera") if alive else (self.cam.error or "not streaming")),
                 _item("USB 3", usb3 if alive else None, ("USB " + usb + ("" if usb3 else " - slow link, 640x480 at 30 fps is what works")) if alive else "-"),
                 _item("Frame rate", alive and self.cam.fps >= 15, "%.1f fps" % self.cam.fps),
                 _item("Depth", bool(d.get("has_depth")), "aligned to colour" if d.get("has_depth") else "colour only"),
                 _item("Picture", f is not None, size)]
        return {"key": "camera", "title": "Camera", "ok": alive, "text": ("yes" if alive else "no") + (" REPLAY" if self.replay else ""),
                "sub": ("%s, %.0f fps" % ("replay" if self.replay else "USB " + usb, self.cam.fps)) if alive else "", "items": items,
                "detail": "REPLAY of saved pictures, not the real camera" if self.replay else ""}

    def _chip_model(self):
        i = self.detector.info()
        if not i["loaded"]:
            return {"key": "model", "title": "Model", "ok": False, "text": "no", "detail": i["error"],
                    "items": [_item("Weights loaded", False, i["error"])]}
        bench = i.get("bench_ms")
        live = self.loop.result().get("ms") or None
        crop = i.get("crop")
        temporary = any(i["name"] == k for k in TEMPORARY_WEIGHTS)
        items = [_item("Weights", True, i["name"]), _item("Classes", True, ", ".join(i["classes"]) or "-"),
                 _item("Crop before detection", None if crop is None else True,
                       ("x0,y0,x1,y1 = %s (%dx%d), masks put back on the full picture" % (crop, crop[2] - crop[0], crop[3] - crop[1]))
                       if crop else "none (full picture)"),
                 _item("Model time (CPU)", None if bench is None else bench <= 300,
                       "-" if bench is None else "%d ms, average of %d frames, imgsz %d" % (bench, i.get("bench_frames", 20), i.get("imgsz", 640))),
                 _item("Live loop time", None, "-" if not live else "%d ms per frame" % live),
                 _item("Confidence", None, str(i.get("conf", "-")))]
        return {"key": "model", "title": "Model", "ok": True, "warn": bool(i["warning"]), "text": "yes",
                "sub": i["name"] + (" (temporary)" if temporary else "") + ("" if bench is None else " - %d ms" % bench),
                "detail": i["warning"], "items": items}

    def _chip_calibration(self):
        ok, c = load_calibration(self.calib_path) if self.calib_path else (False, {})
        if not ok:
            return {"key": "calibration", "title": "Calibration", "ok": False, "text": "no",
                    "sub": "camera -> robot", "items": [_item("Camera to robot", False, "not calibrated yet (stage 3)")]}
        return {"key": "calibration", "title": "Calibration", "ok": True, "text": "yes",
                "sub": ("error %.1f mm" % c["rms_mm"]) if c.get("rms_mm") is not None else "",
                "items": [_item("Camera to robot", True, "saved %s" % (c.get("saved") or "?")),
                          _item("Points", True, str(c.get("points") or "?")),
                          _item("Active TCP when taken", None, c.get("tcp") or "unknown")]}

    # ------------------------------------------------------------------ state
    def state(self):
        f = self.cam.newest()
        det = self.loop.result()
        now = time.time()
        return {"stage": 1, "time": now, "replay": self.replay,
                "chips": [self._chip_robot(), self._chip_gripper(), self._chip_camera(), self._chip_model(),
                          self._chip_calibration()],
                "frame": {"seq": f.seq if f else 0, "age_s": round(now - f.t, 2) if f else None,
                          "width": f.color.shape[1] if f else 0, "height": f.color.shape[0] if f else 0},
                "detections": det, "counts": det.get("counts") or count_tools([]), "detections_age_s": round(now - det["t"], 2) if det["t"] else None,
                "motion": False}

    # ------------------------------------------------------------------ pictures
    def jpeg(self, quality=80):
        import cv2
        f = self.cam.newest()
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
                f = self.cam.wait_new(seq, timeout=2.0)
                if f is None:
                    if not self.cam.alive():
                        return
                    continue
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

    # ------------------------------------------------------------------ web server hooks
    def http_get(self, h, path, query):
        if path == "/api/control/state":
            return h._json(self.state())
        if path == "/control/frame.jpg":
            jpeg = self.jpeg()
            return h._send(200, jpeg, "image/jpeg") if jpeg else h._send(503, "no picture yet", "text/plain")
        if path == "/control/stream.mjpg":
            return self._stream(h)
        return h._send(404, "not found", "text/plain")

    def http_post(self, h, path):
        # Stage 1 has no action: nothing on the page may reach the robot.
        return h._send(404, "not found", "text/plain")

    # ------------------------------------------------------------------ lifecycle
    def shutdown(self):
        for part in (self.loop, self.gripper, self.robot):
            try:
                if part is not None:
                    part.close()
            except Exception:                                      # noqa: BLE001
                pass
