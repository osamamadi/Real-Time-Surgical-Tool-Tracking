"""The small web server (Python standard library only). It serves three pages and a JSON API.

    /            the live OR screen (during the run and, on the same screen, the end count)
    /kit         the kit-list editor
    /engineer    the numbers (not linked from the OR screen)
    /vision      the live vision feed (annotated video + detections + log from vision_agent/, see vision_hub.py)

The pages ask /api/state about once per second. Answers and Confirm POST to /api/<action>.
There is no start, pause or auto-look action: the dashboard is always looking while the robot is ready.
"""
import json
import os
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import HERE

STATIC = os.path.join(HERE, "static")
PAGES = {"/": "or.html", "/index.html": "or.html", "/kit": "kit.html", "/engineer": "engineer.html",
         "/collect": "collect.html", "/vision": "vision.html", "/usb": "usb.html"}
FILES = {"or.css": "text/css", "live.css": "text/css", "live.js": "application/javascript", "kit.js": "application/javascript",
         "engineer.js": "application/javascript", "draw.js": "application/javascript",
         "map.js": "application/javascript", "monitor.js": "application/javascript", "monitor.css": "text/css",
         "collect.js": "application/javascript", "collect.css": "text/css",
         "vision.js": "application/javascript", "vision.css": "text/css", "usb.js": "application/javascript",
         "usb.css": "text/css"}
MAX_BODY = 64 * 1024
MAX_FRAME = 8 * 1024 * 1024         # one vision frame: JSON + JPEG
LOCAL_ONLY = ("127.0.0.1", "::1", "::ffff:127.0.0.1")


def make_handler(engine):
    class Handler(BaseHTTPRequestHandler):
        server_version = "or_dashboard"

        def log_message(self, fmt, *args):      # keep the console quiet: one line per POST only
            if self.command == "POST":
                print("  %s %s" % (self.command, self.path))

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype + ("; charset=utf-8" if not ctype.startswith("image") else ""))
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj))

        def _file(self, name, ctype):
            with open(os.path.join(STATIC, name), "rb") as f:
                self._send(200, f.read(), ctype)

        def _stream(self, vision):
            """Motion-JPEG: one long response, a new picture each time the agent sends a frame."""
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            seq = -1
            try:
                while True:
                    jpeg, seq2 = vision.wait_next(seq, timeout=2.0)
                    if seq2 == seq or jpeg is None:
                        continue                    # nothing new yet; wait again (a closed page ends the write below)
                    seq = seq2
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionError, OSError):
                pass                                # the page was closed

        def _ingest(self, vision):
            """Agent -> dashboard. Body = <X-Meta-Length bytes of JSON> + <JPEG>. This PC only."""
            if self.client_address[0] not in LOCAL_ONLY:
                return self._json({"ok": False, "error": "vision ingest is for this PC only"}, 403)
            try:
                n = int(self.headers.get("Content-Length") or 0)
                m = int(self.headers.get("X-Meta-Length") or 0)
            except ValueError:
                return self._json({"ok": False, "error": "bad request"}, 400)
            if n <= 0 or n > MAX_FRAME or not 0 <= m <= n:
                return self._json({"ok": False, "error": "bad size"}, 413 if n > MAX_FRAME else 400)
            body = self.rfile.read(n)
            try:
                meta = json.loads(body[:m] or b"{}")
            except ValueError:
                return self._json({"ok": False, "error": "bad json"}, 400)
            jpeg = body[m:]
            if jpeg and jpeg[:2] != b"\xff\xd8":
                return self._json({"ok": False, "error": "not a jpeg"}, 400)
            vision.ingest(meta, jpeg or None)
            self._json({"ok": True, "error": "", "conf": vision.conf, "conf_cls": vision.conf_cls})   # the agent applies the page's sliders

        def _vision_conf(self, vision):
            """Page -> dashboard: {"conf": 0.8} (all tools) or {"class": "stick", "conf": 0.7}. This PC only (the page on a LAN screen can look, not steer)."""
            if self.client_address[0] not in LOCAL_ONLY:
                return self._json({"ok": False, "error": "the threshold can be changed from this PC only"}, 403)
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                n = 0
            if not 0 < n <= MAX_BODY:
                return self._json({"ok": False, "error": "bad request"}, 400)
            try:
                body = json.loads(self.rfile.read(n))
                body = body if isinstance(body, dict) else {}
                value = vision.set_conf(body.get("conf"), body.get("class"))
            except ValueError as e:
                return self._json({"ok": False, "error": "conf must be a number" if "number" in str(e) else str(e)}, 400)
            self._json({"ok": True, "error": "", "conf": value, "conf_cls": vision.conf_cls})

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in PAGES:
                page = getattr(engine, "page", None) if path in ("/", "/index.html") else None
                return self._file(page or PAGES[path], "text/html")
            if path.startswith("/static/") and path[8:] in FILES and os.path.exists(os.path.join(STATIC, path[8:])):
                return self._file(path[8:], FILES[path[8:]])
            usb = getattr(engine, "usb", None)
            if path == "/usb" and usb is None:
                return self._send(404, "The USB camera page needs  --source usb", "text/plain")
            if path == "/api/usb/state" and usb is not None:
                return self._json(usb.state())
            if path in ("/usb/color.jpg", "/usb/depth.jpg") and usb is not None:
                q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[-1].split("&") if "=" in kv)
                if path == "/usb/color.jpg":
                    jpeg = usb.color_jpeg()
                else:
                    jpeg = usb.depth_jpeg(_int(q.get("lo")) or 300, _int(q.get("hi")) or 700)
                return self._send(200, jpeg, "image/jpeg") if jpeg else self._send(404, "no picture yet", "text/plain")
            if path == "/api/state":
                return self._json(engine.snapshot())
            col = getattr(engine, "collector", None)
            if path == "/collect" and col is None:
                return self._send(404, "Collect data needs the main screen with the robot (--source robot)", "text/plain")
            if path == "/api/collect/state" and col is not None:
                return self._json(col.snapshot())
            if path == "/collect/pic" and col is not None:
                q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[-1].split("&") if "=" in kv)
                jpeg = col.picture(q.get("scene", ""), q.get("shot", ""))
                if jpeg is None:
                    return self._send(404, "no such picture", "text/plain")
                return self._send(200, jpeg, "image/jpeg")
            vision = getattr(engine, "vision", None)
            if path == "/api/vision/state" and vision is not None:
                after = self.path.split("after=", 1)[1].split("&", 1)[0] if "after=" in self.path else None
                return self._json(vision.snapshot(_int(after)))
            if path == "/vision/frame.jpg" and vision is not None:
                jpeg = vision.latest()[0]
                if jpeg is None:
                    return self._send(503, "no vision frame yet", "text/plain")
                return self._send(200, jpeg, "image/jpeg")
            if path == "/vision/stream.mjpg" and vision is not None:
                return self._stream(vision)
            if path == "/api/engineer":
                return self._json(engine.engineer())
            if path == "/camera.jpg":                # the newest camera frame; the screens never reach the camera
                jpeg = engine.camera.latest()[0] if engine.camera else None
                if jpeg is None:
                    return self._send(503, "no camera picture", "text/plain")
                return self._send(200, jpeg, "image/jpeg")
            if path == "/sam.jpg":                   # the exact picture SAM 3 used (kept by the SAM client)
                sam = getattr(engine, "sam", None)
                fid = _int(self.path.split("f=", 1)[1].split("&", 1)[0]) if "f=" in self.path else None
                jpeg = sam.frame(fid) if sam is not None and fid is not None else None
                if jpeg is None:
                    return self._send(404, "no such picture", "text/plain")
                return self._send(200, jpeg, "image/jpeg")
            self._send(404, "not found", "text/plain")

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == "/api/vision/ingest" and getattr(engine, "vision", None) is not None:
                return self._ingest(engine.vision)
            if path == "/api/vision/conf" and getattr(engine, "vision", None) is not None:
                return self._vision_conf(engine.vision)
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                n = 0
            if n > MAX_BODY:
                return self._json({"ok": False, "error": "request too large"}, 413)
            try:
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
            except ValueError:
                return self._json({"ok": False, "error": "bad request"}, 400)
            if not isinstance(body, dict):
                body = {}
            actions = {
                "/api/look": lambda: engine.look_now(),
                "/api/answer": lambda: engine.answer(str(body.get("id", "")), str(body.get("answer", ""))),
                "/api/confirm": lambda: engine.confirm(str(body.get("who", "")), bool(body.get("force")),
                                                      str(body.get("note", ""))),
                "/api/recount": lambda: engine.recount(),
                "/api/abandon": lambda: engine.abandon(),
                "/api/kit": lambda: engine.set_kit(body.get("kit")),
                "/api/tray": lambda: engine.set_tray(body.get("tray") or {}),
                # real robot: Look / Removed start a countdown; the arm moves only when it ends (Cancel stops it)
                "/api/press": lambda: engine.press(str(body.get("kind", "")), _int(body.get("id"))),
                "/api/cancel": lambda: engine.cancel(),
                "/api/mode": lambda: engine.set_mode(str(body.get("mode", ""))),
                "/api/start": lambda: engine.start(),          # monitor mode
                "/api/stop": lambda: engine.stop(),
                "/api/grab": lambda: engine.grab(),            # monitor: the one arm action (HOVER, 2 s, HOME)
                "/api/auto/on": lambda: engine.auto_on(),      # monitor: AUTO toggle
                "/api/auto/off": lambda: engine.auto_off_(),
                "/api/newtray": lambda: engine.new_tray(),
                "/api/source": lambda: engine.set_source(str(body.get("source", ""))),   # Eyes | SAM | Both
                "/api/sam/shot": lambda: engine.sam_shot(),    # one-shot SAM on the picture on screen (shown only)
                "/api/sam/close": lambda: engine.sam_close(),
                "/api/picture": lambda: engine.open_picture(str(body.get("key", ""))),   # offline saved pictures
                "/api/calib/point": lambda: engine.calib_point(_int(body.get("id")), float(body.get("u", -1)),
                                                               float(body.get("v", -1)), body.get("image")),
                "/api/calib/save": lambda: engine.calib_save(),
                "/api/calib/clear": lambda: engine.calib_clear(),
                "/api/shape": lambda: engine.set_shape(body.get("type"), body.get("shape") or {}),
            }
            col = getattr(engine, "collector", None)
            if path.startswith("/api/collect/") and col is not None:
                acts = {"start": col.start, "stop": col.stop, "ready": col.ready, "skip": col.skip, "pause": col.pause,
                        "undo": col.undo, "redo0": col.redo_step0, "keep": lambda: col.keep_same(True), "discard": lambda: col.keep_same(False),
                        "target": lambda: col.set_target(str(body.get("category", "")), body.get("n"))}
                if hasattr(col, "set_crop"):                         # the USB camera: the tray area is drawn on the page
                    acts["crop"] = lambda: col.set_crop(body.get("x0"), body.get("y0"), body.get("x1"), body.get("y1"))
                    acts["redo_crop"] = col.redo_crop
                f = acts.get(path[len("/api/collect/"):])
                if f is None:
                    return self._send(404, "not found", "text/plain")
                try:
                    ok, err = f()
                except (TypeError, ValueError):
                    ok, err = False, "bad request"
                return self._json({"ok": ok, "error": err})
            fn = actions.get(path)
            needs = {"/api/start": "start", "/api/stop": "stop", "/api/grab": "grab", "/api/auto/on": "auto_on", "/api/auto/off": "auto_off_",
                     "/api/newtray": "new_tray", "/api/source": "set_source", "/api/press": "press",
                     "/api/sam/shot": "sam_shot", "/api/sam/close": "sam_close", "/api/picture": "open_picture", "/api/cancel": "cancel",
                     "/api/mode": "set_mode", "/api/answer": "answer", "/api/confirm": "confirm",
                     "/api/look": "look_now", "/api/recount": "recount", "/api/abandon": "abandon"}
            if fn is None or not callable(getattr(engine, needs.get(path, "snapshot"), None)):
                return self._send(404, "not found", "text/plain")     # not an action of this mode
            try:
                ok, err = fn()
            except (TypeError, ValueError):
                ok, err = False, "bad request"
            self._json({"ok": ok, "error": err})

    return Handler


def _int(v):
    try:
        return int(v) if v is not None and v != "" else None
    except (TypeError, ValueError):
        return None


def exclusive_bind(sock):
    """Make a listening socket fail if another program already holds the port.
    On Windows SO_REUSEADDR lets a second program bind the same port silently (seen in the lab: a sim
    dashboard kept answering on 8080 while the robot one started without error), so use
    SO_EXCLUSIVEADDRUSE there. Elsewhere SO_REUSEADDR only allows a quick restart and is kept."""
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    else:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)


class Server(ThreadingHTTPServer):
    allow_reuse_address = False         # set by exclusive_bind instead
    daemon_threads = True

    def server_bind(self):
        exclusive_bind(self.socket)
        super().server_bind()


def serve(engine, host="0.0.0.0", port=8080):
    httpd = Server((host, port), make_handler(engine))
    httpd.daemon_threads = True
    return httpd
