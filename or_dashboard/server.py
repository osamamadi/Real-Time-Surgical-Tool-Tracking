"""The small web server (Python standard library only). The app has two pages (plus /usb, the camera check that
/collect links to) and a JSON API.

    /            the control page: status chips, live video with the detected tools (control.py)
    /collect     collect training pictures (collect.py)
    /usb         camera check, colour + depth side by side (linked from /collect)

/api/control/* and /control/* belong to the control page (control.py). /api/collect/* belongs to /collect.
The other /api/<action> routes below are the old main-screen API of the Monitor engine; they answer only when the
engine has that action (the old robot-mode /collect and its tests use them), so the control app answers 404 to them.
"""
import json
import os
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import HERE

STATIC = os.path.join(HERE, "static")
PAGES = {"/": "control.html", "/index.html": "control.html", "/collect": "collect.html", "/usb": "usb.html"}
FILES = {"live.css": "text/css", "monitor.css": "text/css",      # live.css + monitor.css: /collect's look
         "control.js": "application/javascript", "control.css": "text/css",
         "collect.js": "application/javascript", "collect.css": "text/css",
         "usb.js": "application/javascript", "usb.css": "text/css"}
MAX_BODY = 64 * 1024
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

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in PAGES:
                return self._file(PAGES[path], "text/html")
            ctl = getattr(engine, "control", None)
            if ctl is not None and (path.startswith("/api/control/") or path.startswith("/control/")):
                return ctl.http_get(self, path, self.path.split("?", 1)[1] if "?" in self.path else "")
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
            if path == "/api/state" and callable(getattr(engine, "snapshot", None)):
                return self._json(engine.snapshot())
            col = getattr(engine, "collector", None)
            if path == "/collect" and col is None:
                return self._send(404, "Collect data is not available in this mode", "text/plain")
            if path == "/api/collect/state" and col is not None:
                return self._json(col.snapshot())
            if path == "/collect/pic" and col is not None:
                q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[-1].split("&") if "=" in kv)
                jpeg = col.picture(q.get("scene", ""), q.get("shot", ""))
                if jpeg is None:
                    return self._send(404, "no such picture", "text/plain")
                return self._send(200, jpeg, "image/jpeg")
            if path == "/api/engineer" and callable(getattr(engine, "engineer", None)):
                return self._json(engine.engineer())
            if path == "/camera.jpg" and engine.camera:      # the old Eyes picture (robot-mode /collect only)
                jpeg = engine.camera.latest()[0]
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
            ctl = getattr(engine, "control", None)
            if ctl is not None and path.startswith("/api/control/"):
                return ctl.http_post(self, path)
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
            except AttributeError:                                   # this engine has no such action
                return self._send(404, "not found", "text/plain")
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
