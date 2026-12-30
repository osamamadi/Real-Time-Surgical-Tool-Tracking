"""The small web server (Python standard library only). The pages and a JSON API.

    /            the start menu: Manual, Auto, Collect, Calibration (reads /api/menu/state)
    /manual      the main page: status items, live video with the detected tools, click to pick / put down (control.py)
    /auto        the computer tidies the tools by itself (/api/auto/*)
    /collect     collect training pictures with the USB camera (collect/usb.py)
    /usb         camera check, colour + depth side by side (linked from /collect)

/calib is the camera -> robot calibration page (calib.py; /api/calib/*).
/api/control/* and /control/* belong to the main page (control.py), which also answers /api/arm/*, /api/auto/* and
/api/menu/*. /api/collect/* and /collect/pic belong to /collect, /api/usb/* and /usb/*.jpg to /usb. Anything else is 404.
"""
import json
import os
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import HERE

STATIC = os.path.join(HERE, "static")
PAGES = {"/": "menu.html", "/index.html": "menu.html", "/manual": "control.html", "/auto": "auto.html", "/collect": "collect.html",
         "/usb": "usb.html", "/calib": "calib.html"}
CONTROL_GET = ("/api/control/", "/control/", "/api/calib/", "/api/arm/", "/api/auto/", "/api/menu/")       # control.py answers these
CONTROL_POST = ("/api/control/", "/api/calib/", "/api/arm/", "/api/auto/")
FILES = {"live.css": "text/css", "monitor.css": "text/css",      # live.css + monitor.css: /collect's look
         "menu.js": "application/javascript", "menu.css": "text/css",
         "view.js": "application/javascript",                    # the live picture and its drawing: /manual and /auto
         "control.js": "application/javascript", "control.css": "text/css",
         "auto.js": "application/javascript", "auto.css": "text/css",
         "collect.js": "application/javascript", "collect.css": "text/css",
         "traycollect.js": "application/javascript",                             # /collect "Tray" mode
         "overlap.js": "application/javascript", "overlap.css": "text/css",      # /collect "Overlap" mode
         "usb.js": "application/javascript", "usb.css": "text/css",
         "calib.js": "application/javascript", "calib.css": "text/css"}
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
            try:
                with open(os.path.join(STATIC, name), "rb") as f:
                    data = f.read()
            except FileNotFoundError:
                return self._send(404, "not found", "text/plain")
            self._send(200, data, ctype)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in PAGES:
                return self._file(PAGES[path], "text/html")
            ctl = getattr(engine, "control", None)
            if ctl is not None and path.startswith(CONTROL_GET):
                return ctl.http_get(self, path, self.path.split("?", 1)[1] if "?" in self.path else "")
            if path.startswith("/static/") and path[8:] in FILES and os.path.exists(os.path.join(STATIC, path[8:])):
                return self._file(path[8:], FILES[path[8:]])
            usb = getattr(engine, "usb", None)
            if path == "/usb" and usb is None:
                return self._send(404, "The camera check needs the USB camera (it is not streaming)", "text/plain")
            if path == "/api/usb/state" and usb is not None:
                return self._json(usb.state())
            if path in ("/usb/color.jpg", "/usb/depth.jpg") and usb is not None:
                q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[-1].split("&") if "=" in kv)
                if path == "/usb/color.jpg":
                    jpeg = usb.color_jpeg()
                else:
                    jpeg = usb.depth_jpeg(_int(q.get("lo")) or 300, _int(q.get("hi")) or 700)
                return self._send(200, jpeg, "image/jpeg") if jpeg else self._send(404, "no picture yet", "text/plain")
            ov = getattr(engine, "overlap", None)
            if path == "/api/overlap/state" and ov is not None:
                return self._json(ov.snapshot())
            if path == "/overlap/last.jpg" and ov is not None:
                jpeg = ov.last_jpeg()
                return self._send(200, jpeg, "image/jpeg") if jpeg else self._send(404, "no shot yet", "text/plain")
            tc = getattr(engine, "tray_collector", None)
            if path == "/api/traycollect/state":
                return self._json(tc.snapshot() if tc is not None else {"available": False, "why": "The Tray mode needs the camera, the robot position and a saved HOME position."})
            if path == "/traycollect/last.jpg" and tc is not None:
                jpeg = tc.last_jpeg()
                return self._send(200, jpeg, "image/jpeg") if jpeg else self._send(404, "no picture yet", "text/plain")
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
            self._send(404, "not found", "text/plain")

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            ctl = getattr(engine, "control", None)
            if ctl is not None and path.startswith(CONTROL_POST):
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
            ov = getattr(engine, "overlap", None)
            if path.startswith("/api/overlap/") and ov is not None:
                f = {"capture": ov.capture, "next": ov.next_scene, "skip": ov.skip, "export": ov.export}.get(path[len("/api/overlap/"):])
                if f is None:
                    return self._send(404, "not found", "text/plain")
                ok, err = f()
                return self._json({"ok": ok, "error": "" if ok else err, "message": err if ok else ""})
            tc = getattr(engine, "tray_collector", None)
            if path.startswith("/api/traycollect/") and tc is not None:
                if self.client_address[0] not in LOCAL_ONLY:                      # "go" moves the arm
                    return self._json({"ok": False, "error": "only on the dashboard PC", "message": ""}, 403)
                f = {"go": tc.go, "capture": tc.capture, "export": tc.export, "tool": lambda: tc.toggle(str(body.get("tool")))}.get(path[len("/api/traycollect/"):])
                if f is None:
                    return self._send(404, "not found", "text/plain")
                ok, err = f()
                return self._json({"ok": ok, "error": "" if ok else err, "message": err if ok else ""})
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
            self._send(404, "not found", "text/plain")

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
