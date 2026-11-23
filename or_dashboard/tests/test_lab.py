"""Fixes for things found on the real hardware (lab session 17 Nov 2026)."""
import os
import socket
import sys
import threading
import time
import types
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                      # noqa: E402,F401  (puts tray_brain on the path)
from or_dashboard.camera import CameraFeed               # noqa: E402
from or_dashboard.server import Server, exclusive_bind, make_handler   # noqa: E402
from or_dashboard.sources import LookLog, RobotSource    # noqa: E402
from http.server import BaseHTTPRequestHandler           # noqa: E402


class StartsInRobotMode(unittest.TestCase):
    def test_main_starts_and_prints_the_banner_in_robot_mode(self):
        import io
        import socket as _s
        from or_dashboard import __main__ as M
        ports = []
        for _ in range(2):
            x = _s.socket(); x.bind(("127.0.0.1", 0)); ports.append(x.getsockname()[1]); x.close()
        tmp = __import__("tempfile").mkdtemp()
        out, old = io.StringIO(), sys.stdout
        real_serve = M.serve

        class Stop(Exception):
            pass

        def serve(engine, host, port):
            httpd = real_serve(engine, host, port)
            httpd.serve_forever = lambda **kw: (_ for _ in ()).throw(KeyboardInterrupt())
            return httpd
        M.serve = serve
        sys.stdout = out
        try:
            M.main(["--source", "robot", "--robot-ip", "127.0.0.1", "--host", "127.0.0.1", "--port", str(ports[0]),
                    "--robot-port", str(ports[1]), "--dash-port", "1", "--data", tmp])
        finally:
            sys.stdout, M.serve = old, real_serve
        text = out.getvalue()
        self.assertIn("OR dashboard running  (source: robot, mode: monitor)", text)
        self.assertIn("camera picture from:", text)
        self.assertIn("WATCH every 3 s - the robot refuses", text)


class PortsAreExclusive(unittest.TestCase):
    """A sim dashboard kept answering on 8080 while the robot dashboard started 'fine' on the same port
    (Windows SO_REUSEADDR). A second program on a port must now fail at start."""

    def test_second_web_server_on_same_port_fails(self):
        a = Server(("127.0.0.1", 0), BaseHTTPRequestHandler)
        try:
            with self.assertRaises(OSError):
                Server(("127.0.0.1", a.server_address[1]), BaseHTTPRequestHandler).server_close()
        finally:
            a.server_close()

    def test_second_robot_listener_on_same_port_fails(self):
        holder = socket.socket()
        exclusive_bind(holder)
        holder.bind(("127.0.0.1", 0))
        holder.listen(1)
        try:
            with self.assertRaises(OSError):
                RobotSource("127.0.0.1", port=holder.getsockname()[1], dash_port=1, log=LookLog(),
                            bind="127.0.0.1").close()
        finally:
            holder.close()


JPEG = b"\xff\xd8\xff\xe0" + b"fake-jpeg-body" + b"\xff\xd9"


class FakeEyes:
    """Port 4444 of the Eyes compute box: one JPEG per GET."""

    def __init__(self):
        from http.server import ThreadingHTTPServer
        outer = self
        self.body, self.paths = JPEG, []

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                outer.paths.append(self.path)
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(outer.body)))
                self.end_headers()
                self.wfile.write(outer.body)

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.url = "http://127.0.0.1:%d/?multipart=0&h=480" % self.httpd.server_address[1]

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()


class CameraPicture(unittest.TestCase):
    """Eyes serves a JPEG at :4444/?multipart=0&h=480 (lab, 17 Nov). The dashboard fetches it and serves it at
    /camera.jpg; state.image points there while frames are fresh, and is null (black panel) otherwise."""

    def setUp(self):
        self.eyes = FakeEyes()

    def tearDown(self):
        self.eyes.close()

    def test_clean_url_probe_saves_variants_get_only_same_path(self):
        import shutil
        import tempfile
        d = tempfile.mkdtemp()
        try:
            cam = CameraFeed(self.eyes.url)
            cam.probe_dir = d
            self.assertTrue(cam.grab())
            files = sorted(os.listdir(d))
            self.assertEqual(len(files), 1 + len(CameraFeed.PROBE))
            self.assertTrue(any(f.endswith("__normal.jpg") for f in files))
            self.assertTrue(all(p.startswith("/?") for p in self.eyes.paths))     # same path, only the query differs
            self.assertEqual(len(self.eyes.paths), 1 + len(CameraFeed.PROBE))
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_fetch_and_page_url(self):
        cam = CameraFeed(self.eyes.url)
        self.assertIsNone(cam.page_url())                 # nothing yet: black panel
        self.assertTrue(cam.fetch_once())
        self.assertEqual(cam.latest(), (JPEG, 1))
        self.assertEqual(cam.page_url(), "/camera.jpg?n=1")
        self.assertEqual(self.eyes.paths, ["/?multipart=0&h=480"])   # GET only, the tablet's own address

    def test_the_eyes_placeholder_is_never_a_picture(self):
        import hashlib
        from or_dashboard import camera as CAM
        CAM.PLACEHOLDERS.add(hashlib.sha1(JPEG).hexdigest())
        try:
            cam = CameraFeed(self.eyes.url)
            self.assertFalse(cam.fetch_once())
            self.assertEqual((cam.latest(), cam.page_url(), cam.placeholders), ((None, None), None, 1))
        finally:
            CAM.PLACEHOLDERS.discard(hashlib.sha1(JPEG).hexdigest())

    def test_camera_down_or_not_a_jpeg(self):
        self.eyes.body = b"<html>error</html>"
        cam = CameraFeed(self.eyes.url)
        self.assertFalse(cam.fetch_once())
        self.assertIsNone(cam.page_url())
        dead = CameraFeed("http://127.0.0.1:1/", timeout=0.5)
        self.assertFalse(dead.fetch_once())

    def test_served_by_the_dashboard(self):
        cam = CameraFeed(self.eyes.url)
        engine = types.SimpleNamespace(camera=cam)
        httpd = Server(("127.0.0.1", 0), make_handler(engine))
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        base = "http://127.0.0.1:%d" % httpd.server_address[1]
        try:
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(base + "/camera.jpg", timeout=2)
            self.assertEqual(e.exception.code, 503)        # no frame yet
            cam.fetch_once()
            with urllib.request.urlopen(base + "/camera.jpg?n=1", timeout=2) as r:
                self.assertEqual(r.headers["Content-Type"], "image/jpeg")
                self.assertEqual(r.read(), JPEG)
        finally:
            httpd.shutdown()
            httpd.server_close()

    def test_grab_after_a_look_keeps_the_last_real_picture(self):
        cam = CameraFeed(self.eyes.url)
        self.assertTrue(cam.grab(window=0.5))
        self.assertRegex(cam.taken, r"^\d\d:\d\d:\d\d$")
        self.eyes.body = b"<html>down</html>"           # later the camera has nothing: the last picture stays
        self.assertFalse(cam.grab(window=0.3))
        self.assertEqual(cam.latest(), (JPEG, 1))


if __name__ == "__main__":
    unittest.main()
