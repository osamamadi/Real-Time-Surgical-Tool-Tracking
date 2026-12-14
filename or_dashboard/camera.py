"""The camera picture for the OR screen: the picture of the LAST LOOK, with its time.

The OnRobot Eyes compute box (192.168.1.1) serves images on port 4444 (one JPEG per GET with ?multipart=0).
Found on 18 Nov 2026 (read-only investigation, program stopped):
  * it gives a REAL frame (853 x 480, ~40-46 KB, the camera's outlines on it) only for about one second right
    after Eyes Locate has run; the rest of the time it serves a fixed PLACEHOLDER image (grey mountain icon);
  * the Eyes web page's own live view is the same server without multipart=0 (an MJPEG stream) and only shows
    frames while a vision program runs - which the page starts itself. We never start one.
So: no polling. Right after the last LOCATE of a look the engine calls grab(): a few quick GETs (never during a
LOCATE) until a real frame arrives. That frame stays on screen until the next look. A placeholder is never shown.
"""
import datetime
import hashlib
import threading
import time
import urllib.request

DEFAULT_URL = "http://192.168.1.1:4444/?multipart=0&h=480"
MAX_BYTES = 4 * 1024 * 1024
PLACEHOLDERS = {"132c4e7266c7979c4f0c9e7f6283f4cdd67755af"}   # sha1 of Eyes' "no image" picture (853x480)
NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # the camera is on the robot LAN only


def explain(e):
    """A GET error in plain words: the log and the /collect message say WHY there was no picture."""
    t = str(e).lower()
    if "timed out" in t:
        return "timed out (the Eyes box accepts or ignores the request but does not answer)"
    if "refused" in t or "10061" in t:
        return "connection refused (nothing listens on the Eyes box's image port 4444: its image server is down)"
    if "unreachable" in t or "10051" in t or "10065" in t:
        return "network unreachable (cable / PC address)"
    return str(e)


class CameraFeed:
    def __init__(self, url=DEFAULT_URL, timeout=1.0, log=None, **_old):
        self.url, self.timeout, self.log = url, timeout, log
        self.lock = threading.Lock()
        self.jpeg, self.n, self.taken = None, 0, None      # last REAL frame, its number, its clock time
        self.placeholders = 0
        self.last_error = ""                               # why the last GET gave no real frame ("" = it did)
        self.fetches = []                                  # perf_counter time of the last GETs (tests)

    def start(self):            # kept for the old call sites: there is no background reading any more
        return self

    def close(self):
        pass

    def fetch_once(self):
        """One GET. True only if a REAL frame arrived (a placeholder is counted and ignored)."""
        self.fetches = self.fetches[-50:] + [time.perf_counter()]
        try:
            with NO_PROXY.open(self.url, timeout=self.timeout) as r:
                data = r.read(MAX_BYTES + 1)
        except (OSError, ValueError) as e:
            self.last_error = explain(e)
            if self.log:
                self.log.add("camera picture not available: %s" % e, to_file=False)
            return False
        if len(data) > MAX_BYTES or not data.startswith(b"\xff\xd8"):
            self.last_error = "the camera server answered something that is not a picture"
            return False
        if hashlib.sha1(data).hexdigest() in PLACEHOLDERS:
            self.placeholders += 1
            self.last_error = "the camera server gave its grey placeholder (no real frame)"
            return False
        self.last_error = ""
        with self.lock:
            self.jpeg, self.n, self.taken = data, self.n + 1, datetime.datetime.now().strftime("%H:%M:%S")
        return True

    probe_dir = None          # --probe-clean-url: after each real frame, also save the variants (see probe_variants)
    PROBE = ["?multipart=0&h=480&overlay=0", "?multipart=0&h=480&raw=1", "?multipart=0&h=480&draw=0",
             "?multipart=0&h=480&annotate=0", "?multipart=0&h=480&results=0", "?multipart=0&h=480&image=raw",
             "?multipart=0&raw", "?multipart=0"]

    def probe_variants(self):
        """Clean-URL probe (read-only): right after a REAL frame, GET the same image server with other query strings
        and save what comes back next to the normal frame. Same server, same port, GET only - never another path.
        tray_brain/vision/url_probe_report.py then tells which variant (if any) has no Eyes drawing."""
        import os
        if not self.probe_dir or self.jpeg is None:
            return
        base = self.url.split("?", 1)[0]
        stamp = datetime.datetime.now().strftime("%H%M%S_%f")[:9]
        os.makedirs(self.probe_dir, exist_ok=True)
        with open(os.path.join(self.probe_dir, "%s__normal.jpg" % stamp), "wb") as f:
            f.write(self.jpeg)
        for q in self.PROBE:
            try:
                with NO_PROXY.open(base + q, timeout=self.timeout) as r:
                    data = r.read(MAX_BYTES + 1)
            except (OSError, ValueError) as e:
                data = ("ERROR %s" % e).encode()
            name = "%s__%s.%s" % (stamp, q.lstrip("?").replace("&", "_").replace("=", "-"),
                                  "jpg" if data[:2] == b"\xff\xd8" else "txt")
            with open(os.path.join(self.probe_dir, name), "wb") as f:
                f.write(data[:MAX_BYTES])

    def grab(self, window=1.5, every=0.1):
        """Right after a LOCATE: try for up to `window` seconds to get the real frame. True if one arrived."""
        end = time.monotonic() + window
        while True:
            if self.fetch_once():
                if self.probe_dir:
                    self.probe_variants()
                return True
            if time.monotonic() + every > end:
                return False
            time.sleep(every)

    def latest(self):
        """(jpeg bytes, frame number) of the last real frame, or (None, None)."""
        with self.lock:
            return (self.jpeg, self.n) if self.jpeg is not None else (None, None)

    def page_url(self):
        _, n = self.latest()
        return None if n is None else "/camera.jpg?n=%d" % n
