"""Where the results go: the log (console + CSV files) and the dashboard."""
import csv
import datetime
import http.client
import json
import os
import threading
import time
from urllib.parse import urlparse


class RunLog:
    """One line per frame on the console, plus two CSV files that grow while it runs (flushed every row):

        frames_<time>.csv      one row per frame: time, frame, image, model ms, fps, number of tools, counts
        detections_<time>.csv  one row per detected tool: time, frame, class, confidence, box, distance
    Every console line is also passed to on_line (the dashboard's log panel).
    """
    FRAME_COLS = ["time", "frame", "source", "image", "latency_ms", "fps", "n_detections", "counts", "camera_fps", "dropped"]
    DET_COLS = ["time", "frame", "image", "class_id", "class_name", "conf", "x1", "y1", "x2", "y2", "area_px", "distance_m", "depth_mm"]

    def __init__(self, folder, echo=True, on_line=None):
        self.echo = echo
        self.on_line = on_line
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.frames_path = os.path.join(folder, "frames_%s.csv" % stamp)
        self.dets_path = os.path.join(folder, "detections_%s.csv" % stamp)
        self._f1 = open(self.frames_path, "w", newline="", encoding="utf-8")
        self._f2 = open(self.dets_path, "w", newline="", encoding="utf-8")
        self._w1, self._w2 = csv.writer(self._f1), csv.writer(self._f2)
        self._w1.writerow(self.FRAME_COLS)
        self._w2.writerow(self.DET_COLS)
        self._f1.flush()
        self._f2.flush()

    def info(self, msg):
        line = "%s  %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg)
        if self.echo:
            print(line, flush=True)
        if self.on_line:
            self.on_line(line)

    def frame(self, n, source, image, latency_ms, fps, dets, counts, extra=None):
        extra = extra or {}
        iso = datetime.datetime.now().isoformat(timespec="milliseconds")
        self._w1.writerow([iso, n, source, image, "%.1f" % latency_ms, "%.2f" % fps, len(dets),
                           json.dumps(counts, sort_keys=True), extra.get("camera_fps", ""), extra.get("dropped", "")])
        for d in dets:
            x1, y1, x2, y2 = d["box"]
            self._w2.writerow([iso, n, image, d["class_id"], d["class_name"], "%.3f" % d["conf"],
                               "%.1f" % x1, "%.1f" % y1, "%.1f" % x2, "%.1f" % y2, d.get("area_px", ""),
                               "" if d.get("distance_m") is None else "%.3f" % d["distance_m"],
                               "" if d.get("distance_m") is None else int(round(d["distance_m"] * 1000))])
        self._f1.flush()
        self._f2.flush()
        desc = ", ".join("%d %s" % (c, k) for k, c in sorted(counts.items())) or "nothing"
        dist = [d for d in dets if d.get("distance_m") is not None]
        dtxt = ("  [" + ", ".join("%s %d mm" % (d["class_name"], round(d["distance_m"] * 1000)) for d in dist) + "]") if dist else ""
        cam = ("  | camera %.0f fps, dropped %d" % (extra["camera_fps"], extra["dropped"])) if "camera_fps" in extra else ""
        self.info("frame %d  %s  %s%s  | %.0f ms  %.1f fps%s" % (n, image, desc, dtxt, latency_ms, fps, cam))

    def close(self):
        for f in (self._f1, self._f2):
            try:
                f.close()
            except OSError:
                pass


class DashboardSink:
    """Sends every result to the dashboard (POST /api/vision/ingest) from a background thread.

    The model never waits for the network: submit() just replaces the waiting frame, so a slow or missing
    dashboard makes the page skip frames, never the agent stall. If the dashboard is down the agent keeps
    running and logging, tells you ONCE, and connects again by itself.
    """

    def __init__(self, url, on_state=None):
        u = urlparse(url if "//" in url else "http://" + url)
        self.host, self.port = u.hostname or "127.0.0.1", u.port or 80
        self.url = "http://%s:%d" % (self.host, self.port)
        self.on_state = on_state                    # called with a text when the link goes up / down
        self.ok = None                              # None = not tried yet
        self.conf_all = None                        # "all tools" threshold chosen on the page (None = nothing chosen)
        self.conf_cls = {}                          # per-tool thresholds chosen on the page: {"stick": 0.7}
        self._slot = None
        self._lines = []                            # log lines not yet delivered (kept if the dashboard is away)
        self._cv = threading.Condition()
        self._stop = False
        self._conn = None
        self._t = threading.Thread(target=self._run, name="dashboard-sink", daemon=True)
        self._t.start()

    def add_log(self, line):
        with self._cv:
            self._lines.append(line)
            del self._lines[:-500]                  # never grow without limit

    def submit(self, meta, jpeg):
        with self._cv:
            self._slot = (meta, jpeg)
            self._cv.notify()

    def close(self, flush_timeout=2.0):
        deadline = time.time() + flush_timeout
        while self._slot is not None and time.time() < deadline:
            time.sleep(0.02)
        with self._cv:
            self._stop = True
            self._cv.notify()
        self._t.join(1.0)

    # -- background thread --------------------------------------------------
    def _run(self):
        while True:
            with self._cv:
                while self._slot is None and not self._stop:
                    self._cv.wait()
                if self._slot is None:
                    return
                meta, jpeg = self._slot
                self._slot = None
                lines, self._lines = self._lines, []
            ok = self._post(dict(meta, log=lines), jpeg)
            if not ok:
                with self._cv:
                    self._lines = (lines + self._lines)[-500:]
            self._set_state(ok)
            if self.ok is False:
                time.sleep(1.0)                       # do not hammer a dashboard that is not there

    def _post(self, meta, jpeg):
        body = json.dumps(meta).encode("utf-8")
        mlen = len(body)
        try:
            if self._conn is None:
                self._conn = http.client.HTTPConnection(self.host, self.port, timeout=3)
            self._conn.request("POST", "/api/vision/ingest", body + jpeg,
                               {"Content-Type": "application/octet-stream", "X-Meta-Length": str(mlen)})
            resp = self._conn.getresponse()
            answer = resp.read()
            if resp.status != 200:
                raise OSError("dashboard answered %d" % resp.status)
            try:
                a = json.loads(answer)
                self.conf_all = float(a["conf"]) if a.get("conf") is not None else None
                self.conf_cls = {str(k): float(v) for k, v in (a.get("conf_cls") or {}).items()}
            except (ValueError, TypeError, AttributeError):
                pass                                # an older dashboard without the slider: nothing to apply
            return True
        except (OSError, http.client.HTTPException) as e:
            try:
                self._conn.close()
            except (OSError, AttributeError):
                pass
            self._conn = None
            self._last_error = str(e)
            return False

    def _set_state(self, ok):
        if ok == self.ok:
            return
        first = self.ok is None
        self.ok = ok
        if self.on_state:
            if ok:
                self.on_state("dashboard connected: %s/vision" % self.url)
            else:
                self.on_state("dashboard NOT reachable at %s (%s) - still running and logging, will retry%s"
                              % (self.url, getattr(self, "_last_error", "?"),
                                 "" if not first else ". Start it with: python -m or_dashboard --source sim"))
