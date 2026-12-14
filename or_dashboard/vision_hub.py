"""Live vision feed: where the vision agent (vision_agent/, its own process) puts its annotated video, its
detections / counts and its log. Python standard library only, like the rest of the dashboard.

The agent POSTs every frame to /api/vision/ingest. The /vision page shows the newest one:

    /vision                  the page
    /vision/stream.mjpg      the annotated video (Motion-JPEG, any <img> shows it)
    /vision/frame.jpg        the newest annotated frame as one picture
    /api/vision/state        JSON: agent status, detections, counts, last log lines
    POST /api/vision/ingest  agent -> dashboard (this PC only, see server.py); the answer carries the confidence
                             threshold the page's slider is set to
    POST /api/vision/conf    page -> dashboard: the sliders (this PC only): {"conf": 0.8} = every tool,
                             {"class": "stick", "conf": 0.7} = that tool only

Nothing here touches the robot, the brain or the SQLite file: the vision feed is watching only.
"""
import math
import threading
import time
from collections import deque

STALE_AFTER = 5.0          # seconds without a frame -> the page says the agent stopped
LOG_LINES = 200
CONF_MIN, CONF_MAX = 0.05, 0.95      # the slider's range (the model runs at exactly the chosen value)


class VisionHub:
    def __init__(self, log_lines=LOG_LINES):
        self._cv = threading.Condition()
        self._jpeg = None
        self._seq = 0                       # counts every frame received (the MJPEG stream waits on it)
        self._meta = {}                     # the agent's last JSON (status, detections, counts)
        self._t = None                      # time.time() of the last frame
        self._log = deque(maxlen=log_lines)
        self._log_n = 0                     # total log lines ever received (the page asks "after n")
        self._rate = 0.0                    # frames per second really arriving here (smoothed)
        self._delay_ms = None               # now - the moment the camera took the frame (same PC, same clock)
        self._conf = None                   # "all tools" threshold chosen on the page (None = the agent keeps its own)
        self._conf_cls = {}                 # per-tool thresholds chosen on the page (they win over the "all tools" one)

    # ---- agent -> dashboard -------------------------------------------------
    def ingest(self, meta, jpeg):
        """meta: dict from the agent. Its "log" key is a list of new log lines (strings)."""
        if not isinstance(meta, dict):
            meta = {}
        lines = meta.pop("log", None) or []
        with self._cv:
            for line in lines[:50]:
                self._log.append(str(line)[:400])
                self._log_n += 1
            if jpeg:
                self._jpeg = jpeg
            self._meta = meta
            now = time.time()
            if self._t is not None and now - self._t < 5:
                inst = 1.0 / max(1e-6, now - self._t)
                self._rate = inst if not self._rate else 0.8 * self._rate + 0.2 * inst
            else:
                self._rate = 0.0
            taken = (meta.get("info") or {}).get("t")
            self._delay_ms = round((now - taken) * 1000) if isinstance(taken, (int, float)) and 0 <= now - taken < 60 else None
            self._t = now
            self._seq += 1
            self._cv.notify_all()

    # ---- the page's confidence slider ----------------------------------------
    @property
    def conf(self):
        return self._conf

    @property
    def conf_cls(self):
        with self._cv:
            return dict(self._conf_cls)

    def known_classes(self):
        """The tool names the agent reported (empty before the first frame)."""
        info = self._meta.get("info") or {}
        return [c.get("name") for c in info.get("classes") or [] if isinstance(c, dict) and c.get("name")]

    def set_conf(self, value, cls=None):
        """Set a threshold (clamped to CONF_MIN..CONF_MAX, rounded to 0.01) and return the value kept.
        cls=None: every tool (this also clears the per-tool values). cls="stick": that tool only.
        ValueError if the value is not a number or the tool is not one the agent reported."""
        try:
            v = float(value)
        except (TypeError, ValueError):
            raise ValueError("not a number")
        if not math.isfinite(v):
            raise ValueError("not a number")
        v = round(min(CONF_MAX, max(CONF_MIN, v)), 2)
        with self._cv:
            if cls is None:
                self._conf = v
                self._conf_cls = {}
            else:
                known = self.known_classes()
                if not isinstance(cls, str) or (known and cls not in known) or (not known and not 0 < len(cls) <= 40):
                    raise ValueError("unknown tool")
                if len(self._conf_cls) >= 32 and cls not in self._conf_cls:
                    raise ValueError("too many tools")
                self._conf_cls[cls] = v
            return v

    # ---- dashboard -> pages --------------------------------------------------
    def latest(self):
        with self._cv:
            return self._jpeg, self._seq

    def wait_next(self, seq, timeout=2.0):
        """Block until a frame newer than `seq` arrives (or the timeout). Returns (jpeg, seq)."""
        with self._cv:
            if self._seq == seq:
                self._cv.wait(timeout)
            return self._jpeg, self._seq

    def snapshot(self, log_after=None):
        with self._cv:
            age = None if self._t is None else round(time.time() - self._t, 2)
            out = dict(self._meta)
            out["connected"] = age is not None and age <= STALE_AFTER
            out["age"] = age
            out["frame_seq"] = self._seq
            out["ingest_fps"] = round(self._rate, 1) if age is not None and age <= STALE_AFTER else 0.0
            out["delay_ms"] = self._delay_ms
            out["conf_set"] = self._conf
            out["conf_cls"] = dict(self._conf_cls)
            out["has_frame"] = self._jpeg is not None
            lines = list(self._log)
            if log_after is not None:                # only the lines the page has not seen
                new = max(0, min(len(lines), self._log_n - int(log_after)))
                lines = lines[len(lines) - new:] if new else []
            out["log"] = lines
            out["log_n"] = self._log_n
            return out
