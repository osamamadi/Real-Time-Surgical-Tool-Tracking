"""Talks to the SAM 3 service (tray_brain/vision/service.py, http://127.0.0.1:8090). Standard library only.

The dashboard never waits for SAM: submit() only stores the picture; one background thread sends the newest
picture and asks for the newest result about twice a second. If the service is not running the state is "off",
while it loads its model "loading"; Eyes and the count go on either way.

FrameLog: every camera picture of a run + what Eyes saw, and the SAM result when it comes (our dataset):
    or_dashboard/data/frames/<run>/look_0001.jpg + look_0001.json
"""
import collections
import json
import os
import threading
import time
import urllib.error
import urllib.request

DEFAULT_URL = "http://127.0.0.1:8090"
KEEP = 30                 # pictures kept in memory (so the screen can show the exact picture SAM used)
STALE = 60.0              # a picture SAM has not answered for this long -> "SAM slow": the count uses Eyes
NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))
WORD = {"off": "SAM off", "loading": "SAM loading...", "ready": "SAM ready", "error": "SAM error",
        "slow": "SAM slow"}


class SamClient:
    def __init__(self, url=DEFAULT_URL, every=0.5, timeout=1.0, stale=STALE):
        self.url, self.every, self.timeout, self.stale = url.rstrip("/"), every, timeout, stale
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.frames = collections.OrderedDict()     # frame_id -> {"jpeg", "taken"}
        self.pending = None                         # frame_id not sent yet
        self.state, self.error = "off", ""
        self.result = None                          # newest result whose frame we still know
        self.taken_id = None                        # newest result handed to the monitor
        self.waiting_since = None                   # oldest unanswered picture (monotonic)
        self.stop_ev = threading.Event()
        self.thread = None

    # -------------------------------------------------------------- the monitor's side (never blocks)
    def start(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name="sam-client")
        self.thread.start()
        return self

    def close(self):
        self.stop_ev.set()
        self.wake.set()

    def submit(self, frame_id, jpeg, taken=None):
        with self.lock:
            self.frames[frame_id] = {"jpeg": jpeg, "taken": taken or time.time()}
            while len(self.frames) > KEEP:
                self.frames.popitem(last=False)
            self.pending = frame_id                 # an older picture not sent yet is simply skipped
            if self.waiting_since is None:
                self.waiting_since = time.monotonic()
        self.wake.set()

    def frame(self, frame_id):
        with self.lock:
            f = self.frames.get(frame_id)
            return f["jpeg"] if f else None

    def live(self):
        """True when SAM results may drive the count (ready and not stuck)."""
        return self.status()["state"] == "ready"

    def status(self):
        with self.lock:
            st = self.state
            if st == "ready" and self.waiting_since is not None and time.monotonic() - self.waiting_since > self.stale:
                st = "slow"
            r = self.result
            age = None
            if r is not None:
                f = self.frames.get(r["frame_id"])
                age = round(time.time() - f["taken"], 1) if f else None
            return {"state": st, "word": WORD.get(st, st), "error": self.error,
                    "run_s": r.get("run_s") if r else None, "frame": r["frame_id"] if r else None,
                    "age_s": age}

    def take_new(self):
        """The newest result not handed out yet (or None)."""
        with self.lock:
            r = self.result
            if r is None or r["frame_id"] == self.taken_id:
                return None
            self.taken_id = r["frame_id"]
            return r

    def latest(self):
        with self.lock:
            return self.result

    def reset(self):
        """New run: forget results of the last one (the frame numbers start again)."""
        with self.lock:
            self.frames.clear()
            self.pending, self.result, self.taken_id, self.waiting_since = None, None, None, None

    # -------------------------------------------------------------- background thread
    def _http(self, path, data=None):
        req = urllib.request.Request(self.url + path, data=data, method="POST" if data is not None else "GET",
                                     headers={"Content-Type": "image/jpeg"} if data is not None else {})
        with NO_PROXY.open(req, timeout=self.timeout) as r:
            return json.loads(r.read(1024 * 1024).decode("utf-8"))

    def _loop(self):
        while not self.stop_ev.is_set():
            self.wake.wait(self.every)
            self.wake.clear()
            if self.stop_ev.is_set():
                return
            fid = jpeg = None
            try:
                with self.lock:
                    fid = self.pending
                    jpeg = self.frames[fid]["jpeg"] if fid in self.frames else None
                    self.pending = None
                if jpeg is not None:
                    self._http("/frame?id=%d" % fid, jpeg)
                res = self._http("/result")
            except (OSError, ValueError) as e:
                with self.lock:
                    if fid is not None and jpeg is not None and self.pending is None:
                        self.pending = fid            # not sent: try again when the service is back
                    self.state, self.error = "off", str(e)[:120]
                continue
            with self.lock:
                self.state, self.error = res.get("state", "off"), res.get("error", "") or ""
                if "frame_id" in res and res["frame_id"] in self.frames and \
                        (self.result is None or res["frame_id"] != self.result["frame_id"]):
                    self.result = res
                    newer = [k for k in self.frames if k > res["frame_id"]]
                    self.waiting_since = time.monotonic() if newer else None


class FrameLog:
    """One folder per run: look_NNNN.jpg + .json (time, view, Eyes items; SAM result + fusion added later)."""

    def __init__(self, root):
        self.root = root
        self.dir = None

    def new_run(self, name):
        self.dir = os.path.join(self.root, name)
        os.makedirs(self.dir, exist_ok=True)

    def _path(self, n, ext):
        return os.path.join(self.dir, "look_%04d.%s" % (n, ext))

    def frame(self, n, jpeg, eyes, view):
        if self.dir is None:
            return
        try:
            with open(self._path(n, "jpg"), "wb") as f:
                f.write(jpeg)
            # "picture": Eyes draws its detections into the picture. Provisional tag from Eyes' list (the dashboard
            # cannot decode JPEGs); tray_brain/vision/eyes_vs_sam.py re-tags from the pixels ("picture_tag_from").
            self._write(n, {"look": n, "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "view": view, "image": "look_%04d.jpg" % n,
                            "picture": "eyes_drawing" if eyes else "clean", "picture_tag_from": "eyes_list",
                            "eyes": [{"type": d.type, "x": round(d.x, 1), "y": round(d.y, 1), "z": round(d.z, 2),
                                      "yaw": round(d.yaw, 1)} for d in eyes], "sam": None, "fusion": None})
        except OSError:
            pass                                       # the dataset must never stop the count

    def sam(self, n, result, fusion_rows, poses=None, accuracy=None, on_top=None):
        if self.dir is None:
            return
        try:
            with open(self._path(n, "json"), "r", encoding="utf-8") as f:
                meta = json.load(f)
        except (OSError, ValueError):
            return
        meta["sam"] = {k: result.get(k) for k in ("run_s", "model", "size", "tools", "on_top", "error")}
        meta["sam_poses"], meta["accuracy"], meta["on_top"] = poses, accuracy, on_top
        meta["fusion"] = [{"type": r["type"], "verdict": r["verdict"],
                           "sam_tool": r["sam"]["tool"] if r["sam"] else None,
                           "sam_score": r["sam"]["score"] if r["sam"] else None} for r in fusion_rows]
        self._write(n, meta)

    def _write(self, n, meta):
        p = self._path(n, "json")
        with open(p + ".tmp", "w", encoding="utf-8") as f:
            json.dump(meta, f)
        os.replace(p + ".tmp", p)
