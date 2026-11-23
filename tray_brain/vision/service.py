"""SAM 3 as a small local service for the OR dashboard (separate process, vision/.venv).

    .venv\\Scripts\\python service.py                 http://127.0.0.1:8090  (loads SAM 3, ~1 min on CPU)
    .venv\\Scripts\\python service.py --fake          no model (fixed fake masks): for tests / a dry run
    options: --port 8090  --dtype f32|bf16  --modes text,exemplar  --device cpu|cuda

API (localhost only):
    POST /frame?id=<n>     body = one JPEG. Returns at once. Only the LATEST frame waits: a newer one replaces
                           a frame not started yet (counted as dropped). Never blocks the caller.
    GET  /result           the newest finished result (JSON, below) + the service state
    GET  /health           {"state": "loading" | "ready" | "error", "busy", "pending", "dropped", "model", ...}

Result:  {"frame_id", "received", "done", "run_s", "size": [w, h], "model",
          "tools": [{"tool", "type", "score", "polygon": [[u, v]...], "centroid": [u, v], "angle": deg, "box", "source"}]}
          polygon = the largest outline of the mask; angle = main axis of the mask in the picture, degrees, 0 = to the
          right, counter-clockwise positive (picture y points down, so it is flipped), in (-90, 90].
"""
import argparse
import io
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from common import TOOLS, free_ram_gb

MAX_BODY = 8 * 1024 * 1024


def mask_pose(mask):
    """(centroid [u, v], angle deg) of a boolean mask; angle from the principal axis of its pixels."""
    ys, xs = np.nonzero(mask)
    cx, cy = float(xs.mean()), float(ys.mean())
    if len(xs) < 3:
        return [round(cx, 1), round(cy, 1)], 0.0
    cov = np.cov(np.vstack([xs - cx, ys - cy]))
    w, v = np.linalg.eigh(cov)
    ax = v[:, int(np.argmax(w))]
    ang = math.degrees(math.atan2(-ax[1], ax[0]))           # picture y down -> flip to counter-clockwise
    if ang <= -90:
        ang += 180
    elif ang > 90:
        ang -= 180
    return [round(cx, 1), round(cy, 1)], round(ang, 1)


def result_tools(dets):
    """Per tool: class, score, outline(s), centroid, angle (undirected), axis (scissors: rings -> tip), pieces."""
    from sam3_engine import directed_axis, pieces
    out = []
    for d in dets:
        polys = d["polygons"]
        if not polys:
            continue
        poly = max(polys, key=len)
        c, ang = mask_pose(d["_mask"])
        kind = TOOLS[d["tool"]].get("kind", "straight")
        out.append({"tool": d["tool"], "type": TOOLS[d["tool"]]["type"], "score": d["score"], "polygon": poly,
                    "polygons": polys, "centroid": c, "angle": ang, "axis": directed_axis(d["_mask"], kind),
                    "directed": kind == "ring_handle", "pieces": len(pieces(d["_mask"])),
                    "joined": d.get("joined", 1), "box": d["box"], "source": d["source"],
                    "scores": d.get("scores", {d["tool"]: d["score"]}), "unsure_class": d.get("unsure_class", False)})
    return out


def result_on_top(dets):
    """[{"top", "under", "top_i", "under_i"}]: i = index in result_tools(dets) (the same order, outlines only)."""
    from sam3_engine import on_top
    shown = [d for d in dets if d["polygons"]]
    return [{"top": shown[t]["tool"], "under": shown[u]["tool"], "top_i": t, "under_i": u}
            for t, u in on_top(shown, index=True)]


class Service:
    def __init__(self, make_segmenter, modes=("text", "exemplar"), exemplars=None):
        self.make_segmenter, self.modes, self.exemplars = make_segmenter, modes, exemplars or {}
        self.cv = threading.Condition()
        self.state, self.error, self.model = "loading", "", ""
        self.pending = None            # (frame_id, jpeg, received)
        self.busy = None               # frame_id being processed
        self.result = None
        self.dropped = self.done = 0
        self.stop = False
        self.seg = None

    def submit(self, frame_id, jpeg):
        with self.cv:
            if self.pending is not None:
                self.dropped += 1
            self.pending = (frame_id, jpeg, time.time())
            self.cv.notify()
        return self.dropped

    def health(self):
        with self.cv:
            return {"state": self.state, "error": self.error, "model": self.model, "busy": self.busy,
                    "pending": self.pending[0] if self.pending else None, "dropped": self.dropped,
                    "done": self.done, "last_run_s": self.result["run_s"] if self.result else None}

    def latest(self):
        with self.cv:
            return dict(self.result or {}, state=self.state)

    def run(self):
        try:
            self.seg = self.make_segmenter()
            with self.cv:
                self.state, self.model = "ready", self.seg.name
            print("SAM service ready (%s, loaded in %.0f s)" % (self.seg.name, self.seg.load_s), flush=True)
        except Exception as e:                       # noqa: BLE001 - shown on /health and on the dashboard
            with self.cv:
                self.state, self.error = "error", "%s: %s" % (type(e).__name__, e)
            print("SAM service: model failed to load: %s" % self.error, flush=True)
            return
        from PIL import Image
        from sam3_engine import detect
        while True:
            with self.cv:
                while self.pending is None and not self.stop:
                    self.cv.wait(0.5)
                if self.stop:
                    return
                (fid, jpeg, received), self.pending = self.pending, None
                self.busy = fid
            t = time.perf_counter()
            try:
                img = Image.open(io.BytesIO(jpeg)).convert("RGB")
                dets, _ = detect(self.seg, img, self.exemplars, self.modes)
                res = {"frame_id": fid, "received": received, "done": time.time(),
                       "run_s": round(time.perf_counter() - t, 2), "size": [img.width, img.height],
                       "model": self.seg.name, "tools": result_tools(dets), "on_top": result_on_top(dets),
                       "error": ""}
            except Exception as e:                   # noqa: BLE001 - a bad frame must not stop the service
                res = {"frame_id": fid, "received": received, "done": time.time(),
                       "run_s": round(time.perf_counter() - t, 2), "size": None, "model": self.seg.name,
                       "tools": [], "error": "%s: %s" % (type(e).__name__, e)}
            with self.cv:
                self.result, self.busy = res, None
                self.done += 1
            print("frame %s: %.1f s, %s" % (fid, res["run_s"], ", ".join(
                "%s %.2f" % (x["tool"], x["score"]) for x in res["tools"]) or res["error"] or "nothing"), flush=True)


def make_handler(svc):
    class H(BaseHTTPRequestHandler):
        server_version = "sam3-service"

        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            p = urlparse(self.path).path
            if p == "/health":
                return self._json(svc.health())
            if p == "/result":
                return self._json(svc.latest())
            self._json({"error": "not found"}, 404)

        def do_POST(self):
            u = urlparse(self.path)
            if u.path != "/frame":
                return self._json({"error": "not found"}, 404)
            try:
                n = int(self.headers.get("Content-Length") or 0)
                fid = int(parse_qs(u.query).get("id", ["0"])[0])
            except ValueError:
                return self._json({"error": "bad request"}, 400)
            if n <= 0 or n > MAX_BODY:
                return self._json({"error": "bad size"}, 413)
            jpeg = self.rfile.read(n)
            if not jpeg.startswith(b"\xff\xd8"):
                return self._json({"error": "not a JPEG"}, 400)
            self._json({"ok": True, "queued": fid, "dropped": svc.submit(fid, jpeg), "state": svc.state})
    return H


def serve(svc, port=8090, host="127.0.0.1"):
    httpd = ThreadingHTTPServer((host, port), make_handler(svc))
    httpd.daemon_threads = True
    return httpd


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--dtype", default="f32", choices=["f32", "bf16", "f16"])
    ap.add_argument("--device", default=None)
    ap.add_argument("--size", type=int, default=1008, help="SAM input size: 1008 (default), 672, 336")
    ap.add_argument("--modes", default="text,exemplar")
    ap.add_argument("--fake-delay", type=float, default=1.0, help="--fake: seconds per picture")
    a = ap.parse_args(argv)

    from sam3_engine import FakeSegmenter, load_exemplars, load_segmenter
    ex = load_exemplars()

    def make():
        if a.fake:
            return FakeSegmenter(delay=a.fake_delay)
        return load_segmenter(dtype=a.dtype, device=a.device, size=a.size)
    svc = Service(make, tuple(m for m in a.modes.split(",") if m), ex)
    try:
        httpd = serve(svc, a.port)
    except OSError as e:
        print("Port %d busy - is the SAM service already running? (%s)" % (a.port, e))
        return 1
    threading.Thread(target=svc.run, daemon=True, name="sam").start()
    free = free_ram_gb()
    print("SAM service on http://127.0.0.1:%d  (%s; exemplars: %s; free RAM %.1f GB) - loading the model..."
          % (a.port, "fake" if a.fake else a.dtype, ", ".join(ex) or "none", free or -1), flush=True)
    try:
        httpd.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        print("stopping")
    finally:
        svc.stop = True
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
