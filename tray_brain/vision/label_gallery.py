"""STEP 1c - the AUTO-ACCEPT gallery: every SAM 3 pre-label as a thumbnail with its masks. Green = auto-accepted, red = needs review.

    .venv\\Scripts\\python label_gallery.py          opens http://127.0.0.1:8096 in the browser
    options: --raw DIR   --port 8096   --no-browser   --threshold 0.6

Click a thumbnail to flip it (green -> red "needs review", or red -> green "accept as it is"). The slider changes the score
threshold (every score must be >= it). The header counts how many pictures still need review. [Save green pictures] writes
the accepted ones to reviewed/ (auto_accepted); pictures you flipped to red are taken back. Your choices (threshold + flips)
are saved at once in dataset/labelling/<day>/auto_accept.json, so closing the page loses nothing.
Local only: the server listens on 127.0.0.1.
"""
import argparse
import json
import os
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from auto_accept import apply, load_state, save_state, units
from common import HERE, load_json
from label_common import DEFAULT_RAW, pic_file, prelabel_path

PAGE = os.path.join(HERE, "label_gallery.html")
COLORS = {"stick": (255, 160, 40), "scissors": (60, 60, 240), "round box": (60, 200, 60),               # BGR
          "scissors_large": (30, 120, 255), "scissors_small": (200, 60, 200), "tweezers": (230, 230, 40),
          "gauze_ball": (235, 235, 235), "dressing_pack": (140, 190, 235), "sterile_wrap_blue": (220, 120, 40)}
THUMB_W = 480


def render(raw, scene, shot, width=THUMB_W):
    """JPEG bytes: the picture with SAM's masks (filled, outlined) and 'tool score' labels; '*' = on top."""
    img = cv2.imread(os.path.join(raw, scene, pic_file(raw, scene, shot)))
    pre = load_json(prelabel_path(raw, scene, shot), {"detections": []})
    over = img.copy()
    for d in pre["detections"]:
        col = COLORS.get(d["tool"], (200, 200, 200))
        for p in d["polygons"]:
            pts = np.array(p, np.int32)
            cv2.fillPoly(over, [pts], col)
    img = cv2.addWeighted(over, 0.35, img, 0.65, 0)
    for d in pre["detections"]:
        col = COLORS.get(d["tool"], (200, 200, 200))
        for p in d["polygons"]:
            cv2.polylines(img, [np.array(p, np.int32)], True, col, 2)
        if d.get("box"):
            x, y = d["box"][0], max(18, d["box"][1] - 5)
            txt = "%s %.2f%s%s" % (d["tool"], d["score"], "*" if d.get("on_top") else "", " ?" if d.get("unsure_class") else "")
            cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    if width and img.shape[1] != width:
        img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()


class Gallery:
    def __init__(self, raw, threshold=None):
        self.raw = raw
        self.lock = threading.Lock()
        self.cache = {}
        if threshold is not None:
            self.set_threshold(threshold)

    def state(self):
        res = units(self.raw)
        return {"threshold": res["threshold"], "counts": res["counts"], "units": res["units"]}

    def set_threshold(self, value):
        value = float(value)
        if not 0.0 <= value <= 1.0:
            raise ValueError("threshold must be between 0 and 1")
        with self.lock:
            st = load_state(self.raw)
            st["threshold"] = round(value, 3)
            save_state(self.raw, st)
        return self.state()

    def flip(self, key):
        """green <-> red. The flip is stored as an override only while it differs from the automatic verdict."""
        with self.lock:
            cur = next((u for u in units(self.raw)["units"] if u["key"] == key), None)
            if cur is None:
                raise ValueError("unknown picture")
            if cur["human_reviewed"]:
                raise ValueError("a human already reviewed this picture in the label tool - flip it there")
            want = "review" if cur["final"] == "accept" else "accept"
            st = load_state(self.raw)
            if (want == "accept") == cur["auto_ok"]:
                st["overrides"].pop(key, None)                  # back to what the rules say
            else:
                st["overrides"][key] = want
            save_state(self.raw, st)
        return self.state()

    def save(self):
        with self.lock:
            return apply(self.raw)

    def thumb(self, key, big=False):
        scene, shot = key.rsplit("__shot_", 1)
        shot = int(shot)
        k = (key, big, os.path.getmtime(prelabel_path(self.raw, scene, shot)))
        if k not in self.cache:
            self.cache[k] = render(self.raw, scene, shot, width=0 if big else THUMB_W)
        return self.cache[k]


def make_handler(g):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, (bytes, bytearray)):
                body = json.dumps(body).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                if u.path in ("/", "/index.html"):
                    with open(PAGE, "rb") as f:
                        return self._send(200, f.read(), "text/html; charset=utf-8")
                if u.path == "/api/state":
                    return self._send(200, g.state())
                if u.path == "/thumb":
                    return self._send(200, g.thumb(q["key"], big=q.get("big") == "1"), "image/jpeg")
                self._send(404, {"error": "not found"})
            except Exception as e:
                self._send(400, {"error": str(e)})

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/api/flip":
                    return self._send(200, g.flip(body["key"]))
                if self.path == "/api/threshold":
                    return self._send(200, g.set_threshold(body["value"]))
                if self.path == "/api/save":
                    return self._send(200, g.save())
                self._send(404, {"error": "not found"})
            except Exception as e:
                self._send(400, {"error": str(e)})

    return H


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--port", type=int, default=8096)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--threshold", type=float, default=None)
    a = ap.parse_args(argv)
    g = Gallery(a.raw, a.threshold)
    c = g.state()["counts"]
    if not c["total"]:
        print("no SAM pre-labels yet - run label_sam.py, or unpack the Colab result (make_sam_zip.py --unpack)")
        return 1
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(g))
    url = "http://127.0.0.1:%d" % a.port
    print("gallery: %s   %d pictures, %d green, %d need review   (Ctrl+C to stop)" % (url, c["total"], c["green"], c["red"]))
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
