"""Mock of the OR dashboard API for designing the live screen. Standard library only.

    python mock_server.py <static folder> [port]      (default port 8090)

Serves <static>/or.html at /, files at /static/<name>, and a scripted /api/state that walks through a run:
waiting -> start -> running (numbers change) -> a check -> end. ?state=<name> pins one state
(waiting, start, running, check, missing, end, endbad, stale, safety, offline).
"""
import json
import os
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

STATIC = os.path.abspath(sys.argv[1])
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8090
T0 = time.time()
ANS3 = [{"id": "present", "label": "Still there"}, {"id": "removed", "label": "Taken out"},
        {"id": "nothing", "label": "Nothing there"}]
ANS2 = ANS3[:2]
answered = set()


def kit(st):
    names = ["Scissors", "Stick", "Round box"]
    return [{"name": n, "count": 1, "status": s} for n, s in zip(names, st)]


def base(phase="running"):
    return {"phase": phase, "robot": {"status": "live", "word": "Live"}, "looking": False, "age": 0.8,
            "stale": False, "updated": time.strftime("%H:%M:%S"), "image": None, "count": None, "next": None,
            "kit": kit(["pending"] * 3), "checks": [], "end": None, "saved": None}


def state(name):
    s = base()
    if name == "waiting":
        s["phase"] = "waiting"
        s["kit"] = kit(["pending"] * 3)
    elif name == "start":
        s["phase"] = "start"
        s["count"] = {"on_tray": 3, "out": 0, "kit": 3, "state": "counting"}
    elif name in ("running", "running2"):
        n = 1 if name == "running" else 2
        s["count"] = {"on_tray": 3 - n, "out": n, "kit": 3, "state": "ok"}
        s["next"] = "Stick" if n == 1 else "Round box"
        s["kit"] = kit(["out", "next", "on_tray"] if n == 1 else ["out", "out", "next"])
    elif name == "check":
        s["count"] = {"on_tray": 2, "out": 1, "kit": 3, "state": "check"}
        s["next"] = "Stick"
        s["kit"] = kit(["out", "next", "check"])
        if "t3" not in answered:
            s["checks"] = [{"id": "t3", "name": "Round box", "question": "Still on the tray?", "answers": ANS2}]
    elif name == "check3":
        s["count"] = {"on_tray": 2, "out": 1, "kit": 3, "state": "check"}
        s["next"] = "Stick"
        s["kit"] = kit(["out", "next", "check"])
        s["checks"] = [{"id": "g2", "name": "Stick", "question": "Is it on the tray?", "answers": ANS3}]
    elif name == "missing":
        s["count"] = {"on_tray": 2, "out": 0, "kit": 3, "state": "missing"}
        s["next"] = "Scissors"
        s["kit"] = kit(["next", "missing", "on_tray"])
    elif name in ("end", "endbad"):
        s["phase"] = "end"
        ok = name == "end"
        s["count"] = {"on_tray": 0, "out": 3 if ok else 2, "kit": 3, "state": "ok" if ok else "missing"}
        s["kit"] = kit(["out", "out", "out"] if ok else ["out", "missing", "out"])
        s["end"] = {"counted": 3 if ok else 2, "total": 3, "ok": ok, "problems": 0 if ok else 1,
                    "rows": [{"name": "Scissors", "in_kit": 1, "counted": 1, "how": "robot", "ok": True},
                             {"name": "Stick", "in_kit": 1, "counted": 1 if ok else 0,
                              "how": "robot" if ok else "none", "ok": ok},
                             {"name": "Round box", "in_kit": 1, "counted": 1, "how": "staff", "ok": True}]}
    elif name == "stale":
        s = state("running")
        s["age"], s["stale"], s["updated"] = 42.0, True, "14:02:51"
        s["robot"] = {"status": "offline", "word": "No robot"}
    elif name == "safety":
        s = state("running")
        s["age"], s["stale"], s["updated"] = 15.0, True, "14:02:51"
        s["robot"] = {"status": "safety", "word": "Safety stop"}
    elif name == "offline":
        s = state("waiting")
        s["age"], s["stale"], s["updated"] = None, True, None
        s["robot"] = {"status": "offline", "word": "No robot"}
    return s


SCRIPT = [("waiting", 4), ("start", 4), ("running", 5), ("check", 8), ("running2", 5), ("check3", 6), ("end", 12)]


def scripted():
    t = (time.time() - T0) % sum(d for _, d in SCRIPT)
    for name, d in SCRIPT:
        if t < d:
            s = state(name)
            s["looking"] = int(t * 2) % 4 == 0
            return s
        t -= d
    return state("waiting")


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body, ctype):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            with open(os.path.join(STATIC, "or.html"), "rb") as f:
                return self.send(200, f.read(), "text/html; charset=utf-8")
        if u.path.startswith("/static/"):
            p = os.path.join(STATIC, os.path.basename(u.path))
            if os.path.exists(p):
                ct = {"css": "text/css", "js": "application/javascript", "svg": "image/svg+xml",
                      "woff2": "font/woff2"}.get(p.rsplit(".", 1)[-1], "application/octet-stream")
                with open(p, "rb") as f:
                    return self.send(200, f.read(), ct)
        if u.path == "/api/state":
            q = parse_qs(u.query).get("state")
            ref = self.headers.get("Referer", "")
            if not q and "state=" in ref:
                q = parse_qs(urlparse(ref).query).get("state")
            return self.send(200, json.dumps(state(q[0]) if q else scripted()), "application/json")
        self.send(404, "not found", "text/plain")

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}") if n else {}
        if self.path == "/api/answer":
            answered.add(body.get("id"))
            return self.send(200, json.dumps({"ok": True, "error": ""}), "application/json")
        if self.path == "/api/confirm":
            ok = bool(body.get("force")) or "endbad" not in self.headers.get("Referer", "")
            return self.send(200, json.dumps({"ok": ok, "error": "" if ok else "problems"}), "application/json")
        self.send(404, "not found", "text/plain")


print("mock on http://localhost:%d  (?state=waiting|start|running|check|check3|missing|end|endbad|stale|safety|offline)" % PORT)
ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
