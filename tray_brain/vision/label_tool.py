"""STEP 2 - the review tool: a local web page (plain HTML/JS, label_tool.html) + this small server.

    .venv\\Scripts\\python label_tool.py                  opens http://127.0.0.1:8095 in the browser
    options: --raw DIR   --port 8095   --no-browser   --summary (print the numbers for the report and quit)

Shows each picture with SAM 3's pre-labels and the CARD TRUTH in big text. Pictures where SAM disagrees with the card come
first. Click on a tool = a new mask with SAM 2.1 small (facebook/sam2.1-hiera-small, models/sam2_small, runs on CPU).
Mouse-first: paint over a tool with the tool buttons, [Done - next] (Enter), [Skip], Ctrl+Z.
Every saved picture is written to dataset/labelling/<raw>/reviewed/ as "reviewed by human"; progress is kept there, so
starting the tool again resumes at the first picture you have not reviewed.
Local only: the server listens on 127.0.0.1 and nothing leaves this PC.
"""
import argparse
import base64
import json
import os
import re
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
from PIL import Image

from common import HERE, load_json, save_json
from label_common import (DEFAULT_RAW, pic_file, copies_of, key_of, label_root, load_inventory, mask_polys, now, poly_mask,
                          prelabel_path, reviewed_path, sam_targets, save_review, summary, summary_text)

SAM2_DIR = os.path.join(HERE, "models", "sam2_small")
PAGE = os.path.join(HERE, "label_tool.html")
KEY_RE = re.compile(r"^(scene_\d{3}_[a-z_]+)__shot_([1-3])$")
MAX_AREA = 0.25            # a region bigger than this share of the picture is the tray, never a tool


# ------------------------------------------------------------------------------------------------ SAM 2.1 small
class Sam2:
    """Point prompts on one picture. The image is encoded once and cached while you stay on that picture."""

    def __init__(self, fake=False):
        self.state, self.err, self.fake = "loading", None, fake
        self.lock = threading.Lock()
        self.cache_key = None

    def load(self):
        try:
            if self.fake:
                self.state = "ready"
                return
            import torch
            from transformers import Sam2Model, Sam2Processor
            self.torch = torch
            torch.set_num_threads(os.cpu_count() or 4)
            self.proc = Sam2Processor.from_pretrained(SAM2_DIR)
            self.model = Sam2Model.from_pretrained(SAM2_DIR).eval()
            self.state = "ready"
        except Exception as e:                      # reported on the page; the rest of the tool still works
            self.state, self.err = "error", "%s: %s" % (type(e).__name__, e)

    def predict(self, key, image, points):
        """points [[x, y, 1|0]] in picture px -> bool mask (H, W)."""
        w, h = image.size
        if self.state != "ready":
            raise RuntimeError("SAM 2.1 is %s%s" % (self.state, ": " + self.err if self.err else " - wait a moment"))
        if self.fake:                                # tests: a disc around the first positive point
            yy, xx = np.mgrid[:h, :w]
            x, y = points[0][:2]
            return (xx - x) ** 2 + (yy - y) ** 2 <= 20 ** 2
        torch = self.torch
        with self.lock:
            if self.cache_key != key:
                inp = self.proc(images=image, return_tensors="pt")
                with torch.inference_mode():
                    self.emb = self.model.get_image_embeddings(inp["pixel_values"])
                self.sizes = inp["original_sizes"]
                self.cache_key = key
            pts = [[[float(p[0]), float(p[1])] for p in points]]
            lab = [[int(p[2]) for p in points]]
            inp = self.proc(images=image, input_points=[pts], input_labels=[lab], return_tensors="pt")
            multi = len(points) == 1                  # one click is ambiguous (part / whole): take the best of three
            with torch.inference_mode():
                out = self.model(image_embeddings=self.emb, input_points=inp["input_points"],
                                 input_labels=inp["input_labels"], multimask_output=multi)
            masks = self.proc.post_process_masks(out.pred_masks.cpu(), self.sizes)[0][0]      # (n, H, W)
            scores = out.iou_scores.float().cpu().numpy().reshape(-1)
        cands = [(float(scores[i]), masks[i].numpy().astype(bool)) for i in range(masks.shape[0])]
        ok = [c for c in cands if c[1].sum() <= MAX_AREA * w * h] or [min(cands, key=lambda c: c[1].sum())]
        return max(ok, key=lambda c: c[0])[1]


# ------------------------------------------------------------------------------------------------ data for the page
class Store:
    def __init__(self, raw, sam2):
        self.raw, self.sam2 = raw, sam2
        self.inv = load_inventory(raw)
        self.by_scene = {s["scene"]: s for s in self.inv["scenes"]}
        self.lock = threading.Lock()

    def units(self):
        """Queue: one unit per picture a human looks at (the primary shot of a scene, or a clean shot that does not
        match it). Only pictures that have a SAM pre-label yet. Disagreement with the card first, then by scene."""
        out = []
        for s in self.inv["scenes"]:
            for sh in sam_targets(s):
                pre = load_json(prelabel_path(self.raw, s["scene"], sh))
                if not pre:
                    continue
                rev = load_json(reviewed_path(self.raw, s["scene"], sh))
                out.append({"key": key_of(s["scene"], sh), "scene": s["scene"], "shot": sh, "n": s["n"],
                            "category": s["category"], "card": s["card"], "compare": pre["compare"],
                            "disagree": pre["compare"]["disagree"], "reviewed": bool(rev),
                            "covers": [sh] + copies_of(s, sh)})
        skip = (load_json(os.path.join(label_root(self.raw), "state.json"), {}) or {}).get("skip", [])
        rank = {k: i for i, k in enumerate(skip)}
        out.sort(key=lambda u: (u["key"] in rank, rank.get(u["key"], 0), not u["disagree"], u["n"], u["shot"]))
        return out

    def skip(self, key):
        """[Skip]: the picture goes to the end of the queue."""
        self.parse(key)
        p = os.path.join(label_root(self.raw), "state.json")
        with self.lock:
            st = load_json(p, {}) or {}
            st["skip"] = [k for k in st.get("skip", []) if k != key] + [key]
            save_json(p, st)
        return {"ok": True}

    def queue(self):
        u = self.units()
        total = sum(len(sam_targets(s)) for s in self.inv["scenes"])
        prog = load_json(os.path.join(label_root(self.raw), "prelabels", "progress.json"), {}) or {}
        pics = sum(1 for _ in os.listdir(os.path.join(label_root(self.raw), "reviewed"))) \
            if os.path.isdir(os.path.join(label_root(self.raw), "reviewed")) else 0
        return {"units": u, "total_units": total, "ready_units": len(u), "reviewed_units": sum(x["reviewed"] for x in u),
                "reviewed_pictures": pics, "clean_pictures": self.inv["counts"]["_all"]["clean_pictures"],
                "sam_progress": prog, "sam2": self.sam2.state, "sam2_error": self.sam2.err,
                "first_open": next((i for i, x in enumerate(u) if not x["reviewed"]), 0)}

    def parse(self, key):
        m = KEY_RE.match(key or "")
        if not m or m.group(1) not in self.by_scene:
            raise ValueError("bad picture key")
        scene, shot = m.group(1), int(m.group(2))
        if shot not in sam_targets(self.by_scene[scene]):
            raise ValueError("this picture is labelled through its scene's primary shot")
        return scene, shot

    def image_path(self, scene, shot):
        return os.path.join(self.raw, scene, pic_file(self.raw, scene, shot))

    def item(self, key):
        scene, shot = self.parse(key)
        pre = load_json(prelabel_path(self.raw, scene, shot))
        rev = load_json(reviewed_path(self.raw, scene, shot))
        sc = self.by_scene[scene]
        sam = {d["id"]: d for d in pre["detections"]}
        if rev:
            masks = [{"tool": m["tool"], "polygons": m["polygons"], "on_top": m["on_top"], "relation": m.get("relation") or ("on" if m["on_top"] else None),
                      "relation_source": m.get("relation_source"), "sam_id": m["sam_id"],
                      "origin": m["origin"], "refined": m["refined"],
                      "score": sam[m["sam_id"]]["score"] if m["sam_id"] in sam else None,
                      "unsure": bool(sam.get(m["sam_id"], {}).get("unsure_class"))} for m in rev["masks"]]
        else:
            masks = [{"tool": d["tool"], "polygons": d["polygons"], "on_top": d["on_top"],
                      "relation": ("through" if sc["card"].get("relation") == "through" else "on") if d["on_top"] else None,
                      "sam_id": d["id"],
                      "origin": "sam3", "refined": False, "score": d["score"], "unsure": d["unsure_class"]}
                     for d in pre["detections"]]
        return {"key": key, "scene": scene, "shot": shot, "n": sc["n"], "category": sc["category"], "card": sc["card"],
                "compare": pre["compare"], "width": pre["width"], "height": pre["height"], "model": pre["model"],
                "reviewed": bool(rev), "covers": [shot] + copies_of(sc, shot), "masks": masks}

    def save(self, key, masks, labelmap=None):
        """masks: [{tool, on_top, relation, sam_id, origin, refined, polygons}] - or, from the paint page, no polygons but
        `iid` + labelmap (PNG data URL, red channel = instance id per pixel): the polygons are cut out of it here."""
        scene, shot = self.parse(key)
        pre = load_json(prelabel_path(self.raw, scene, shot))
        if labelmap:
            raw = base64.b64decode(labelmap.split(",", 1)[1])
            lab = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if lab is None or lab.shape[:2] != (pre["height"], pre["width"]):
                raise ValueError("label map has the wrong size")
            lab = lab[:, :, 2]                                                    # BGR: red = instance id
            masks = [dict(m, polygons=mask_polys(lab == m["iid"], min_area=15)) for m in masks]
        with self.lock:
            rec = save_review(self.raw, self.inv, scene, shot, masks, pre["width"], pre["height"])
            st = load_json(os.path.join(label_root(self.raw), "state.json"), {}) or {}
            st.update(last_key=key, updated=now(), skip=[k for k in st.get("skip", []) if k != key])
            save_json(os.path.join(label_root(self.raw), "state.json"), st)
        return {"ok": True, "changes": rec["changes"], "masks": len(rec["masks"])}

    def sam2_mask(self, key, points, base=None, op=None):
        scene, shot = self.parse(key)
        img = Image.open(self.image_path(scene, shot)).convert("RGB")
        w, h = img.size
        m = self.sam2.predict(key, img, points)
        if base is not None:
            b = poly_mask(base, w, h)
            if op == "add":
                if (m & ~b).sum() > MAX_AREA * w * h:
                    raise ValueError("that region is too big (the tray, not a tool): click on the tool itself")
                m = b | m
            elif op == "remove":
                m = b & ~m
        return {"polygons": mask_polys(m), "area": int(m.sum())}


# ------------------------------------------------------------------------------------------------ http
def make_handler(store):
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
                if u.path == "/api/queue":
                    return self._send(200, store.queue())
                if u.path == "/api/item":
                    return self._send(200, store.item(q.get("key")))
                if u.path == "/api/summary":
                    s = summary(store.raw)
                    return self._send(200, {"summary": s, "text": summary_text(s)})
                if u.path == "/img":
                    scene, shot = store.parse(q.get("key"))
                    with open(store.image_path(scene, shot), "rb") as f:
                        return self._send(200, f.read(), "image/jpeg")
                self._send(404, {"error": "not found"})
            except Exception as e:
                self._send(400, {"error": str(e)})

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/api/save":
                    return self._send(200, store.save(body["key"], body["masks"], body.get("labelmap")))
                if self.path == "/api/skip":
                    return self._send(200, store.skip(body["key"]))
                if self.path == "/api/sam2":
                    return self._send(200, store.sam2_mask(body["key"], body["points"], body.get("base"), body.get("op")))
                self._send(404, {"error": "not found"})
            except Exception as e:
                self._send(400, {"error": str(e)})

    return H


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--summary", action="store_true")
    ap.add_argument("--fake-sam2", action="store_true", help="tests: no model")
    a = ap.parse_args(argv)
    if a.summary:
        s = summary(a.raw)
        txt = summary_text(s)
        print(txt)
        save_json(os.path.join(label_root(a.raw), "summary.json"), s)
        with open(os.path.join(label_root(a.raw), "summary.txt"), "w", encoding="utf-8") as f:
            f.write(txt + "\n")
        return 0
    sam2 = Sam2(fake=a.fake_sam2)
    threading.Thread(target=sam2.load, daemon=True).start()       # first click is instant once this is done
    store = Store(a.raw, sam2)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(store))
    url = "http://127.0.0.1:%d" % a.port
    print("review tool: %s   (Ctrl+C to stop; your work is saved on every Enter)" % url)
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
