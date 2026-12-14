"""Tests of the labelling chain (inventory -> SAM pre-labels -> review store / tool server -> YOLO export), no real model.

    cd tray_brain\\vision  &&  .venv\\Scripts\\python -m unittest discover -s tests -v
"""
import io
import json
import os
import shutil
import sys
import tempfile
import threading
import unittest
import urllib.request
from contextlib import redirect_stdout
from http.server import ThreadingHTTPServer

import cv2
import numpy as np

VISION = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, VISION)

import label_common as L  # noqa: E402
import label_sam  # noqa: E402
import label_tool  # noqa: E402
import to_yolo  # noqa: E402

W, H = 853, 480
CATS = {1: "alone", 2: "alone", 3: "on_top", 4: "alone", 5: "empty", 6: "alone"}


def picture(path, drawn=False, shift=0, seed=0):
    """A tray picture: grey table, Eyes' yellow search frame (always), a dark 'tool'; drawn=True adds a tool outline + axis."""
    rng = np.random.RandomState(seed)
    a = np.full((H, W, 3), 140, np.uint8)
    cv2.rectangle(a, (40, 25), (810, 455), (60, 220, 200), 2)                 # the static search frame (BGR yellow)
    cv2.rectangle(a, (300 + shift, 200), (420 + shift, 230), (60, 60, 60), -1)
    a = np.clip(a.astype(np.int16) + rng.randint(-3, 4, a.shape), 0, 255).astype(np.uint8)
    if drawn:
        cv2.circle(a, (360, 215), 80, (255, 255, 255), 3)
        cv2.line(a, (360, 215), (470, 215), (50, 35, 170), 4)
    cv2.imwrite(path, a)


def make_raw(root):
    """6 scenes x 3 shots. Scene 3 shot 3 is drawn; scene 4 shot 3 has the tool moved 40 px; scene 6 has no clean shot."""
    raw = os.path.join(root, "raw", "20990101")
    for n, cat in CATS.items():
        d = os.path.join(raw, "scene_%03d_%s" % (n, cat))
        os.makedirs(d)
        tools = [] if cat == "empty" else [{"type": 2, "tool": "scissors"}] + ([{"type": 3, "tool": "round box"}] if cat == "on_top" else [])
        top = "round box" if cat == "on_top" else None
        with open(os.path.join(d, "scene.json"), "w") as f:
            json.dump({"n": n, "category": cat, "card": {"title": cat.upper()},
                       "truth": {"on_tray": tools, "top_tool": top, "under_tool": "scissors" if top else None,
                                 "relation": cat}}, f)
        for s in (1, 2, 3):
            drawn = (n == 3 and s == 3) or n == 6
            picture(os.path.join(d, "shot_%d.jpg" % s), drawn=drawn, shift=40 if (n == 4 and s == 3) else 0, seed=n * 10 + s)
            with open(os.path.join(d, "shot_%d.json" % s), "w") as f:
                json.dump({"picture": "eyes_drawing" if drawn else "clean"}, f)
    return raw


class Base(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self._old = L.DATASET_DIR
        L.DATASET_DIR = os.path.join(self.d, "dataset")
        self.raw = make_raw(self.d)

    def tearDown(self):
        L.DATASET_DIR = self._old
        shutil.rmtree(self.d, ignore_errors=True)

    def quiet(self, fn, *a, **k):
        with redirect_stdout(io.StringIO()) as buf:
            rc = fn(*a, **k)
        return rc, buf.getvalue()


class TestInventory(Base):
    def test_clean_from_pixels_and_scene_groups(self):
        inv = L.build_inventory(self.raw)
        sc = {s["n"]: s for s in inv["scenes"]}
        self.assertEqual(sc[1]["clean_shots"], [1, 2, 3])
        self.assertEqual(sc[3]["clean_shots"], [1, 2])                      # shot 3 has Eyes' tool drawing
        self.assertEqual(sc[6]["clean_shots"], [])                          # all drawn: nothing to label
        self.assertEqual(inv["tag_vs_pixels_mismatch"], [])
        self.assertEqual(inv["counts"]["alone"]["clean_pictures"], 3 + 3 + 3)
        self.assertEqual(inv["counts"]["_all"]["clean_pictures"], 3 + 3 + 2 + 3 + 3)

    def test_same_picture_check(self):
        inv = L.build_inventory(self.raw)
        sc = {s["n"]: s for s in inv["scenes"]}
        self.assertTrue(all(o["match"] for o in sc[1]["others"]))           # noise only: copy the labels
        moved = {o["shot"]: o["match"] for o in sc[4]["others"]}
        self.assertTrue(moved[2] and not moved[3])                          # the moved tool is labelled separately
        self.assertEqual(L.sam_targets(sc[4]), [sc[4]["primary"], 3])
        self.assertEqual(L.sam_targets(sc[6]), [])

    def test_tag_vs_pixels_mismatch_is_reported(self):
        p = os.path.join(self.raw, "scene_001_alone", "shot_1.json")
        json.dump({"picture": "eyes_drawing"}, open(p, "w"))                  # tag says drawn, pixels say clean
        inv = L.build_inventory(self.raw)
        self.assertEqual(len(inv["tag_vs_pixels_mismatch"]), 1)
        self.assertNotIn(1, next(s for s in inv["scenes"] if s["n"] == 1)["clean_shots"])

    def test_compare(self):
        card = {"tools": ["scissors", "stick"], "top": "stick"}
        c = L.compare(card, ["scissors", "scissors"], None)
        self.assertEqual((c["missing"], c["extra"], c["top_ok"], c["disagree"]), (["stick"], ["scissors"], False, True))
        self.assertFalse(L.compare(card, ["stick", "scissors"], "stick")["disagree"])


class TestChain(Base):
    def prelabel(self):
        rc, out = self.quiet(label_sam.main, ["--raw", self.raw, "--fake", "--modes", "text"])
        self.assertEqual(rc, 0, out)
        return L.load_inventory(self.raw)

    def test_one_sam_run_per_scene_and_copies(self):
        inv = self.prelabel()
        n = L.label_root(self.raw)
        files = sorted(os.listdir(os.path.join(n, "prelabels")))
        self.assertIn("scene_001_alone__shot_2.json", files)                 # a copy
        copy = json.load(open(os.path.join(n, "prelabels", "scene_001_alone__shot_2.json")))
        self.assertTrue(copy["label_from"].startswith("copy of scene_001_alone__shot_"))
        own = json.load(open(os.path.join(n, "prelabels", "scene_004_alone__shot_3.json")))
        self.assertEqual(own["label_from"], "self")                           # the moved shot got its own run
        self.assertFalse(any(f.startswith("scene_006") for f in files))      # no clean shot: no label
        self.assertEqual(inv["counts"]["_all"]["sam_runs"], 6 - 1 + 1)        # 5 scenes + the separately labelled shot

    def test_review_store_summary_and_yolo(self):
        inv = self.prelabel()
        store = label_tool.Store(self.raw, label_tool.Sam2(fake=True))
        q = store.queue()
        self.assertEqual(q["total_units"], 6)
        self.assertEqual(q["reviewed_units"], 0)
        flags = [u["disagree"] for u in q["units"]]
        self.assertEqual(flags, sorted(flags, reverse=True))                  # disagreeing pictures come first
        for u in q["units"]:
            it = store.item(u["key"])
            masks = it["masks"]
            if u["scene"].startswith("scene_001"):                           # human: drop the stick, change a class
                masks = [m for m in masks if m["tool"] != "stick"]
                masks[0]["tool"] = "round box"
            store.save(u["key"], masks)
        q = store.queue()
        self.assertEqual(q["reviewed_units"], 6)
        self.assertGreater(q["reviewed_pictures"], 6)                         # + the copied shots
        rev = json.load(open(L.reviewed_path(self.raw, "scene_001_alone", 2)))
        self.assertTrue(rev["reviewed_by_human"])
        self.assertIn("pixel check", rev["via"])
        s = L.summary(self.raw)
        self.assertEqual(s["units_reviewed"], 6)
        self.assertGreater(s["masks"]["deleted"], 0)
        self.assertGreater(s["masks"]["class_changed"], 0)
        self.assertEqual(s["per_tool"]["stick"]["human_masks"], s["per_tool"]["stick"]["agreed"] + 0)
        self.assertIn("SAM 3 vs your labels", L.summary_text(s))

        dest = os.path.join(self.d, "yolo")
        rc, txt = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", dest])
        self.assertEqual(rc, 0, txt)
        rep = json.load(open(os.path.join(dest, "export_report.json")))
        self.assertEqual(rep["_scene_leak"], [])
        seen = [sc for sp in ("train", "val", "test") for sc in rep[sp]["scenes"]]
        self.assertEqual(len(seen), len(set(seen)))                           # a scene is in ONE split only
        self.assertEqual(sum(rep[sp]["pictures"] for sp in ("train", "val", "test")), q["reviewed_pictures"])
        n_lab = sum(len(fs) for _, _, fs in os.walk(os.path.join(dest, "labels")))
        n_img = sum(len(fs) for _, _, fs in os.walk(os.path.join(dest, "images")))
        self.assertEqual(n_lab, n_img)
        for r, _, fs in os.walk(os.path.join(dest, "labels")):
            for f in fs:
                for line in open(os.path.join(r, f)).read().split("\n"):
                    if line:
                        v = line.split()
                        self.assertIn(int(v[0]), (0, 1, 2))
                        self.assertEqual(len(v) % 2, 1)
                        self.assertTrue(all(0 <= float(x) <= 1 for x in v[1:]))
        yaml = open(os.path.join(dest, "data.yaml")).read()
        self.assertIn("test: images/test", yaml)
        self.assertIn("0: stick", yaml)
        rc, _ = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", dest])  # no silent overwrite
        self.assertEqual(rc, 1)
        rc, txt = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", dest, "--force", "--primary-only"])
        self.assertEqual(rc, 0, txt)
        self.assertEqual(json.load(open(os.path.join(dest, "export_report.json")))["_primary_only"], True)

    def test_paint_page_save_from_label_map_and_skip(self):
        import base64
        self.prelabel()
        store = label_tool.Store(self.raw, label_tool.Sam2(fake=True))
        key = store.queue()["units"][0]["key"]
        it = store.item(key)
        w, h = it["width"], it["height"]
        lab = np.zeros((h, w, 3), np.uint8)
        lab[100:140, 100:300, 2] = 1                                          # instance 1 (red channel)
        lab[100:140, 200:300, 2] = 2                                          # instance 2 painted over it
        png = "data:image/png;base64," + base64.b64encode(cv2.imencode(".png", lab)[1].tobytes()).decode()
        masks = [{"iid": 1, "tool": "scissors", "on_top": False, "sam_id": None, "origin": "paint", "refined": True},
                 {"iid": 2, "tool": "stick", "on_top": True, "relation": "through", "sam_id": None, "origin": "paint", "refined": True},
                 {"iid": 3, "tool": "round box", "on_top": False, "sam_id": None, "origin": "paint"}]   # no pixels: dropped
        self.assertEqual(store.save(key, masks, png)["masks"], 2)
        rev = json.load(open(L.reviewed_path(self.raw, it["scene"], it["shot"])))
        self.assertEqual([(m["tool"], m["relation"]) for m in rev["masks"]], [("scissors", None), ("stick", "through")])
        m1 = L.poly_mask(rev["masks"][0]["polygons"], w, h)
        m2 = L.poly_mask(rev["masks"][1]["polygons"], w, h)
        self.assertLess((m1 & m2).sum(), 0.02 * m2.sum())                     # the stick was cut out of the scissors
        with self.assertRaises(ValueError):
            store.save(key, masks, "data:image/png;base64," + base64.b64encode(cv2.imencode(".png", lab[:10])[1].tobytes()).decode())
        todo = [u["key"] for u in store.queue()["units"] if not u["reviewed"]]
        store.skip(todo[0])
        self.assertEqual([u["key"] for u in store.queue()["units"] if not u["reviewed"]][-1], todo[0])
        self.assertEqual(store.item(key)["masks"][1]["relation"], "through")

    def test_yolo_ignores_unreviewed(self):
        self.prelabel()                                                       # pre-labels only: nothing reviewed
        rc, txt = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", os.path.join(self.d, "y")])
        self.assertEqual(rc, 1)
        self.assertIn("no human-reviewed labels", txt)

    def test_http_endpoints_and_fake_sam2(self):
        self.prelabel()
        sam2 = label_tool.Sam2(fake=True)
        sam2.load()
        store = label_tool.Store(self.raw, sam2)
        srv = ThreadingHTTPServer(("127.0.0.1", 0), label_tool.make_handler(store))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        base = "http://127.0.0.1:%d" % srv.server_address[1]

        def get(p):
            return urllib.request.urlopen(base + p).read()

        def post(p, body):
            req = urllib.request.Request(base + p, json.dumps(body).encode(), {"Content-Type": "application/json"})
            return json.loads(urllib.request.urlopen(req).read())
        try:
            self.assertIn(b"<canvas", get("/"))
            q = json.loads(get("/api/queue"))
            key = q["units"][0]["key"]
            self.assertTrue(get("/img?key=" + key).startswith(b"\xff\xd8"))
            r = post("/api/sam2", {"key": key, "points": [[200, 200, 1]]})
            self.assertTrue(r["polygons"] and r["area"] > 100)
            r2 = post("/api/sam2", {"key": key, "points": [[200, 200, 1]], "base": r["polygons"], "op": "remove"})
            self.assertEqual(r2["polygons"], [])
            with self.assertRaises(urllib.error.HTTPError):
                get("/img?key=../../etc/passwd")
            it = json.loads(get("/api/item?key=" + key))
            masks = it["masks"] + [{"tool": "stick", "polygons": r["polygons"], "on_top": False, "sam_id": None,
                                    "origin": "sam2", "refined": False}]
            self.assertTrue(post("/api/save", {"key": key, "masks": masks})["ok"])
            self.assertEqual(json.loads(get("/api/item?key=" + key))["reviewed"], True)
            self.assertEqual(json.loads(get("/api/queue"))["reviewed_units"], 1)
        finally:
            srv.shutdown()


class TestPolygons(unittest.TestCase):
    def test_merge_pieces_into_one_polygon(self):
        a = [[10, 10], [60, 10], [60, 40], [10, 40]]
        b = [[80, 10], [130, 10], [130, 40], [80, 40]]
        poly = L.merge_polygons([a, b])
        self.assertGreaterEqual(len(poly), 8)
        m = L.poly_mask([poly.astype(int).tolist()], 150, 60)
        both = L.poly_mask([a, b], 150, 60)
        self.assertGreater(L.iou(m, both), 0.85)
        self.assertEqual(len(L.merge_polygons([a])), 4)


class TestCropPictures(Base):
    """/collect (2 Dec 2026) saves shot_k.jpg (original, with Eyes' frame) + shot_k_crop.jpg (inside the frame). The chain
    labels the CROP, trusts the capture guard's verdict (shiny-metal glare is not a drawing) and exports the crop."""

    def setUp(self):
        super().setUp()
        for n in (1, 4):
            d = os.path.join(self.raw, "scene_%03d_alone" % n)
            for s in (1, 2, 3):
                img = cv2.imread(os.path.join(d, "shot_%d.jpg" % s))[40:440, 60:790]
                if (n, s) == (1, 1):                                   # glare: many thin bright strokes on the metal
                    for x in range(300, 420, 6):
                        cv2.line(img, (x, 160), (x, 230), (255, 255, 255), 2)
                cv2.imwrite(os.path.join(d, "shot_%d_crop.jpg" % s), img)
                json.dump({"picture": "clean", "crop": {"file": "shot_%d_crop.jpg" % s}, "clean_check": {"version": 3}},
                          open(os.path.join(d, "shot_%d.json" % s), "w"))

    def test_the_crop_is_the_picture_and_glare_is_not_rejected(self):
        inv = L.build_inventory(self.raw)
        sc = {s["n"]: s for s in inv["scenes"]}
        self.assertEqual(sc[1]["clean_shots"], [1, 2, 3])                   # glare shot kept: the capture guard judged it
        self.assertEqual(inv["tag_vs_pixels_mismatch"], [])
        self.assertEqual(L.pic_rel(self.raw, "scene_001_alone", 1), "scene_001_alone/shot_1_crop.jpg")
        self.assertEqual(L.pic_rel(self.raw, "scene_002_alone", 1), "scene_002_alone/shot_1.jpg")      # old style: unchanged

    def test_sam_labels_the_crop_and_yolo_gets_the_crop(self):
        rc, out = self.quiet(label_sam.main, ["--raw", self.raw, "--fake", "--modes", "text", "--scenes", "1"])
        self.assertEqual(rc, 0, out)
        pre = json.load(open(os.path.join(L.label_root(self.raw), "prelabels", "scene_001_alone__shot_1.json")))
        self.assertEqual((pre["image_rel"], pre["width"], pre["height"]), ("scene_001_alone/shot_1_crop.jpg", 730, 400))
        self.assertEqual(label_tool.pic_file(self.raw, "scene_001_alone", 1), "shot_1_crop.jpg")


if __name__ == "__main__":
    unittest.main()
