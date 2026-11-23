"""Dry-run tests of the whole vision chain with a FAKE model (no SAM 3, no robot, no network).

    cd tray_brain\\vision  &&  .venv\\Scripts\\python -m unittest discover -s tests -v
"""
import io
import json
import os
import shutil
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

import numpy as np
from PIL import Image

VISION = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, VISION)

import capture  # noqa: E402
import hf_access  # noqa: E402
import make_exemplars  # noqa: E402
import sam3_engine as E  # noqa: E402
import sam_test  # noqa: E402
import to_yolo  # noqa: E402
import wait_and_download as W  # noqa: E402


def make_picture(path, w=320, h=180):
    a = np.full((h, w, 3), (120, 200, 190), np.uint8)
    a[60:120, 130:150] = 200
    Image.fromarray(a).save(path)


class Tmp(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def quiet(self, fn, *a, **k):
        with redirect_stdout(io.StringIO()) as buf:
            rc = fn(*a, **k)
        return rc, buf.getvalue()


class TestAccess(unittest.TestCase):
    def test_classify(self):
        self.assertEqual(hf_access.classify("Your request to access model facebook/sam3 is awaiting a review"),
                         "pending")
        self.assertEqual(hf_access.classify("Access to model facebook/sam3 is restricted. You must have access to "
                                            "it and be authenticated"), "not_requested")
        self.assertEqual(hf_access.classify("Your request was rejected"), "rejected")


class TestEngine(Tmp):
    def test_exemplar_canvas_and_strip_dropped(self):
        img = Image.new("RGB", (200, 100))
        crops = {"stick": Image.new("RGB", (30, 60)), "scissors": Image.new("RGB", (40, 50))}
        canvas, boxes = E.exemplar_canvas(img, crops)
        self.assertEqual(canvas.height, 100)
        self.assertGreater(canvas.width, 200)
        for b in boxes.values():
            self.assertGreaterEqual(b[0], 200)            # every exemplar box is in the strip
            self.assertLessEqual(b[3], 100)

    def test_merge_keeps_best_class(self):
        m = np.zeros((50, 50), bool)
        m[10:30, 10:30] = True
        kept = E.merge([("stick", m, 0.6, "text", "a"), ("scissors", m, 0.9, "text", "b")])
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0]["tool"], "scissors")
        self.assertEqual(kept[0]["also"][0]["tool"], "stick")

    def test_detect_fake_text_and_exemplar(self):
        seg = E.FakeSegmenter()
        img = Image.new("RGB", (400, 300))
        ex = {t: Image.new("RGB", (40, 40)) for t in E.TOOLS}
        dets, tm = E.detect(seg, img, ex)
        self.assertEqual(sorted(d["tool"] for d in dets), sorted(E.TOOLS))
        for d in dets:
            self.assertTrue(d["polygons"])
            self.assertLessEqual(d["box"][2], 400)        # nothing from the exemplar strip
        self.assertIn(("text", "scissors"), seg.calls)
        self.assertTrue(any(c[0] == "boxes" for c in seg.calls))


class TestCaptureToYolo(Tmp):
    def test_capture_fake_then_sam_test_then_yolo(self):
        pics = os.path.join(self.d, "pics")
        os.makedirs(pics)
        for i in range(5):
            make_picture(os.path.join(pics, "%d.jpg" % i))
        raw = os.path.join(self.d, "raw")
        answers = iter(["o", "1,2", "2", "", "", "", "a", "1", "q"])
        rc, out = self.quiet(capture.main, ["--fake", pics, "--out", raw], inp=lambda _p: next(answers))
        self.assertEqual(rc, 0, out)
        day = os.path.join(raw, os.listdir(raw)[0])
        metas = sorted(f for f in os.listdir(day) if f.endswith(".json"))
        self.assertEqual(len(metas), 3)
        m = json.load(open(os.path.join(day, metas[0])))
        self.assertEqual(m["scene"], "overlap")
        self.assertEqual(m["truth"]["top"], 2)
        self.assertEqual([e["tool"] for e in m["truth"]["on_tray"]], ["stick", "scissors"])
        self.assertEqual(len(m["eyes"]["items"]), 2)
        self.assertEqual(json.load(open(os.path.join(day, metas[2])))["truth"]["on_tray"][0]["tool"], "stick")

        out_dir = os.path.join(self.d, "out")
        rc, txt = self.quiet(sam_test.main, [day, "--fake", "--out", out_dir, "--modes", "text"])
        self.assertEqual(rc, 0, txt)
        rep = json.load(open(os.path.join(out_dir, "report.json")))
        self.assertEqual(rep["_pictures_with_truth"], 3)
        self.assertEqual(rep["stick"]["found_pct"], 100.0)
        self.assertEqual(rep["_overlap_top_found_pct"], 100.0)
        self.assertGreater(rep["round box"]["wrong_class_pct"], 0)   # the fake always "sees" a round box
        self.assertEqual(len(os.listdir(os.path.join(out_dir, "overlays"))), 3)

        ov = sorted(os.listdir(os.path.join(out_dir, "overlays")))
        os.remove(os.path.join(out_dir, "overlays", ov[0]))           # the review rejects one picture
        dest = os.path.join(self.d, "yolo")
        rc, txt = self.quiet(to_yolo.main, [out_dir, "--dest", dest, "--val", "0.5"])
        self.assertEqual(rc, 0, txt)
        labels = [os.path.join(r, f) for r, _, fs in os.walk(os.path.join(dest, "labels")) for f in fs]
        self.assertEqual(len(labels), 2)
        for p in labels:
            for line in open(p).read().split("\n"):
                if line:
                    v = line.split()
                    self.assertIn(int(v[0]), (0, 1, 2))
                    self.assertEqual(len(v) % 2, 1)
                    self.assertTrue(all(0 <= float(x) <= 1 for x in v[1:]))
        self.assertIn("names:", open(os.path.join(dest, "data.yaml")).read())

    def test_capture_sends_only_locate_and_quit(self):
        robot = capture.FakeRobot()
        robot.command("LOCATE")
        self.assertRaises(AssertionError, robot.command, "MOVE")


class TestExemplars(Tmp):
    def test_cut(self):
        p = os.path.join(self.d, "a.jpg")
        make_picture(p)
        out = make_exemplars.cut(p, [130, 60, 150, 120], "stick", folder=self.d)
        self.assertTrue(os.path.exists(out))
        self.assertIn("stick", E.load_exemplars(self.d))


class TestService(unittest.TestCase):
    def jpeg(self):
        b = io.BytesIO()
        Image.new("RGB", (320, 180), (120, 200, 190)).save(b, "JPEG")
        return b.getvalue()

    def test_latest_only_and_result_shape(self):
        import threading
        import time
        import service
        svc = service.Service(lambda: E.FakeSegmenter(delay=0.3), modes=("text",))
        threading.Thread(target=svc.run, daemon=True).start()
        try:
            for fid in (1, 2, 3, 4):
                svc.submit(fid, self.jpeg())                 # returns at once
            t = time.time()
            while (svc.latest().get("frame_id") != 4) and time.time() - t < 10:
                time.sleep(0.05)
            r = svc.latest()
            self.assertEqual(r["frame_id"], 4)
            self.assertGreaterEqual(svc.health()["dropped"], 2)  # 2 and 3 never ran
            self.assertLess(svc.health()["done"], 4)
            tool = next(x for x in r["tools"] if x["tool"] == "scissors")
            self.assertTrue({"tool", "type", "score", "polygon", "polygons", "centroid", "angle", "axis", "pieces",
                             "box", "source"} <= set(tool))
            self.assertIn("on_top", r)
            self.assertEqual(tool["type"], 2)
            self.assertEqual(r["state"], "ready")
            svc.submit(5, b"\xff\xd8 not really a jpeg")          # a bad picture: an error result, still running
            t = time.time()
            while svc.latest().get("frame_id") != 5 and time.time() - t < 10:
                time.sleep(0.05)
            self.assertTrue(svc.latest()["error"])
            self.assertEqual(svc.health()["state"], "ready")
        finally:
            svc.stop = True

    def test_mask_pose_angle(self):
        import service
        m = np.zeros((100, 200), bool)
        m[45:55, 20:180] = True                                  # a horizontal bar
        c, a = service.mask_pose(m)
        self.assertAlmostEqual(c[0], 99.5, places=0)
        self.assertAlmostEqual(abs(a), 0.0, places=0)
        m = np.eye(100, dtype=bool) | np.eye(100, k=1, dtype=bool)   # down-right in the picture = -45 deg
        self.assertAlmostEqual(service.mask_pose(m)[1], -45.0, delta=1.0)

    def test_load_error_is_reported(self):
        import service

        def boom():
            raise MemoryError("not enough RAM")
        svc = service.Service(boom)
        svc.run()
        self.assertEqual(svc.health()["state"], "error")
        self.assertIn("RAM", svc.health()["error"])


class TestOverlaps(unittest.TestCase):
    """Box lying across the scissors: the scissors come out of SAM in two pieces."""

    def scene(self):
        H, W = 200, 300
        sc_a = np.zeros((H, W), bool); sc_a[95:105, 20:120] = True        # scissors, left piece
        sc_b = np.zeros((H, W), bool); sc_b[95:105, 180:280] = True       # scissors, right piece
        box = np.zeros((H, W), bool); box[60:140, 125:175] = True         # the box over the middle
        stick = np.zeros((H, W), bool); stick[170:180, 20:200] = True     # far away
        return [{"tool": "scissors", "mask": sc_a, "score": 0.9, "source": "text", "prompt": "s", "also": []},
                {"tool": "scissors", "mask": sc_b, "score": 0.6, "source": "text", "prompt": "s", "also": []},
                {"tool": "round box", "mask": box, "score": 0.91, "source": "text", "prompt": "c", "also": []},
                {"tool": "stick", "mask": stick, "score": 0.3, "source": "text", "prompt": "m", "also": []}]

    def test_join_and_on_top(self):
        kept = E.join_fragments(self.scene())
        self.assertEqual(sorted(k["tool"] for k in kept), ["round box", "scissors", "stick"])
        sc = next(k for k in kept if k["tool"] == "scissors")
        self.assertEqual(sc["joined"], 2)
        self.assertEqual(sc["score"], 0.9)
        dets = [dict(k, _mask=k["mask"]) for k in kept]
        self.assertEqual(E.on_top(dets), [("round box", "scissors")])

    def test_blade_seen_as_stick_joins_the_scissors(self):
        sc = self.scene()
        sc[1] = dict(sc[1], tool="stick", score=0.45)     # the blade beyond the box was called "stick"
        sc[0] = dict(sc[0], score=0.68)                   # the rings: scissors
        kept = E.join_fragments(sc)
        names = sorted(k["tool"] for k in kept)
        self.assertEqual(names, ["round box", "scissors", "stick"])      # the far stick stays a stick
        s = next(k for k in kept if k["tool"] == "scissors")
        self.assertEqual((s["joined"], s["bridges"]), (2, ["round box"]))
        self.assertIn(("round box", "scissors"), E.on_top([dict(k, _mask=k["mask"]) for k in kept]))

    def test_stick_not_in_line_is_not_joined(self):
        sc = self.scene()
        blade = np.zeros((200, 300), bool); blade[60:140, 178:186] = True   # touches the box but runs across
        sc[1] = dict(sc[1], tool="stick", mask=blade, score=0.45)
        sc[0] = dict(sc[0], mask=np.pad(sc[0]["mask"][:, :90], ((0, 0), (0, 210))))  # rings piece, off its line
        kept = E.join_fragments(sc)
        self.assertEqual(sum(1 for k in kept if k["tool"] == "stick"), 2)

    def test_classify_scores_and_unsure(self):
        m = np.zeros((50, 50), bool)
        k = {"tool": "scissors", "mask": m, "score": 0.53, "source": "text", "prompt": "s",
             "also": [{"tool": "stick", "score": 0.45}]}
        c = E.classify([k])[0]                            # scissors below its 0.6: the stick (>= 0.2) wins
        self.assertEqual((c["tool"], c["score"], c["unsure_class"]), ("stick", 0.45, True))
        c = E.classify([dict(k, score=0.9)])[0]
        self.assertEqual((c["tool"], c["unsure_class"]), ("scissors", False))
        self.assertEqual(E.classify([dict(k, also=[])]), [])          # nothing passes: dropped

    def test_no_join_without_a_bridge(self):
        sc = self.scene()
        del sc[2]                                         # no box between the two pieces
        self.assertEqual(sum(1 for k in E.join_fragments(sc) if k["tool"] == "scissors"), 2)

    def test_scissors_axis_points_rings_to_tip(self):
        m = np.zeros((200, 300), bool)
        m[95:105, 60:260] = True                          # long thin blades to the right
        m[70:130, 20:70] = True                           # wide rings on the left
        self.assertAlmostEqual(E.directed_axis(m, "ring_handle"), 0.0, delta=2)
        self.assertAlmostEqual(abs(E.directed_axis(m[:, ::-1], "ring_handle")), 180.0, delta=2)
        self.assertIsNone(E.directed_axis(m, "round"))


class TestEyesClean(Tmp):
    def test_mask_and_inpaint_never_overwrite(self):
        import cv2
        import eyes_clean
        img = np.full((120, 200, 3), (150, 130, 100), np.uint8)                      # BGR: the blue-grey table
        cv2.rectangle(img, (80, 40), (130, 90), (200, 200, 200), -1)                  # a bright solid tool: keep
        cv2.line(img, (10, 10), (190, 10), (255, 255, 255), 2)                        # white outline: remove
        cv2.line(img, (10, 100), (100, 100), (50, 35, 170), 2)                        # red axis: remove
        cv2.line(img, (150, 20), (150, 110), (126, 182, 161), 2)                      # yellow frame: remove
        p = os.path.join(self.d, "look_0001.jpg")
        cv2.imwrite(p, img, [cv2.IMWRITE_JPEG_QUALITY, 98])
        before = open(p, "rb").read()
        out, px = eyes_clean.clean_one(p)
        self.assertTrue(out.endswith("_inpaint.jpg"))                                # preview only, never *_clean
        self.assertEqual(open(p, "rb").read(), before)                               # the original is untouched
        m = eyes_clean.overlay_mask(img)
        self.assertTrue(m[10, 50] and m[100, 50] and m[60, 150])
        self.assertFalse(m[65, 105])                                                  # the solid tool stays
        c = cv2.imread(out).astype(int)
        self.assertLess(abs(c[10, 50] - np.array([150, 130, 100])).max(), 40)         # filled with table
        self.assertEqual(eyes_clean.clean_one(p), (out, None))                       # done once, not again


class TestVerify(Tmp):
    def test_safetensors_check(self):
        import struct
        hdr = json.dumps({"w": {"dtype": "F32", "shape": [4], "data_offsets": [0, 16]}}).encode()
        good = os.path.join(self.d, "model.safetensors")
        with open(good, "wb") as f:
            f.write(struct.pack("<Q", len(hdr)) + hdr + b"\0" * 16)
        self.assertTrue(W.safetensors_ok(good)[0])
        with open(good, "r+b") as f:
            f.truncate(8 + len(hdr) + 8)                                # cut download
        self.assertFalse(W.safetensors_ok(good)[0])
        ok, lines = W.verify(self.d)
        self.assertFalse(ok)


if __name__ == "__main__":
    unittest.main()
