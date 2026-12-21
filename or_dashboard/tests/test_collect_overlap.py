"""/collect "Overlap" mode: the tool-set sampler (classes, pairs, size mix), capture only at the pose with a frame taken after the
press, what is saved per shot (colour, depth, JSON, pre-labels marked as such), 3 shots then a new card, restart continues, the
export in the CVAT pack format with the pre-labels as polygons, the HTTP routes. A fake gate and a fake detector: no robot, no camera."""
import io
import json
import os
import random
import shutil
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
import zipfile

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                           # noqa: E402

import or_dashboard                                          # noqa: E402,F401
from or_dashboard.camera.usb_camera import UsbFrame          # noqa: E402
from or_dashboard.collect import overlap as O                # noqa: E402
from or_dashboard.detector import CLASSES, Detected          # noqa: E402
from or_dashboard.server import serve                        # noqa: E402
from or_dashboard.tests.helpers import free_port             # noqa: E402
from labelling import make_overlap_pack as MP                # noqa: E402

CROP = [39, 31, 604, 387]


def load(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


class FakeArm:
    def latest(self):
        return [10.0, -90.0, 90.0, -90.0, -90.0, 0.0], time.time()


class FakeGate:
    """A pose gate that hands out a new frame on every wait_new (t = now), and can be 'off the pose'."""

    def __init__(self):
        self.at_pose, self.arm, self.seq, self.old = True, FakeArm(), 0, 0.0
        self.capture = {"joints_deg": [10.0, -90.0, 90.0, -90.0, -90.0, 0.0]}

    def pose_status(self):
        return {"at_pose": self.at_pose, "reason": "" if self.at_pose else "J2 is 3.00 deg off the capture pose (limit 0.10)",
                "max_diff_deg": 0.01, "capture_deg": self.capture["joints_deg"]}

    def wait_new(self, after_seq, timeout=3.0):
        time.sleep(0.01)
        self.seq = max(self.seq, after_seq) + 1
        color = np.full((480, 640, 3), 90, np.uint8)
        color[:, :, 1] = self.seq % 250
        t = self.old if self.old else time.time()                  # self.old: frames from BEFORE the press only
        return UsbFrame(color, np.full((480, 640), 500, np.uint16), t, self.seq, {"fx": 600.0, "depth_scale": 0.001})

    def newest(self):
        return None


class FakeDetector:
    def __init__(self, fail=False, loaded=True):
        self.fail, self.loaded = fail, loaded

    def info(self):
        return {"name": "surgical_v2_best.pt", "weights": "models/v2/surgical_v2_best.pt", "conf": 0.35, "crop": CROP, "loaded": self.loaded,
                "error": "" if self.loaded else "no weights"}

    def detect(self, bgr):
        if self.fail:
            raise RuntimeError("boom")
        poly = [[100, 100], [300, 100], [300, 200], [100, 200]]                   # FULL-frame pixels
        return [Detected(3, "scissors_large", 0.91, [100, 100, 300, 200], poly),
                Detected(0, "stick", 0.5, [50, 50, 60, 60], [[50, 50], [60, 50]])]    # 2 points: not a polygon


class Sampler(unittest.TestCase):
    def test_every_class_and_pair_about_equally_often_and_the_size_mix(self):
        cov, rng = O.Coverage(), random.Random(7)
        prev = None
        for _ in range(600):
            tools = O.pick_set(cov, rng, [prev] if prev else [])
            self.assertTrue(2 <= len(tools) <= 6 and len(set(tools)) == len(tools))
            self.assertTrue(set(tools) <= set(CLASSES))
            cov.add(tools)
            prev = tools
        c = list(cov.cls.values())
        self.assertLess(max(c) / min(c), 1.25, cov.cls)
        p = list(cov.pair.values())
        self.assertGreater(min(p), 0)
        self.assertLess(max(p) / min(p), 1.35, (min(p), max(p)))
        n = cov.scenes
        self.assertAlmostEqual(cov.size[2] / n, 0.40, delta=0.03)
        self.assertAlmostEqual((cov.size[3] + cov.size[4]) / n, 0.35, delta=0.03)
        self.assertAlmostEqual((cov.size[5] + cov.size[6]) / n, 0.25, delta=0.03)

    def test_all_15_pairs_are_covered_early(self):
        cov, rng = O.Coverage(), random.Random(3)
        for _ in range(40):
            cov.add(O.pick_set(cov, rng))
        self.assertEqual(cov.to_json()["pairs_covered"], 15)

    def test_a_skipped_set_is_not_given_again_even_when_it_is_the_best(self):
        cov, rng = O.Coverage(), random.Random(1)
        first = O.pick_set(cov, rng)
        for _ in range(20):
            self.assertNotEqual(frozenset(O.pick_set(cov, rng, [first])), frozenset(first))


class Collect(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.gate, self.det, self.other = FakeGate(), FakeDetector(), [False]
        self.lines = []
        self.c = self.make()

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)
        shutil.rmtree(self.out, ignore_errors=True) if hasattr(self, "out") else None

    def make(self, day="20261222"):
        return O.OverlapCollector(self.gate, lambda: self.det, self.root, other_active=lambda: self.other[0],
                                  rng=random.Random(5), log=self.lines.append, day=day)

    def shot_dir(self, n, k, day="20261222"):
        return os.path.join(self.root, day, "scene_%03d_shot_%d" % (n, k))

    def test_a_shot_is_saved_with_everything_and_the_card_is_not_a_label(self):
        card = dict(self.c.card)
        self.assertEqual(self.c.capture(), (True, ""))
        d = self.shot_dir(card["scene"], 1)
        self.assertEqual(sorted(os.listdir(d)), ["color.png", "depth_mm.png", "intrinsics.json", "prelabels.json", "shot.json"])
        import cv2
        self.assertEqual(cv2.imread(os.path.join(d, "color.png")).shape, (480, 640, 3))
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        self.assertEqual(depth.dtype, np.uint16)
        self.assertEqual(int(depth[0, 0]), 500)
        meta = load(os.path.join(d, "shot.json"))
        self.assertEqual((meta["scene"], meta["shot"]), (card["scene"], 1))
        self.assertEqual(meta["tools_on_card"], card["tools"])
        self.assertIn("NOT a label", meta["card_note"])
        self.assertEqual(meta["crop"]["rect_x0_y0_x1_y1"], CROP)
        self.assertEqual(meta["robot"]["joints_deg"], [10.0, -90.0, 90.0, -90.0, -90.0, 0.0])
        self.assertEqual(meta["robot"]["capture_pose_deg"], [10.0, -90.0, 90.0, -90.0, -90.0, 0.0])
        pre = load(os.path.join(d, "prelabels.json"))
        self.assertEqual(pre["note"], "prelabel - not ground truth")
        self.assertEqual(pre["model"]["name"], "surgical_v2_best.pt")
        self.assertEqual([i["class"] for i in pre["instances"]], ["scissors_large", "stick"])
        self.assertEqual(pre["instances"][0]["score"], 0.91)
        self.assertNotIn("tools_on_card", pre)                                    # the card never reaches the pre-labels

    def test_three_shots_then_the_next_card_by_itself(self):
        n = self.c.card["scene"]
        for k in (1, 2, 3):
            self.assertEqual(self.c.card["shot"], k)
            self.assertEqual(self.c.capture(), (True, ""))
        self.assertEqual(self.c.card["scene"], n + 1)
        self.assertEqual(self.c.card["shot"], 1)
        self.assertTrue(all(os.path.isdir(self.shot_dir(n, k)) for k in (1, 2, 3)))
        s = self.c.snapshot()
        self.assertEqual((s["scenes"], s["shots"]), (1, 3))
        self.assertTrue(s["has_last"])
        self.assertTrue(self.c.last_jpeg().startswith(b"\xff\xd8"))

    def test_no_picture_away_from_the_capture_pose(self):
        self.gate.at_pose = False
        ok, err = self.c.capture()
        self.assertFalse(ok)
        self.assertIn("not at the capture pose", err)
        self.assertIn("J2", err)
        self.assertFalse(os.path.exists(os.path.join(self.root, "20261222")))
        self.assertFalse(self.c.snapshot()["pose"]["at_pose"])

    def test_a_frame_from_before_the_press_is_never_used(self):
        self.gate.old = time.time() - 5.0                  # the gate only has old frames (the hand was still in the view)
        import or_dashboard.collect.overlap as mod
        mod.FRESH_WAIT_S, keep = 0.3, mod.FRESH_WAIT_S
        try:
            ok, err = self.c.capture()
        finally:
            mod.FRESH_WAIT_S = keep
        self.assertFalse(ok)
        self.assertIn("No new picture", err)
        self.assertEqual(self.c.snapshot()["shots"], 0)

    def test_stays_out_of_the_way_while_the_standard_collection_runs(self):
        self.other[0] = True
        ok, err = self.c.capture()
        self.assertFalse(ok)
        self.assertIn("STOP", err)
        self.assertTrue(self.c.snapshot()["busy_elsewhere"])

    def test_next_and_skip_give_a_new_card_and_keep_what_was_saved(self):
        n, tools = self.c.card["scene"], list(self.c.card["tools"])
        self.c.capture()
        self.assertEqual(self.c.next_scene(), (True, ""))
        self.assertEqual(self.c.card["scene"], n + 1)
        self.assertNotEqual(self.c.card["tools"], tools)
        self.assertTrue(os.path.isdir(self.shot_dir(n, 1)))
        before = list(self.c.card["tools"])
        self.c.skip()
        self.assertEqual(self.c.card["scene"], n + 1)                    # nothing saved for it: the number is reused
        self.assertNotEqual(self.c.card["tools"], before)

    def test_a_model_failure_still_saves_the_picture_and_says_so(self):
        self.det.fail = True
        self.assertEqual(self.c.capture(), (True, ""))
        scene = min(self.c.scenes)
        pre = load(os.path.join(self.shot_dir(scene, 1), "prelabels.json"))
        self.assertEqual(pre["instances"], [])
        self.assertIn("model failed", pre["error"])
        self.assertIn("model failed", load(os.path.join(self.shot_dir(scene, 1), "shot.json"))["prelabel_error"])

    def test_a_restart_continues_the_numbers_and_the_counts(self):
        for _ in range(4):
            self.c.capture()                                    # scene 1 (3 shots) + shot 1 of scene 2
        again = self.make()
        s = again.snapshot()
        self.assertEqual((s["scenes"], s["shots"]), (2, 4))
        self.assertEqual(again.card["scene"], 3)
        self.assertEqual(sum(s["coverage"]["classes"].values()), len(self.c.scenes[1]) + len(self.c.scenes[2]))
        self.assertEqual(self.make(day="20261223").snapshot()["shots"], 0)        # another day = another session folder

    def test_the_page_state_has_the_card_with_colours_and_the_pair_counter(self):
        s = self.c.snapshot()
        self.assertTrue(s["available"])
        self.assertEqual({t["tool"] for t in s["card"]["tools"]}, set(s["card"]["tools"][i]["tool"] for i in range(len(s["card"]["tools"]))))
        self.assertTrue(all(t["color"].startswith("#") for t in s["card"]["tools"]))
        self.assertEqual((s["card"]["shot"], s["card"]["shots"]), (1, 3))
        self.assertEqual((s["coverage"]["pairs_covered"], s["coverage"]["pairs_total"]), (0, 15))

    def test_unavailable_says_why_and_does_nothing(self):
        u = O.Unavailable("no capture pose saved")
        self.assertEqual(u.snapshot(), {"available": False, "why": "no capture pose saved"})
        self.assertEqual(u.capture(), (False, "no capture pose saved"))


class Export(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.c = O.OverlapCollector(FakeGate(), lambda: FakeDetector(), self.root, rng=random.Random(2), log=lambda s: None, day="20261222")
        for _ in range(4):
            self.c.capture()
        self.out = os.path.join(self.root, "pack.zip")

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)

    def test_pack_has_cropped_images_labels_and_the_prelabels_as_editable_polygons(self):
        path, n = MP.pack(self.c.day_dir, out=self.out)
        self.assertEqual(n, 4)
        z = zipfile.ZipFile(path)
        names = z.namelist()
        imgs = [x for x in names if x.startswith("overlap_pack/images/")]
        self.assertEqual(len(imgs), 4)
        import cv2
        im = cv2.imdecode(np.frombuffer(z.read(imgs[0]), np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(im.shape[:2], (356, 565))                                # cut to the training crop
        labels = json.loads(z.read("overlap_pack/cvat_labels.json"))
        self.assertEqual([l["name"] for l in labels], list(CLASSES))
        self.assertTrue(all(l["type"] == "polygon" for l in labels))
        self.assertIn("overlap_pack/README_FOR_ANNOTATOR.md", names)
        coco = json.loads(zipfile.ZipFile(io.BytesIO(z.read("overlap_pack/prelabels_coco.zip"))).read("annotations/instances_default.json"))
        self.assertEqual([c["name"] for c in coco["categories"]], list(CLASSES))
        self.assertEqual(len(coco["images"]), 4)
        self.assertEqual(coco["images"][0]["file_name"], os.path.basename(imgs[0]))
        self.assertEqual(len(coco["annotations"]), 4)                              # 1 polygon per shot; the 2-point guess is dropped
        a = coco["annotations"][0]
        self.assertEqual(a["category_id"], CLASSES.index("scissors_large") + 1)
        self.assertEqual(a["segmentation"], [[61.0, 69.0, 261.0, 69.0, 261.0, 169.0, 61.0, 169.0]])      # shifted by the crop (39, 31)
        self.assertEqual(a["bbox"], [61.0, 69.0, 200.0, 100.0])
        self.assertEqual(a["area"], 20000.0)
        self.assertIn("not ground truth", a["attributes"]["prelabel"])
        self.assertNotIn("tools_on_card", json.dumps(coco))                       # the card is not a label

    def test_export_button_writes_the_pack_and_refuses_when_empty(self):
        self.c.exporter = type("E", (), {"pack": staticmethod(lambda d: MP.pack(d, out=self.out))})
        ok, msg = self.c.export()
        self.assertTrue(ok, msg)
        self.assertIn("4 pictures", msg)
        self.assertTrue(os.path.isfile(self.out))
        empty = O.OverlapCollector(FakeGate(), lambda: FakeDetector(), self.root, log=lambda s: None, day="20261299")
        self.assertEqual(empty.export(), (False, "No shots yet."))


class Http(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.app = type("App", (), {})()
        self.app.overlap = O.OverlapCollector(FakeGate(), lambda: FakeDetector(), self.root, rng=random.Random(4), log=lambda s: None,
                                              day="20261222")
        self.port = free_port()
        self.httpd = serve(self.app, "127.0.0.1", self.port)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        shutil.rmtree(self.root, ignore_errors=True)

    def call(self, path, post=False):
        req = urllib.request.Request("http://127.0.0.1:%d%s" % (self.port, path), data=b"{}" if post else None,
                                     method="POST" if post else "GET")
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def test_routes(self):
        self.assertEqual(self.call("/overlap/last.jpg")[0], 404)
        code, body = self.call("/api/overlap/capture", post=True)
        self.assertEqual(code, 200)
        self.assertTrue(json.loads(body)["ok"])
        s = json.loads(self.call("/api/overlap/state")[1])
        self.assertEqual((s["shots"], s["card"]["shot"]), (1, 2))
        self.assertEqual(self.call("/overlap/last.jpg")[1][:2], b"\xff\xd8")
        self.assertTrue(json.loads(self.call("/api/overlap/next", post=True)[1])["ok"])
        self.assertTrue(json.loads(self.call("/api/overlap/skip", post=True)[1])["ok"])
        self.assertEqual(self.call("/api/overlap/nonsense", post=True)[0], 404)
        for f in ("overlap.js", "overlap.css"):
            self.assertEqual(self.call("/static/" + f)[0], 200)
        page = self.call("/collect")[1].decode()
        self.assertIn("overlap.js", page)
        self.assertIn("Capture", page)


if __name__ == "__main__":
    unittest.main()
