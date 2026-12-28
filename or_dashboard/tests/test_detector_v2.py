"""v2 weights as the default: exact class names, the training crop (and masks put back in full-frame pixels), no TEMPORARY
warning for v2 (kept for v1), the speed test, the 6-tool count, replay skip of empty scenes, the batch script.
No weights, no camera: the YOLO model is replaced by a fake that answers on the CROPPED picture."""
import csv
import json
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                       # noqa: E402
import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard.tools import batch_detect as B                       # noqa: E402
from or_dashboard import control as C                            # noqa: E402
from or_dashboard import detector as D                           # noqa: E402
from or_dashboard.camera.replay_camera import ReplayCamera              # noqa: E402
from or_dashboard.tests.test_control import make_shots          # noqa: E402

X0, Y0, X1, Y1 = D.TRAIN_CROP


class FakeYolo:
    """Stands in for detector.Detector: records the picture size it got, answers in CROP pixels."""

    def __init__(self, names=None):
        self.names = dict(D.EXPECTED_NAMES if names is None else names)
        self.shapes = []

    def __call__(self, img):
        self.shapes.append(img.shape[:2])
        h, w = img.shape[:2]
        m = np.zeros((h, w), bool)
        m[10:40, 20:120] = True                                  # a stick at x 20..120, y 10..40 of what the model sees
        m2 = np.zeros((h, w), bool)
        m2[100:150, 200:260] = True
        return [{"class_id": 0, "class_name": "stick", "conf": 0.9, "box": [20, 10, 120, 40], "mask": m},
                {"class_id": 5, "class_name": "tweezers", "conf": 0.7, "box": [200, 100, 260, 150], "mask": m2}]


def yolo(name="surgical_v2_best.pt", names=None):
    """A YoloDetector set up as __init__ would, without loading weights."""
    y = D.YoloDetector.__new__(D.YoloDetector)
    y._d = FakeYolo(names)
    y.name, y.weights, y.conf = name, "x/" + name, 0.35
    y.classes = [str(v) for _, v in sorted(y._d.names.items())]
    if name not in D.TEMPORARY_WEIGHTS:
        D.check_names(y._d.names, name)
        y.crop = D.TRAIN_CROP
    return y


class NamesTest(unittest.TestCase):
    def test_exact_names_pass(self):
        D.check_names({0: "stick", 1: "scissors", 2: "round box", 3: "scissors_large", 4: "scissors_small", 5: "tweezers"}, "v2")

    def test_names_are_checked_by_name_not_by_index(self):
        self.assertEqual(D.check_names({0: "stick", 1: "scissors", 2: "round box"}, "v1"),             # v1: 3 of 6
                         {0: "stick", 1: "scissors", 2: "round box"})
        m = D.check_names({0: "scissors", 1: "stick", 2: "Round_Box", 3: "scissors-large", 4: "scissors_small", 5: "tweezers"}, "x")
        self.assertEqual(m, {0: "scissors", 1: "stick", 2: "round box", 3: "scissors_large", 4: "scissors_small", 5: "tweezers"})

    def test_only_unknown_names_are_refused_and_shown(self):
        for bad, shown in (({0: "stick", 1: "scissors", 2: "round box", 3: "scissors_large", 4: "scissors_small", 5: "tweezers",
                             6: "pen"}, "6 pen"), ({0: "stick", 1: "forceps"}, "1 forceps"), ({}, "none")):
            with self.assertRaises(D.ClassNamesError) as cm:
                D.check_names(bad, "other.pt")
            self.assertIn("other.pt", str(cm.exception))
            self.assertIn("not one of the 6 tools: %s" % shown, str(cm.exception))

    def test_model_ids_are_mapped_to_our_names(self):
        y = yolo("swapped.pt", {0: "tweezers", 1: "round box", 2: "stick", 3: "scissors", 4: "scissors_large", 5: "scissors_small"})
        y.name_map = D.check_names(y._d.names, y.name)
        dets = y.detect(np.zeros((480, 640, 3), np.uint8))          # the fake says class 0 "stick", class 5 "tweezers"
        self.assertEqual([(d.class_name, d.class_id) for d in dets], [("tweezers", 5), ("scissors_small", 4)])

    def test_make_detector_lets_the_names_error_through(self):
        real = D.YoloDetector

        def boom(*a, **k):
            raise D.ClassNamesError("bad names")
        D.YoloDetector = boom
        try:
            with self.assertRaises(D.ClassNamesError):
                D.make_detector("whatever.pt", say=lambda s: None)
        finally:
            D.YoloDetector = real

    def test_default_weights_are_v3(self):
        from or_dashboard.detector import DEFAULT_WEIGHTS
        self.assertEqual(DEFAULT_WEIGHTS, "v3/surgical_v3_overlap_winner.pt")


class CropTest(unittest.TestCase):
    def test_training_crop_is_565_by_356(self):
        self.assertEqual((X1 - X0, Y1 - Y0), (565, 356))

    def test_model_sees_the_crop_and_results_come_back_in_full_frame_pixels(self):
        y = yolo()
        frame = np.zeros((480, 640, 3), np.uint8)
        dets = y.detect(frame)
        self.assertEqual(y._d.shapes, [(356, 565)])
        stick = dets[0]
        self.assertEqual(stick.box, [20 + X0, 10 + Y0, 120 + X0, 40 + Y0])
        self.assertEqual(stick.mask.shape, (480, 640))
        ys, xs = np.nonzero(stick.mask)
        self.assertEqual((xs.min(), xs.max(), ys.min(), ys.max()), (20 + X0, 119 + X0, 10 + Y0, 39 + Y0))
        px = np.array(stick.polygon)
        self.assertGreaterEqual(px[:, 0].min(), 20 + X0)
        self.assertLessEqual(px[:, 1].max(), 40 + Y0)
        self.assertFalse(stick.mask[:Y0].any() or stick.mask[:, :X0].any())   # nothing outside the crop

    def test_mask_lines_up_with_depth(self):
        """The mean depth under the mapped mask is the depth of the object, not of the crop's top-left corner."""
        y = yolo()
        depth = np.full((480, 640), 900, np.uint16)
        depth[10 + Y0:40 + Y0, 20 + X0:120 + X0] = 600         # the stick, in full-frame pixels
        stick = y.detect(np.zeros((480, 640, 3), np.uint8))[0]
        self.assertEqual(int(depth[stick.mask].mean()), 600)

    def test_wrong_picture_size_is_an_error_not_a_silent_shift(self):
        with self.assertRaises(ValueError):
            yolo().detect(np.zeros((720, 1280, 3), np.uint8))

    def test_v1_runs_on_the_full_picture(self):
        y = yolo("surgical_v1_best.pt", {0: "stick", 1: "scissors", 2: "round box"})
        dets = y.detect(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(y._d.shapes, [(480, 640)])
        self.assertEqual(dets[0].box, [20, 10, 120, 40])

    def test_crop_check_warns_when_collect_crop_changed(self):
        folder = tempfile.mkdtemp()
        try:
            p = os.path.join(folder, "crop.json")
            with open(p, "w") as f:
                json.dump({"rect": list(D.TRAIN_CROP)}, f)
            self.assertEqual(D.crop_check(p), "")
            with open(p, "w") as f:
                json.dump({"rect": [0, 0, 640, 480]}, f)
            self.assertIn("training crop", D.crop_check(p))
            self.assertEqual(D.crop_check(os.path.join(folder, "missing.json")), "")
        finally:
            shutil.rmtree(folder, ignore_errors=True)

    def test_benchmark_times_the_cropped_model(self):
        y = yolo()
        ms = y.benchmark(np.zeros((480, 640, 3), np.uint8), frames=20)
        self.assertEqual(len(y._d.shapes), 20)
        self.assertEqual(set(y._d.shapes), {(356, 565)})
        self.assertGreaterEqual(ms, 0.0)


class InfoAndChipTest(unittest.TestCase):
    def test_v2_has_no_temporary_warning_v1_keeps_it(self):
        y = yolo()
        y.bench_ms = 127.4
        i = y.info()
        self.assertEqual(i["warning"], "")
        self.assertEqual(i["crop"], list(D.TRAIN_CROP))
        self.assertEqual(i["bench_ms"], 127)
        v1 = yolo("surgical_v1_best.pt", {0: "stick", 1: "scissors", 2: "round box"})
        self.assertIn("TEMPORARY", v1.info()["warning"])
        self.assertIsNone(v1.info()["crop"])

    def chip(self, y):
        class Loop:
            def result(self):
                return {"ms": 140.0}
        import threading
        app = C.ControlApp.__new__(C.ControlApp)
        app.detector, app.loop = y, Loop()
        app.weights_dir, app._mlock, app._loading, app._model_error, app._model_error_t = None, threading.Lock(), None, "", 0.0
        return app._chip_model()

    def test_model_chip_shows_file_name_and_time(self):
        y = yolo()
        y.bench_ms = 127.4
        c = self.chip(y)
        self.assertTrue(c["ok"])
        self.assertFalse(c["warn"])
        self.assertEqual(c["text"], "surgical_v2_best.pt")
        items = {it["name"]: it for it in c["items"]}
        self.assertIn("127 ms, average of 20 frames, imgsz 640", items["Model time (CPU)"]["value"])
        self.assertTrue(items["Model time (CPU)"]["ok"])
        self.assertIn("(565x356)", items["Crop before detection"]["value"])
        self.assertIn("140 ms", items["Live loop time"]["value"])
        y.bench_ms = 450
        self.assertFalse({it["name"]: it for it in self.chip(y)["items"]}["Model time (CPU)"]["ok"])

    def test_model_chip_marks_v1_temporary(self):
        v1 = yolo("surgical_v1_best.pt", {0: "stick", 1: "scissors", 2: "round box"})
        c = self.chip(v1)
        self.assertTrue(c["warn"])
        self.assertIn("TEMPORARY", c["detail"])


class CountTest(unittest.TestCase):
    def test_counts_cover_the_6_tools_in_order(self):
        dets = yolo().detect(np.zeros((480, 640, 3), np.uint8))
        c = D.count_tools(dets)
        self.assertEqual([x["class"] for x in c], list(D.CLASSES))
        self.assertEqual({x["class"]: x["n"] for x in c}["stick"], 1)
        self.assertEqual({x["class"]: x["n"] for x in c}["tweezers"], 1)
        self.assertEqual(sum(x["n"] for x in c), 2)
        self.assertEqual(sum(x["n"] for x in D.count_tools([])), 0)

    def test_loop_result_carries_counts_and_crop(self):
        folder = tempfile.mkdtemp()
        try:
            make_shots(folder)
            cam = ReplayCamera(folder, fps=50).open()
            from or_dashboard.tests.helpers import wait_for
            loop = D.DetectionLoop(cam, yolo()).start()
            self.assertTrue(wait_for(lambda: loop.result()["seq"] > 0, 3))
            r = loop.result()
            self.assertEqual(r["crop"], D.TRAIN_CROP)
            self.assertEqual({x["class"]: x["n"] for x in r["counts"]}["stick"], 1)
            json.dumps(r)
            loop.close()
            cam.close()
        finally:
            shutil.rmtree(folder, ignore_errors=True)


class ReplayTest(unittest.TestCase):
    def test_skip_empty_leaves_out_step0_and_empty_scenes(self):
        folder = tempfile.mkdtemp()
        try:
            make_shots(folder, n=2)
            for name in ("scene_010_step0", "scene_011_empty"):
                src = os.path.join(folder, "20261215", "scene_001_alone")
                shutil.copytree(src, os.path.join(folder, "20261215", name))
            before = sorted(os.listdir(os.path.join(folder, "20261215")))
            self.assertEqual(len(ReplayCamera(folder).shots), 4)
            shots = ReplayCamera(folder, skip_empty=True).shots
            self.assertEqual(len(shots), 2)
            self.assertTrue(all("_alone" in s for s in shots))
            self.assertEqual(sorted(os.listdir(os.path.join(folder, "20261215"))), before)   # read only
        finally:
            shutil.rmtree(folder, ignore_errors=True)


class BatchTest(unittest.TestCase):
    def test_batch_writes_pictures_and_counts_outside_the_dataset(self):
        root, out = tempfile.mkdtemp(), tempfile.mkdtemp()
        try:
            make_shots(root, n=2)
            shot = os.path.join(root, "20261215", "scene_001_alone", "shot_1")
            with open(os.path.join(shot, "shot.json"), "w") as f:
                json.dump({"truth": {"on_tray": [{"tool": "stick"}, {"tool": "tweezers"}]}}, f)
            before = {p: os.path.getmtime(p) for p in B.frames(root)}
            r = B.run(yolo(), root, out, say=lambda s: None)
            self.assertEqual(r["frames"], 2)
            self.assertEqual((r["judged"], r["matched"]), (1, 1))
            with open(os.path.join(out, "counts.csv"), newline="", encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(rows[0]["stick"], "1")
            self.assertEqual(rows[0]["tweezers"], "1")
            self.assertEqual(rows[0]["total"], "2")
            self.assertEqual(rows[0]["match"], "yes")
            self.assertEqual(rows[1]["match"], "")                 # no card truth
            for row in rows:
                img = cv2.imread(os.path.join(out, row["picture"]))
                self.assertEqual(img.shape, (480, 640, 3))
            self.assertEqual({p: os.path.getmtime(p) for p in B.frames(root)}, before)
            self.assertEqual(sorted(os.listdir(shot)), ["color.png", "depth_mm.png", "intrinsics.json", "shot.json"])
        finally:
            shutil.rmtree(root, ignore_errors=True)
            shutil.rmtree(out, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
