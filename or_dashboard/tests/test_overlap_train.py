"""The return path of the Overlap data: CVAT COCO export -> YOLO-seg (pieces of one tool joined into ONE instance), the split by scene,
and the scoring functions of the v2-vs-new evaluation. Synthetic data only: no weights, no camera."""
import io
import json
import os
import shutil
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                    # noqa: E402
import numpy as np                                            # noqa: E402

import or_dashboard                                           # noqa: E402,F401
from labelling import make_overlap_pack as MP                 # noqa: E402
from labelling import overlap_to_yolo as Y                    # noqa: E402
from or_dashboard.tools import eval_overlap as E              # noqa: E402

CLS = list(Y.CLASSES)


def rect(x0, y0, x1, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float64)


def raster(poly, shape=(200, 300)):
    m = np.zeros(shape, np.uint8)
    cv2.fillPoly(m, [np.round(np.asarray(poly)).astype(np.int32)], 1)
    return m.astype(bool)


class Merge(unittest.TestCase):
    def test_a_tool_cut_in_two_becomes_one_polygon_that_covers_both_pieces_and_not_the_gap(self):
        a, b = rect(20, 80, 100, 100), rect(140, 80, 220, 100)          # a bar of 200 px with a 40 px gap where another tool lies
        poly = Y.join_pieces([a, b])
        self.assertEqual(poly.ndim, 2)
        m, ma, mb = raster(poly), raster(a), raster(b)
        self.assertGreaterEqual(np.logical_and(m, ma | mb).sum() / (ma | mb).sum(), 0.97)       # both pieces are in it
        gap = np.zeros_like(m)
        gap[82:98, 106:134] = True
        self.assertLess((m & gap).sum() / gap.sum(), 0.05)                                     # the bridge has no width
        self.assertLess(m.sum(), 1.03 * (ma.sum() + mb.sum()))

    def test_three_pieces_and_the_order_does_not_matter(self):
        p = [rect(10, 10, 40, 40), rect(100, 10, 130, 40), rect(190, 10, 220, 40)]
        want = sum(raster(x).sum() for x in p)
        for order in ([0, 1, 2], [2, 0, 1], [1, 2, 0]):
            m = raster(Y.join_pieces([p[i] for i in order]))
            self.assertGreaterEqual(m.sum(), 0.97 * want)
            self.assertLess(m.sum(), 1.06 * want)       # a bridge is a 1 px line: tiny against a real tool
            for x in p:
                self.assertGreaterEqual((m & raster(x)).sum() / raster(x).sum(), 0.95)

    def test_one_piece_is_unchanged_and_a_tiny_one_is_dropped(self):
        a = rect(10, 10, 60, 40)
        np.testing.assert_allclose(Y.join_pieces([a]), a)
        self.assertEqual(len(Y.join_pieces([a, rect(100, 100, 101, 101)])), 4)
        self.assertIsNone(Y.join_pieces([rect(1, 1, 2, 2)]))

    def test_merge_multi_segment_gives_one_closed_walk(self):
        s = Y.merge_multi_segment([rect(0, 0, 10, 10), rect(30, 0, 40, 10)])
        self.assertEqual(sum(len(x) for x in s), 10)                       # 2 x (4 points + the closing point)


def coco(images, anns, cats=CLS):
    return {"images": [{"id": i + 1, "file_name": n + ".png", "width": w, "height": h} for i, (n, w, h) in enumerate(images)],
            "annotations": anns, "categories": [{"id": i + 1, "name": c} for i, c in enumerate(cats)]}


def ann(aid, img, cls, poly, **extra):
    d = {"id": aid, "image_id": img, "category_id": CLS.index(cls) + 1, "segmentation": [list(map(float, np.asarray(poly).ravel()))],
         "area": 1.0, "iscrowd": 0}
    d.update(extra)
    return d


class Coco(unittest.TestCase):
    def test_pieces_of_a_class_in_one_picture_are_one_instance_one_line(self):
        c = coco([("scene_001_shot_1", 300, 200)],
                 [ann(1, 1, "stick", rect(20, 80, 100, 100)), ann(2, 1, "stick", rect(140, 80, 220, 100)),
                  ann(3, 1, "tweezers", rect(20, 10, 80, 40))])
        e, rep = Y.coco_instances(c)
        lines, joined = Y.yolo_lines(e["scene_001_shot_1"])
        self.assertEqual(len(lines), 2)
        self.assertEqual(joined, 1)
        self.assertEqual([int(l.split()[0]) for l in lines], [CLS.index("stick"), CLS.index("tweezers")])
        stick = np.array(lines[0].split()[1:], float).reshape(-1, 2)
        self.assertTrue(((stick >= 0) & (stick <= 1)).all())
        self.assertGreaterEqual(len(stick), 8)
        self.assertEqual(rep, {})

    def test_group_ids_when_asked_keep_two_tools_of_a_class_apart_and_by_default_they_are_one(self):
        a = [ann(1, 1, "scissors", rect(10, 10, 50, 50), group=1), ann(2, 1, "scissors", rect(60, 10, 100, 50), group=1),
             ann(3, 1, "scissors", rect(150, 100, 200, 150), group=2)]
        c = coco([("scene_002_shot_1", 300, 200)], a)
        e, _ = Y.coco_instances(c, "groups")
        self.assertEqual(len(Y.yolo_lines(e["scene_002_shot_1"])[0]), 2)
        e, rep = Y.coco_instances(c, "classes")
        self.assertEqual(len(Y.yolo_lines(e["scene_002_shot_1"])[0]), 1)
        self.assertEqual(sum(rep.values()), 1)                                           # "2+ groups joined" is reported

    def test_masks_and_degenerate_polygons_are_skipped_and_counted(self):
        c = coco([("scene_003_shot_1", 300, 200)],
                 [dict(ann(1, 1, "stick", rect(0, 0, 5, 5)), segmentation={"counts": [1, 2], "size": [200, 300]}),
                  dict(ann(2, 1, "stick", rect(0, 0, 5, 5)), segmentation=[[1, 1, 2, 2]]), ann(3, 1, "stick", rect(10, 10, 60, 40))])
        e, rep = Y.coco_instances(c)
        self.assertEqual(len(Y.yolo_lines(e["scene_003_shot_1"])[0]), 1)
        self.assertEqual(sum(rep.values()), 2)

    def test_read_coco_from_a_cvat_zip_and_a_json(self):
        c = coco([("scene_004_shot_1", 300, 200)], [])
        d = tempfile.mkdtemp()
        try:
            zp = os.path.join(d, "x.zip")
            with zipfile.ZipFile(zp, "w") as z:
                z.writestr("annotations/instances_default.json", json.dumps(c))
            self.assertEqual(Y.read_coco(zp)["images"][0]["file_name"], "scene_004_shot_1.png")
            jp = os.path.join(d, "a.json")
            json.dump(c, open(jp, "w"))
            self.assertEqual(len(Y.read_coco(jp)["images"]), 1)
        finally:
            shutil.rmtree(d, ignore_errors=True)


class Split(unittest.TestCase):
    def sizes(self):
        k = [2] * 22 + [3] * 10 + [4] * 10 + [5] * 7 + [6] * 7
        return {i + 1: n for i, n in enumerate(k)}

    def test_about_15_percent_by_scene_every_group_in_test_and_it_is_repeatable(self):
        s = Y.split_by_scene(self.sizes())
        test = [k for k, v in s.items() if v == "test"]
        self.assertEqual(len(s), 56)
        self.assertTrue(7 <= len(test) <= 10, len(test))
        for lo, hi in ((2, 2), (3, 4), (5, 6)):
            self.assertTrue(any(lo <= self.sizes()[k] <= hi for k in test))
        self.assertEqual(s, Y.split_by_scene(self.sizes()))
        self.assertNotEqual(s, Y.split_by_scene(self.sizes(), seed=1))


class Build(unittest.TestCase):
    """End to end on fake shots: crop, labels, split by scene, nothing of a test scene in train."""

    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.shots, self.out = os.path.join(self.d, "shots"), os.path.join(self.d, "yolo")
        self.images, self.anns = [], []
        aid = 0
        for scene in range(1, 21):
            tools = CLS[:2] if scene % 2 else CLS[:4]
            for k in (1, 2, 3):
                key = "scene_%03d_shot_%d" % (scene, k)
                os.makedirs(os.path.join(self.shots, key))
                cv2.imwrite(os.path.join(self.shots, key, "color.png"), np.full((480, 640, 3), 80, np.uint8))
                json.dump({"scene": scene, "shot": k, "tools_on_card": tools, "crop": {"rect_x0_y0_x1_y1": [39, 31, 604, 387]}},
                          open(os.path.join(self.shots, key, "shot.json"), "w"))
                self.images.append((key, 565, 356))
                iid = len(self.images)
                aid += 1
                self.anns.append(ann(aid, iid, "stick", rect(10, 10, 100, 40)))
                aid += 1
                self.anns.append(ann(aid, iid, "stick", rect(150, 10, 240, 40)))          # the same stick, cut in two
                aid += 1
                self.anns.append(ann(aid, iid, "scissors", rect(10, 100, 120, 200)))
        self.coco = os.path.join(self.d, "export.json")
        json.dump(coco(self.images, self.anns), open(self.coco, "w"))

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def test_dataset_split_by_scene_with_joined_pieces(self):
        rep = Y.build([self.coco], self.shots, self.out, say=lambda s: None)
        split = json.load(open(os.path.join(self.out, "split.json")))
        tr, te = set(split["train_scenes"]), set(split["test_scenes"])
        self.assertFalse(tr & te)
        self.assertEqual(len(tr | te), 20)
        self.assertTrue(2 <= len(te) <= 4)
        for sp, scenes in (("train", tr), ("test", te)):                       # every shot of a scene in the SAME split
            names = sorted(os.listdir(os.path.join(self.out, "images", sp)))
            self.assertEqual(len(names), 3 * len(scenes))
            self.assertEqual({Y.scene_no(n) for n in names}, scenes)
            for n in names:
                lab = open(os.path.join(self.out, "labels", sp, n.replace(".png", ".txt"))).read().splitlines()
                self.assertEqual([int(x.split()[0]) for x in lab], [0, 1])       # ONE stick (joined) + one scissors
        im = cv2.imread(os.path.join(self.out, "images", "train", sorted(os.listdir(os.path.join(self.out, "images", "train")))[0]))
        self.assertEqual(im.shape[:2], (356, 565))
        self.assertEqual(rep["tools_joined_from_pieces"], 60)
        yaml = open(os.path.join(self.out, "data.yaml")).read()
        self.assertIn("0: stick", yaml)
        self.assertIn("5: tweezers", yaml)
        self.assertIn("val: images/test", yaml)

    def test_wrong_picture_size_unlabelled_pictures_and_two_exports_of_one_picture(self):
        bad = coco([(k, 100, 100) for k, _, _ in self.images[:1]], [])
        p = os.path.join(self.d, "bad.json")
        json.dump(bad, open(p, "w"))
        with self.assertRaises(ValueError):
            Y.build([p], self.shots, self.out, say=lambda s: None)
        with self.assertRaises(ValueError):
            Y.build([self.coco, self.coco], self.shots, self.out, say=lambda s: None)
        half = coco(self.images, self.anns[:-3])                                    # the last picture has no polygons
        p2 = os.path.join(self.d, "half.json")
        json.dump(half, open(p2, "w"))
        rep = Y.build([p2], self.shots, os.path.join(self.d, "yolo2"), say=lambda s: None)
        self.assertEqual(rep["pictures_without_polygons_skipped"], ["scene_020_shot_3"])
        self.assertEqual(rep["pictures"], 59)


class Scoring(unittest.TestCase):
    def test_matching_needs_the_same_class_and_iou_and_is_one_to_one(self):
        a = raster(rect(10, 10, 110, 60))
        near = raster(rect(14, 10, 114, 60))
        far = raster(rect(150, 100, 250, 150))
        n = E.match_masks([("stick", a), ("tweezers", far)], [("stick", near), ("scissors", far), ("stick", near)])
        self.assertEqual(dict(n), {"stick": 1})

    def test_summary_found_exact_extra_and_groups(self):
        r1 = E.count_row({"stick": 1, "scissors": 1}, {"stick": 1, "scissors": 1}, {"stick": 1, "scissors": 1})
        r2 = E.count_row({"stick": 1, "scissors": 1}, {"stick": 1, "tweezers": 1}, {"stick": 1})
        s = E.summarize([r1, r2])
        self.assertEqual(s["frames"], 2)
        self.assertEqual(s["exact_pct"], 50.0)
        self.assertEqual(s["found_count_pct"], 75.0)
        self.assertEqual(s["found_iou_pct"], 75.0)
        self.assertEqual(s["extra"], 1)
        self.assertIsNone(E.summarize([E.count_row({"stick": 1}, {"stick": 1})])["found_iou_pct"])
        g = E.by_group([r1, r2], ["clutter", "on_top"])
        self.assertEqual((g["clutter"]["exact_pct"], g["on_top"]["exact_pct"]), (100.0, 0.0))
        self.assertEqual([E.size_group(n) for n in (2, 3, 4, 5, 6)], ["2 tools", "3-4 tools", "3-4 tools", "5-6 tools", "5-6 tools"])

    def test_label_masks_put_crop_labels_back_in_full_frame_pixels(self):
        d = tempfile.mkdtemp()
        try:
            f = os.path.join(d, "a.txt")
            open(f, "w").write("1 0.1 0.1 0.5 0.1 0.5 0.5 0.1 0.5\n")
            (name, m), = E.label_masks(f, (39, 31, 604, 387), (480, 640, 3))
            self.assertEqual(name, "scissors")
            ys, xs = np.where(m)
            self.assertAlmostEqual(xs.min(), 39 + 0.1 * 565, delta=2)
            self.assertAlmostEqual(ys.min(), 31 + 0.1 * 356, delta=2)
        finally:
            shutil.rmtree(d, ignore_errors=True)


class Pack(unittest.TestCase):
    def test_the_annotator_readme_is_the_labelling_doc_and_the_split_is_even_by_scene(self):
        doc = open(MP.DOC, encoding="utf-8").read()
        for must in ("Group id", "filled", "5 pictures", "notes.txt", "about 1 cm"):
            self.assertIn(must, doc)
        d = tempfile.mkdtemp()
        try:
            for scene in range(1, 9):
                for k in (1, 2, 3):
                    p = os.path.join(d, "scene_%03d_shot_%d" % (scene, k))
                    os.makedirs(p)
                    json.dump({"scene": scene, "shot": k, "tools_on_card": CLS[:2 + scene % 4]}, open(os.path.join(p, "shot.json"), "w"))
            s = MP.split_scenes(d, ["osama", "qasem"])
            self.assertEqual(len(s["osama"]), 4)
            self.assertFalse(set(s["osama"]) & set(s["qasem"]))
        finally:
            shutil.rmtree(d, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
