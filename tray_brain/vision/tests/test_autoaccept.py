"""Tests of auto-accept, the gallery, the Roboflow round trip and the Colab zips (no real model).

    cd tray_brain\\vision  &&  .venv\\Scripts\\python -m unittest discover -s tests -v
"""
import io
import json
import os
import sys
import threading
import unittest
import urllib.request
import zipfile
from http.server import ThreadingHTTPServer

import cv2
import numpy as np

VISION = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, VISION)

from common import TOOLS  # noqa: E402
import auto_accept as A  # noqa: E402
import label_common as L  # noqa: E402
import label_gallery  # noqa: E402
import label_sam  # noqa: E402
import label_tool  # noqa: E402
import make_sam_zip  # noqa: E402
import roboflow_io  # noqa: E402
import to_yolo  # noqa: E402
from test_labelling import Base  # noqa: E402

BOX = {"scissors": [[100, 200], [220, 200], [220, 250], [100, 250]],
       "round box": [[300, 100], [380, 100], [380, 180], [300, 180]],
       "stick": [[400, 300], [560, 300], [560, 320], [400, 320]]}


def set_pre(raw, key, tools, scores=None, top=None, unsure=()):
    """Rewrite the pre-label of one picture: `tools` found, with scores; `top` = the tool SAM calls on top."""
    scene, shot = key.rsplit("__shot_", 1)
    p = L.prelabel_path(raw, scene, int(shot))
    pre = json.load(open(p))
    dets = []
    for i, t in enumerate(tools):
        poly = BOX[t]
        xs, ys = [q[0] for q in poly], [q[1] for q in poly]
        dets.append({"id": i, "tool": t, "score": (scores or {}).get(t, 0.9), "scores": {t: 0.9}, "source": "text",
                     "prompt": t, "unsure_class": t in unsure, "on_top": t == top,
                     "box": [min(xs), min(ys), max(xs), max(ys)], "polygons": [poly]})
    card = next(s for s in L.load_inventory(raw)["scenes"] if s["scene"] == scene)["card"]
    pre.update(detections=dets, sam_top=top, compare=L.compare(card, tools, top))
    json.dump(pre, open(p, "w"))


class AutoBase(Base):
    def setUp(self):
        super().setUp()
        for n in (1, 4):                                   # the crops /collect makes (730 x 400), like TestCropPictures
            d = os.path.join(self.raw, "scene_%03d_alone" % n)
            for s in (1, 2, 3):
                img = cv2.imread(os.path.join(d, "shot_%d.jpg" % s))[40:440, 60:790]
                cv2.imwrite(os.path.join(d, "shot_%d_crop.jpg" % s), img)
                json.dump({"picture": "clean", "crop": {"file": "shot_%d_crop.jpg" % s}, "clean_check": {"version": 3}},
                          open(os.path.join(d, "shot_%d.json" % s), "w"))
        rc, out = self.quiet(label_sam.main, ["--raw", self.raw, "--fake", "--modes", "text"])
        self.assertEqual(rc, 0, out)
        inv = L.load_inventory(self.raw)
        self.keys = [L.key_of(s["scene"], sh) for s in inv["scenes"] for sh in L.sam_targets(s)]
        # card: scenes 1,2,4,6 alone = scissors; 3 on_top = scissors + round box (box on top); 5 empty
        for k in self.keys:
            n = int(k.split("_")[1])
            if n == 3:
                set_pre(self.raw, k, ["scissors", "round box"], top="round box")
            elif n == 5:
                set_pre(self.raw, k, [])
            else:
                set_pre(self.raw, k, ["scissors"])
        self.k1 = "scene_001_alone__shot_1"
        self.k4 = "scene_004_alone__shot_1"
        self.k4b = "scene_004_alone__shot_3"                # the moved shot: its own SAM run

    def by_key(self, thr=None):
        return {u["key"]: u for u in A.units(self.raw, thr)["units"]}


class TestJudge(AutoBase):
    def test_all_matching_pictures_are_green(self):
        c = A.units(self.raw)["counts"]
        self.assertEqual((c["total"], c["green"], c["red"]), (len(self.keys), len(self.keys), 0))

    def test_every_rule_turns_a_picture_red(self):
        set_pre(self.raw, self.k1, ["scissors", "stick"])                                  # extra tool
        set_pre(self.raw, "scene_002_alone__shot_1", [])                                   # missing tool
        set_pre(self.raw, "scene_003_on_top__shot_1", ["scissors", "round box"], top="scissors")     # wrong on top
        set_pre(self.raw, self.k4, ["scissors"], scores={"scissors": 0.45})                # low score
        set_pre(self.raw, self.k4b, ["scissors"], unsure=("scissors",))                    # unsure class
        u = self.by_key()
        self.assertEqual({k: v["final"] for k, v in u.items() if v["final"] == "review"}.keys(),
                         {self.k1, "scene_002_alone__shot_1", "scene_003_on_top__shot_1", self.k4, self.k4b})
        self.assertIn("extra stick", u[self.k1]["reasons"])
        self.assertIn("missing scissors", u["scene_002_alone__shot_1"]["reasons"])
        self.assertTrue(any(r.startswith("on top") for r in u["scene_003_on_top__shot_1"]["reasons"]))
        self.assertTrue(any(r.startswith("low score") for r in u[self.k4]["reasons"]))
        self.assertTrue(any(r.startswith("unsure") for r in u[self.k4b]["reasons"]))

    def test_the_threshold_moves_pictures(self):
        set_pre(self.raw, self.k4, ["scissors"], scores={"scissors": 0.7})
        self.assertEqual(self.by_key(0.6)[self.k4]["final"], "accept")
        self.assertEqual(self.by_key(0.8)[self.k4]["final"], "review")
        self.assertEqual(self.by_key(0.7)[self.k4]["final"], "accept")                     # exactly the limit passes

    def test_two_of_the_same_tool_are_not_one(self):
        set_pre(self.raw, self.k1, ["scissors", "scissors"])
        self.assertEqual(self.by_key()[self.k1]["final"], "review")


class TestApply(AutoBase):
    def test_apply_writes_green_with_copies_and_marks_them_auto(self):
        set_pre(self.raw, self.k4, ["scissors"], scores={"scissors": 0.3})
        r = A.apply(self.raw)
        self.assertEqual(r["counts"]["red"], 1)
        rec = json.load(open(L.reviewed_path(self.raw, "scene_001_alone", 1)))
        self.assertTrue(rec["auto_accepted"])
        self.assertFalse(rec["reviewed_by_human"])
        self.assertEqual(rec["image_rel"], "scene_001_alone/shot_1_crop.jpg")
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_001_alone", 2)))   # a copied shot
        self.assertFalse(os.path.exists(L.reviewed_path(self.raw, "scene_004_alone", 1)))  # red: not written
        top = json.load(open(L.reviewed_path(self.raw, "scene_003_on_top", 1)))
        self.assertEqual([m["on_top"] for m in top["masks"] if m["tool"] == "round box"], [True])

    def test_auto_accepted_are_not_counted_as_human_work_and_go_to_yolo(self):
        A.apply(self.raw)
        s = L.summary(self.raw)
        self.assertEqual(s["units_reviewed"], 0)
        dest = os.path.join(self.d, "yolo")
        rc, txt = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", dest])
        self.assertEqual(rc, 0, txt)
        rep = json.load(open(os.path.join(dest, "export_report.json")))
        self.assertGreater(rep["_auto_accepted_pictures"], 0)
        self.assertEqual(rep["_human_reviewed_pictures"], 0)
        imgs = os.listdir(os.path.join(dest, "images", "train"))
        self.assertTrue(imgs)
        rc, txt = self.quiet(to_yolo.main, ["--raw", self.raw, "--dest", dest, "--force", "--no-auto"])
        self.assertEqual(rc, 1)                                                           # nothing human-reviewed

    def test_flip_to_review_takes_back_the_auto_accept_and_human_review_wins(self):
        g = label_gallery.Gallery(self.raw)
        A.apply(self.raw)
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_001_alone", 1)))
        st = g.flip(self.k1)                                                              # green -> red
        self.assertEqual(next(u for u in st["units"] if u["key"] == self.k1)["final"], "review")
        self.assertEqual(load_overrides(self.raw), {self.k1: "review"})
        r = g.save()
        self.assertGreaterEqual(r["auto_accepts_taken_back"], 2)                          # the picture + its copied shots
        self.assertFalse(os.path.exists(L.reviewed_path(self.raw, "scene_001_alone", 1)))
        st = g.flip(self.k1)                                                              # back to the rules' verdict
        self.assertEqual(load_overrides(self.raw), {})
        g.save()
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_001_alone", 1)))
        # a human review in the label tool is never undone by the gallery
        store = label_tool.Store(self.raw, label_tool.Sam2(fake=True))
        store.save(self.k4, store.item(self.k4)["masks"])
        with self.assertRaises(ValueError):
            g.flip(self.k4)
        g.set_threshold(0.99)
        g.save()
        self.assertTrue(json.load(open(L.reviewed_path(self.raw, "scene_004_alone", 1)))["reviewed_by_human"])

    def test_a_red_picture_flipped_to_green_is_accepted(self):
        set_pre(self.raw, self.k4, ["scissors"], scores={"scissors": 0.3})
        g = label_gallery.Gallery(self.raw)
        g.flip(self.k4)
        g.save()
        rec = json.load(open(L.reviewed_path(self.raw, "scene_004_alone", 1)))
        self.assertTrue(rec["auto_accepted"])


def load_overrides(raw):
    return A.load_state(raw)["overrides"]


class TestGallery(AutoBase):
    def test_thumbnail_is_a_jpeg_with_masks(self):
        g = label_gallery.Gallery(self.raw)
        small = g.thumb(self.k1)
        big = g.thumb(self.k1, big=True)
        a = cv2.imdecode(np.frombuffer(small, np.uint8), 1)
        b = cv2.imdecode(np.frombuffer(big, np.uint8), 1)
        self.assertEqual(a.shape[1], label_gallery.THUMB_W)
        self.assertEqual(b.shape[:2], (400, 730))                                          # the crop at full size
        plain = cv2.imread(os.path.join(self.raw, "scene_001_alone", "shot_1_crop.jpg"))
        self.assertGreater(np.abs(b.astype(int) - plain.astype(int)).sum(), 0)             # something was drawn

    def test_http_endpoints(self):
        g = label_gallery.Gallery(self.raw)
        srv = ThreadingHTTPServer(("127.0.0.1", 0), label_gallery.make_handler(g))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        base = "http://127.0.0.1:%d" % srv.server_address[1]
        try:
            st = json.load(urllib.request.urlopen(base + "/api/state"))
            self.assertEqual(st["counts"]["green"], len(self.keys))
            req = urllib.request.Request(base + "/api/threshold", json.dumps({"value": 0.95}).encode(),
                                         {"Content-Type": "application/json"})
            self.assertEqual(json.load(urllib.request.urlopen(req))["threshold"], 0.95)
            # at 0.95 only the empty tray stays green (no mask = no score below the limit)
            self.assertEqual(json.load(urllib.request.urlopen(base + "/api/state"))["counts"]["green"], 1)
            img = urllib.request.urlopen(base + "/thumb?key=" + self.k1).read()
            self.assertTrue(img.startswith(b"\xff\xd8"))
            self.assertIn(b"<title>", urllib.request.urlopen(base + "/").read())
        finally:
            srv.shutdown()


class TestRoboflow(AutoBase):
    def setUp(self):
        super().setUp()
        set_pre(self.raw, self.k4, ["scissors", "stick"])                    # red: extra stick
        set_pre(self.raw, "scene_003_on_top__shot_1", ["scissors"], top=None)   # red: round box missing
        A.apply(self.raw)                                                     # the rest is green

    def test_export_has_only_the_red_pictures(self):
        rc, out = self.quiet(roboflow_io.main, ["export", "--raw", self.raw])
        self.assertEqual(rc, 0, out)
        folder = roboflow_io.upload_dir(self.raw)
        coco = json.load(open(os.path.join(folder, "_annotations.coco.json")))
        names = sorted(i["file_name"] for i in coco["images"])
        self.assertEqual(names, sorted(k + ".jpg" for k in (self.k4, "scene_003_on_top__shot_1")))
        self.assertEqual(sorted(c["name"] for c in coco["categories"]), sorted(TOOLS))             # all 9 classes
        self.assertEqual(len(coco["annotations"]), 3)
        for a in coco["annotations"]:
            self.assertTrue(a["segmentation"] and len(a["segmentation"][0]) >= 6)
        self.assertTrue(zipfile.is_zipfile(folder + ".zip"))
        rc, out = self.quiet(roboflow_io.main, ["export", "--raw", self.raw, "--format", "yolo"])
        self.assertEqual(rc, 0, out)
        self.assertTrue(os.path.exists(os.path.join(folder, "data.yaml")))
        self.assertEqual(len(os.listdir(os.path.join(folder, "labels"))), 2)

    def roboflow_download(self, edit):
        """Fake what Roboflow gives back: renamed files (.rf.<hash>), a different size, the annotations you corrected."""
        self.quiet(roboflow_io.main, ["export", "--raw", self.raw])
        coco = json.load(open(os.path.join(roboflow_io.upload_dir(self.raw), "_annotations.coco.json")))
        for i in coco["images"]:
            i["file_name"] = i["file_name"].replace(".jpg", "_jpg.rf.abc123.jpg")
            i["width"], i["height"] = i["width"] // 2, i["height"] // 2                # exported at half size
        for a in coco["annotations"]:
            a["segmentation"] = [[c / 2 for c in p] for p in a["segmentation"]]
        edit(coco)
        folder = os.path.join(self.d, "rf_download", "train")
        os.makedirs(folder)
        json.dump(coco, open(os.path.join(folder, "_annotations.coco.json"), "w"))
        return os.path.join(self.d, "rf_download")

    def test_import_back_makes_human_reviewed_labels(self):
        def edit(coco):                                                    # you deleted the stick, added the round box
            sid = {c["name"]: c["id"] for c in coco["categories"]}
            img3 = next(i for i in coco["images"] if i["file_name"].startswith("scene_003"))
            coco["annotations"] = [a for a in coco["annotations"] if a["category_id"] != sid["stick"]]
            coco["annotations"].append({"id": 99, "image_id": img3["id"], "category_id": sid["round box"],
                                        "segmentation": [[c / 2 for c in sum(BOX["round box"], [])]], "iscrowd": 0,
                                        "bbox": [0, 0, 1, 1], "area": 1})
        src = self.roboflow_download(edit)
        rc, out = self.quiet(roboflow_io.main, ["import", src, "--raw", self.raw])
        self.assertEqual(rc, 0, out)
        self.assertIn("imported 2 pictures", out)
        self.assertIn("without a human-reviewed label: 4 of 6", out)
        r4 = json.load(open(L.reviewed_path(self.raw, "scene_004_alone", 1)))
        self.assertTrue(r4["reviewed_by_human"])
        self.assertEqual([m["tool"] for m in r4["masks"]], ["scissors"])
        self.assertEqual(r4["masks"][0]["polygons"][0][0], BOX["scissors"][0])            # scaled back to our size
        self.assertEqual(r4["changes"]["deleted"], 1)                                      # the stick was removed
        r3 = json.load(open(L.reviewed_path(self.raw, "scene_003_on_top", 1)))
        top = [m for m in r3["masks"] if m["on_top"]]
        self.assertEqual([m["tool"] for m in top], ["round box"])                          # on-top comes from the card
        self.assertEqual(top[0]["origin"], "roboflow")
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_004_alone", 2)))   # copied shot got it too

    def test_a_picture_without_masks_is_skipped_unless_accepted(self):
        def edit(coco):
            coco["annotations"] = [a for a in coco["annotations"]
                                   if a["image_id"] != next(i["id"] for i in coco["images"] if i["file_name"].startswith("scene_004"))]
        src = self.roboflow_download(edit)
        rc, out = self.quiet(roboflow_io.main, ["import", src, "--raw", self.raw])
        self.assertIn("scene_004_alone__shot_1 (no mask although the card has tools", out)
        self.assertFalse(os.path.exists(L.reviewed_path(self.raw, "scene_004_alone", 1)))
        rc, out = self.quiet(roboflow_io.main, ["import", src, "--raw", self.raw, "--accept-empty"])
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_004_alone", 1)))

    def test_import_from_a_zip(self):
        src = self.roboflow_download(lambda coco: None)
        z = os.path.join(self.d, "rf.zip")
        with zipfile.ZipFile(z, "w") as f:
            for root, _, files in os.walk(src):
                for n in files:
                    f.write(os.path.join(root, n), os.path.relpath(os.path.join(root, n), src))
        rc, out = self.quiet(roboflow_io.main, ["import", z, "--raw", self.raw])
        self.assertEqual(rc, 0, out)
        self.assertIn("imported 2", out)


class TestCvatFromScratch(Base):
    """CVAT path: no SAM pre-labels at all, the annotator draws polygons; CVAT's COCO 1.0 export is imported."""

    def setUp(self):
        super().setUp()
        for n in (1, 3):
            d = os.path.join(self.raw, "scene_%03d_%s" % (n, CATS_NAME[n]))
            for s in (1, 2, 3):
                cv2.imwrite(os.path.join(d, "shot_%d_crop.jpg" % s), cv2.imread(os.path.join(d, "shot_%d.jpg" % s))[40:440, 60:790])
                json.dump({"picture": "clean", "crop": {"file": "shot_%d_crop.jpg" % s}, "clean_check": {"version": 3}},
                          open(os.path.join(d, "shot_%d.json" % s), "w"))
        L.build_inventory(self.raw)

    def test_polygons_of_one_tool_are_joined_and_on_top_comes_from_the_card(self):
        sq = lambda x, y, w=40: [x, y, x + w, y, x + w, y + w, x, y + w]
        coco = {"images": [{"id": 1, "file_name": "scene_001_alone__shot_1.jpg", "width": 730, "height": 400},
                           {"id": 2, "file_name": "scene_003_on_top__shot_1.jpg", "width": 730, "height": 400}],
                "categories": [{"id": 1, "name": "scissors"}, {"id": 2, "name": "round box"}],     # CVAT numbers from 1
                "annotations": [
                    {"id": 1, "image_id": 1, "category_id": 1, "segmentation": [sq(100, 100)], "iscrowd": 0},
                    {"id": 2, "image_id": 2, "category_id": 1, "segmentation": [sq(100, 100)], "iscrowd": 0},
                    {"id": 3, "image_id": 2, "category_id": 1, "segmentation": [sq(200, 100)], "iscrowd": 0},     # 2nd piece
                    {"id": 4, "image_id": 2, "category_id": 2, "segmentation": [sq(150, 90, 60)], "iscrowd": 0}]}
        src = os.path.join(self.d, "cvat")
        os.makedirs(src)
        json.dump(coco, open(os.path.join(src, "instances_default.json"), "w"))
        rc, out = self.quiet(roboflow_io.main, ["import", src, "--raw", self.raw])
        self.assertEqual(rc, 0, out)
        r = json.load(open(L.reviewed_path(self.raw, "scene_003_on_top", 1)))
        self.assertEqual(sorted(m["tool"] for m in r["masks"]), ["round box", "scissors"])      # 2 pieces -> ONE scissors
        self.assertEqual(len(next(m for m in r["masks"] if m["tool"] == "scissors")["polygons"]), 2)
        self.assertEqual([m["tool"] for m in r["masks"] if m["on_top"]], ["round box"])
        self.assertTrue(r["reviewed_by_human"])
        self.assertTrue(os.path.exists(L.reviewed_path(self.raw, "scene_001_alone", 3)))        # copied shots too
        self.assertIn("without a human-reviewed label: 5 of 7", out)


CATS_NAME = {1: "alone", 3: "on_top"}


class TestColabZips(AutoBase):
    def test_pack_is_small_and_has_crops_not_originals(self):
        out = os.path.join(self.d, "sam_colab.zip")
        rc, txt = self.quiet(make_sam_zip.main, ["--raw", self.raw, "--out", out])
        self.assertEqual(rc, 0, txt)
        names = zipfile.ZipFile(out).namelist()
        day = os.path.basename(self.raw)
        self.assertIn("vision/label_sam.py", names)
        self.assertIn("vision/dataset/labelling/%s/inventory.json" % day, names)
        self.assertIn("vision/dataset/raw/%s/scene_001_alone/shot_1_crop.jpg" % day, names)
        self.assertNotIn("vision/dataset/raw/%s/scene_001_alone/shot_1.jpg" % day, names)   # crop exists: no original
        self.assertTrue(any(n.endswith("exemplars/exemplars.json") for n in names))

    def test_unpack_checks_the_prelabels(self):
        pre = os.path.join(L.label_root(self.raw), "prelabels")
        z = os.path.join(self.d, "back.zip")
        with zipfile.ZipFile(z, "w") as f:
            for n in os.listdir(pre):
                f.write(os.path.join(pre, n), "prelabels/" + n)
            f.writestr("prelabels/scene_001_alone__shot_9.json", "{broken")
        for n in os.listdir(pre):
            os.remove(os.path.join(pre, n))
        rc, out = self.quiet(make_sam_zip.main, ["--raw", self.raw, "--unpack", z])
        self.assertEqual(rc, 2, out)                                                       # the broken file is reported
        self.assertIn("not a valid pre-label", out)
        self.assertIn("SAM pictures with a pre-label: %d of %d" % (len(self.keys), len(self.keys)), out)
        rc, out = self.quiet(make_sam_zip.main, ["--raw", self.raw, "--unpack", z])
        self.assertIn("0 pre-labels", out)                                                 # nothing overwritten without --force


if __name__ == "__main__":
    unittest.main()
