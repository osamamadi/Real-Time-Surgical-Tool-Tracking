"""Agent tests. They need numpy + OpenCV only (no ultralytics, no weights): a fake detector stands in for the model.
Run from the repo folder:  python -m unittest discover -s vision_agent/tests -t .
"""
import csv
import glob
import os
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace

import cv2
import numpy as np

from or_dashboard.server import serve
from or_dashboard.vision_hub import VisionHub
from vision_agent import annotate
from vision_agent.agent import Agent
from vision_agent.depth import distance_m
from vision_agent.sources import (Frame, FrameSource, ImagesSource, RealSenseSource, SourceEnded, SourceError,
                                  VideoSource, make_source)


def write_images(folder, n):
    for i in range(n):
        cv2.imwrite(os.path.join(folder, "img_%02d.jpg" % i), np.full((60, 80, 3), 40 * i, np.uint8))


class FakeDetector:
    """Finds one 'scissors' (a square) in every picture."""
    name = "fake.pt"

    def __call__(self, image):
        mask = np.zeros(image.shape[:2], bool)
        mask[10:40, 20:50] = True
        return [{"class_id": 1, "class_name": "scissors", "conf": 0.9, "box": [20.0, 10.0, 50.0, 40.0], "mask": mask}]


class DepthSource(FrameSource):
    """A pretend depth camera: scene at 0.80 m, the square 'scissors' at 0.42 m, a few dead pixels."""
    label = "fake depth camera"
    has_depth = True

    def __init__(self, n=3):
        super().__init__(None)
        self.n = n

    def read(self):
        if self.n <= 0:
            raise SourceEnded()
        self.n -= 1
        depth = np.full((60, 80), 0.80, np.float32)
        depth[10:40, 20:50] = 0.42
        depth[20:22, 30:40] = 0.0
        return Frame(np.zeros((60, 80, 3), np.uint8), depth, "d%d" % self.n, time.time())


class DepthTests(unittest.TestCase):
    def test_median_ignores_dead_pixels_and_background(self):
        depth = np.full((60, 80), 0.8, np.float32)
        depth[10:40, 20:50] = 0.42
        depth[20:22, 30:40] = 0.0
        mask = np.zeros((60, 80), bool)
        mask[10:40, 20:50] = True
        self.assertAlmostEqual(distance_m(depth, mask), 0.42, places=3)

    def test_no_reading_gives_none(self):
        mask = np.zeros((60, 80), bool)
        mask[10:40, 20:50] = True
        self.assertIsNone(distance_m(np.zeros((60, 80), np.float32), mask))
        self.assertIsNone(distance_m(None, mask))

    def test_thin_tool_still_measured(self):
        depth = np.full((60, 80), 0.8, np.float32)
        depth[30, 5:70] = 0.5
        mask = np.zeros((60, 80), bool)
        mask[30, 5:70] = True                         # one pixel thick: shrinking would remove it all
        self.assertAlmostEqual(distance_m(depth, mask), 0.5, places=3)


class SourceTests(unittest.TestCase):
    def test_images_loop_and_end(self):
        with tempfile.TemporaryDirectory() as d:
            write_images(d, 3)
            s = ImagesSource(d, fps=None, loop=True)
            s.open()
            names = [s.read().name for _ in range(5)]
            self.assertEqual(names, ["img_00.jpg", "img_01.jpg", "img_02.jpg", "img_00.jpg", "img_01.jpg"])
            s = ImagesSource(d, fps=None, loop=False)
            s.open()
            for _ in range(3):
                s.read()
            with self.assertRaises(SourceEnded):
                s.read()

    def test_images_errors_are_plain(self):
        with self.assertRaises(SourceError):
            ImagesSource(os.path.join(tempfile.gettempdir(), "no_such_folder_xyz")).open()
        with tempfile.TemporaryDirectory() as d, self.assertRaises(SourceError):
            ImagesSource(d).open()

    def test_images_fps_cap(self):
        with tempfile.TemporaryDirectory() as d:
            write_images(d, 2)
            s = ImagesSource(d, fps=20.0)
            s.open()
            t0 = time.perf_counter()
            for _ in range(6):
                s.read()
            self.assertGreater(time.perf_counter() - t0, 0.2)     # 5 gaps of 50 ms

    def test_video_loops(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "v.avi")
            w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 10, (80, 60))
            for i in range(4):
                w.write(np.full((60, 80, 3), 50 * i, np.uint8))
            w.release()
            s = VideoSource(path, fps=1000, loop=True)
            s.open()
            self.addCleanup(s.close)                             # Windows cannot delete an open file
            frames = [s.read() for _ in range(10)]
            self.assertEqual(len(frames), 10)                    # more than the 4 in the file: it started again
            s.close()
            s = VideoSource(path, fps=1000, loop=False)
            s.open()
            self.addCleanup(s.close)
            with self.assertRaises(SourceEnded):
                for _ in range(10):
                    s.read()
            s.close()

    def test_video_missing_file(self):
        with self.assertRaises(SourceError):
            VideoSource("nope.mp4").open()

    def test_realsense_without_sdk_says_what_to_do(self):
        try:
            import pyrealsense2  # noqa: F401
            self.skipTest("pyrealsense2 is installed here")
        except ImportError:
            pass
        with self.assertRaises(SourceError) as cm:
            RealSenseSource().open()
        self.assertIn("pyrealsense2", str(cm.exception))

    def test_make_source_needs_video_path(self):
        args = SimpleNamespace(video=None, images=".", fps=None, no_loop=False, camera=0, width=None, height=None)
        with self.assertRaises(SourceError):
            make_source("video", args)


class AnnotateTests(unittest.TestCase):
    def test_draw_does_not_change_input_and_encodes(self):
        img = np.zeros((60, 80, 3), np.uint8)
        dets = FakeDetector()(img)
        dets[0]["distance_m"] = 0.42
        out = annotate.draw(img, dets, "hud")
        self.assertEqual(int(img.sum()), 0)
        self.assertGreater(int(out.sum()), 0)
        self.assertEqual(annotate.to_jpeg(out)[:2], b"\xff\xd8")
        self.assertIn("420 mm", annotate.label_text(dets[0]))


class AgentToDashboardTests(unittest.TestCase):
    """The real agent loop, a real dashboard server on a free port, a fake model."""

    def setUp(self):
        self.hub = VisionHub()
        self.httpd = serve(SimpleNamespace(vision=self.hub), "127.0.0.1", 0)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def test_depth_distance_reaches_csv_and_dashboard(self):
        agent = Agent(DepthSource(3), FakeDetector(), self.tmp.name, "http://127.0.0.1:%d" % self.port, echo=False)
        reason = agent.run()
        self.assertEqual(reason, "source ended")
        snap = self.hub.snapshot()
        self.assertTrue(snap["connected"])
        self.assertEqual(snap["counts"], {"scissors": 1})
        self.assertEqual(snap["info"]["depth"], True)
        self.assertAlmostEqual(snap["detections"][0]["distance_m"], 0.42, places=2)
        self.assertTrue(any("frame 3" in line for line in snap["log"]))
        self.assertTrue(any("agent stopped (source ended)" in line for line in snap["log"]))
        self.assertEqual(self.hub.latest()[0][:2], b"\xff\xd8")
        with open(glob.glob(os.path.join(self.tmp.name, "detections_*.csv"))[0], newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 3)
        self.assertAlmostEqual(float(rows[0]["distance_m"]), 0.42, places=2)
        with open(glob.glob(os.path.join(self.tmp.name, "frames_*.csv"))[0], newline="") as f:
            self.assertEqual(len(list(csv.DictReader(f))), 3)

    def test_dashboard_down_does_not_stop_the_agent(self):
        self.httpd.shutdown()
        self.httpd.server_close()                       # nothing listens on that port any more
        agent = Agent(DepthSource(2), FakeDetector(), self.tmp.name, "http://127.0.0.1:%d" % self.port, echo=False)
        t0 = time.time()
        agent.run()
        self.assertLess(time.time() - t0, 8)
        with open(glob.glob(os.path.join(self.tmp.name, "frames_*.csv"))[0], newline="") as f:
            self.assertEqual(len(list(csv.DictReader(f))), 2)     # still logged
        self.httpd = serve(SimpleNamespace(vision=self.hub), "127.0.0.1", 0)    # so tearDown has something to close
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def test_ingest_refuses_garbage(self):
        import http.client
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=3)
        c.request("POST", "/api/vision/ingest", b"{}not a jpeg", {"X-Meta-Length": "2"})
        r = c.getresponse()
        r.read()
        self.assertEqual(r.status, 400)
        self.assertIsNone(self.hub.latest()[0])


if __name__ == "__main__":
    unittest.main()
