"""Main page step 1: 3 status items, model menu (background reload, class-name check), per-class thresholds (saved),
hidden replay flags, fixed class colours. Fake camera frames and fake detectors only: no weights, no robot."""
import http.client
import json
import os
import shutil
import sys
import tempfile
import threading
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard import control as C                            # noqa: E402
from or_dashboard import detector as D                           # noqa: E402
from or_dashboard import thresholds as T                         # noqa: E402
from or_dashboard.camera.replay_camera import ReplayCamera              # noqa: E402
from or_dashboard.server import serve                            # noqa: E402
from or_dashboard.tests.test_control import make_shots           # noqa: E402
from or_dashboard.tests.helpers import free_port, wait_for    # noqa: E402


class ScoredDetector:
    """One detection per tool with a chosen score; name = the weights file name."""

    def __init__(self, name="surgical_v2_best.pt", scores=None, known=None):
        self.name = name
        self.scores = scores or {"stick": 0.30, "scissors": 0.50, "tweezers": 0.90}
        self.known = list(known or D.CLASSES)
        self.scores = {k: v for k, v in self.scores.items() if k in self.known}
        self.crop = D.TRAIN_CROP

    def info(self):
        warn = "" if len(self.known) == 6 else "knows %d of 6 tools: %s." % (len(self.known), ", ".join(self.known))
        return {"name": self.name, "weights": self.name, "classes": self.known, "known": self.known, "loaded": True,
                "warning": warn, "error": "",
                "conf": T.MODEL_CONF, "crop": list(D.TRAIN_CROP), "bench_ms": 120, "bench_frames": 20, "imgsz": 640}

    def detect(self, bgr):
        out = []
        for i, (c, s) in enumerate(self.scores.items()):
            m = np.zeros(bgr.shape[:2], bool)
            m[100 + 40 * i:120 + 40 * i, 100:300] = True
            out.append(D.Detected(D.CLASSES.index(c), c, s, [100, 100 + 40 * i, 300, 120 + 40 * i], D.mask_polygon(m), m))
        return out


class ThresholdsTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "thresholds.json")

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_defaults_range_and_snap(self):
        t = T.Thresholds(self.path)
        self.assertEqual(t.values, {c: 0.35 for c in D.CLASSES})
        self.assertEqual((T.LOW, T.HIGH, T.STEP, T.MODEL_CONF), (0.25, 0.95, 0.05, 0.25))
        self.assertEqual(T.snap(0.1), 0.25)
        self.assertEqual(T.snap(0.99), 0.95)
        self.assertEqual(T.snap(0.62), 0.6)
        self.assertEqual(T.snap(0.63), 0.65)

    def test_set_saves_and_loads_at_start(self):
        t = T.Thresholds(self.path)
        self.assertEqual(t.set({"stick": 0.5, "tweezers": 0.8}), (True, ""))
        t2 = T.Thresholds(self.path)
        self.assertEqual(t2.get("stick"), 0.5)
        self.assertEqual(t2.get("tweezers"), 0.8)
        self.assertEqual(t2.get("scissors"), 0.35)
        self.assertEqual(t2.reset(), (True, ""))
        self.assertEqual(T.Thresholds(self.path).get("stick"), 0.35)

    def test_bad_input_is_refused(self):
        t = T.Thresholds(self.path)
        self.assertFalse(t.set({"pen": 0.5})[0])
        self.assertFalse(t.set({"stick": "x"})[0])
        self.assertFalse(t.set({})[0])
        self.assertFalse(t.set(None)[0])
        self.assertFalse(os.path.exists(self.path))

    def test_broken_file_means_defaults_and_a_message(self):
        with open(self.path, "w") as f:
            f.write("{not json")
        t = T.Thresholds(self.path)
        self.assertEqual(t.get("stick"), 0.35)
        self.assertIn("defaults", t.error)

    def test_passes_is_score_at_or_above(self):
        t = T.Thresholds(None)
        self.assertTrue(t.passes("stick", 0.35))
        self.assertFalse(t.passes("stick", 0.349))
        self.assertTrue(t.passes("pen", 0.4))                       # unknown names use the default


class ByNameModelTest(unittest.TestCase):
    """YoloDetector checks class names BY NAME: v1 (3 of 6) loads with a warning; an unknown name is refused."""

    def test_v1_loads_with_a_warning_and_unknown_names_are_refused(self):

        class FakeVM:
            def __init__(self, weights, conf=0.35, imgsz=640):
                self.weights, self.name = weights, os.path.basename(weights)
                self.names = getattr(FakeVM, "names_override", None) or {0: "stick", 1: "scissors", 2: "round box"}

            def warm_up(self, shape=None):
                pass

            def __call__(self, img):
                return []
        real = D.Detector
        D.Detector = FakeVM
        try:
            y = D.YoloDetector("x/surgical_v1_best.pt", bench_frames=0)
            self.assertIsNone(y.crop)                                  # old Eyes weights: full picture
            i = y.info()
            self.assertEqual(i["known"], ["stick", "scissors", "round box"])
            self.assertIn("knows 3 of 6 tools: stick, scissors, round box", i["warning"])
            FakeVM.names_override = {0: "stick", 1: "pen"}
            with self.assertRaises(D.ClassNamesError) as cm:
                D.YoloDetector("x/v9.pt", bench_frames=0)
            self.assertIn("1 pen", str(cm.exception))
        finally:
            D.Detector = real

    def test_list_weights_shows_every_pt_file(self):
        d = tempfile.mkdtemp()
        try:
            for f in ("surgical_v2_best.pt", "v3.pt", "notes.txt", "B.PT"):
                open(os.path.join(d, f), "w").close()
            os.mkdir(os.path.join(d, "folder.pt"))
            self.assertEqual(D.list_weights(d), ["B.PT", "surgical_v2_best.pt", "v3.pt"])
            self.assertEqual(D.list_weights(os.path.join(d, "missing")), [])
            os.makedirs(os.path.join(d, "v1"))                         # models/<version>/x.pt: listed one folder down
            open(os.path.join(d, "v1", "surgical_v1_best.pt"), "w").close()
            self.assertEqual(D.list_weights(d), ["B.PT", "surgical_v2_best.pt", "v1/surgical_v1_best.pt", "v3.pt"])
            self.assertEqual(D.resolve_weights("v1/surgical_v1_best.pt", d), os.path.join(d, "v1", "surgical_v1_best.pt"))
            self.assertEqual(D.resolve_weights("surgical_v1_best.pt", d), os.path.join(d, "v1", "surgical_v1_best.pt"))
            with self.assertRaises(D.ModelError):
                D.resolve_weights("nope.pt", d)
        finally:
            shutil.rmtree(d, ignore_errors=True)


class MainPageTest(unittest.TestCase):
    def setUp(self):
        self.folder, self.data, self.wdir = tempfile.mkdtemp(), tempfile.mkdtemp(), tempfile.mkdtemp()
        make_shots(self.folder)
        for f in ("surgical_v2_best.pt", "surgical_v1_best.pt", "v3.pt", "bad.pt"):
            open(os.path.join(self.wdir, f), "w").close()
        self.cam = ReplayCamera(self.folder, fps=30).open()
        self.det = ScoredDetector()
        self.loop = D.DetectionLoop(self.cam, self.det).start()
        self.gate = threading.Event()
        self.gate.set()

        def loader(path):
            self.gate.wait(5)
            name = os.path.basename(path)
            if name == "bad.pt":
                D.check_names({0: "stick", 1: "pen"}, name)
            if name == "surgical_v1_best.pt":
                return ScoredDetector(name, known=["stick", "scissors", "round box"])
            return ScoredDetector(name)
        self.app = C.ControlApp(self.cam, self.loop, self.det, replay=True, weights_dir=self.wdir, loader=loader,
                                thresholds=T.Thresholds(os.path.join(self.data, "thresholds.json")), log=lambda s: None)
        self.httpd = serve(self.app, "127.0.0.1", free_port())
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True).start()
        wait_for(lambda: self.loop.result()["seq"] > 0)

    def tearDown(self):
        self.gate.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.loop.close()
        self.cam.close()
        for d in (self.folder, self.data, self.wdir):
            shutil.rmtree(d, ignore_errors=True)

    def req(self, path, body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        if body is None:
            c.request("GET", path)
        else:
            c.request("POST", path, json.dumps(body), {"Content-Type": "application/json"})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, (json.loads(data) if data[:1] in (b"{", b"[") else data)

    def state(self):
        return self.req("/api/control/state")[1]

    def test_three_items_camera_fps_and_dev_tag(self):
        s = self.state()
        self.assertEqual([c["key"] for c in s["chips"]], ["robot", "camera", "model"])
        cam = s["chips"][1]
        self.assertTrue(cam["text"].endswith("fps"))
        self.assertTrue(cam["dev"])
        self.assertNotIn("REPLAY", cam["text"])                    # no banner word on the bar; the details may say replay
        self.assertEqual(s["chips"][2]["text"], "surgical_v2_best.pt")

    def test_thresholds_decide_what_is_drawn_and_counted(self):
        s = self.state()                                           # stick 0.30 < 0.35: hidden
        self.assertEqual(sorted(d["class"] for d in s["detections"]["detections"]), ["scissors", "tweezers"])
        self.assertEqual(s["total"], 2)
        n = {c["class"]: c["n"] for c in s["counts"]}
        self.assertEqual((n["stick"], n["scissors"], n["tweezers"]), (0, 1, 1))
        st, r = self.req("/api/control/thresholds", {"values": {"stick": 0.25, "tweezers": 0.95}})
        self.assertTrue(r["ok"], r)
        s = self.state()
        self.assertEqual(sorted(d["class"] for d in s["detections"]["detections"]), ["scissors", "stick"])
        self.assertEqual(s["thresholds"]["values"]["stick"], 0.25)
        with open(os.path.join(self.data, "thresholds.json")) as f:
            self.assertEqual(json.load(f)["tweezers"], 0.95)
        st, r = self.req("/api/control/thresholds", {"reset": True})
        self.assertTrue(r["ok"])
        self.assertEqual(self.state()["total"], 2)

    def test_bad_threshold_post_is_refused(self):
        self.assertFalse(self.req("/api/control/thresholds", {"values": {"pen": 0.5}})[1]["ok"])
        self.assertEqual(self.req("/api/control/pick", {})[0], 404)

    def test_model_menu_lists_every_pt_and_switches_in_the_background(self):
        m = self.state()["chips"][2]["models"]
        self.assertEqual(m["files"], ["bad.pt", "surgical_v1_best.pt", "surgical_v2_best.pt", "v3.pt"])
        self.assertEqual(m["current"], "surgical_v2_best.pt")
        self.gate.clear()                                          # the load takes a while
        st, r = self.req("/api/control/model", {"name": "v3.pt"})
        self.assertTrue(r["ok"], r)
        self.assertEqual(self.state()["chips"][2]["models"]["loading"], "v3.pt")
        self.assertEqual(self.req("/control/frame.jpg")[0], 200)  # the video keeps running meanwhile
        self.assertFalse(self.req("/api/control/model", {"name": "surgical_v2_best.pt"})[1]["ok"])   # one at a time
        self.gate.set()
        self.assertTrue(wait_for(lambda: self.state()["chips"][2]["text"] == "v3.pt", 5))
        self.assertIs(self.loop.detector, self.app.detector)
        self.assertIsNone(self.state()["chips"][2]["models"]["loading"])

    def test_v1_works_from_the_menu_with_a_warning_and_dashes(self):
        self.assertTrue(self.req("/api/control/model", {"name": "surgical_v1_best.pt"})[1]["ok"])
        self.assertTrue(wait_for(lambda: self.state()["chips"][2]["text"] == "surgical_v1_best.pt", 5))
        s = self.state()
        m = s["chips"][2]
        self.assertTrue(m["warn"])
        self.assertIn("knows 3 of 6 tools: stick, scissors, round box", m["detail"])
        known = {c["class"]: c["known"] for c in s["counts"]}
        self.assertEqual(known, {"stick": True, "scissors": True, "round box": True, "scissors_large": False,
                                 "scissors_small": False, "tweezers": False})

    def test_unknown_names_are_refused_and_the_old_model_stays(self):
        st, r = self.req("/api/control/model", {"name": "bad.pt"})
        self.assertTrue(r["ok"])                                  # accepted for loading ...
        self.assertTrue(wait_for(lambda: self.state()["chips"][2]["models"]["error"], 5))
        m = self.state()["chips"][2]
        self.assertIn("Refused bad.pt", m["models"]["error"])
        self.assertIn("not one of the 6 tools: 1 pen", m["models"]["error"])
        self.assertEqual(m["text"], "surgical_v2_best.pt")         # ... and refused: v2 keeps running
        self.app._model_error_t -= C.MODEL_ERROR_S + 1               # the message fades after a while
        self.assertEqual(self.state()["chips"][2]["models"]["error"], "")

    def test_only_files_of_the_folder_can_be_picked(self):
        for bad in ("../secret.pt", "nope.pt", None, 5, "C:/Windows/x.pt"):
            self.assertFalse(self.req("/api/control/model", {"name": bad})[1]["ok"], bad)

    def test_changes_are_refused_from_other_screens(self):
        class H:
            client_address = ("10.0.0.5", 5000)
            headers = {"Content-Length": "2"}
            sent = None

            def _json(self, obj, code=200):
                H.sent = (code, obj)
        self.app.http_post(H(), "/api/control/thresholds")
        self.assertEqual(H.sent[0], 403)


class OverlayTest(unittest.TestCase):
    """Masks vs. the newest frame: faded when older than 0.6 s, cleared in replay when the picture changed."""

    def app(self, replay, picture_seq=None):
        class Cam:
            pass
        cam = Cam()
        if picture_seq is not None:
            cam.picture_seq = picture_seq
        a = C.ControlApp.__new__(C.ControlApp)
        a.cam, a.replay = cam, replay
        return a

    def frame(self, t, seq):
        class F:
            pass
        f = F()
        f.t, f.seq = t, seq
        return f

    def test_fresh_stale_and_cleared(self):
        a = self.app(False)
        self.assertEqual(a.overlay(self.frame(100.3, 10), {"seq": 7, "t": 100.0}), {"lag_s": 0.3, "stale": False, "cleared": False})
        self.assertEqual(a.overlay(self.frame(101.0, 30), {"seq": 7, "t": 100.0})["stale"], True)
        self.assertEqual(a.overlay(None, {"seq": 7, "t": 100.0})["stale"], False)
        self.assertEqual(a.overlay(self.frame(1, 1), {"seq": 0, "t": 0})["lag_s"], None)
        r = self.app(True, picture_seq=12)
        self.assertTrue(r.overlay(self.frame(100.1, 13), {"seq": 11, "t": 100.0})["cleared"])     # detected on the old picture
        self.assertFalse(r.overlay(self.frame(100.1, 13), {"seq": 12, "t": 100.0})["cleared"])
        self.assertFalse(self.app(False, picture_seq=12).overlay(self.frame(100.1, 13), {"seq": 11, "t": 100.0})["cleared"])

    def test_replay_marks_the_first_frame_of_each_picture(self):
        folder = tempfile.mkdtemp()
        try:
            make_shots(folder, n=2)
            cam = ReplayCamera(folder, fps=50, hold_s=0.3).open()
            self.assertTrue(wait_for(lambda: cam.picture_seq > 1, 3))   # a second picture came
            p = cam.picture_seq
            self.assertTrue(wait_for(lambda: cam.newest().seq > p + 2, 3))
            self.assertLessEqual(cam.picture_seq, cam.newest().seq)
            cam.close()
        finally:
            shutil.rmtree(folder, ignore_errors=True)


class CliTest(unittest.TestCase):
    def test_replay_and_weights_flags_are_hidden_from_help(self):
        from or_dashboard import __main__ as M
        h = M.parser().format_help()
        for hidden in ("--camera", "--replay", "--weights "):
            self.assertNotIn(hidden, h)
        self.assertIn("--weights-dir", h)
        self.assertIn("--no-robot", h)
        a = M.parser().parse_args(["--camera", "replay"])          # still works for developers
        self.assertEqual(a.camera, "replay")
        self.assertEqual(M.parser().parse_args([]).conf, 0.25)


class PageTest(unittest.TestCase):
    def test_fixed_colours_and_removed_parts(self):
        static = os.path.join(or_dashboard.HERE, "static")
        js = ""
        for name in ("view.js", "control.js"):                     # the colours are in view.js, shared with the Auto page
            with open(os.path.join(static, name), encoding="utf-8") as f:
                js += f.read()
        with open(os.path.join(static, "control.html"), encoding="utf-8") as f:
            html = f.read()
        self.assertNotIn("charCodeAt", js)                         # no hashing of names into colours
        for name in D.CLASSES:
            self.assertIn('"%s": "#' % name, js)
        for gone in ("REPLAY", "Tools seen", "Stage 1", "tool(s) in the last detection", "Calibration", "Gripper"):
            self.assertNotIn(gone, html)
        self.assertIn("On the table", html)
        self.assertIn("Thresholds", html)


if __name__ == "__main__":
    unittest.main()
