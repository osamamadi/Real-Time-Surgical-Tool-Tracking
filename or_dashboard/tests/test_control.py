"""Stage 1 of the control page: status chips, robot link (read only), gripper probe (GET only), detector interface,
replay camera, the web routes. No robot, no camera, no model weights are needed: all fakes."""
import http.client
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import cv2                                                       # noqa: E402
import numpy as np                                               # noqa: E402

import or_dashboard                                              # noqa: E402,F401
from or_dashboard import control as C                            # noqa: E402
from or_dashboard import detector as D                           # noqa: E402
from or_dashboard import robot_link as RL                        # noqa: E402
from or_dashboard.camera.replay_camera import ReplayCamera              # noqa: E402
from or_dashboard.server import serve                            # noqa: E402
from or_dashboard.tests.helpers import FakeDashboard, free_port, wait_for   # noqa: E402


def make_shots(folder, n=2):
    """n fake saved shots: a grey picture with a bright bar, a flat depth."""
    for k in range(n):
        d = os.path.join(folder, "20261215", "scene_%03d_alone" % (k + 1), "shot_1")
        os.makedirs(d)
        img = np.full((480, 640, 3), 90, np.uint8)
        cv2.rectangle(img, (200, 200), (400, 230), (240, 240, 240), -1)
        cv2.imwrite(os.path.join(d, "color.png"), img)
        cv2.imwrite(os.path.join(d, "depth_mm.png"), np.full((480, 640), 600, np.uint16))
        with open(os.path.join(d, "intrinsics.json"), "w") as f:
            json.dump({"width": 640, "height": 480, "fx": 609.0, "fy": 608.0, "ppx": 317.0, "ppy": 247.0,
                       "depth_scale_m_per_unit": 0.001, "usb": "2.1"}, f)


class FakeDetector:
    def __init__(self, loaded=True, warning="", fail=False):
        self.loaded, self.warning, self.fail = loaded, warning, fail
        self.seen = 0

    def info(self):
        return {"name": "fake.pt" if self.loaded else "none", "weights": "fake.pt", "classes": ["stick", "round box"],
                "loaded": self.loaded, "warning": self.warning, "error": "" if self.loaded else "no weights"}

    def detect(self, bgr):
        self.seen += 1
        if self.fail:
            raise RuntimeError("boom")
        mask = np.zeros(bgr.shape[:2], bool)
        mask[200:230, 200:400] = True
        return [D.Detected(0, "stick", 0.9, [200, 200, 400, 230], D.mask_polygon(mask), mask)]


class FakeRobotScript(threading.Thread):
    """Connects to the PC like the robot program: greeting, then answers PING. Records every line it receives."""

    def __init__(self, port, greeting="READY v4-monitor-pick"):
        super().__init__(daemon=True)
        self.port, self.greeting, self.got = port, greeting, []
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.sock.sendall((self.greeting + "\n").encode())
        self.stop = False

    def run(self):
        self.sock.settimeout(0.2)
        buf = b""
        while not self.stop:
            try:
                chunk = self.sock.recv(256)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.got.append(line.decode().strip())
                if line.strip() == b"<PING>":
                    self.sock.sendall(b"OK PING v4-monitor-pick\n")

    def close(self):
        self.stop = True
        try:
            self.sock.close()
        except OSError:
            pass


class FakeGripperDriver(threading.Thread):
    def __init__(self, port, values):
        super().__init__(daemon=True)
        self.values, self.got = values, []
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(5)
        self.stop = False

    def run(self):
        self.srv.settimeout(0.2)
        while not self.stop:
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with c:
                f = c.makefile("rw", newline="\n")
                for line in f:
                    self.got.append(line.strip())
                    w = line.split()[-1]
                    f.write("%s %d\n" % (w, self.values[w]))
                    f.flush()

    def close(self):
        self.stop = True
        self.srv.close()


class RobotLinkTest(unittest.TestCase):
    def setUp(self):
        self.dport, self.port = free_port(), free_port()
        self.dash = FakeDashboard(self.dport)
        self.dash.start()
        self.link = RL.RobotLink("127.0.0.1", port=self.port, dash_port=self.dport, bind="127.0.0.1", poll_every=0.1, ping_every=0.2)
        self.link.start()
        self.script = None

    def tearDown(self):
        if self.script:
            self.script.close()
        self.link.close()
        self.dash.close()

    def test_robot_chip_is_yes_only_with_link_playing_and_version(self):
        self.assertFalse(self.link.state()["linked"])
        self.script = FakeRobotScript(self.port)
        self.script.start()
        self.assertTrue(wait_for(lambda: self.link.state()["linked"] and self.link.state()["playing"]))
        st = self.link.state()
        self.assertEqual(st["script"], "v4-monitor-pick")
        self.assertTrue(st["playing"])
        self.dash.state["programState"] = "STOPPED test.urp"
        self.assertTrue(wait_for(lambda: self.link.state()["playing"] is False))

    def test_only_ping_is_ever_sent(self):
        self.script = FakeRobotScript(self.port)
        self.script.start()
        self.assertTrue(wait_for(lambda: len(self.script.got) >= 3, 6))
        self.assertEqual(set(self.script.got), {"<PING>"})

    def test_a_connection_from_another_address_is_refused(self):
        link2 = RL.RobotLink("10.9.9.9", port=free_port(), dash_port=self.dport, bind="127.0.0.1")
        link2.start()
        s = socket.create_connection(("127.0.0.1", link2.port), timeout=3)
        self.assertTrue(wait_for(lambda: s.recv(10) == b"", 3))
        self.assertFalse(link2.state()["linked"])
        s.close()
        link2.close()

    def test_busy_port_is_reported_not_raised(self):
        link2 = RL.RobotLink("127.0.0.1", port=self.port, dash_port=self.dport, bind="127.0.0.1")
        self.assertIn("busy", link2.port_error)
        link2.start()
        self.assertTrue(link2.state()["port_error"])
        link2.close()

    def test_script_version_parsing(self):
        self.assertEqual(RL.script_version("OK PING v4-monitor-robotiq"), "v4-monitor-robotiq")
        self.assertIsNone(RL.script_version("hello"))


class GripperProbeTest(unittest.TestCase):
    def test_reads_the_driver_with_get_only(self):
        port = free_port()
        drv = FakeGripperDriver(port, {"ACT": 1, "STA": 3, "FLT": 0, "POS": 12, "OBJ": 3, "PRE": 12})
        drv.start()
        try:
            st = RL.GripperProbe("127.0.0.1", port=port).read_once()
        finally:
            drv.close()
        self.assertTrue(st["known"] and st["activated"])
        self.assertEqual((st["fault"], st["position"]), (0, 12))
        self.assertTrue(drv.got and all(g.startswith("GET ") for g in drv.got))
        self.assertEqual(sorted(g[4:] for g in drv.got), sorted(RL.READ_WORDS))

    def test_unreachable_driver_is_unknown_not_no(self):
        p = RL.GripperProbe("127.0.0.1", port=free_port(), every=0.05, timeout=0.3)
        p.start()
        self.assertTrue(wait_for(lambda: "cannot read" in p.state().get("why", ""), 3))
        self.assertFalse(p.state()["known"])
        p.close()

    def test_not_activated_and_fault_are_real_answers(self):
        port = free_port()
        drv = FakeGripperDriver(port, {"ACT": 0, "STA": 0, "FLT": 5, "POS": 0, "OBJ": 0, "PRE": 0})
        drv.start()
        try:
            st = RL.GripperProbe("127.0.0.1", port=port).read_once()
        finally:
            drv.close()
        self.assertTrue(st["known"])
        self.assertFalse(st["activated"])
        self.assertEqual(st["fault"], 5)

    def test_a_word_outside_the_list_is_never_written(self):
        from robot.robot_guard import SafetyViolation
        with self.assertRaises(SafetyViolation):
            RL.GripperProbe._get(None, None, "SET")


class DetectorTest(unittest.TestCase):
    def test_polygon_and_json(self):
        mask = np.zeros((100, 100), bool)
        mask[20:40, 10:90] = True
        poly = D.mask_polygon(mask)
        self.assertTrue(3 <= len(poly) <= 60)
        d = D.Detected(1, "stick", 0.8123, [10, 20, 90, 40], poly, mask)
        j = d.to_json()
        self.assertNotIn("mask", j)
        self.assertEqual(j["class"], "stick")
        json.dumps(j)

    def test_no_detector_says_why(self):
        i = D.NoDetector("no ultralytics").info()
        self.assertFalse(i["loaded"])
        self.assertIn("ultralytics", i["error"])

    def test_first_weights_carry_the_temporary_warning(self):
        y = D.YoloDetector.__new__(D.YoloDetector)
        y.name, y.weights, y.classes, y.conf = "surgical_v1_best.pt", "x", ["stick", "scissors", "round box"], 0.35
        i = y.info()
        self.assertIn("TEMPORARY", i["warning"])
        self.assertIn("knows 3 of 6 tools: stick, scissors, round box", i["warning"])
        self.assertEqual(i["known"], ["stick", "scissors", "round box"])
        y.name, y.classes = "usb_yolo26.pt", list(D.CLASSES)
        self.assertEqual(y.info()["warning"], "")

    def test_make_detector_never_raises(self):
        d = D.make_detector("no_such_weights.pt", say=lambda s: None)
        self.assertFalse(d.info()["loaded"])

    def test_loop_survives_a_failing_detector(self):
        folder = tempfile.mkdtemp()
        try:
            make_shots(folder)
            cam = ReplayCamera(folder, fps=50).open()
            loop = D.DetectionLoop(cam, FakeDetector(fail=True)).start()
            self.assertTrue(wait_for(lambda: loop.result()["error"], 3))
            self.assertEqual(loop.result()["detections"], [])
            loop.close()
            cam.close()
        finally:
            shutil.rmtree(folder, ignore_errors=True)


class ControlAppTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.mkdtemp()
        make_shots(self.folder)
        self.cam = ReplayCamera(self.folder, fps=30).open()
        self.det = FakeDetector(warning="TEMPORARY model (test)")
        self.loop = D.DetectionLoop(self.cam, self.det).start()
        self.app = C.ControlApp(self.cam, self.loop, self.det, calib_path=os.path.join(self.folder, "calib.json"), replay=True)
        self.httpd = serve(self.app, "127.0.0.1", free_port())
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True).start()
        wait_for(lambda: self.loop.result()["seq"] > 0)

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.loop.close()
        self.cam.close()
        shutil.rmtree(self.folder, ignore_errors=True)

    def get(self, path, method="GET"):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request(method, path)
        r = c.getresponse()
        body = r.read()
        c.close()
        return r.status, body

    def chip(self, s, key):
        return [c for c in s["chips"] if c["key"] == key][0]

    def test_state_has_the_three_status_items_and_the_detections(self):
        st, body = self.get("/api/control/state")
        self.assertEqual(st, 200)
        s = json.loads(body)
        self.assertEqual([c["key"] for c in s["chips"]], ["robot", "camera", "model"])       # gripper inside robot, no calibration
        self.assertFalse(s["motion"])
        self.assertEqual(s["detections"]["detections"][0]["class"], "stick")
        self.assertTrue(self.chip(s, "camera")["ok"])
        self.assertTrue(self.chip(s, "model")["ok"])
        self.assertTrue(self.chip(s, "model")["warn"])
        self.assertIn("TEMPORARY", self.chip(s, "model")["detail"])
        robot = self.chip(s, "robot")
        self.assertIs(robot["ok"], None)                            # no robot object = off
        grip = {it["name"]: it for it in robot["items"]}
        self.assertIs(grip["Gripper activated"]["ok"], None)        # unknown = grey, never a guessed yes / no
        self.assertEqual(grip["Gripper activated"]["value"], "unknown")

    def test_calibration_file_is_read_but_not_on_the_top_bar(self):
        with open(self.app.calib_path, "w") as f:
            json.dump({"T_base_cam": np.eye(4).tolist(), "rms_mm": 1.4, "n_points": 7, "saved": "2026-12-15", "tcp_name": "x"}, f)
        self.assertTrue(C.load_calibration(self.app.calib_path)[0])
        s = json.loads(self.get("/api/control/state")[1])
        self.assertNotIn("calibration", [c["key"] for c in s["chips"]])
        with open(self.app.calib_path, "w") as f:
            f.write("{not json")
        self.assertFalse(C.load_calibration(self.app.calib_path)[0])

    def _write_cal(self, name, ok=True):
        path = os.path.join(self.folder, name)
        with open(path, "w") as f:
            json.dump({"T_base_cam": np.eye(4).tolist(), "max_mm": 2.5, "n_points": 9, "saved": name}, f) if ok else f.write("{broken")
        return path

    def test_the_page_reads_hand_eye_json_and_the_old_file_only_as_a_warned_fallback(self):
        new = os.path.join(self.folder, "hand_eye.json")
        old = os.path.join(self.folder, "camera_to_robot_usb.json")
        self.app.calib_path, self.app.calib_legacy_path = new, old
        state = lambda: json.loads(self.get("/api/control/state")[1])["calibration"]      # noqa: E731
        cal = state()                                                  # neither file: not calibrated, nothing to warn about
        self.assertFalse(cal["ok"])
        self.assertEqual((cal["source"], cal["warning"]), (None, ""))
        self._write_cal("camera_to_robot_usb.json")                    # only the old file: used, with a visible warning
        cal = state()
        self.assertTrue(cal["ok"])
        self.assertEqual(cal["source"], "legacy")
        self.assertIn("hand_eye.json is missing", cal["warning"])
        self.assertIn("camera_to_robot_usb.json", cal["warning"])
        self._write_cal("hand_eye.json")                               # the new file wins, no warning, even with the old one still there
        cal = state()
        self.assertEqual((cal["source"], cal["file"], cal["warning"]), ("hand_eye", "hand_eye.json", ""))
        self.assertEqual(cal["info"]["max_mm"], 2.5)
        self._write_cal("hand_eye.json", ok=False)                     # a broken new file is never silent: fallback + the reason
        cal = state()
        self.assertEqual(cal["source"], "legacy")
        self.assertIn("hand_eye.json is unreadable", cal["warning"])
        os.remove(old)                                                 # broken new file and no old file: not calibrated, and it says why
        cal = state()
        self.assertFalse(cal["ok"])
        self.assertIn("unreadable", cal["warning"])

    def test_the_main_page_shows_the_calibration_warning(self):
        html = self.get("/manual")[1].decode()
        self.assertIn('id="calwarn"', html)
        js = self.get("/static/control.js")[1].decode()
        self.assertIn("s.calibration", js)
        self.assertIn("calwarn", js)

    def test_main_uses_hand_eye_json_in_the_calib_folder(self):
        import inspect
        from or_dashboard import __main__ as M
        src = inspect.getsource(M.build)
        self.assertIn("HAND_EYE_FILE", src)
        self.assertIn('"camera_to_robot_usb.json"', src)
        self.assertEqual(M.HAND_EYE_FILE, "hand_eye.json")

    def test_robot_chip_with_a_link(self):
        dport, port = free_port(), free_port()
        dash = FakeDashboard(dport)
        dash.start()
        link = RL.RobotLink("127.0.0.1", port=port, dash_port=dport, bind="127.0.0.1", poll_every=0.1, ping_every=0.2).start()
        self.app.robot = link
        script = FakeRobotScript(port)
        script.start()
        try:
            self.assertTrue(wait_for(lambda: self.chip(json.loads(self.get("/api/control/state")[1]), "robot")["ok"], 5))
            r = self.chip(json.loads(self.get("/api/control/state")[1]), "robot")
            self.assertEqual(r["text"], "link up")
            items = {it["name"]: it["value"] for it in r["items"]}
            self.assertEqual(items["Script version"], "v4-monitor-pick")
            self.assertIn("Gripper position", items)                  # the gripper facts live inside the Robot item
            dash.state["programState"] = "STOPPED test.urp"           # link still up = green, but warn (orange)
            self.assertTrue(wait_for(lambda: self.chip(json.loads(self.get("/api/control/state")[1]), "robot")["warn"] is True, 5))
            self.assertTrue(self.chip(json.loads(self.get("/api/control/state")[1]), "robot")["ok"])
        finally:
            script.close()
            link.close()
            dash.close()
            self.app.robot = None

    def test_no_model_loaded_is_a_no(self):
        self.app.detector = FakeDetector(loaded=False)
        s = json.loads(self.get("/api/control/state")[1])
        self.assertFalse(self.chip(s, "model")["ok"])

    def test_picture_routes(self):
        st, jpeg = self.get("/control/frame.jpg")
        self.assertEqual(st, 200)
        self.assertEqual(jpeg[:2], b"\xff\xd8")
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request("GET", "/control/stream.mjpg")
        r = c.getresponse()
        self.assertEqual(r.status, 200)
        self.assertIn("multipart/x-mixed-replace", r.getheader("Content-Type"))
        data = r.read(4000)
        self.assertIn(b"--frame", data)
        c.close()

    def test_pages_and_removed_routes(self):
        self.assertEqual(self.get("/manual")[0], 200)
        self.assertIn(b"Control", self.get("/manual")[1])
        for gone in ("/kit", "/engineer", "/vision", "/api/state", "/api/vision/state", "/static/or.css", "/static/live.js",
                     "/camera.jpg", "/api/engineer"):
            self.assertEqual(self.get(gone)[0], 404, gone)
        for post in ("/api/start", "/api/grab", "/api/look", "/api/vision/ingest", "/api/control/anything", "/api/control/pick"):
            self.assertEqual(self.get(post, "POST")[0], 404, post)

    def test_the_busy_adapter_for_collect(self):
        m = self.app.busy
        self.assertEqual((m.phase, m.press), ("stopped", None))

    def test_the_page_has_no_innerhtml_and_posts_only_model_thresholds_and_the_arm_calls(self):
        import re
        with open(os.path.join(or_dashboard.HERE, "static", "control.js"), encoding="utf-8") as f:
            js = f.read()
        self.assertNotIn("innerHTML", js)
        self.assertEqual(set(re.findall(r'\bpost\("([^"]+)"', js)), {"/api/control/model", "/api/control/thresholds"})
        # click-to-move (arm_move.py): its own helper, only /api/arm/* (the arm MOVES: every one of them is checked again on the server)
        self.assertEqual(set(re.findall(r'armPost\("([^"]+)"', js)),
                         {"/api/arm/plan", "/api/arm/go", "/api/arm/stop", "/api/arm/home", "/api/arm/gripper", "/api/arm/tray", "/api/arm/cancel", "/api/arm/direction"})     # (cancel sends nothing)
        self.assertEqual(js.count('method: "POST"'), 2)                 # the two helpers: post() and armPost()


class BannerTest(unittest.TestCase):
    """21 Dec 2026: the console still said "stage 1: looks only, nothing can move the arm" while the page could move it."""

    def test_the_banner_says_whether_a_click_moves_the_arm(self):
        import types
        from or_dashboard import __main__ as M
        a = types.SimpleNamespace(camera="usb", port=8080)
        live = types.SimpleNamespace(dry_run=False)
        app = types.SimpleNamespace(arm_move=live, robot=object(), calib=object())
        text = "\n".join(M.banner(a, app))
        self.assertIn("CAN MOVE THE ARM", text)
        self.assertIn("LIVE (--live): a click on the picture MOVES the arm", text)
        dry = "\n".join(M.banner(a, types.SimpleNamespace(arm_move=types.SimpleNamespace(dry_run=True), robot=object(), calib=None)))
        self.assertIn("DRY RUN (default): nothing is sent", dry)
        self.assertNotIn("LIVE", dry)
        self.assertIn("tablet e-stop is the real stop", text)
        self.assertNotIn("looks only", text)
        self.assertNotIn("moves nothing", text)
        self.assertIn("YOU move the arm by hand", text)                                # /calib: true, and said correctly
        text = "\n".join(M.banner(a, types.SimpleNamespace(arm_move=live, robot=None, calib=None)))
        self.assertIn("--no-robot", text)
        text = "\n".join(M.banner(a, types.SimpleNamespace(arm_move=None, robot=None, calib=None)))
        self.assertIn("nothing on this run can move the arm", text)


class StartsTest(unittest.TestCase):
    def test_main_starts_with_a_replay_camera_and_prints_the_banner(self):
        import io
        from or_dashboard import __main__ as M
        folder, tmp = tempfile.mkdtemp(), tempfile.mkdtemp()
        make_shots(folder)
        out, old, real_serve = io.StringIO(), sys.stdout, M.serve

        def serve_(engine, host, port):
            httpd = real_serve(engine, host, port)
            httpd.serve_forever = lambda **kw: (_ for _ in ()).throw(KeyboardInterrupt())
            return httpd
        M.serve = serve_
        sys.stdout = out
        try:
            M.main(["--camera", "replay", "--replay-folder", folder, "--no-robot", "--no-model", "--host", "127.0.0.1",
                    "--port", str(free_port()), "--data", tmp])
        finally:
            sys.stdout, M.serve = old, real_serve
            shutil.rmtree(folder, ignore_errors=True)
            shutil.rmtree(tmp, ignore_errors=True)
        text = out.getvalue()
        self.assertIn("Dashboard running (looks only", text)                         # the replay camera has no pose gate: nothing can move the arm
        self.assertIn("nothing on this run can move the arm", text)
        self.assertNotIn("stage 1", text)
        self.assertIn("NOT LOADED - started with --no-model", text)
        self.assertIn("/collect", text)


class ReplayCameraTest(unittest.TestCase):
    def test_frames_have_depth_and_intrinsics(self):
        folder = tempfile.mkdtemp()
        try:
            make_shots(folder)
            cam = ReplayCamera(folder, fps=50).open()
            f = cam.wait_new(0, 3)
            self.assertEqual(f.color.shape, (480, 640, 3))
            self.assertEqual(f.depth_mm.dtype, np.uint16)
            self.assertAlmostEqual(f.intr["fx"], 609.0)
            f2 = cam.wait_new(f.seq, 3)
            self.assertGreater(f2.seq, f.seq)
            self.assertTrue(cam.alive())
            cam.close()
        finally:
            shutil.rmtree(folder, ignore_errors=True)

    def test_empty_folder_raises(self):
        folder = tempfile.mkdtemp()
        try:
            with self.assertRaises(RuntimeError):
                ReplayCamera(folder).open()
        finally:
            shutil.rmtree(folder, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
