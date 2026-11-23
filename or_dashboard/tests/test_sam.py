"""Eyes | SAM | Both: the source switch, the fusion table, Grab / AUTO safety, the "SAM off" fallback, the SAM
client and the frame log. The robot is the fake v4 robot over a real socket; SAM is faked at the client."""
import http.server
import json
import math
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest
import urllib.request

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from brain import Detection                                  # noqa: E402

from or_dashboard import fusion as F                         # noqa: E402
from or_dashboard import monitor as M                        # noqa: E402
from or_dashboard.calib import project                       # noqa: E402
from or_dashboard.sam_client import FrameLog, SamClient      # noqa: E402
from or_dashboard.server import serve                        # noqa: E402
from or_dashboard.tests import test_main_screen as TMS          # noqa: E402
KIT = TMS.KIT
from or_dashboard.tests.test_robot import free_port, wait_for     # noqa: E402

H = [[1.0, 0.0, 800.0], [0.0, 1.0, 240.0], [0.0, 0.0, 1.0]]   # robot mm -> picture px (a plain shift)
JPEG = b"\xff\xd8\xff\xe0fake-jpeg"


def sam_tool(name, x, y, score=0.9):
    u, v = project(H, x, y)
    return {"tool": name, "type": 0, "score": score, "centroid": [u, v], "angle": 0.0,
            "polygon": [[u - 25, v - 25], [u + 25, v - 25], [u + 25, v + 25], [u - 25, v + 25]]}


class Calib:
    H, valid = H, True


class Cam:
    """The camera feed as the monitor uses it: one real picture after every look."""

    def __init__(self):
        self.n, self.taken = 0, None

    def grab(self):
        self.n += 1
        self.taken = time.strftime("%H:%M:%S")
        return True

    def latest(self):
        return (JPEG + bytes([self.n % 256]), self.n) if self.n else (None, None)   # like CameraFeed

    def page_url(self):
        return "/camera.jpg?n=%d" % self.n


class FakeSam:
    """The SamClient interface. Answers each picture at once with `see(eyes)` (default: agrees with Eyes)."""

    def __init__(self, monitor):
        self.m, self.up, self.frames, self.new = monitor, True, {}, None
        self.see = lambda eyes: [sam_tool(next(k["name"] for k in KIT if k["type"] == d.type), d.x, d.y)
                                 for d in eyes]

    def live(self):
        return self.up

    def status(self):
        return {"state": "ready" if self.up else "off", "word": "SAM ready" if self.up else "SAM off",
                "error": "", "run_s": 8.2, "frame": None, "age_s": 6.0}

    def submit(self, fid, jpeg, taken=None):
        self.frames[fid] = jpeg
        if self.up:
            self.new = {"frame_id": fid, "run_s": 8.2, "size": [853, 480], "model": "fake",
                        "tools": self.see(self.m.frame_look[fid]["eyes"])}

    def frame(self, fid):
        return self.frames.get(fid)

    def take_new(self):
        r, self.new = self.new, None
        return r


class Fusion(unittest.TestCase):
    def test_agree_only_and_conflict(self):
        eyes = [Detection(1, -340, -120, 8, 0), Detection(2, -300, 90, 8, 90), Detection(3, -230, -10, 27, 0)]
        sam = [sam_tool("scissors", -340, -120), sam_tool("scissors", -300, 90),     # #2 seen as scissors
               sam_tool("stick", -400, 150)]                                          # where Eyes sees nothing
        rows = F.fuse(eyes, sam, H, KIT)
        v = sorted((r["type"], r["verdict"]) for r in rows)
        self.assertEqual(v, [(1, "agree"), (2, "conflict"), (2, "sam_only"), (3, "eyes_only")])
        who = {w["name"]: w for w in F.who_sees_what(KIT, rows, {})}
        self.assertEqual((who["scissors"]["eyes"], who["scissors"]["sam"], who["scissors"]["final"]),
                         (True, 0.9, "Eyes + SAM"))
        self.assertEqual(who["round box"]["final"], "Eyes only")
        self.assertIsNone(who["round box"]["sam"])
        self.assertEqual(who["stick"]["final"], "SAM only")

    def test_counted_both_uses_eyes_pose_and_conflict_is_unsure(self):
        e = Detection(1, -340, -120, 8, 33)
        rows = F.fuse([e, Detection(2, -300, 90, 8, 90)],
                      [sam_tool("scissors", -335, -118), sam_tool("round box", -300, 90)], H, KIT)
        dets, unsure = F.counted(rows, "both", F.invert(H), lambda t: 10.0)
        self.assertIn(e, dets)                                  # agree -> the Eyes detection itself
        self.assertEqual(sorted(d.type for d, _ in unsure), [2, 3])
        sdets, _ = F.counted(rows, "sam", F.invert(H), lambda t: 10.0)
        self.assertEqual(sorted(d.type for d in sdets), [1, 3])
        s1 = next(d for d in sdets if d.type == 1)
        self.assertAlmostEqual(s1.x, -335, places=3)            # SAM pose through H^-1
        self.assertAlmostEqual(s1.y, -118, places=3)

    def test_no_calibration_pairs_by_type(self):
        rows = F.fuse([Detection(1, 0, 0, 8, 0)], [sam_tool("scissors", 500, 500), sam_tool("stick", 0, 0)], None, KIT)
        self.assertEqual(sorted(r["verdict"] for r in rows), ["agree", "sam_only"])


class Switch(unittest.TestCase):
    tearDown = TMS.MainScreen.tearDown

    def setUp(self):
        TMS.MainScreen.setUp(self)
        self.m.z_band = dict(M.Z_BAND)                          # real bands: a SAM mask gets the band's middle height
        self.m.calib = Calib()
        self.m.camera = Cam()
        self.sam = FakeSam(self.m)
        self.m.sam = self.sam
        self.m.sam_mode = "live"                             # these tests: the GPU-PC switch

    def tick(self, n=1):
        for _ in range(n):
            self.m.step()
            self.m.poll_sam()

    def test_switch_values(self):
        self.assertEqual(self.m.set_source("both"), (True, ""))
        self.assertEqual(self.m.snapshot()["source"]["view"], "both")
        self.assertFalse(self.m.set_source("camera")[0])

    def test_sam_mode_is_watching_only(self):
        self.m.set_source("sam")
        self.m.start()
        self.tick(4)
        s = self.m.snapshot()
        self.assertEqual(s["count"]["on"], 3)                   # counted from SAM
        self.assertTrue(s["source"]["drives"])
        self.assertTrue(s["plan"])                              # planned from SAM
        self.assertEqual(s["grab"], {"enabled": False, "why": M.SAM_WATCH_ONLY, "name": s["plan"][0]["name"]})
        self.assertFalse(s["auto"]["can"])
        self.assertEqual(self.m.auto_on(), (False, M.SAM_WATCH_ONLY))
        self.assertEqual(self.m.grab()[0], False)
        self.assertEqual(s["source"]["note"], M.SAM_WATCH_ONLY)

    def test_switch_to_sam_cancels_a_grab_countdown_and_auto(self):
        self.m.countdown = 30.0
        self.m.start()
        self.m.due = 0
        self.tick(4)
        self.assertEqual(self.m.grab(), (True, ""))
        self.assertIsNotNone(self.m.press)
        self.m.set_source("sam")
        self.assertIsNone(self.m.press)
        self.assertFalse([c for c in self.robot.got if c.startswith("HOVER")])

    def test_both_agree_enables_grab_and_pictures_match(self):
        self.m.set_source("both")
        self.m.start()
        self.tick(4)
        s = self.m.snapshot()
        self.assertEqual(s["count"]["on"], 3)
        self.assertTrue(s["grab"]["enabled"], s["grab"])
        self.assertEqual({w["final"] for w in s["who"]}, {"Eyes + SAM"})
        self.assertTrue(s["image"].startswith("/sam.jpg?f="))   # the picture SAM used
        fid = int(s["image"].split("=")[1])
        self.assertEqual(self.m.frame_look[fid]["look"], self.m.look_no)
        self.assertEqual(len(s["overlay"]["sam"]), 3)
        self.assertEqual(len(s["overlay"]["eyes"]), 3)

    def test_both_conflict_is_not_sure_never_missing_and_blocks_grab(self):
        self.m.set_source("both")
        self.m.start()
        self.tick(3)
        self.sam.see = lambda eyes: [sam_tool("round box" if d.type == 2 else
                                              next(k["name"] for k in KIT if k["type"] == d.type), d.x, d.y)
                                     for d in eyes]
        self.tick(6)
        s = self.m.snapshot()
        states = {t["name"]: t["state"] for t in s["tools"]}
        self.assertEqual(states["stick"], "unsure")              # Eyes: stick, SAM: round box -> not sure
        self.assertEqual(states["round box"], "on")              # the real box: Eyes and SAM agree
        self.assertNotIn("missing", states.values())
        who = {w["name"]: w["final"] for w in s["who"]}
        self.assertEqual(who["stick"], "not sure")

    def test_both_sam_only_tool_does_not_get_grab(self):
        self.m.set_source("both")
        self.m.start()
        self.tick(3)
        self.sam.see = lambda eyes: [sam_tool(next(k["name"] for k in KIT if k["type"] == d.type), d.x, d.y)
                                     for d in eyes if d.type != 1]       # SAM misses the scissors
        self.tick(3)
        rows = self.m.plan()
        r = next(r for r in rows if r["name"] == "scissors")
        self.assertEqual(self.m.grab_state(r), (False, M.NOT_AGREED))

    def test_sam_off_eyes_keeps_counting(self):
        self.sam.up = False
        self.m.set_source("both")
        self.m.start()
        self.tick(4)
        s = self.m.snapshot()
        self.assertEqual(s["count"]["on"], 3)                   # Eyes counted: the count never stops
        self.assertFalse(s["source"]["drives"])
        self.assertIn("SAM off", s["source"]["note"])
        self.assertEqual(s["grab"]["why"], "SAM off: Grab from Eyes")
        self.assertTrue(s["image"].startswith("/camera.jpg"))
        self.assertEqual({(w["eyes"], w["sam"], w["final"]) for w in s["who"]}, {(True, None, "Eyes only")})
        self.m.set_source("eyes")
        self.assertTrue(self.m.snapshot()["grab"]["enabled"])  # Eyes view: Grab as today

    def test_sam_goes_down_mid_run(self):
        self.m.set_source("sam")
        self.m.start()
        self.tick(4)
        self.sam.up = False
        del self.cam.tools[3]                                   # the box leaves; only Eyes is there to see it
        self.tick(5)
        states = {t["name"]: t["state"] for t in self.m.snapshot()["tools"]}
        self.assertEqual(states["round box"], "missing")

    def test_no_sam_client_page_has_no_switch(self):
        self.m.sam = None
        s = self.m.snapshot()
        self.assertEqual(s["source"]["sam"]["state"], "none")
        self.assertEqual(s["who"], [])

    def test_server_source_and_sam_picture(self):
        port = free_port()
        httpd = serve(self.m, "127.0.0.1", port)
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        try:
            self.m.set_source("both")
            self.m.start()
            self.tick(3)
            req = urllib.request.Request("http://127.0.0.1:%d/api/source" % port, data=b'{"source": "sam"}',
                                         method="POST", headers={"Content-Type": "application/json"})
            self.assertEqual(json.loads(urllib.request.urlopen(req, timeout=3).read()), {"ok": True, "error": ""})
            self.assertEqual(self.m.view, "sam")
            fid = self.m.sam_frame
            pic = urllib.request.urlopen("http://127.0.0.1:%d/sam.jpg?f=%d" % (port, fid), timeout=3).read()
            self.assertTrue(pic.startswith(b"\xff\xd8"))
        finally:
            httpd.shutdown()
            httpd.server_close()


class OneShot(unittest.TestCase):
    """Laptop: the button "SAM on this picture". Shown only: never counted, never planned, never moves the arm."""
    tearDown = TMS.MainScreen.tearDown

    def setUp(self):
        TMS.MainScreen.setUp(self)
        self.m.z_band = dict(M.Z_BAND)
        self.m.calib = Calib()
        self.m.camera = Cam()
        self.sam = FakeSam(self.m)
        self.m.sam = self.sam                                   # sam_mode stays "oneshot" (the default)
        self.d = tempfile.mkdtemp()
        self.m.frames = FrameLog(self.d)

    def tick(self, n=1):
        for _ in range(n):
            self.m.step()
            self.m.poll_sam()

    def test_no_picture_yet(self):
        ok, why = self.m.sam_shot()
        self.assertFalse(ok)
        self.assertIn("No picture", why)

    def test_shot_is_shown_saved_and_changes_nothing(self):
        self.m.start()
        self.tick(4)
        self.assertEqual(self.sam.frames, {})                   # nothing goes to SAM by itself
        before = self.m.snapshot()
        sent_before = list(self.robot.got)
        self.sam.see = lambda eyes: [sam_tool("round box", d.x, d.y, 0.87) for d in eyes]   # SAM disagrees on all
        self.assertEqual(self.m.sam_shot(), (True, ""))
        self.assertEqual(self.m.snapshot()["shot"]["state"], "working")
        self.assertFalse(self.m.sam_shot()[0])                  # one at a time
        self.m.poll_sam()
        s = self.m.snapshot()
        sh = s["shot"]
        self.assertEqual(sh["state"], "done")
        self.assertTrue(sh["image"].startswith("/sam.jpg?f="))
        self.assertEqual(len(sh["sam_marks"]), 3)
        self.assertEqual(len(sh["eyes_marks"]), 3)
        self.assertEqual({w["final"] for w in sh["who"]}, {"not sure", "Eyes + SAM"})
        self.assertEqual(s["count"], before["count"])           # the count did not move
        self.assertEqual([t["state"] for t in s["tools"]], [t["state"] for t in before["tools"]])
        self.assertEqual([r["name"] for r in s["plan"]], [r["name"] for r in before["plan"]])
        self.assertEqual(s["grab"]["enabled"], before["grab"]["enabled"])
        self.assertTrue(all(c in ("LOCATE", "WATCH", "PING") for c in self.robot.got[len(sent_before):]))
        self.assertEqual(s["image"][:11], "/camera.jpg")            # the live picture goes on underneath
        self.tick(3)                                            # watching goes on; the result stays
        self.assertEqual(self.m.snapshot()["shot"]["state"], "done")
        run = os.listdir(self.d)[0]
        meta = [json.load(open(os.path.join(self.d, run, f))) for f in os.listdir(os.path.join(self.d, run))
                if f.endswith(".json")]
        withsam = [x for x in meta if x["sam"]]
        self.assertEqual(len(withsam), 1)
        self.assertEqual(len(withsam[0]["eyes"]), 3)
        self.assertEqual(len(withsam[0]["sam"]["tools"]), 3)
        self.assertEqual(self.m.sam_close(), (True, ""))
        self.assertEqual(self.m.snapshot()["shot"]["state"], "idle")

    def test_sam_off_refuses_and_eyes_counts(self):
        self.sam.up = False
        self.m.start()
        self.tick(4)
        ok, why = self.m.sam_shot()
        self.assertFalse(ok)
        self.assertIn("SAM off", why)
        self.assertEqual(self.m.snapshot()["count"]["on"], 3)

    def test_switch_refused_in_oneshot(self):
        self.assertFalse(self.m.set_source("sam")[0])
        self.assertEqual(self.m.view, "eyes")
        self.assertFalse(self.m.sam_drives())


class Pose(unittest.TestCase):
    """One-shot SAM pose: x y from the mask centroid through H^-1, yaw in Eyes' convention, z stacked."""

    def setUp(self):
        from sim.benchmark import or_kit_specs
        self.specs = or_kit_specs()                                      # 1 scissors, 2 stick, 3 round box
        self.spec_of = lambda t: self.specs[t]
        self.z_of = {1: 8.5, 2: 8.0, 3: 25.0}.get

    def test_rotvec_is_eyes_convention(self):
        from brain import rotvec_to_yaw_deg
        for yaw in (0.0, 37.0, 93.4, 181.0, 261.7, 359.0):
            self.assertAlmostEqual(rotvec_to_yaw_deg(*F.yaw_to_rotvec(yaw)) % 360, yaw % 360, places=6)
        rx, ry, rz = F.yaw_to_rotvec(93.4)                              # an Eyes reading of 18 Nov: [-2.17, -2.30, 0]
        self.assertAlmostEqual(math.hypot(rx, ry), math.pi, places=6)

    def test_pose_xy_yaw_and_stacking(self):
        sc = dict(sam_tool("scissors", -340, -120, 0.96), axis=0.0, directed=True, pieces=2)
        box = dict(sam_tool("round box", -330, -110, 0.91), axis=None)
        tops = [{"top": "round box", "under": "scissors"}]
        poses = F.sam_poses([sc, box], tops, KIT, F.invert(H), self.spec_of, self.z_of)
        p = {q["name"]: q for q in poses}
        self.assertAlmostEqual(p["scissors"]["x"], -340, places=1)
        self.assertAlmostEqual(p["scissors"]["y"], -120, places=1)
        self.assertAlmostEqual(p["scissors"]["yaw"], (0.0 - self.specs[1].axis_deg) % 360, places=1)
        self.assertEqual(p["scissors"]["z"], 8.5)
        self.assertEqual(p["round box"]["z"], 25.0 + self.specs[1].thickness)   # lies on the scissors
        self.assertEqual(p["round box"]["under"], ["scissors"])
        self.assertIsNone(p["round box"]["yaw"])
        self.assertIsNone(F.sam_poses([sc], [], KIT, None, self.spec_of, self.z_of))   # no calibration: no pose

    def test_accuracy_only_for_tools_alone(self):
        spec = self.specs[2]
        eyes = [Detection(2, -300, 90, 8, 30.0), Detection(1, -340, -120, 8, 0)]
        stick = dict(sam_tool("stick", -297, 94, 0.4), axis=None, directed=False, pieces=1)
        # the stick's picture axis that means Eyes yaw 30 + 4 degrees
        stick["axis"] = -((34.0 + spec.axis_deg) % 180.0)
        sc = dict(sam_tool("scissors", -340, -120, 0.9), axis=0.0, directed=True, pieces=1)
        box = dict(sam_tool("round box", -200, 0, 0.9), axis=None)
        tops = [{"top": "round box", "under": "scissors"}]
        rows = F.fuse(eyes, [stick, sc, box], H, KIT)
        poses = F.sam_poses([stick, sc, box], tops, KIT, F.invert(H), self.spec_of, self.z_of)
        acc = F.accuracy(rows, poses, tops)
        self.assertEqual([a["name"] for a in acc], ["stick"])            # the scissors are under the box: left out
        self.assertAlmostEqual(acc[0]["d_mm"], 5.0, places=1)
        self.assertAlmostEqual(acc[0]["d_deg"], 4.0, places=1)


class LearnedOffset(unittest.TestCase):
    """Eyes' point sits 12 mm along the tool from the mask centre and Eyes' yaw is 3 deg off; the offset turns
    with the tool, so it is learned in the tool's own frame."""

    def pair(self, yaw, x=-350.0, y=50.0, noise=0.0):
        from or_dashboard.sam_offsets import _rot
        ex, ey = x, y                                                    # Eyes' point
        ox, oy = _rot(yaw, 12.0 + noise, -4.0)                           # mask centre relative to it (tool frame)
        return {"name": "scissors", "type": 1, "eyes_x": ex, "eyes_y": ey, "eyes_yaw": (yaw + 3.0) % 360,
                "sam_x": ex + ox, "sam_y": ey + oy, "sam_yaw": yaw, "period": 360.0}

    def test_learns_in_the_tool_frame_and_corrects(self):
        from or_dashboard.sam_offsets import Offsets
        o = Offsets(os.path.join(tempfile.mkdtemp(), "off.json"))
        for yaw, n in ((10, 0.5), (100, -0.5), (200, 0.3), (300, -0.3)):
            o.add(1, Offsets.make_pair(self.pair(yaw, noise=n)))
        m = o.mean(1)
        self.assertAlmostEqual(m[0], 12.0, delta=0.1)
        self.assertAlmostEqual(m[1], -4.0, delta=0.1)
        self.assertAlmostEqual(m[2], 3.0, delta=0.01)
        a = self.pair(57.0, x=-300, y=-100)                              # a new pose: raw error ~12.6 mm, 3 deg
        x, y, yaw = Offsets.correct(m, a["sam_x"], a["sam_y"], a["sam_yaw"])
        self.assertAlmostEqual(math.hypot(x - a["eyes_x"], y - a["eyes_y"]), 0.0, delta=0.2)
        self.assertAlmostEqual(yaw, a["eyes_yaw"], delta=0.01)
        st = o.stats()["1"]
        self.assertEqual(st["n"], 4)
        self.assertAlmostEqual(st["before_mm"], math.hypot(12, 4), delta=0.5)
        self.assertLess(st["after_mm"], 1.0)                             # leave-one-out
        self.assertLess(st["after_deg"], 0.1)
        self.assertEqual(Offsets(o.path).mean(1)[3], 4)                  # saved and read back

    def test_area_drops_the_bag_and_renumbers_on_top(self):
        area = [(0, 0), (500, 0), (500, 400), (0, 400)]
        inside_t = dict(sam_tool("round box", -500, -100), polygons=None)   # centroid 300,140
        bag = {"tool": "scissors", "score": 0.86, "centroid": [700, 300],
               "polygon": [[650, 280], [750, 280], [750, 320], [650, 320]]}
        under = dict(sam_tool("scissors", -480, -90), polygons=None)
        tops = [{"top": "round box", "under": "scissors", "top_i": 0, "under_i": 2},
                {"top": "scissors", "under": "round box", "top_i": 1, "under_i": 0}]
        kept, t2, n = F.limit_to_area([inside_t, bag, under], tops, area)
        self.assertEqual(n, 1)
        self.assertEqual([k["tool"] for k in kept], ["round box", "scissors"])
        self.assertEqual(t2, [{"top": "round box", "under": "scissors", "top_i": 0, "under_i": 1}])


class OfflinePictures(unittest.TestCase):
    """--source pictures: saved pictures, the one-shot button, no robot at all."""

    def setUp(self):
        from or_dashboard.monitor import Monitor
        from or_dashboard.pictures import PictureSource, StaticCamera
        from or_dashboard.sources import LookLog
        from or_dashboard.store import Store
        self.d = tempfile.mkdtemp()
        fl = FrameLog(self.d)
        fl.new_run("run7_20261123_100000")
        for n in (1, 2):
            fl.frame(n, JPEG + bytes([n]), [Detection(1, -340, -120, 8, 0), Detection(2, -300, 90, 8, 90)], "eyes")
        self.log = LookLog(None)
        self.src = PictureSource(self.d, self.log)
        store = Store(":memory:")
        store.save_kit(KIT)
        self.m = Monitor(self.src, store, z_band=dict(M.Z_BAND), workspace=[])
        self.m.calib, self.m.camera = Calib(), StaticCamera()
        self.m.frames = FrameLog(self.d)
        self.sam = FakeSam(self.m)
        self.m.sam = self.sam

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def test_pick_a_picture_and_run_sam(self):
        P = self.m.snapshot()["pictures"]
        self.assertEqual([p["key"] for p in P["list"]], ["run7_20261123_100000/look_0001", "run7_20261123_100000/look_0002"])
        self.assertEqual(P["list"][0]["eyes"], 2)
        self.assertEqual(self.m.open_picture("run7_20261123_100000/look_0002"), (True, ""))
        s = self.m.snapshot()
        self.assertTrue(s["image"].startswith("/camera.jpg"))
        self.assertEqual(len(s["overlay"]["eyes"]), 2)                    # the saved Eyes items, drawn
        self.assertFalse(s["can_start"])                                  # no robot: no Start, Grab, AUTO
        self.assertFalse(s["grab"]["enabled"])
        self.assertEqual(self.m.sam_shot(), (True, ""))
        self.m.poll_sam()
        sh = self.m.snapshot()["shot"]
        self.assertEqual(sh["state"], "done")
        self.assertEqual(len(sh["eyes_marks"]), 2)
        with open(os.path.join(self.d, "run7_20261123_100000", "look_0002.json")) as f:
            meta = json.load(f)
        self.assertEqual(len(meta["sam"]["tools"]), 2)                    # saved into THAT picture's json
        self.assertTrue(self.m.snapshot()["pictures"]["list"][1]["sam"])

    def test_no_robot_and_bad_keys(self):
        self.assertFalse(self.m.open_picture("../../secret/look_0001")[0])
        self.assertFalse(self.m.open_picture("run7_20261123_100000/look_0099")[0])
        self.assertFalse(self.m.start()[0])
        self.assertRaises(RuntimeError, self.src.arm, "HOME")


class Client(unittest.TestCase):
    def test_service_down_is_off(self):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        c = SamClient("http://127.0.0.1:%d" % port, every=0.05, timeout=0.3).start()
        try:
            c.submit(1, JPEG)
            self.assertTrue(wait_for(lambda: c.error != ""))
            self.assertEqual(c.status()["state"], "off")
            self.assertEqual(c.status()["word"], "SAM off")
            self.assertFalse(c.live())
            self.assertEqual(c.frame(1), JPEG)                  # the picture is kept anyway
        finally:
            c.close()

    def test_talks_to_a_service_and_keeps_only_the_latest(self):
        got = []

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _j(self, o):
                d = json.dumps(o).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(d)))
                self.end_headers()
                self.wfile.write(d)

            def do_POST(self):
                got.append(int(self.path.split("id=")[1]))
                self.rfile.read(int(self.headers["Content-Length"]))
                self._j({"ok": True})

            def do_GET(self):
                if not got:
                    return self._j({"state": "loading"})
                self._j({"state": "ready", "frame_id": got[-1], "run_s": 8.2, "tools": []})

        srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        c = SamClient("http://127.0.0.1:%d" % srv.server_address[1], every=0.05)
        try:
            for fid in (10, 11, 12):                            # three pictures before the thread runs
                c.submit(fid, JPEG)
            c.start()
            self.assertTrue(wait_for(lambda: c.status()["state"] == "ready" and c.latest() is not None))
            self.assertEqual(got, [12])                         # only the newest was sent
            r = c.take_new()
            self.assertEqual(r["frame_id"], 12)
            self.assertIsNone(c.take_new())
            self.assertEqual(c.status()["run_s"], 8.2)
            self.assertTrue(c.live())
        finally:
            c.close()
            srv.shutdown()
            srv.server_close()


class Log(unittest.TestCase):
    def test_frame_then_sam(self):
        d = tempfile.mkdtemp()
        try:
            fl = FrameLog(d)
            fl.new_run("run1")
            fl.frame(1, JPEG, [Detection(1, -340, -120, 8, 0)], "both")
            rows = F.fuse([Detection(1, -340, -120, 8, 0)], [sam_tool("scissors", -340, -120)], H, KIT)
            fl.sam(1, {"run_s": 8.2, "tools": [sam_tool("scissors", -340, -120)]}, rows)
            with open(os.path.join(d, "run1", "look_0001.json")) as f:
                meta = json.load(f)
            self.assertEqual(meta["eyes"][0]["type"], 1)
            self.assertEqual(meta["sam"]["run_s"], 8.2)
            self.assertEqual(meta["fusion"][0]["verdict"], "agree")
            self.assertTrue(os.path.exists(os.path.join(d, "run1", "look_0001.jpg")))
        finally:
            shutil.rmtree(d, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
