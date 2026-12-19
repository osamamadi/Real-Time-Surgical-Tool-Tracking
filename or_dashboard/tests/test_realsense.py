"""RealSenseSource against a SIMULATED pyrealsense2 (no camera needed). This tests OUR logic - USB-aware profile
choice, newest-frame-only reads, errors, the keepalive - NOT the real device or the real SDK.

The keepalive runs as a separate helper process (camera/rs_keepalive.py) on the real camera. Here it is tested in three parts:
  * RealSenseSource's wiring: the keepalive is replaced by ThreadKeepalive, which runs the helper's OWN code (pick_poller +
    poll_loop) in a thread against the simulated camera, so "the camera needs it" can be simulated;
  * FwLogKeepalive's process protocol ("ready" / "stats" / "fail" lines, stop on close) with a tiny fake helper process;
  * the helper's method choice and its loop (survives a failing call) directly.
"""
import importlib.util
import os
import sys
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import numpy as np                                                       # noqa: E402

from or_dashboard.camera import realsense as R                           # noqa: E402
from or_dashboard.camera import rs_keepalive as K                        # noqa: E402
from or_dashboard.camera.realsense import (FwLogKeepalive, RealSenseSource, SourceError, build_attempts,   # noqa: E402
                                           rank_color_profiles, rank_profiles, with_timeout)


class ThreadKeepalive:
    """FwLogKeepalive's interface, but the helper's own code (K.pick_poller + K.poll_loop) runs in a thread against the
    simulated pyrealsense2 of the test, instead of in a separate process (which cannot see the simulation)."""

    def __init__(self, serial=None, method="log"):
        self.serial, self.method_arg = serial, method
        self.method, self.polls, self.msgs, self.errors, self.last_error = None, 0, 0, 0, ""
        self._stop, self._thread = threading.Event(), None

    def start(self):
        rs = sys.modules["pyrealsense2"]
        dev = rs.context().query_devices()[0]
        try:
            self.method, step = K.pick_poller(dev, self.method_arg)
        except RuntimeError as e:
            raise SourceError("keepalive helper: %s" % e)

        def run():
            self.polls, self.msgs, self.errors, self.last_error = K.poll_loop(step, lambda line: None, self._stop.is_set,
                                                                              every=0.05, pause=0.01)
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()
        return "%s, in a test thread" % self.method

    def alive(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2.0)

    def summary(self):
        return "polls %d, log messages read %d, errors %d" % (self.polls, self.msgs, self.errors)


FAKE_HELPER = r"""
import sys, threading, time, os
mode = os.environ.get("FAKE_KA", "ok")
if mode == "fail":
    print("fail camera not found", flush=True); sys.exit(1)
print("ready fake drain", flush=True)
threading.Thread(target=lambda: (sys.stdin.read(), os._exit(0)), daemon=True).start()
n = 0
while True:
    n += 5
    print("stats %d %d 0 " % (n, n // 5), flush=True)
    time.sleep(0.05)
"""

# what a D415 lists (approximately): colour and depth modes as (w, h, fps)
COLOR = [(w, h, f) for (w, h) in ((1280, 720), (640, 480), (424, 240)) for f in (6, 15, 30)] + [(640, 480, 60)]
DEPTH = [(w, h, f) for (w, h) in ((1280, 720), (848, 480), (640, 480), (424, 240)) for f in (6, 15, 30)] + [(640, 480, 90)]


def fake_rs(usb="3.2", fps=30.0, devices=1, bad=None, silent=None, die_after=None, color=COLOR, depth=DEPTH,
            color_formats=("bgr8", "yuyv"), hang_on_stop=False, fw_logger=True, require_keepalive=False):
    """A stand-in for pyrealsense2.  bad(c, d): start() raises.  silent(c, d): starts but never delivers a frame."""
    state = {"n": 0, "starts": []}
    CI = types.SimpleNamespace(name="name", serial_number="serial", firmware_version="fw",
                               recommended_firmware_version="rfw", usb_type_descriptor="usb")
    STREAM = types.SimpleNamespace(color="color", depth="depth", infrared="ir")
    FORMAT = types.SimpleNamespace(bgr8="bgr8", rgb8="rgb8", bgra8="bgra8", rgba8="rgba8", z16="z16", yuyv="yuyv")

    class Profile:
        def __init__(self, st, fmt, m):
            self.st, self.fmt, self.m = st, fmt, m

        def as_video_stream_profile(self):
            return self

        def stream_type(self):
            return self.st

        def format(self):
            return self.fmt

        def width(self):
            return self.m[0]

        def height(self):
            return self.m[1]

        def fps(self):
            return self.m[2]

    class Sensor:
        def get_stream_profiles(self):
            ps = [Profile(STREAM.color, getattr(FORMAT, f), m) for f in color_formats for m in color]
            ps += [Profile(STREAM.depth, FORMAT.z16, m) for m in depth] + [Profile(STREAM.infrared, FORMAT.z16, m) for m in depth]
            return ps

    class FwLogger:
        def create_message(self):
            return object()

        def get_firmware_log(self, msg):
            state["fw_polls"] = state.get("fw_polls", 0) + 1
            return state["fw_polls"] % 3 == 0                    # sometimes a message was waiting

    class Dev:
        def as_firmware_logger(self):
            if not fw_logger:
                raise RuntimeError("not a firmware logger device")
            return FwLogger()

        def get_device_time_ms(self):
            state["time_polls"] = state.get("time_polls", 0) + 1
            return 12345.0

        def supports(self, i):
            return True

        def get_info(self, i):
            return {"name": "Intel RealSense D415", "serial": "SIM123", "fw": "5.16.0.1", "rfw": "5.16.0.1", "usb": usb}[i]

        def query_sensors(self):
            return [Sensor()]

    class DevList:
        def size(self):
            return devices

        def __getitem__(self, i):
            return Dev()

        def __iter__(self):
            return iter([Dev()] * devices)

    class Config:
        def __init__(self):
            self.s, self.fmt = {}, {}

        def enable_device(self, serial):
            pass

        def enable_stream(self, st, w, h, fmt, f):
            self.s[st] = (w, h, f)
            self.fmt[st] = fmt

    class Plane:
        def __init__(self, a):
            self.a = a

        def get_data(self):
            return self.a

        def __bool__(self):
            return True

    class FrameSet:
        def __init__(self, n, fmt="bgr8", has_d=True):
            c = np.zeros((48, 64, 3), np.uint8)
            c[0, 0] = (n % 256, n // 256, 77)                      # the frame number rides in the first pixel (as B, G, R)
            if fmt == "rgb8":
                c = c[:, :, ::-1].copy()                           # the camera hands over R, G, B
            elif fmt == "yuyv":
                c = np.full((48, 64, 2), 128, np.uint8)
            self.c, self.d = Plane(c), Plane(np.full((48, 64), 400, np.uint16))
            self.has_d = has_d

        def get_color_frame(self):
            return self.c

        def get_depth_frame(self):
            return self.d if self.has_d else None

    class Pipeline:
        def __init__(self, ctx=None):
            pass

        def start(self, cfg):
            c, d = cfg.s["color"], cfg.s.get("depth")
            state["starts"].append((c, d))
            self.mode, self.fmt, self.has_d = (c, d), cfg.fmt["color"], d is not None
            if bad and bad(c, d):
                raise RuntimeError("Couldn't resolve requests")
            sensor = types.SimpleNamespace(get_depth_scale=lambda: 0.001)
            return types.SimpleNamespace(get_device=lambda: types.SimpleNamespace(first_depth_sensor=lambda: sensor))

        def wait_for_frames(self, timeout=5000):
            if require_keepalive:                                          # "the link is dead without the keepalive"
                t_end = time.time() + 1.5                                  # (a real wait_for_frames blocks until its timeout)
                while state.get("fw_polls", 0) < 3 and time.time() < t_end:
                    time.sleep(0.02)
            if require_keepalive and state.get("fw_polls", 0) < 3:
                raise RuntimeError("Frame didn't arrive within 4000")
            if silent and silent(*self.mode):
                raise RuntimeError("Frame didn't arrive within 4000")
            state["n"] += 1
            if die_after is not None and state["n"] > die_after:
                raise RuntimeError("Frame didn't arrive within 5000")
            time.sleep(1.0 / fps)
            return FrameSet(state["n"], self.fmt, self.has_d)

        def stop(self):
            if hang_on_stop:
                time.sleep(60)

    class Align:
        def __init__(self, st):
            pass

        def process(self, fs):
            return fs

    mod = types.ModuleType("pyrealsense2")
    mod.context = lambda: types.SimpleNamespace(query_devices=lambda: DevList())
    mod.config = Config
    mod.pipeline = Pipeline
    mod.align = Align
    mod.stream, mod.format, mod.camera_info = STREAM, FORMAT, CI
    mod.state = state
    return mod


def usb2_bad(c, d):
    """On USB 2 the D415 cannot carry more than 15 fps, nor 1280x720 colour, nor 1280x720 depth."""
    return c[2] > 15 or c[0] >= 1280 or (d is not None and (d[2] > 15 or d[0] >= 1280))


class RankTests(unittest.TestCase):
    def test_usb3_prefers_640x480_at_30(self):
        c, d = rank_profiles(COLOR, DEPTH, usb2=False)[0]
        self.assertEqual((c, d), ((640, 480, 30), (640, 480, 30)))

    def test_usb2_prefers_640x480_at_15(self):
        c, d = rank_profiles(COLOR, DEPTH, usb2=True)[0]
        self.assertEqual((c, d), ((640, 480, 15), (640, 480, 15)))

    def test_same_fps_before_mismatched(self):
        order = rank_profiles([(640, 480, 15)], [(640, 480, 6), (424, 240, 15)], usb2=True)
        self.assertEqual(order[0], ((640, 480, 15), (424, 240, 15)))      # same fps wins over the closer size

    def test_wanted_size_is_respected(self):
        c, d = rank_profiles(COLOR, DEPTH, 1280, 720, usb2=False)[0]
        self.assertEqual(c[:2], (1280, 720))


class ColourOnlyRankTests(unittest.TestCase):
    def test_usb2_colour_only_starts_with_424x240_at_15(self):
        self.assertEqual(rank_color_profiles(COLOR, usb2=True)[0], (424, 240, 15))

    def test_usb3_colour_only_wants_640x480_at_30(self):
        self.assertEqual(rank_color_profiles(COLOR, usb2=False)[0], (640, 480, 30))

    def test_wanted_size_moves_the_choice(self):
        self.assertEqual(rank_color_profiles(COLOR, 640, 480, usb2=True)[0], (640, 480, 15))

    def test_auto_on_usb2_is_colour_only_first_then_colour_depth(self):
        a = build_attempts(COLOR, DEPTH, "auto", usb2=True)
        self.assertEqual(a[0], ((424, 240, 15), None))
        self.assertTrue(a[0][1] is None and any(d is not None for _, d in a))
        self.assertIsNotNone(a[3][1])                      # after the 3 colour-only tries come colour + depth

    def test_auto_on_usb3_is_the_old_colour_depth_order(self):
        self.assertEqual(build_attempts(COLOR, DEPTH, "auto", usb2=False), rank_profiles(COLOR, DEPTH, 640, 480, False))

    def test_forced_modes(self):
        self.assertTrue(all(d is None for _, d in build_attempts(COLOR, DEPTH, "color", usb2=False)))
        self.assertTrue(all(d is not None for _, d in build_attempts(COLOR, DEPTH, "color-depth", usb2=True)))


class RealSenseSimTests(unittest.TestCase):
    def test_usb2_auto_starts_424x240_15_colour_only_rgb8(self):
        s = self.open(usb="2.1", bad=usb2_bad, color_formats=("bgr8", "rgb8", "yuyv"))
        self.assertEqual(s.chosen, ((424, 240, 15), None))
        self.assertEqual(s.color_fmt, "rgb8")                         # colour-only prefers what RealSense Viewer streams
        self.assertFalse(s.has_depth)
        f = s.read()
        self.assertIsNone(f.depth_m)
        self.assertEqual(f.image.shape, (48, 64, 3))
        self.assertIn("NO depth", "\n".join(s.info_lines))
        self.assertIn("(colour only)", s.label)
        self.assertEqual(s.mod.state["starts"][0], ((424, 240, 15), None))     # the very first try

    def test_usb2_keepalive_is_on_by_default_and_says_so(self):
        s = self.open(usb="2.1", bad=usb2_bad)
        self.assertIsNotNone(s.keepalive)
        self.assertIn("keepalive: ON", "\n".join(s.info_lines))
        time.sleep(0.4)
        self.assertGreater(s.mod.state["fw_polls"], 3)

    def test_usb3_keepalive_is_off_by_default(self):
        s = self.open(usb="3.2")
        self.assertIsNone(s.keepalive)
        self.assertIn("keepalive: OFF", "\n".join(s.info_lines))
        self.assertNotIn("fw_polls", s.mod.state)

    def test_keepalive_can_be_forced_on_usb3_and_off_on_usb2(self):
        self.assertIsNotNone(self.open(usb="3.2", rs_kw={"fw_keepalive": True}).keepalive)
        s = self.open(usb="2.1", bad=usb2_bad, rs_kw={"fw_keepalive": False})
        self.assertIsNone(s.keepalive)
        self.assertIn("switched off", "\n".join(s.info_lines))

    def test_camera_that_needs_the_keepalive_fails_without_it_and_streams_with_it(self):
        with self.assertRaises(SourceError):
            mod = fake_rs(usb="2.1", bad=usb2_bad, require_keepalive=True)
            with mock.patch.dict(sys.modules, {"pyrealsense2": mod}), mock.patch.object(R, "FwLogKeepalive", ThreadKeepalive):
                RealSenseSource(fw_keepalive=False).open()
        s = self.open(usb="2.1", bad=usb2_bad, require_keepalive=True)
        self.assertEqual(s.read().image.shape, (48, 64, 3))

    def test_falls_back_to_device_time_when_there_is_no_firmware_logger(self):
        s = self.open(usb="2.1", bad=usb2_bad, fw_logger=False)
        self.assertIn("device-time", s.keepalive.method)
        time.sleep(0.4)
        self.assertGreater(s.mod.state["time_polls"], 3)

    def test_keepalive_is_stopped_on_close_and_summarised(self):
        s = self.open(usb="2.1", bad=usb2_bad)
        time.sleep(0.3)
        s.close()
        self.assertIsNone(s.keepalive)
        polls = s.mod.state["fw_polls"]
        time.sleep(0.3)
        self.assertEqual(s.mod.state["fw_polls"], polls)               # no polling after close
        self.assertIn("keepalive stopped: polls", "\n".join(s.info_lines))

    def test_keepalive_survives_a_failing_call(self):
        dev = mock.Mock()
        calls = {"n": 0}

        def log(msg):                                                    # pick_poller's test call, then polls: the 3rd fails
            calls["n"] += 1
            if calls["n"] == 3:
                raise RuntimeError("usb hiccup")
            return False
        dev.as_firmware_logger.return_value.get_firmware_log.side_effect = log
        text, step = K.pick_poller(dev, "log")
        self.assertIn("firmware log", text)
        seen, t_end = [], time.time() + 0.3
        polls, msgs, errors, last = K.poll_loop(step, seen.append, lambda: time.time() > t_end, every=0.05, pause=0.01)
        self.assertEqual(errors, 1)
        self.assertEqual(last, "usb hiccup")
        self.assertGreater(polls, 5)
        self.assertTrue(seen and seen[-1].startswith("stats "))

    def test_no_keepalive_method_at_all_is_reported_not_fatal(self):
        dev = mock.Mock()
        dev.as_firmware_logger.side_effect = RuntimeError("no")
        dev.get_device_time_ms.side_effect = RuntimeError("no")
        with self.assertRaises(RuntimeError) as cm:                         # the helper prints "fail <this>" and exits
            K.pick_poller(dev)
        self.assertIn("firmware logger", str(cm.exception))
        self.assertIn("device time", str(cm.exception))

    # ------------------------------------------------------------------ FwLogKeepalive: the helper PROCESS protocol
    def helper(self, mode):
        ka = FwLogKeepalive("SIM123")
        ka.HELPER = ("-c", FAKE_HELPER)
        ka.START_TIMEOUT = 10
        self.addCleanup(ka.stop)
        os.environ["FAKE_KA"] = mode
        self.addCleanup(os.environ.pop, "FAKE_KA", None)
        return ka

    def test_the_helper_process_starts_reports_and_stops(self):
        ka = self.helper("ok")
        text = ka.start()
        self.assertIn("fake drain", text)
        self.assertIn("separate process", text)
        self.assertTrue(ka.alive())
        time.sleep(0.4)
        self.assertGreater(ka.polls, 10)                                 # its "stats" lines are read
        ka.stop()
        self.assertFalse(ka.alive())
        self.assertIn("polls", ka.summary())

    def test_a_helper_that_fails_gives_a_plain_error(self):
        with self.assertRaises(SourceError) as cm:
            self.helper("fail").start()
        self.assertIn("camera not found", str(cm.exception))

    def test_the_real_helper_module_is_found_from_the_repo_folder(self):
        self.assertEqual(FwLogKeepalive.HELPER, ("-m", "or_dashboard.camera.rs_keepalive"))
        self.assertTrue(os.path.isfile(os.path.join(R.REPO, "or_dashboard", "camera", "rs_keepalive.py")))
        self.assertIsNotNone(importlib.util.find_spec("or_dashboard.camera.rs_keepalive"))

    def open(self, rs_kw=None, **kw):
        mod = fake_rs(**kw)
        with mock.patch.dict(sys.modules, {"pyrealsense2": mod}), mock.patch.object(R, "FwLogKeepalive", ThreadKeepalive):
            s = RealSenseSource(**(rs_kw or {}))
            s.open()
        self.addCleanup(s.close)
        s.mod = mod
        return s

    def test_usb2_picks_15fps_profiles_and_says_so(self):
        s = self.open(usb="2.1", bad=usb2_bad, rs_kw={"mode": "color-depth"})
        self.assertEqual(s.chosen, ((640, 480, 15), (640, 480, 15)))
        text = "\n".join(s.info_lines)
        self.assertIn("USB 2.1", text)
        self.assertIn("color 640x480@15 bgr8 + depth 640x480@15 z16", text)
        self.assertIn("USB2.1", s.label)

    def test_usb3_picks_30fps(self):
        s = self.open(usb="3.2")
        self.assertEqual(s.chosen, ((640, 480, 30), (640, 480, 30)))

    def test_falls_back_when_a_profile_starts_but_delivers_nothing(self):
        s = self.open(usb="3.2", silent=lambda c, d: c[2] == 30)       # 30 fps "starts" but no frames come
        self.assertEqual(s.chosen[0][2], 15)
        self.assertTrue(any("failed:" in line for line in s.info_lines))

    def test_every_profile_failing_gives_one_plain_error(self):
        with mock.patch.dict(sys.modules, {"pyrealsense2": fake_rs(bad=lambda c, d: True)}):
            with self.assertRaises(SourceError) as cm:
                RealSenseSource().open()
        self.assertIn("would not start", str(cm.exception))
        self.assertIn("Busy", str(cm.exception))

    def test_only_bgr8_and_z16_are_listed(self):
        s = self.open()
        for c, d in s.mod.state["starts"]:
            self.assertIn(c, COLOR)
            self.assertIn(d, DEPTH)

    def test_slow_consumer_always_gets_the_newest_frame(self):
        s = self.open(fps=30.0)
        seen, ages = [], []
        for _ in range(8):
            time.sleep(0.12)                                       # the "model": ~4 camera frames pass per read
            f = s.read()
            seen.append(int(f.image[0, 0, 0]) + 256 * int(f.image[0, 0, 1]))
            ages.append(time.time() - f.t)
        self.assertEqual(seen, sorted(set(seen)))                  # never the same frame twice, never going back
        self.assertGreater(seen[-1] - seen[0], 15)                 # it kept up with the camera clock (no backlog)
        self.assertLess(max(ages), 0.12)                           # the frame it got was taken at most ~3 frames ago
        self.assertGreater(s.dropped, 10)                          # and the skipped camera frames were counted
        self.assertTrue(20 <= s.read().extra["camera_fps"] <= 40)

    def test_depth_is_in_metres(self):
        f = self.open().read()
        self.assertEqual(f.image.shape, (48, 64, 3))
        self.assertAlmostEqual(float(f.depth_m[5, 5]), 0.4, places=4)      # 400 units x 0.001 m

    def test_camera_dying_raises_a_plain_error(self):
        s = self.open(fps=100.0, die_after=8)                      # 3 probe frames + a few, then it dies
        with self.assertRaises(SourceError) as cm:
            for _ in range(50):
                s.read()
                time.sleep(0.02)
        self.assertIn("stopped sending", str(cm.exception))

    def test_camera_with_only_rgb8_and_yuyv_still_works_and_gives_bgr(self):
        s = self.open(usb="2.1", bad=usb2_bad, color_formats=("rgb8", "yuyv"), rs_kw={"mode": "color-depth"})
        self.assertEqual(s.color_fmt, "rgb8")
        self.assertEqual(s.chosen, ((640, 480, 15), (640, 480, 15)))
        self.assertIn("rgb8", "\n".join(s.info_lines))
        f = s.read()
        self.assertEqual(tuple(int(v) for v in f.image[0, 0]), (int(f.image[0, 0, 0]), int(f.image[0, 0, 1]), 77))   # B, G, R restored
        self.assertEqual(f.image.shape, (48, 64, 3))

    def test_yuyv_only_is_converted(self):
        s = self.open(usb="2.1", bad=usb2_bad, color_formats=("yuyv",), rs_kw={"mode": "color-depth"})
        self.assertEqual(s.color_fmt, "yuyv")
        self.assertEqual(s.read().image.shape, (48, 64, 3))

    def test_no_usable_colour_format_names_what_it_has(self):
        mod = fake_rs(color_formats=())
        with mock.patch.dict(sys.modules, {"pyrealsense2": mod}):
            with self.assertRaises(SourceError) as cm:
                RealSenseSource().open()
        self.assertIn("no usable colour", str(cm.exception))

    def test_a_stuck_driver_call_cannot_hang_forever(self):
        t0 = time.time()
        with self.assertRaises(SourceError) as cm:
            with_timeout(lambda: time.sleep(30), 0.3, "testing")
        self.assertLess(time.time() - t0, 3)
        self.assertIn("did not answer", str(cm.exception))

    def test_close_returns_even_if_stop_hangs(self):
        s = self.open(hang_on_stop=True)
        s.START_TIMEOUT = 1
        t0 = time.time()
        s.close()
        self.assertLess(time.time() - t0, 10)


    def test_no_camera_message(self):
        with mock.patch.dict(sys.modules, {"pyrealsense2": fake_rs(devices=0)}):
            with self.assertRaises(SourceError) as cm:
                RealSenseSource().open()
        self.assertIn("No RealSense camera", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
