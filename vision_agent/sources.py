"""Frame sources: where the pictures come from. The agent only knows this tiny interface:

    source.open()            get ready (raise SourceError with a plain message if it cannot)
    source.read() -> Frame   the next picture; None = "nothing this time, ask again"; raises SourceEnded when a
                             finite source (a video that does not loop) is finished
    source.close()
    source.label             a short text for the log / page, e.g. "images: 16 files"

A Frame carries the colour picture (BGR, what OpenCV uses) and, if the source has a depth camera, `depth_m`:
a float32 array the same size as the picture, in METRES, 0 = no reading. The agent turns that into a
distance per detection.

TO ADD A NEW SOURCE: write a class like the ones below and add one line to SOURCES at the bottom.
The Intel RealSense D415 is already there (RealSenseSource) - see the note on that class.
"""
import argparse
import glob
import os
import sys
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np


class SourceError(Exception):
    """The source cannot start or broke. The message is shown to the user as it is."""


class SourceEnded(Exception):
    """A finite source has no more frames."""


@dataclass
class Frame:
    image: np.ndarray                  # BGR uint8, H x W x 3
    depth_m: "np.ndarray | None" = None    # float32 H x W, metres, 0 = no reading; same size as image
    name: str = ""                     # image file name or frame number, for the log
    t: float = 0.0                     # time.time() when it was taken
    extra: dict = field(default_factory=dict)    # source-specific numbers for the log (camera_fps, dropped, ...)


class FrameSource:
    label = "source"
    has_depth = False
    info_lines = ()                    # extra start-up facts for the log (RealSense: camera, USB type, chosen profiles)

    def __init__(self, fps=None):
        self.fps = fps                 # maximum pictures per second (None = as fast as the model can go)
        self._next = 0.0

    def _pace(self):
        """Sleep so that we do not go faster than self.fps."""
        if self.fps:
            now = time.monotonic()
            if now < self._next:
                time.sleep(self._next - now)
            self._next = max(now, self._next) + 1.0 / self.fps

    def open(self):
        pass

    def read(self):
        raise NotImplementedError

    def close(self):
        pass


# --------------------------------------------------------------------------------------------------------------
class ImagesSource(FrameSource):
    """A folder of pictures, shown one after the other, looped (loop=False: stop after the last one)."""
    EXT = (".jpg", ".jpeg", ".png", ".bmp")

    def __init__(self, folder, fps=2.0, loop=True):
        super().__init__(fps)
        self.folder, self.loop = folder, loop
        self.files, self.i = [], 0

    def open(self):
        if not os.path.isdir(self.folder):
            raise SourceError("Image folder not found: %s" % self.folder)
        self.files = sorted(p for p in glob.glob(os.path.join(self.folder, "*")) if p.lower().endswith(self.EXT))
        if not self.files:
            raise SourceError("No pictures (%s) in %s" % ("/".join(self.EXT), self.folder))
        self.label = "images: %d files in %s" % (len(self.files), os.path.basename(os.path.abspath(self.folder)))

    def read(self):
        if self.i >= len(self.files):
            if not self.loop:
                raise SourceEnded()
            self.i = 0
        path = self.files[self.i]
        self.i += 1
        self._pace()
        img = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)    # also works for odd characters in paths
        if img is None:
            return None                                       # not a readable picture: skip it
        return Frame(img, None, os.path.basename(path), time.time())


# --------------------------------------------------------------------------------------------------------------
class WebcamSource(FrameSource):
    """The laptop webcam (or any USB camera): index 0 is the first one."""

    def __init__(self, index=0, fps=None, width=None, height=None):
        super().__init__(fps)
        self.index, self.width, self.height = index, width, height
        self.cap, self.n, self.bad = None, 0, 0

    def open(self):
        # DirectShow is the reliable backend on Windows; elsewhere OpenCV picks its own.
        self.cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(self.index)
        if not self.cap.isOpened():
            self.cap.release()
            raise SourceError("Cannot open webcam %d. Is another program using it, or is camera access blocked in "
                              "Windows (Settings > Privacy > Camera)? Try --camera 1 for another camera." % self.index)
        if self.width:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.label = "webcam %d" % self.index

    def read(self):
        self._pace()
        ok, img = self.cap.read()
        if not ok or img is None:
            self.bad += 1
            if self.bad >= 30:
                raise SourceError("The webcam stopped sending pictures.")
            time.sleep(0.05)
            return None
        self.bad = 0
        self.n += 1
        return Frame(img, None, "cam%d_%06d" % (self.index, self.n), time.time())

    def close(self):
        if self.cap is not None:
            self.cap.release()


# --------------------------------------------------------------------------------------------------------------
class VideoSource(FrameSource):
    """A video file. Plays at its own speed (or --fps), starts again at the end unless loop=False."""

    def __init__(self, path, fps=None, loop=True):
        super().__init__(fps)
        self.path, self.loop = path, loop
        self.cap, self.n = None, 0

    def open(self):
        if not os.path.isfile(self.path):
            raise SourceError("Video file not found: %s" % self.path)
        self.cap = cv2.VideoCapture(self.path)
        if not self.cap.isOpened():
            raise SourceError("OpenCV cannot open the video: %s" % self.path)
        native = self.cap.get(cv2.CAP_PROP_FPS)
        if self.fps is None and native and 1 <= native <= 120:
            self.fps = native                       # play at the video's own speed
        self.label = "video: %s" % os.path.basename(self.path)

    def read(self):
        self._pace()
        ok, img = self.cap.read()
        if not ok or img is None:
            if not self.loop or self.n == 0:        # n == 0: it never gave a frame, looping would spin forever
                raise SourceEnded()
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, img = self.cap.read()
            if not ok or img is None:
                raise SourceEnded()
        self.n += 1
        return Frame(img, None, "frame_%06d" % self.n, time.time())

    def close(self):
        if self.cap is not None:
            self.cap.release()


# --------------------------------------------------------------------------------------------------------------
def rank_profiles(color, depth, want_w=640, want_h=480, usb2=False, limit=8, want_fps=None):
    """Which (colour mode, depth mode) pairs to try, best first. Pure function (no camera needed, unit-tested).

    color, depth : iterables of (width, height, fps) that the DEVICE says it supports.
    Rules: colour and depth at the SAME fps first; the fps closest to 30 (USB 3) or to 15 (USB 2 - the D415 cannot
    carry 30 fps colour+depth over USB 2); colour size closest to what was asked (default 640x480); depth size
    closest to the colour size (so alignment is cheap). Anything else comes after, as a last resort.
    """
    target_fps = want_fps or (15 if usb2 else 30)

    def size_gap(a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    pairs = [(c, d) for c in set(color) for d in set(depth)]
    pairs.sort(key=lambda p: (p[0][2] != p[1][2],                       # same fps first
                              abs(p[0][2] - target_fps) + (0.1 if p[0][2] > target_fps else 0),   # then near the target fps (lower wins a tie)
                              size_gap(p[0], (want_w, want_h, 0)),      # colour size near the wanted one
                              size_gap(p[1], p[0]),                     # depth size near the colour size
                              -p[1][0]))
    out, per_fps = [], {}                  # at most 2 tries per colour fps, so a failing fps cannot use up every try
    for c, d in pairs:
        if per_fps.get(c[2], 0) < 2:
            per_fps[c[2]] = per_fps.get(c[2], 0) + 1
            out.append((c, d))
    return out[:limit]


def rank_color_profiles(color, want_w=None, want_h=None, usb2=False, limit=3, want_fps=None):
    """Colour-ONLY modes to try, best first (no depth stream). Pure function, unit-tested.

    color : iterables of (width, height, fps) the device lists.  Wanted size default: 424x240 on USB 2 (the small mode
    that is known to stream on a weak USB-2 link), 640x480 on USB 3.  fps closest to 15 (USB 2) / 30 (USB 3) first,
    then the size closest to the wanted one.
    """
    target_fps = want_fps or (15 if usb2 else 30)
    want_w, want_h = want_w or (424 if usb2 else 640), want_h or (240 if usb2 else 480)
    modes = sorted(set(color), key=lambda m: (abs(m[2] - target_fps) + (0.1 if m[2] > target_fps else 0),
                                              abs(m[0] - want_w) + abs(m[1] - want_h)))
    return modes[:limit]


def build_attempts(color, depth, mode="auto", usb2=False, want_w=None, want_h=None, want_fps=None):
    """The ordered list of (colour mode, depth mode or None) to try.
    mode: "color" = colour only; "color-depth" = colour + depth; "auto" = USB 2: colour-only 424x240@15 first, then a few
    more colour-only sizes, then colour + depth; USB 3: colour + depth only (the original behaviour)."""
    co = [(c, None) for c in rank_color_profiles(color, want_w, want_h, usb2, want_fps=want_fps)]
    cd = rank_profiles(color, depth, want_w or 640, want_h or 480, usb2, want_fps=want_fps) if depth else []
    if mode == "color":
        return co
    if mode == "color-depth":
        return cd
    return co + cd if (usb2 or not cd) else cd


COLOR_FORMATS = ("bgr8", "rgb8", "bgra8", "rgba8", "yuyv")      # best first; all can be turned into BGR for the model


def fmt_name(p):
    """'format.rgb8' / 'rgb8' -> 'rgb8' (pyrealsense2 prints enums with a prefix)."""
    return str(p.format()).split(".")[-1]


def list_profiles(rs, dev):
    """What the camera itself says it can stream.
    Returns (colour, depth):  colour = {(w, h, fps): {format names it offers at that mode}},  depth = {(w, h, fps)} (z16)."""
    color, depth = {}, set()
    for sensor in dev.query_sensors():
        for p in sensor.get_stream_profiles():
            try:
                vp = p.as_video_stream_profile()
            except (RuntimeError, AttributeError):
                continue
            mode = (vp.width(), vp.height(), vp.fps())
            if p.stream_type() == rs.stream.color and fmt_name(p) in COLOR_FORMATS:
                color.setdefault(mode, set()).add(fmt_name(p))
            elif p.stream_type() == rs.stream.depth and fmt_name(p) == "z16":
                depth.add(mode)
    return color, depth


def best_format(formats, prefer=()):
    """The colour format to ask for: the first of `prefer` the mode offers, else the first of COLOR_FORMATS."""
    return next(f for f in tuple(prefer) + COLOR_FORMATS if f in formats)


def all_color_formats(rs, dev):
    """For the check tool: every colour format the camera offers, whether we can use it or not: {name: {modes}}."""
    out = {}
    for sensor in dev.query_sensors():
        for p in sensor.get_stream_profiles():
            try:
                vp = p.as_video_stream_profile()
            except (RuntimeError, AttributeError):
                continue
            if p.stream_type() == rs.stream.color:
                out.setdefault(fmt_name(p), set()).add((vp.width(), vp.height(), vp.fps()))
    return out


def to_bgr(arr, fmt):
    """A colour frame in any of COLOR_FORMATS -> BGR uint8 H x W x 3 (the order OpenCV and the model use)."""
    if fmt == "bgr8":
        return arr.copy()
    if fmt == "rgb8":
        return np.ascontiguousarray(arr[:, :, ::-1])
    if fmt == "bgra8":
        return np.ascontiguousarray(arr[:, :, :3])
    if fmt == "rgba8":
        return np.ascontiguousarray(arr[:, :, 2::-1])
    if fmt == "yuyv":
        return cv2.cvtColor(arr, cv2.COLOR_YUV2BGR_YUY2)
    raise SourceError("Unsupported colour format %s" % fmt)


def mode_text(m):
    return "%dx%d@%d" % m


def with_timeout(fn, seconds, what):
    """Run fn() in a helper thread; if it does not return in `seconds`, raise SourceError instead of hanging for ever
    (a RealSense call on a stuck USB stream can block indefinitely). The stuck thread is left behind (daemon)."""
    box = {}

    def run():
        try:
            box["v"] = fn()
        except BaseException as e:             # re-raised in the caller
            box["e"] = e

    t = threading.Thread(target=run, name="rs-" + what.replace(" ", "-"), daemon=True)
    t.start()
    t.join(seconds)
    if t.is_alive():
        raise SourceError("The RealSense camera did not answer within %d s while: %s. Another program may hold it, or "
                          "the USB link is stuck: close RealSense Viewer / other vision_agent windows, unplug the "
                          "camera, plug it in again and retry." % (seconds, what))
    if "e" in box:
        raise box["e"]
    return box.get("v")


class FwLogKeepalive:
    """Keeps the camera's control channel busy from a SEPARATE PROCESS (vision_agent/rs_keepalive.py) - the copy of what
    RealSense Viewer does with "Enable Firmware Logs". On this lab's weak USB-2 link the D415 delivers NO frames without
    it (found 2026-12-10). It must be a process, not a thread: the calls block ~30 ms each and hold Python's GIL, which
    made the model ~7x slower when tried as a thread. See rs_keepalive.py for the measurements.
    """
    START_TIMEOUT = 25                     # seconds for the helper to import pyrealsense2 and find the camera

    def __init__(self, serial=None, method="log"):
        self.serial, self.method_arg = serial, method
        self.method = None
        self.polls = self.msgs = self.errors = 0
        self.last_error = ""
        self._proc, self._ready, self._reason = None, threading.Event(), ""

    def start(self):
        """Returns a short text saying what is polling. Raises SourceError if the helper cannot start."""
        import subprocess
        cmd = [sys.executable, "-m", "vision_agent.rs_keepalive", "--method", self.method_arg]
        if self.serial and self.serial != "?":
            cmd += ["--serial", self.serial]
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # the repo folder, so "-m vision_agent" is found
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self._proc = subprocess.Popen(cmd, cwd=here, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      text=True, creationflags=flags)
        threading.Thread(target=self._read, name="rs-keepalive-reader", daemon=True).start()
        if not self._ready.wait(self.START_TIMEOUT) or self.method is None:
            self.stop()
            raise SourceError(self._reason or "the keepalive helper did not start within %d s" % self.START_TIMEOUT)
        return "%s, in a separate process (pid %d)" % (self.method, self._proc.pid)

    def _read(self):
        for line in self._proc.stdout:
            parts = line.rstrip("\n").split(" ", 4)
            if parts[0] == "ready":
                self.method = line.rstrip("\n").split(" ", 1)[1]
                self._ready.set()
            elif parts[0] == "fail":
                self._reason = "keepalive helper: " + line.rstrip("\n").split(" ", 1)[-1]
                self._ready.set()
            elif parts[0] == "stats" and len(parts) >= 4:
                try:
                    self.polls, self.msgs, self.errors = int(parts[1]), int(parts[2]), int(parts[3])
                except ValueError:
                    continue
                self.last_error = parts[4] if len(parts) > 4 else ""
        self._ready.set()                                  # the helper ended

    def alive(self):
        return self._proc is not None and self._proc.poll() is None

    def stop(self):
        p = self._proc
        if p is None:
            return
        try:
            p.stdin.close()                                # the helper exits when its stdin closes
            p.wait(3)
        except Exception:                                  # noqa: BLE001
            p.kill()
        self._proc = None

    def summary(self):
        return "polls %d, log messages read %d, errors %d%s" % (
            self.polls, self.msgs, self.errors, (" (last: %s)" % self.last_error) if self.errors else "")


class RealSenseSource(FrameSource):
    """Intel RealSense D415: colour + depth aligned to colour -> a distance for every detection.
    (Colour-only mode, no depth, also exists: it is what is tried FIRST on USB 2 - see `mode` below.)

    PROFILES: it asks the camera which colour / depth modes it supports (ALL colour formats: bgr8, rgb8, bgra8, rgba8,
    yuyv), reads the USB type (3.x or 2.x), ranks the pairs (rank_profiles) and starts the first pair that really
    delivers frames - so USB 2 ends up on something like 640x480@15 by itself. The colour format is converted to BGR
    for the model. What was chosen is printed while opening and kept in `info_lines`.

    NEVER HANGS: every call into the camera driver has a time limit (with_timeout).

    LIVE, NO BACKLOG: a background thread pulls every frameset the camera produces and keeps ONLY the newest one.
    read() hands out that newest frame and never the same one twice. If the model is slower than the camera, the
    extra camera frames are dropped, so the picture on screen is always the present moment and the delay does not
    grow. `Frame.extra` carries camera_fps and the number of dropped frames.

    Depth is converted to metres with the sensor's depth scale; 0 = "no reading" (too close, too far, shiny or
    black surface). The D415 works best about 0.3 - 3 m away.
    Check the camera first with:  .venv\\Scripts\\python -m vision_agent.realsense_check
    """
    has_depth = True                       # set per instance after open(): False in colour-only mode
    PROBE_FRAMES = 3                       # a profile only counts as working if this many framesets really arrive
    START_TIMEOUT = 15                     # seconds each camera call may take before we give up on it
    STALL_LIMIT = 30.0                     # a weak USB link can go quiet for several seconds and then come back: only
                                           # after this many seconds without ANY frame is the camera declared dead

    def __init__(self, width=None, height=None, serial=None, say=print, mode="auto", fw_keepalive=None,
                 fps=None):
        """width/height: wanted picture size (None = 424x240 colour-only / 640x480 colour+depth on USB 2, 640x480 on USB 3).
        mode: "auto" | "color" | "color-depth" (see build_attempts).
        fw_keepalive: True / False / None (= on when the camera is on USB 2). fps: wanted camera frame rate."""
        super().__init__(None)             # the camera paces itself
        self.w, self.h, self.serial, self.say = width, height, serial, say
        self.mode, self.fw_keepalive, self.want_fps = mode, fw_keepalive, fps
        self.keepalive = None
        self.pipeline = self.align = self.depth_scale = None
        self.usb = "?"
        self.chosen = None                 # ((w,h,fps) colour, (w,h,fps) depth)
        self.color_fmt = "bgr8"
        self.info_lines = []
        self._cv = threading.Condition()
        self._latest, self._seq, self._served = None, 0, 0
        self._err, self._stop, self._thread = None, False, None
        self._cam_fps, self.dropped = 0.0, 0
        self.n = 0

    def _note(self, text):
        self.info_lines.append(text)
        if self.say:
            self.say("realsense: " + text)

    def open(self):
        try:
            import pyrealsense2 as rs
        except ImportError:
            raise SourceError("pyrealsense2 is not installed. Run: .venv\\Scripts\\python -m pip install pyrealsense2")
        self._rs = rs
        T = self.START_TIMEOUT
        ctx = rs.context()
        devs = with_timeout(lambda: ctx.query_devices(), T, "looking for the camera")
        if not devs.size():
            raise SourceError("No RealSense camera found. Plug it in (USB 2 is OK, USB 3 is better) and run "
                              ".venv\\Scripts\\python -m vision_agent.realsense_check")
        dev = devs[0]
        if self.serial:
            dev = next((d for d in devs if d.get_info(rs.camera_info.serial_number) == self.serial), None)
            if dev is None:
                raise SourceError("No RealSense camera with serial %s." % self.serial)

        def info(i):
            return dev.get_info(i) if dev.supports(i) else "?"
        name, serial, fw = info(rs.camera_info.name), info(rs.camera_info.serial_number), info(rs.camera_info.firmware_version)
        self.usb = info(rs.camera_info.usb_type_descriptor)
        usb2 = self.usb.startswith("2")
        color, depth = list_profiles(rs, dev)
        if not color or (not depth and self.mode == "color-depth"):
            seen = sorted(all_color_formats(rs, dev))
            raise SourceError("The camera lists no usable %s profile (colour formats it offers: %s; usable: %s; depth z16 modes: %d)."
                              % ("colour" if not color else "depth", ", ".join(seen) or "none", ", ".join(COLOR_FORMATS), len(depth)))
        cands = build_attempts(color, depth, self.mode, usb2, self.w, self.h, self.want_fps)
        self._note("camera: %s  serial %s  firmware %s  USB %s%s" % (
            name, serial, fw, self.usb, "  (USB 2: using lower profiles)" if usb2 else ""))
        self._note("mode: %s  (%s)" % (self.mode, " -> ".join("%s%s" % (mode_text(c), "" if d is None else "+depth") for c, d in cands[:4])
                                       + (" ..." if len(cands) > 4 else "")))
        want_ka = usb2 if self.fw_keepalive is None else self.fw_keepalive
        if want_ka:
            ka = FwLogKeepalive(serial)
            try:
                self._note("firmware-log keepalive: ON - %s%s" % (ka.start(), "" if self.fw_keepalive else "  (automatic on USB 2)"))
                self.keepalive = ka
            except SourceError as e:
                self._note("firmware-log keepalive: requested but NOT active - %s" % e)
        else:
            self._note("firmware-log keepalive: OFF (%s)" % ("switched off by the user" if self.fw_keepalive is False else "USB 3: not needed"))
        failures = []
        for c, d in cands:
            fmt = best_format(color[c], prefer=("rgb8",) if d is None else ())    # colour-only: rgb8 = what RealSense Viewer streams
            self._note("trying color %s %s%s ..." % (mode_text(c), fmt, " + depth %s z16" % mode_text(d) if d else " only (no depth)"))
            pipeline = rs.pipeline(ctx)
            cfg = rs.config()
            cfg.enable_device(serial)
            cfg.enable_stream(rs.stream.color, c[0], c[1], getattr(rs.format, fmt), c[2])
            if d:
                cfg.enable_stream(rs.stream.depth, d[0], d[1], rs.format.z16, d[2])
            try:
                profile = with_timeout(lambda: pipeline.start(cfg), T, "starting the streams")
                for _ in range(self.PROBE_FRAMES):               # does it really deliver, not just start?
                    with_timeout(lambda: pipeline.wait_for_frames(4000), T, "waiting for the first frames")
            except (RuntimeError, SourceError) as e:
                failures.append("color %s %s%s: %s" % (mode_text(c), fmt, " + depth " + mode_text(d) if d else "", str(e).splitlines()[0][:90]))
                self._note("  failed: " + failures[-1].split(": ", 1)[-1])
                try:
                    with_timeout(pipeline.stop, 5, "stopping a failed try")
                except (RuntimeError, SourceError):
                    pass
                if isinstance(e, SourceError) and "did not answer" in str(e):
                    self._stop_keepalive()
                    raise                                   # the driver is stuck: more tries would just hang too
                continue
            self.pipeline, self.chosen, self.color_fmt = pipeline, (c, d), fmt
            break
        else:
            self._stop_keepalive()
            raise SourceError("RealSense would not start with any of the %d profiles tried (%s). Busy? Close RealSense "
                              "Viewer / any other program using the camera. Then run vision_agent.realsense_check."
                              % (len(cands), "; ".join(failures[:3])))
        self.has_depth = self.chosen[1] is not None
        self._note("profiles chosen: color %s %s (converted to BGR)%s   [camera lists %d colour / %d depth modes]"
                   % (mode_text(self.chosen[0]), self.color_fmt,
                      " + depth %s z16" % mode_text(self.chosen[1]) if self.has_depth else ", NO depth (colour only)", len(color), len(depth)))
        if self.has_depth:
            self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()    # metres per depth unit
            self.align = rs.align(rs.stream.color)                                           # depth -> colour pixels
        self.label = "RealSense D415 USB%s color %s %s" % (
            self.usb, mode_text(self.chosen[0]), ("depth " + mode_text(self.chosen[1])) if self.has_depth else "(colour only)")
        self._thread = threading.Thread(target=self._grab, name="realsense-grab", daemon=True)
        self._thread.start()

    def _grab(self):
        """Background: take every frameset, keep only the newest."""
        t_prev, t_ok, stalled = None, time.time(), False
        while not self._stop:
            try:
                frames = self.pipeline.wait_for_frames(5000)
            except RuntimeError as e:
                if self._stop:
                    return
                if time.time() - t_ok > self.STALL_LIMIT:
                    with self._cv:
                        self._err = "The RealSense camera stopped sending frames for %d s (%s). Cable? USB hub?" % (self.STALL_LIMIT, e)
                        self._cv.notify_all()
                    return
                if not stalled:
                    stalled = True
                    self._note("no frame for 5 s - the USB link stalled; waiting (gives up after %d s)" % self.STALL_LIMIT)
                time.sleep(0.05)
                continue
            if stalled:
                stalled = False
                self._note("frames are flowing again after %.0f s" % (time.time() - t_ok))
            t_ok = t = time.time()
            if self.has_depth:
                frames = self.align.process(frames)
            color, depth = frames.get_color_frame(), frames.get_depth_frame() if self.has_depth else None
            if not color or (self.has_depth and not depth):
                continue
            frame = Frame(to_bgr(np.asanyarray(color.get_data()), self.color_fmt),
                          np.asanyarray(depth.get_data()).astype(np.float32) * self.depth_scale if self.has_depth else None, "", t)
            if t_prev is not None:
                inst = 1.0 / max(1e-6, t - t_prev)
                self._cam_fps = inst if not self._cam_fps else 0.9 * self._cam_fps + 0.1 * inst
            t_prev = t
            with self._cv:
                self._seq += 1
                frame.name = "rs_%06d" % self._seq
                self._latest = frame
                self._cv.notify_all()

    def read(self):
        with self._cv:
            deadline = time.time() + 1.0
            while self._seq == self._served and not self._err:
                left = deadline - time.time()
                if left <= 0:
                    return None                                # nothing yet: the agent asks again (the grab thread keeps waiting)
                self._cv.wait(left)
            if self._err and self._seq == self._served:
                raise SourceError(self._err)
            frame, seq = self._latest, self._seq
            self.dropped += seq - self._served - 1          # camera frames we skipped to stay live
            self._served = seq
        self.n += 1
        frame.extra = {"camera_fps": round(self._cam_fps, 1), "dropped": self.dropped}
        return frame

    def _stop_keepalive(self):
        if self.keepalive is not None:
            self.keepalive.stop()
            self._note("firmware-log keepalive stopped: " + self.keepalive.summary())
            self.keepalive = None

    def close(self):
        self._stop = True
        if self.pipeline is not None:
            try:
                with_timeout(self.pipeline.stop, 5, "stopping the camera")
            except (RuntimeError, SourceError):
                pass
        if self._thread is not None:
            self._thread.join(2.0)
        self._stop_keepalive()                             # last: the camera must not go quiet while it is still stopping


# --------------------------------------------------------------------------------------------------------------
SOURCES = ("images", "webcam", "video", "realsense")      # the names --source accepts


def add_realsense_args(ap):
    """The RealSense command-line options (shared by __main__ and realsense_check)."""
    ap.add_argument("--rs-mode", choices=("auto", "color", "color-depth"), default="auto",
                    help="realsense: auto = on USB 2 colour-only 424x240@15 first, then colour+depth; on USB 3 colour+depth. "
                         "color = colour only (no distances); color-depth = colour + depth only")
    ap.add_argument("--fw-log-keepalive", action=argparse.BooleanOptionalAction, default=None,
                    help="realsense: poll the camera's firmware log in the background (copies what RealSense Viewer's "
                         "'Enable Firmware Logs' does; without it the D415 sends no frames on this lab's USB 2 link). "
                         "Default: on for USB 2, off for USB 3. --no-fw-log-keepalive forces it off")
    ap.add_argument("--rs-fps", type=int, default=None,
                    help="realsense: wanted camera frame rate (default 15 on USB 2, 30 on USB 3). On this lab's USB 2 link 6 "
                         "delivers ~5 fps cleanly, 15 delivers only 1-2")


def make_source(kind, args):
    """args: the parsed command line (see __main__.py)."""
    if kind == "images":
        return ImagesSource(args.images, fps=args.fps if args.fps is not None else 2.0, loop=not args.no_loop)
    if kind == "webcam":
        return WebcamSource(args.camera, fps=args.fps, width=args.width, height=args.height)
    if kind == "video":
        if not args.video:
            raise SourceError("--source video needs a file:  --video path\\to\\clip.mp4")
        return VideoSource(args.video, fps=args.fps, loop=not args.no_loop)
    if kind == "realsense":
        return RealSenseSource(args.width, args.height, mode=getattr(args, "rs_mode", "auto"),
                               fw_keepalive=getattr(args, "fw_log_keepalive", None),
                               fps=getattr(args, "rs_fps", None))
    raise SourceError("Unknown source %r (choose from: %s)" % (kind, ", ".join(SOURCES)))
