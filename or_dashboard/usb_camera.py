"""The USB camera on this PC (Intel RealSense D415) for /collect and the live check page /usb. No robot is involved.

UsbCamera = vision_agent.sources.RealSenseSource (picks the profile that really streams, runs the firmware-log keepalive
that this lab's USB 2 link needs, never hangs) with a different frame loop:
    colour (BGR) + depth ALIGNED to the colour picture, in millimetres (uint16, 0 = no reading),
    depth filters: threshold (depth_min..depth_max), spatial, temporal. NO hole filling anywhere (a hole stays a hole).
    The colour intrinsics (they are also the aligned depth's) travel with every frame.

Also here (pure functions, no camera needed): colorize_depth, plane_fit (is the camera mounted straight? how high?),
camera_shift (did the camera move since the saved empty-tray picture?), UsbSource (the little adapter /collect needs where
it expects a robot source).
"""
import math
import threading
import time
from dataclasses import dataclass, field

import numpy as np

DEPTH_MIN_M = 0.15
DEPTH_MAX_M = 1.5
FILTERS = {"threshold_m": [DEPTH_MIN_M, DEPTH_MAX_M],
           "spatial": {"magnitude": 2, "smooth_alpha": 0.5, "smooth_delta": 20, "holes_fill": 0},
           "temporal": {"smooth_alpha": 0.4, "smooth_delta": 20, "persistency": "disabled (0)"},
           "hole_filling": "none"}


@dataclass
class UsbFrame:
    color: np.ndarray                       # BGR uint8 H x W x 3
    depth_mm: "np.ndarray | None"           # uint16 H x W, aligned to colour, 0 = no reading
    t: float                                # time.time() when the frame arrived
    seq: int                                # 1, 2, 3 ... of the frames this camera object has produced
    intr: dict = field(default_factory=dict)  # colour intrinsics (also the aligned depth's) + depth scale + camera facts


# ------------------------------------------------------------------------------------------------ pure helpers
def colorize_depth(depth_mm, lo=300, hi=700):
    """Depth as a colour picture for people (JET, near = blue ... far = red between lo and hi mm); no reading = black."""
    import cv2
    d = np.clip((depth_mm.astype(np.float32) - lo) / max(1.0, hi - lo), 0.0, 1.0)
    img = cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_JET)
    img[depth_mm == 0] = 0
    return img


def plane_fit(depth_mm, intr, step=6, margin=0.2):
    """Fit the table plane to the depth readings of the middle of the picture. -> {"height_mm", "tilt_deg", "tilt_x_deg",
    "tilt_y_deg", "valid_share", "points"} or None. height_mm = distance from the camera to the plane along its normal;
    tilt_deg = angle between the plane's normal and the camera's viewing direction (0 = the camera looks straight down at a
    flat table); tilt_x / tilt_y = the slope of the table along the picture's x / y axis (degrees)."""
    h, w = depth_mm.shape
    y0, y1, x0, x1 = int(h * margin), int(h * (1 - margin)), int(w * margin), int(w * (1 - margin))
    sub = depth_mm[y0:y1:step, x0:x1:step].astype(np.float64)
    vs, us = np.mgrid[y0:y1:step, x0:x1:step]
    ok = sub > 0
    share = float((depth_mm[y0:y1, x0:x1] > 0).mean())
    if ok.sum() < 50 or not intr.get("fx"):
        return None
    z = sub[ok]
    x = (us[ok] - intr["ppx"]) / intr["fx"] * z
    y = (vs[ok] - intr["ppy"]) / intr["fy"] * z
    P = np.stack([x, y, z], axis=1)
    keep = np.ones(len(P), bool)
    n = np.array([0.0, 0.0, 1.0])
    d = -float(np.median(z))
    for _ in range(4):                                       # fit, drop what is more than 8 mm off the plane (a tool), refit
        Q = P[keep]
        if len(Q) < 30:
            return None
        c = Q.mean(axis=0)
        _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
        n = vt[2]
        if n[2] < 0:
            n = -n
        d = -float(n @ c)
        keep = np.abs(P @ n + d) < 8.0
    height = abs(d)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, n[2]))))
    return {"height_mm": round(height, 1), "tilt_deg": round(tilt, 2),
            "tilt_x_deg": round(math.degrees(math.atan2(n[0], n[2])), 2),
            "tilt_y_deg": round(math.degrees(math.atan2(n[1], n[2])), 2),
            "valid_share": round(share, 2), "points": int(keep.sum())}


def camera_shift(ref_bgr, cur_bgr, ignore=None):
    """(dx, dy, response): how far the picture moved against a reference (phase correlation of the grey pictures).
    `ignore` = a rectangle [x0, y0, x1, y1] that is blanked in both pictures: the tray area, where tools or a dark sheet
    may be, so only the surroundings (table, pendant ...) are compared. response is 0..1: low = the two pictures do not
    look alike (cannot compare)."""
    import cv2
    a = cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    b = cv2.cvtColor(cur_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    if a.shape != b.shape:
        return 0.0, 0.0, 0.0
    if ignore:
        x0, y0, x1, y1 = [int(v) for v in ignore]
        a[y0:y1, x0:x1] = a.mean()
        b[y0:y1, x0:x1] = b.mean()
    win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(a, b, win)
    return float(dx), float(dy), float(resp)


# ------------------------------------------------------------------------------------------------ the camera
class UsbCamera:
    """Wraps RealSenseSource; see the module docstring. `say` prints the start-up facts."""

    def __init__(self, say=print, mode="color-depth", fps=30, fw_keepalive=None, depth_min=DEPTH_MIN_M,
                 depth_max=DEPTH_MAX_M, serial=None):
        from vision_agent.sources import RealSenseSource
        self.say = say
        self.depth_min, self.depth_max = depth_min, depth_max
        self.rs = RealSenseSource(None, None, serial=serial, say=say, mode=mode, fw_keepalive=fw_keepalive, fps=fps)
        self._cv = threading.Condition()
        self._latest = None
        self._seq = 0
        self._stop = False
        self._err = ""
        self._fps = 0.0
        self.facts = {}
        self.filters_note = ""
        self.last_error = ""

    # -- start / stop
    def open(self):
        rs_src = self.rs
        rs_src.open()                                      # picks a profile that really streams (raises SourceError)
        self._build_filters()
        import re
        m = re.search(r"camera: (.+?)\s+serial (\S+)\s+firmware (\S+)", " ".join(rs_src.info_lines))
        self.facts = {"camera": "Intel " + m.group(1) if m else "Intel RealSense D415", "serial": m.group(2) if m else "?",
                      "firmware": m.group(3) if m else "?", "usb": rs_src.usb, "color": rs_src.chosen[0],
                      "depth": rs_src.chosen[1], "has_depth": rs_src.has_depth, "info": list(rs_src.info_lines)}
        rs_src._stop = True                                # stop the base class' own grab thread: ours takes over
        if rs_src._thread is not None:
            rs_src._thread.join(3.0)
        rs_src._stop = False
        self._thread = threading.Thread(target=self._grab, name="usb-camera", daemon=True)
        self._thread.start()
        return self

    def close(self):
        self._stop = True
        t = getattr(self, "_thread", None)
        if t is not None:
            t.join(2.0)
        self.rs.close()

    def alive(self):
        return not self._stop and not self._err and getattr(self, "_thread", None) is not None and self._thread.is_alive()

    # -- filters
    def _build_filters(self):
        rs = self.rs._rs
        self._thr = rs.threshold_filter(self.depth_min, self.depth_max)
        self._d2d = rs.disparity_transform(True)
        self._dd2 = rs.disparity_transform(False)
        self._spatial = rs.spatial_filter()
        self._spatial.set_option(rs.option.filter_magnitude, FILTERS["spatial"]["magnitude"])
        self._spatial.set_option(rs.option.filter_smooth_alpha, FILTERS["spatial"]["smooth_alpha"])
        self._spatial.set_option(rs.option.filter_smooth_delta, FILTERS["spatial"]["smooth_delta"])
        self._spatial.set_option(rs.option.holes_fill, 0)             # NO hole filling
        self._temporal = rs.temporal_filter()
        self._temporal.set_option(rs.option.filter_smooth_alpha, FILTERS["temporal"]["smooth_alpha"])
        self._temporal.set_option(rs.option.filter_smooth_delta, FILTERS["temporal"]["smooth_delta"])
        self._temporal.set_option(rs.option.holes_fill, 0)            # persistency control off: a missing reading stays missing
        self._disparity = True
        self.filters_note = ("threshold %.2f-%.2f m, spatial, temporal; no hole filling" % (self.depth_min, self.depth_max))

    def _filter(self, depth):
        """The filter chain on one (aligned) depth frame. A step that the driver rejects is dropped, once, with a note."""
        try:
            f = self._thr.process(depth)
            if self._disparity:
                f = self._d2d.process(f)
            f = self._spatial.process(f)
            f = self._temporal.process(f)
            if self._disparity:
                f = self._dd2.process(f)
            return f
        except Exception as e:                              # noqa: BLE001 - the driver raises RuntimeError
            if self._disparity:
                self._disparity = False
                self.filters_note += " (disparity step not possible on the aligned frame: " + str(e).splitlines()[0][:60] + ")"
                self.say("usb: " + self.filters_note)
                return self._filter(depth)
            raise

    # -- the frame loop
    def _intrinsics(self, color_frame):
        rs_src = self.rs
        i = color_frame.profile.as_video_stream_profile().get_intrinsics()
        scale = rs_src.depth_scale or 0.001
        return {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
                "model": str(i.model).split(".")[-1], "coeffs": list(i.coeffs), "depth_scale_m_per_unit": scale,
                "depth_aligned_to": "color", "color_format": rs_src.color_fmt,
                "camera": self.facts.get("camera"), "serial": self.facts.get("serial"),
                "firmware": self.facts.get("firmware"), "usb": rs_src.usb,
                "color_profile": list(self.facts["color"]) if self.facts.get("color") else None,
                "depth_profile": list(self.facts["depth"]) if self.facts.get("depth") else None,
                "filters": dict(FILTERS, threshold_m=[self.depth_min, self.depth_max])}

    def _grab(self):
        from vision_agent.sources import to_bgr
        rs_src = self.rs
        t_prev, t_ok, intr = None, time.time(), None
        while not self._stop:
            try:
                frames = rs_src.pipeline.wait_for_frames(5000)
            except RuntimeError as e:
                if self._stop:
                    return
                if time.time() - t_ok > rs_src.STALL_LIMIT:
                    with self._cv:
                        self._err = "The camera stopped sending frames for %d s (%s). Cable? USB port?" % (rs_src.STALL_LIMIT, e)
                        self._cv.notify_all()
                    return
                time.sleep(0.05)
                continue
            t_ok = t = time.time()
            try:
                if rs_src.has_depth:
                    frames = rs_src.align.process(frames)
                color = frames.get_color_frame()
                depth = frames.get_depth_frame() if rs_src.has_depth else None
                if not color or (rs_src.has_depth and not depth):
                    continue
                if intr is None:
                    intr = self._intrinsics(color)
                depth_mm = None
                if depth:
                    d = np.asanyarray(self._filter(depth).get_data()).astype(np.float32) * intr["depth_scale_m_per_unit"] * 1000.0
                    depth_mm = np.clip(np.rint(d), 0, 65535).astype(np.uint16)
                    lo, hi = self.depth_min * 1000, self.depth_max * 1000
                    depth_mm[(depth_mm < lo) | (depth_mm > hi)] = 0                    # the threshold, exactly
                img = to_bgr(np.asanyarray(color.get_data()), rs_src.color_fmt)
            except Exception as e:                                                   # noqa: BLE001
                self.last_error = str(e).splitlines()[0][:100]
                continue
            if t_prev is not None:
                inst = 1.0 / max(1e-6, t - t_prev)
                self._fps = inst if not self._fps else 0.9 * self._fps + 0.1 * inst
            t_prev = t
            with self._cv:
                self._seq += 1
                self._latest = UsbFrame(img, depth_mm, t, self._seq, intr)
                self._cv.notify_all()

    # -- reading (never consumes: the live page and /collect read the same newest frame)
    def newest(self):
        with self._cv:
            return self._latest

    def wait_new(self, after_seq, timeout=3.0):
        """The first frame newer than `after_seq` (waits up to `timeout` s); None if none came."""
        end = time.time() + timeout
        with self._cv:
            while (self._latest is None or self._latest.seq <= after_seq) and not self._err:
                left = end - time.time()
                if left <= 0:
                    return None
                self._cv.wait(left)
            if self._err and (self._latest is None or self._latest.seq <= after_seq):
                return None
            return self._latest

    def page_url(self):
        return "/usb/color.jpg?n=%d" % self._seq

    @property
    def fps(self):
        return round(self._fps, 1)

    @property
    def error(self):
        return self._err

    def describe(self):
        f = self.facts
        return {"camera": f.get("camera", "?"), "usb": f.get("usb", "?"), "color": f.get("color"), "depth": f.get("depth"),
                "has_depth": f.get("has_depth", False), "filters": self.filters_note, "serial": f.get("serial"),
                "firmware": f.get("firmware"), "keepalive": bool(self.rs.keepalive)}


# ------------------------------------------------------------------------------------------------ /collect adapter
class UsbSource:
    """What /collect expects of a robot source, for a camera on this PC: always 'ready' while the camera streams, a look
    needs no robot, there is no Eyes list (every look returns no detections)."""
    kind = "usb"
    version = "usb"
    last_final = None

    def __init__(self, cam, log):
        self.cam, self.log = cam, log

    def state(self):
        ok = self.cam.alive()
        return {"ready": ok, "word": "USB camera %s" % ("streaming" if ok else "NOT streaming")}

    def shots(self, n=1, gap=0.0, watch=False):
        return [[] for _ in range(n)]

    def snap(self):
        pass

    def close(self):
        pass


# ------------------------------------------------------------------------------------------------ the live check page
class UsbLive:
    """What the /usb page (colour + depth side by side) and the crop drawing on /collect read. `crop` = a function giving the
    saved crop rectangle [x0, y0, x1, y1] or None."""

    def __init__(self, cam, crop=lambda: None):
        self.cam, self.crop = cam, crop
        self._plane = (0, None)

    def state(self):
        f = self.cam.newest()
        d = self.cam.describe()
        out = {"ok": self.cam.alive(), "error": self.cam.error, "fps": self.cam.fps, "camera": d["camera"], "usb": d["usb"],
               "color": d["color"], "depth": d["depth"], "has_depth": d["has_depth"], "filters": d["filters"],
               "keepalive": d["keepalive"], "serial": d["serial"], "firmware": d["firmware"], "crop": self.crop(),
               "seq": f.seq if f else 0}
        if f is not None:
            h, w = f.color.shape[:2]
            out.update(width=w, height=h, age_s=round(time.time() - f.t, 2))
            if f.depth_mm is not None:
                valid = float((f.depth_mm > 0).mean())
                cy, cx = h // 2, w // 2
                c = f.depth_mm[cy - 20:cy + 20, cx - 20:cx + 20]
                c = c[c > 0]
                if self._plane[0] != f.seq and f.seq % 5 == 0 or self._plane[1] is None:
                    self._plane = (f.seq, plane_fit(f.depth_mm, f.intr))
                out.update(depth_valid_share=round(valid, 2), centre_mm=int(np.median(c)) if c.size else None,
                           plane=self._plane[1])
        return out

    def color_jpeg(self):
        import cv2
        f = self.cam.newest()
        return cv2.imencode(".jpg", f.color, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes() if f is not None else None

    def depth_jpeg(self, lo=300, hi=700):
        import cv2
        f = self.cam.newest()
        if f is None or f.depth_mm is None:
            return None
        return cv2.imencode(".jpg", colorize_depth(f.depth_mm, lo, hi), [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
