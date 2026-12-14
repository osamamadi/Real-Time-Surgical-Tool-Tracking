"""The loop:  frame -> model -> (distance from depth) -> annotated picture -> log + dashboard."""
import time
from collections import Counter

from . import annotate
from .depth import distance_m
from .sinks import DashboardSink, RunLog
from .sources import SourceEnded, SourceError


def summarize(dets):
    """The JSON-friendly part of the detections (no masks) + the counts per tool name."""
    out = []
    for d in dets:
        out.append({"class_id": d["class_id"], "class_name": d["class_name"], "conf": round(d["conf"], 3),
                    "box": [round(v, 1) for v in d["box"]], "area_px": d.get("area_px"),
                    "distance_m": None if d.get("distance_m") is None else round(d["distance_m"], 3),
                    "depth_mm": None if d.get("distance_m") is None else int(round(d["distance_m"] * 1000))})
    counts = Counter(d["class_name"] for d in dets)
    return out, dict(counts)


class Agent:
    def __init__(self, source, detector, log_dir, dashboard_url=None, stream_width=960, jpeg_quality=80,
                 echo=True):
        self.source, self.detector = source, detector
        self.stream_width, self.jpeg_quality = stream_width, jpeg_quality
        self.sink = DashboardSink(dashboard_url, on_state=lambda m: self.log.info(m)) if dashboard_url else None
        self.log = RunLog(log_dir, echo=echo, on_line=self.sink.add_log if self.sink else None)
        self.stop = False
        self.frames = 0
        self.base_conf, self.thresholds, self.default_thr = None, {}, None     # see apply_threshold
        self._last = None            # (meta, jpeg) of the last frame, re-sent at the end so the page gets the final log lines

    def apply_threshold(self):
        """The page's sliders: the dashboard answers every frame with the values they are set to. A tool's own
        slider wins over the "all tools" one, which wins over the --conf the agent started with. The model runs at the
        LOWEST of them (so nothing a slider could still show is lost) and process() then drops what is under its tool's value."""
        if not hasattr(self.detector, "conf"):
            return
        if self.base_conf is None:
            self.base_conf = self.detector.conf
        all_ = self.sink.conf_all if self.sink else None
        own = dict(self.sink.conf_cls) if self.sink else {}
        default = all_ if all_ is not None else self.base_conf
        names = list(getattr(self.detector, "names", {}).values())
        self.thresholds = {n: own.get(n, default) for n in names}
        self.default_thr = default
        self.detector.conf = min(self.thresholds.values()) if self.thresholds else default

    def class_info(self):
        """For the page: the tools the model knows and the colour each one has in the picture."""
        out = []
        for i, n in sorted(getattr(self.detector, "names", {}).items()):
            b, g, r = annotate.color_for(i)
            out.append({"id": i, "name": n, "color": "#%02x%02x%02x" % (r, g, b)})
        return out

    def process(self, frame):
        """One frame. Returns (summary dets, counts, jpeg, latency_ms)."""
        t0 = time.perf_counter()
        dets = self.detector(frame.image)
        latency = (time.perf_counter() - t0) * 1000.0
        if self.default_thr is not None:                       # each tool's own slider
            dets = [d for d in dets if d["conf"] >= self.thresholds.get(d["class_name"], self.default_thr) - 1e-9]
        for d in dets:
            d["area_px"] = int(d["mask"].sum())
            if frame.depth_m is not None:
                d["distance_m"] = distance_m(frame.depth_m, d["mask"])
        small, counts = summarize(dets)
        hud = "frame %d | %d tools | %.0f ms" % (self.frames, len(dets), latency)
        img = annotate.draw(frame.image, dets, hud)
        jpeg = annotate.to_jpeg(img, self.jpeg_quality, self.stream_width)
        return small, counts, jpeg, latency

    def run(self, max_frames=None):
        """Runs until Ctrl+C, the source ends, or max_frames. Returns a short reason text."""
        log = self.log
        log.info("vision agent started: source = %s | model = %s | dashboard = %s" % (
            self.source.label, self.detector.name, self.sink.url + "/vision" if self.sink else "off"))
        for line in self.source.info_lines:
            log.info("source: " + line)
        log.info("logs: %s  and  %s" % (log.frames_path, log.dets_path))
        fps, t_prev, reason = 0.0, time.perf_counter(), "done"
        try:
            while not self.stop and (max_frames is None or self.frames < max_frames):
                try:
                    frame = self.source.read()
                except SourceEnded:
                    reason = "source ended"
                    break
                if frame is None:
                    continue
                self.frames += 1
                self.apply_threshold()
                small, counts, jpeg, latency = self.process(frame)
                now = time.perf_counter()
                inst = 1.0 / max(1e-6, now - t_prev)
                fps = inst if self.frames == 1 else 0.8 * fps + 0.2 * inst        # smoothed
                t_prev = now
                log.frame(self.frames, self.source.label, frame.name, latency, fps, small, counts, frame.extra)
                if self.sink:
                    meta = {"info": {"source": self.source.label, "model": self.detector.name, "frame": self.frames,
                                     "fps": round(fps, 2), "latency_ms": round(latency),
                                     "size": [frame.image.shape[1], frame.image.shape[0]],
                                     "image_name": frame.name, "depth": frame.depth_m is not None,
                                     "thresholds": self.thresholds, "classes": self.class_info(),
                                     "t": round(frame.t, 3), **frame.extra},
                            "counts": counts, "detections": small}
                    self._last = (meta, jpeg)
                    self.sink.submit(meta, jpeg)
        except KeyboardInterrupt:
            reason = "Ctrl+C"
        except SourceError as e:
            reason = "source error: %s" % e
        log.info("vision agent stopped (%s) after %d frames" % (reason, self.frames))
        self.shutdown()
        return reason

    def shutdown(self):
        if self.sink and self._last:
            self.sink.submit(*self._last)          # delivers the last log lines
        if self.sink:
            self.sink.close()
        self.source.close()
        self.log.close()
