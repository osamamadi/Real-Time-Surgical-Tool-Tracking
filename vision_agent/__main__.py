"""Start the vision agent.   Run from the repository folder, with the repo's venv (it has ultralytics):

    .venv\\Scripts\\python -m vision_agent --source images          the 16 test pictures, looped
    .venv\\Scripts\\python -m vision_agent --source webcam          the laptop webcam
    .venv\\Scripts\\python -m vision_agent --source video --video clip.mp4
    .venv\\Scripts\\python -m vision_agent --source realsense       Intel RealSense D415 (needs pyrealsense2)

Then open http://localhost:8080/vision  (start the dashboard first:  python -m or_dashboard --source sim).
"""
import argparse
import os
import sys

from .model import DEFAULT_WEIGHTS, WEIGHTS_DIR, Detector, ModelError
from .sources import SOURCES, SourceError, add_realsense_args, make_source

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_IMAGES = os.path.join(WEIGHTS_DIR, "test_images")
DEFAULT_LOGS = os.path.join(HERE, "logs")


def parse(argv=None):
    ap = argparse.ArgumentParser(prog="python -m vision_agent",
                                 description="Surgical-tool vision agent: frames -> model -> dashboard + log")
    ap.add_argument("--source", choices=SOURCES, default="images", help="where the pictures come from (default: images)")
    ap.add_argument("--images", default=DEFAULT_IMAGES, help="images source: the folder (default: FirstWeightsTest/test_images)")
    ap.add_argument("--video", default=None, help="video source: the file")
    ap.add_argument("--camera", type=int, default=0, help="webcam source: camera number (default 0)")
    ap.add_argument("--width", type=int, default=None, help="webcam / realsense: requested picture width")
    ap.add_argument("--height", type=int, default=None, help="webcam / realsense: requested picture height")
    add_realsense_args(ap)
    ap.add_argument("--fps", type=float, default=None,
                    help="at most this many pictures per second (images default 2; video default = its own speed)")
    ap.add_argument("--no-loop", action="store_true", help="images / video: stop at the end instead of starting again")
    ap.add_argument("--weights", default=DEFAULT_WEIGHTS,
                    help="weights file name in FirstWeightsTest, or a full path (default %s)" % DEFAULT_WEIGHTS)
    ap.add_argument("--conf", type=float, default=0.35, help="minimum confidence (default 0.35)")
    ap.add_argument("--dashboard", default="http://127.0.0.1:8080", help="dashboard address (default http://127.0.0.1:8080)")
    ap.add_argument("--no-dashboard", action="store_true", help="only log (console + CSV), send nothing")
    ap.add_argument("--log-dir", default=DEFAULT_LOGS, help="where the CSV logs go (default vision_agent/logs)")
    ap.add_argument("--stream-width", type=int, default=960, help="width of the video sent to the page (default 960)")
    ap.add_argument("--max-frames", type=int, default=None, help="stop after this many frames (for tests)")
    return ap.parse_args(argv)


def main(argv=None):
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    a = parse(argv)
    try:
        source = make_source(a.source, a)
        source.open()                                # fail early and clearly, before loading the model
        print("loading the model (%s) ..." % a.weights, flush=True)
        detector = Detector(a.weights, conf=a.conf)
        detector.warm_up()
    except (SourceError, ModelError) as e:
        print("Cannot start: %s" % e)
        return 2
    from .agent import Agent
    agent = Agent(source, detector, a.log_dir, None if a.no_dashboard else a.dashboard, a.stream_width)
    agent.run(a.max_frames)
    return 0


if __name__ == "__main__":
    sys.exit(main())
