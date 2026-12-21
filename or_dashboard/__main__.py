"""Start the dashboard: the control page (/) and /collect, both on the RealSense D415 of this PC.

    .venv\\Scripts\\python -m or_dashboard                 camera + robot link + model
    .venv\\Scripts\\python -m or_dashboard --no-robot      camera and model only (nothing listens on 50007)

Use the vision venv (it has pyrealsense2, OpenCV and ultralytics). Open http://localhost:8080 .
Stage 1: the control page only LOOKS. Port 50007 has one owner: this program, or robot/gripper_test.py - never both.
(The old robot-mode /collect with the Eyes camera: python -m or_dashboard.legacy_robot_collect)
"""
import argparse
import datetime
import os
import sys

from . import DATA, REPO, paths                  # noqa: F401
from .calib import HAND_EYE_FILE
from .arm_move import STOP_PORT as STOP_PORT_FOR_BANNER
from .server import serve
from .looklog import LookLog
from .thresholds import MODEL_CONF, Thresholds
from .detector import DEFAULT_WEIGHTS, WEIGHTS_DIR

from robot.config import DEFAULT_ROBOT_IP as ROBOT_IP, robot_ip as robot_ip_from_env   # only ROBOT_IP is read from robot/.env
REPLAY_ROOT = paths.RAW_USB


class NoCamera:
    """The camera could not be opened: the page still starts and shows Camera = no."""
    replay = False
    fps = 0.0
    facts = {}

    def __init__(self, error):
        self.error = error

    def alive(self):
        return False

    def newest(self):
        return None

    def wait_new(self, after_seq, timeout=3.0):
        import time
        time.sleep(min(timeout, 1.0))
        return None

    def describe(self):
        return {"camera": "none", "usb": "-", "color": None, "depth": None, "has_depth": False, "filters": "",
                "serial": None, "firmware": None, "keepalive": False}

    def close(self):
        pass


def lan_addresses():
    import socket
    out = []
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if not ip.startswith("127.") and ip not in out:
                out.append(ip)
    except OSError:
        pass
    return out


def parser():
    ap = argparse.ArgumentParser(prog="python -m or_dashboard", description="Control page + /collect (RealSense D415)")
    ap.add_argument("--port", type=int, default=8080, help="web page port (default 8080)")
    ap.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = this PC only (default). 0.0.0.0 = other screens can look")
    ap.add_argument("--robot-ip", default=None, help="default: ROBOT_IP from robot/.env, else %s" % ROBOT_IP)
    ap.add_argument("--robot-port", type=int, default=50007, help="port the robot connects to (default 50007)")
    ap.add_argument("--dash-port", type=int, default=29999, help="robot status server port (default 29999)")
    ap.add_argument("--no-robot", action="store_true", help="do not listen on 50007 and do not talk to the robot")
    ap.add_argument("--calib-dir", default=None, help=argparse.SUPPRESS)          # developer / tests: another data/calib folder
    ap.add_argument("--capture-pose", default=None, help=argparse.SUPPRESS)      # developer / tests: another capture_pose.json
    ap.add_argument("--no-pose-gate", action="store_true",
                    help="developer: use every camera frame even when the arm is not at the saved capture pose "
                         "(default: the wrist camera's frames count only at data/calib/capture_pose.json, within 0.1 deg)")
    # developer only, hidden from --help: --camera replay plays saved pictures (read only) instead of the RealSense
    ap.add_argument("--camera", choices=("usb", "replay"), default="usb", help=argparse.SUPPRESS)
    ap.add_argument("--replay-folder", default=REPLAY_ROOT, help=argparse.SUPPRESS)
    ap.add_argument("--replay-hold", type=float, default=5.0, help=argparse.SUPPRESS)
    ap.add_argument("--replay-skip-empty", action=argparse.BooleanOptionalAction, default=True, help=argparse.SUPPRESS)
    ap.add_argument("--weights-dir", default=WEIGHTS_DIR, help="folder of the model menu: every *.pt in it or one folder down can be picked "
                                                               "on the page (default models/)")
    ap.add_argument("--weights", default=None, help=argparse.SUPPRESS)       # developer: start with other weights
    ap.add_argument("--conf", type=float, default=MODEL_CONF, help="the model's own confidence floor (default %.2f); the page's "
                                                                   "per-tool thresholds decide what is shown and counted" % MODEL_CONF)
    ap.add_argument("--no-model", action="store_true", help="do not load a detector (live picture only)")
    ap.add_argument("--data", default=DATA, help="folder for logs and the calibration file")
    ap.add_argument("--usb-mode", choices=("color-depth", "color"), default="color-depth")
    ap.add_argument("--rs-fps", type=int, default=30)
    ap.add_argument("--fw-log-keepalive", action=argparse.BooleanOptionalAction, default=None,
                    help="firmware-log keepalive (default: on for USB 2, off for USB 3)")
    ap.add_argument("--depth-min", type=float, default=0.15)
    ap.add_argument("--depth-max", type=float, default=1.5)
    ap.add_argument("--usb-root", default=None, help="/collect dataset folder (default: paths.RAW_USB)")
    return ap


def open_camera(a):
    if a.camera == "replay":
        from .camera.replay_camera import ReplayCamera
        cam = ReplayCamera(a.replay_folder, hold_s=a.replay_hold, skip_empty=a.replay_skip_empty, say=lambda s: print("  " + s))
        print("replay: %d saved pictures from %s, %.0f s each" % (len(cam.shots), a.replay_folder, a.replay_hold))
        try:
            cam.open()
        except RuntimeError as e:
            return NoCamera(str(e))
        return cam
    from .camera.usb_camera import UsbCamera
    from .camera.realsense import SourceError
    print("opening the USB camera (a few seconds) ...")
    try:
        cam = UsbCamera(say=lambda s: print("  " + s), mode=a.usb_mode, fps=a.rs_fps, fw_keepalive=a.fw_log_keepalive,
                        depth_min=a.depth_min, depth_max=a.depth_max)
        cam.open()
        cam.replay = False
        return cam
    except (SourceError, ImportError) as e:
        print("USB camera: %s" % e)
        return NoCamera(str(e).splitlines()[0][:200])


def build(argv=None):
    a = parser().parse_args(argv)
    os.makedirs(a.data, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log = LookLog(os.path.join(a.data, "looks_control_%s.txt" % stamp))
    say = lambda s: print("  " + s)                                          # noqa: E731

    cam = open_camera(a)
    from .detector import ClassNamesError, DetectionLoop, NoDetector, YoloDetector, make_detector
    weights = a.weights or DEFAULT_WEIGHTS                  # at start ALWAYS surgical_v2_best.pt unless a developer says otherwise
    if not os.path.isabs(weights) and not os.path.isfile(weights):
        weights = os.path.join(a.weights_dir, weights)
    try:
        detector = NoDetector("started with --no-model") if a.no_model else make_detector(weights, a.conf, say=say)
    except ClassNamesError as e:
        cam.close()
        log.close()
        raise SystemExit("REFUSED TO START: %s" % e)
    ip = a.robot_ip or robot_ip_from_env() or ROBOT_IP

    page_cam = cam                                          # what the detector and the page see; /collect keeps the raw camera
    capture = None
    if a.camera != "replay" and cam.alive() and not a.no_pose_gate:
        from .camera.pose_gate import ArmPose, PoseGate, TOL_DEG, load_capture
        capture = load_capture(a.capture_pose or paths.CAPTURE_POSE)
        if capture is None:
            say("pose gate: OFF - no capture pose saved yet (python -m or_dashboard.tools.capture_pose save)")
        else:
            page_cam = PoseGate(cam, ArmPose(ip).start(), capture).start()
            say("pose gate: ON - frames count only within %.2f deg of the capture pose saved %s (reads the robot on %s:30013, read only)"
                % (TOL_DEG, capture.get("saved"), ip))
    loop = DetectionLoop(page_cam, detector)

    robot = gripper = None
    if not a.no_robot:
        from .robot_link import GripperProbe, RobotLink
        robot = RobotLink(ip, port=a.robot_port, dash_port=a.dash_port, log=log.add)
        gripper = GripperProbe(ip, enabled=lambda: robot.status is not None, log=log.add)

    from .control import ControlApp
    thresholds = Thresholds(os.path.join(a.data, "thresholds.json"))
    if thresholds.error:
        say(thresholds.error)
    app = ControlApp(page_cam, loop, detector, robot=robot, gripper=gripper,
                     calib_path=os.path.join(a.calib_dir or paths.CALIB_DIR, HAND_EYE_FILE),
                     calib_legacy_path=os.path.join(a.calib_dir or paths.CALIB_DIR, "camera_to_robot_usb.json"),
                     replay=a.camera == "replay", log=say,
                     weights_dir=a.weights_dir, thresholds=thresholds,
                     loader=None if a.no_model else (lambda path: YoloDetector(path, conf=a.conf, say=say)))

    if capture is not None and page_cam is not cam:     # the pose gate is on: the /calib page (camera -> robot calibration)
        from .calib import CalibApp
        app.calib = CalibApp(page_cam, page_cam.arm, capture, a.calib_dir or paths.CALIB_DIR, robot=robot, log=say)
        # click-to-move on the main page (robot script v9). DRY-RUN is on at every start. The STOP channel (port 50008) only exists with
        # the robot link; without it (--no-robot) the page can still compute and show everything.
        from .arm_move import ArmMove, StopChannel
        stop_ch = StopChannel(ip, log=say).start() if robot is not None else None
        app.arm_move = ArmMove(page_cam, capture, os.path.join(a.calib_dir or paths.CALIB_DIR, HAND_EYE_FILE), robot=robot, stop_channel=stop_ch,
                               log=say, log_path=os.path.join(a.data, "arm_commands.jsonl"), tools=app.shown_tools)

    if cam.alive():                                    # /collect and /usb need a real stream
        from .collect.usb import UsbCollector
        from .camera.usb_camera import UsbLive
        if a.camera == "replay":                       # never write into the real dataset from a replay
            usb_root = os.path.join(a.data, "replay_collect", "raw_usb")
        else:
            usb_root = a.usb_root or paths.RAW_USB
        app.collector = UsbCollector(cam, log, monitor=app.busy, root=usb_root,
                                     profiles_path=os.path.join(os.path.dirname(usb_root), "tool_profiles_usb.json"))
        app.usb = UsbLive(cam, crop=lambda: app.collector.rect)

    from robot.ports import PortBusy, busy_message, is_busy_error
    try:
        httpd = serve(app, a.host, a.port)
    except OSError as e:
        app.shutdown()
        cam.close()
        if is_busy_error(e):
            raise PortBusy(busy_message(a.port)) from e
        raise
    return a, app, httpd, cam, log


def banner(a, app):
    """The start-up lines about what this run can do to the arm (tested)."""
    dev = "  [dev: replay]" if a.camera == "replay" else ""
    arm = getattr(app, "arm_move", None)
    out = []
    if arm is not None:
        live = app.robot is not None
        out.append("Dashboard running - the main page CAN MOVE THE ARM (click-to-move, robot script v9). DRY-RUN IS ON at start: nothing is sent until you turn it off on the page%s%s"
                   % ("" if live else " (this run has no robot link: --no-robot, so it can only compute and show)", dev))
        out.append("  control page:  http://localhost:%d/   (click a spot -> the arm goes ABOVE it; click a tool -> PICK it; 3 s countdown; red STOP / Space; the tablet e-stop is the real stop)" % a.port)
    else:
        out.append("Dashboard running (looks only: click-to-move needs the pose gate, so nothing on this run can move the arm)%s" % dev)
        out.append("  control page:  http://localhost:%d/" % a.port)
    out.append("  collect data:  http://localhost:%d/collect" % a.port)
    if app.calib is not None:
        out.append("  calibration:   http://localhost:%d/calib   (camera -> robot: YOU move the arm by hand in freedrive; this page does not move it)" % a.port)
    return out


def main(argv=None):
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    from robot.ports import PortBusy
    try:
        a, app, httpd, cam, log = build(argv)
    except PortBusy as e:
        print(str(e))
        sys.exit(1)
    except OSError as e:
        print("Cannot start: %s" % e)
        sys.exit(1)
    app.loop.start()
    if app.robot is not None:
        app.robot.start()
        app.gripper.start()
    if app.collector is not None:
        app.collector.run_forever()
    for line in banner(a, app):
        print(line)
    if a.host == "0.0.0.0":
        for ip in lan_addresses():
            print("  from another screen: http://%s:%d" % (ip, a.port))
    info = app.detector.info()
    print("  model:         %s" % ((info["name"] + ("" if info.get("bench_ms") is None else ", %d ms per frame" % info["bench_ms"])
                                    + ("" if not info.get("crop") else ", crop %s" % info["crop"]))
                                   if info["loaded"] else "NOT LOADED - " + info["error"]))
    if info["warning"]:
        print("  WARNING:       %s" % info["warning"])
    if app.robot is not None:
        if app.robot.port_error:
            print("  robot link:    " + app.robot.port_error)
        else:
            print("  robot link:    listening on port %d - press Play on test.urp" % a.robot_port)
            if getattr(app, "arm_move", None) is not None and app.arm_move.stop_ch is not None:
                err = app.arm_move.stop_ch.error
                print("  stop channel:  " + (err if err else "listening on port %d (the robot script v9 connects to it at Play; without it no move is accepted)" % STOP_PORT_FOR_BANNER))
    print("Press Ctrl+C to stop.")
    try:
        httpd.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        print("stopping...")
    finally:
        httpd.server_close()
        if app.collector is not None:
            app.collector.shutdown()
        app.shutdown()
        cam.close()
        log.close()


if __name__ == "__main__":
    main()
