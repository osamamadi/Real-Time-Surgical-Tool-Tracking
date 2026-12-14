"""Start the OR dashboard.

    python -m or_dashboard --source sim                     simulated tray, a pretend nurse takes the tools
    python -m or_dashboard --source replay <log file>       a recorded look log (advisor.py or this dashboard)
    python -m or_dashboard --source robot                   the real robot: press Play on test.urp

Then open http://localhost:8080 on this PC, or http://<this PC's address>:8080 from another screen.
"""
import argparse
import datetime
import os
import socket
import sys

from . import DATA, REPO, TRAY_BRAIN, camera, sam_client
from .calib import Calibration
from .engine import Engine
from .server import serve
from .sources import LookLog, ReplaySource, RobotSource, SimSource
from .store import Store

ROBOT_IP = "192.168.1.2"


def robot_ip_from_env():
    """Only ROBOT_IP is read from robot/.env; nothing else in that file is touched or shown."""
    path = os.path.join(REPO, "robot", ".env")
    try:
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                if line.strip().startswith("ROBOT_IP="):
                    return line.split("=", 1)[1].strip() or None
    except OSError:
        pass
    return None


def brain_factory(source):
    from brain import Brain
    if source.kind == "sim":
        def make():
            b = Brain(mode="human")
            b.lib.specs.update(source.specs())
            for typ, z in source.sim.nz.items():       # as if each tool had been taught once
                b.mem.see_z(typ, z)
            return b
        return make
    tools = os.path.join(TRAY_BRAIN, "tools.json")
    memory = os.path.join(TRAY_BRAIN, "brain_memory.json")

    def make():
        # mode="human": the robot only looks, people take the tools out. The brain then never writes its
        # memory file, so tools.json / brain_memory.json (taught with advisor.py) are only read here.
        return Brain(tools_path=tools, memory_path=memory if os.path.exists(memory) else None, mode="human")
    return make


def sam_area(path):
    """Optional data/sam_area.json {"polygon_mm": [[x, y], ...]} (robot mm): where SAM masks count.
    Missing: the Eyes workspace (the yellow rectangle)."""
    import json
    try:
        with open(path, "r", encoding="utf-8") as f:
            poly = json.load(f).get("polygon_mm")
        return [(float(x), float(y)) for x, y in poly] if poly and len(poly) >= 3 else None
    except (OSError, ValueError, TypeError):
        return None


def lan_addresses():
    out = []
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if not ip.startswith("127.") and ip not in out:
                out.append(ip)
    except OSError:
        pass
    return out


def build(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard", description="Operating-room tray count dashboard")
    ap.add_argument("--source", nargs="+", default=["sim"], metavar="KIND",
                    help="sim | replay <log file> | robot | pictures [frames folder] | usb   (default: sim). usb = the "
                         "camera on this PC (RealSense D415), no robot: /collect and /usb")
    ap.add_argument("--port", type=int, default=8080, help="web page port (default 8080)")
    ap.add_argument("--host", default="0.0.0.0", help="0.0.0.0 = reachable from the LAN; 127.0.0.1 = this PC only")
    ap.add_argument("--robot-ip", default=None, help="default: ROBOT_IP from robot/.env, else %s" % ROBOT_IP)
    ap.add_argument("--robot-port", type=int, default=50007, help="port the robot connects to (default 50007)")
    ap.add_argument("--dash-port", type=int, default=29999, help="robot status server port (default 29999)")
    ap.add_argument("--look-every", type=float, default=None, help="seconds between looks (sim 2, replay 1.5, robot 4)")
    ap.add_argument("--shots", type=int, default=3, help="camera shots per look (default 3)")
    ap.add_argument("--seed", type=int, default=1, help="sim only: which simulated tray")
    ap.add_argument("--data", default=DATA, help="folder for the SQLite file and the look logs")
    ap.add_argument("--camera-url", default=None,
                    help="robot only: camera picture address (default %s); 'none' = no picture" % camera.DEFAULT_URL)
    ap.add_argument("--camera-every", type=float, default=1.0,
                    help="seconds between camera pictures (default 1; never while Eyes Locate runs)")
    ap.add_argument("--countdown", type=float, default=3.0, help="robot: seconds of 'Hands out of the tray' (default 3)")
    ap.add_argument("--mode", choices=("monitor", "guided"), default="monitor",
                    help="monitor (default): Start / Stop, it watches and counts. guided: Look / Removed / Next / Arm guide")
    ap.add_argument("--every", type=float, default=3.0, help="monitor: seconds between pictures while watching (default 3)")
    ap.add_argument("--sam-url", default=None,
                    help="monitor + robot: SAM 3 service (default %s, started separately: tray_brain/vision/service.py);"
                         " 'none' = no SAM" % sam_client.DEFAULT_URL)
    ap.add_argument("--probe-clean-url", action="store_true",
                    help="robot: after each real camera picture also GET the same image server with other query strings"
                         " (read-only) and save them in data/url_probe/ - then run tray_brain/vision/url_probe_report.py")
    ap.add_argument("--usb-mode", choices=("color-depth", "color"), default="color-depth",
                    help="usb: colour + depth (default) or colour only")
    ap.add_argument("--rs-fps", type=int, default=30, help="usb: wanted camera frame rate (default 30; lower ones failed on this PC's USB 2.1 link)")
    ap.add_argument("--fw-log-keepalive", action=argparse.BooleanOptionalAction, default=None,
                    help="usb: firmware-log keepalive (default: on for USB 2, off for USB 3)")
    ap.add_argument("--depth-min", type=float, default=0.15, help="usb: nearest distance kept, metres (threshold filter)")
    ap.add_argument("--depth-max", type=float, default=1.5, help="usb: farthest distance kept, metres (threshold filter)")
    ap.add_argument("--usb-root", default=None, help="usb: dataset folder (default tray_brain/vision/dataset/raw_usb)")
    ap.add_argument("--sam-mode", choices=("oneshot", "live"), default="oneshot",
                    help="oneshot (default, laptop): button 'SAM on this picture', shown only, never counted. "
                         "live (GPU PC): every picture to SAM and the Eyes | SAM | Both switch")
    a = ap.parse_args(argv)

    kind = a.source[0]
    if kind not in ("sim", "replay", "robot", "pictures", "usb") or (kind == "replay" and len(a.source) != 2) or \
            (kind in ("sim", "robot", "usb") and len(a.source) != 1) or len(a.source) > 2:
        ap.error("--source must be: sim | replay <log file> | robot | pictures [frames folder] | usb")
    if kind == "usb" and a.mode != "monitor":
        ap.error("--source usb works with the main screen mode (--mode monitor)")
    if kind == "pictures" and a.mode != "monitor":
        ap.error("--source pictures works with the main screen (--mode monitor)")
    os.makedirs(a.data, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log = LookLog(os.path.join(a.data, "looks_%s_%s.txt" % (kind, stamp)))
    if kind == "sim":
        source = SimSource(seed=a.seed, log=log)
        every = a.look_every or 2.0
    elif kind == "usb":                      # the camera on this PC: the engine runs on an offline stand-in, no robot
        from .pictures import PictureSource
        source = PictureSource(os.path.join(a.data, "frames"), log)
        every = 1.0
    elif kind == "pictures":                 # offline: saved pictures, no robot link at all
        from .pictures import PictureSource
        source = PictureSource(a.source[1] if len(a.source) == 2 else os.path.join(a.data, "frames"), log)
        every = 1.0
    elif kind == "replay":
        if not os.path.exists(a.source[1]):
            ap.error("no such log file: %s" % a.source[1])
        source = ReplaySource(a.source[1], log=log)
        every = a.look_every or 1.5
    else:
        ip = a.robot_ip or robot_ip_from_env() or ROBOT_IP
        source = RobotSource(ip, port=a.robot_port, dash_port=a.dash_port, log=log)
        every = a.look_every or 4.0     # not used: the real robot looks only after a button press
    store = Store(os.path.join(a.data, "or_dashboard.sqlite3"))
    names = None if kind == "sim" else os.path.join(TRAY_BRAIN, "tools.json")   # the one name mapping
    calib = Calibration(os.path.join(a.data, "camera_calib.json")) if kind in ("robot", "pictures") else None   # camera -> robot: later
    if a.mode == "monitor":
        from .monitor import Monitor
        engine = Monitor(source, store, names_path=names, calib=calib, every=max(1.0, a.every),
                         countdown=max(0.0, a.countdown), z_band={} if kind == "sim" else None,
                         auto_start=kind != "robot", make_brain=brain_factory(source))
    else:
        engine = Engine(source, store, brain_factory(source), look_every=every, shots=a.shots, names_path=names,
                        calib=calib, countdown=max(0.0, a.countdown))
    cam_url = a.camera_url or (camera.DEFAULT_URL if kind == "robot" else None)
    if kind == "pictures":
        from .pictures import StaticCamera
        engine.camera = StaticCamera()
    elif cam_url and cam_url.lower() != "none":
        engine.camera = camera.CameraFeed(cam_url, every=max(0.1, a.camera_every), log=log)
        if a.probe_clean_url:
            engine.camera.probe_dir = os.path.join(a.data, "url_probe")
    sam_url = a.sam_url or (sam_client.DEFAULT_URL if kind in ("robot", "pictures") else None)
    if a.mode == "monitor" and engine.camera is not None and sam_url and sam_url.lower() != "none":
        engine.sam = sam_client.SamClient(sam_url)
        engine.sam_mode = a.sam_mode
    if a.mode == "monitor" and engine.camera is not None:      # dataset: every picture + Eyes (+ SAM when asked)
        engine.frames = sam_client.FrameLog(source.root if kind == "pictures" else os.path.join(a.data, "frames"))
        from .sam_offsets import Offsets
        engine.offsets = Offsets(os.path.join(a.data, "sam_offsets.json"))
        engine.sam_area = sam_area(os.path.join(a.data, "sam_area.json"))
    if a.mode == "monitor" and kind == "robot":               # /collect: same robot link, never at the same time
        from .collect import Collector
        engine.collector = Collector(source, lambda: engine.camera, monitor=engine)
    if kind == "usb":                                          # /collect + /usb on the camera of this PC
        from .collect import RAW
        from .collect_usb import UsbCollector, mark_eyes_dataset
        from .usb_camera import UsbCamera, UsbLive
        from vision_agent.sources import SourceError
        cam = UsbCamera(say=lambda s: print("  " + s), mode=a.usb_mode, fps=a.rs_fps, fw_keepalive=a.fw_log_keepalive,
                        depth_min=a.depth_min, depth_max=a.depth_max)
        print("opening the USB camera (a few seconds) ...")
        try:
            cam.open()
        except SourceError as e:
            source.close()
            raise SystemExit("USB camera: %s" % e)
        usb_root = a.usb_root or os.path.join(os.path.dirname(RAW), "raw_usb")
        marked = mark_eyes_dataset(RAW)
        if marked:
            print("  marked %d old Eyes day folder(s) in %s as another camera (CAMERA.json)" % (marked, RAW))
        engine.collector = UsbCollector(cam, log, monitor=engine, root=usb_root,
                                        profiles_path=os.path.join(os.path.dirname(usb_root), "tool_profiles_usb.json"))
        engine.usb = UsbLive(cam, crop=lambda: engine.collector.rect)
        engine.usb_camera = cam
    from .vision_hub import VisionHub
    engine.vision = VisionHub()                 # the live vision feed (/vision); filled by vision_agent/
    from ports import PortBusy, busy_message, is_busy_error
    try:
        httpd = serve(engine, a.host, a.port)
    except OSError as e:
        source.close()
        if is_busy_error(e):
            raise PortBusy(busy_message(a.port)) from e
        raise
    return a, engine, httpd


def main(argv=None):
    try:
        sys.stdout.reconfigure(line_buffering=True)    # show each line at once
    except (AttributeError, ValueError):
        pass
    from ports import PortBusy
    try:
        a, engine, httpd = build(argv)
    except PortBusy as e:                      # 50007 (robot) or the web page port
        print(str(e))
        print("Only one program may hold the robot port: this dashboard OR live_priority.py / advisor.py.")
        sys.exit(1)
    except OSError as e:
        print("Cannot start: %s" % e)
        sys.exit(1)
    engine.run_forever()
    if getattr(engine, "collector", None) is not None:
        engine.collector.run_forever()
    if engine.camera:
        engine.camera.start()
    sam = getattr(engine, "sam", None)
    if sam is not None:
        sam.start()
    print("OR dashboard running  (source: %s, mode: %s)" % ("usb" if getattr(engine, "usb", None) is not None
                                                          else engine.source.kind, a.mode))
    if sam is not None:
        print("  SAM 3 service:     %s (%s; Eyes works without it)" % (sam.url, "button 'SAM on this picture'"
              if a.sam_mode == "oneshot" else "Eyes | SAM | Both switch"))
    if getattr(engine, "frames", None) is not None:
        print("  frames + Eyes + SAM saved to %s" % engine.frames.root)
    if engine.camera and getattr(engine.camera, "url", None):
        print("  camera picture from: %s (read once right after each look, never during LOCATE)" % engine.camera.url)
    if engine.source.kind == "pictures" and getattr(engine, "usb", None) is None:
        print("  OFFLINE: saved pictures from %s - no robot link. Pick a picture at the top, then 'SAM on this"
              " picture' (start the SAM service first)." % engine.source.root)
    if engine.source.kind == "pictures" and getattr(engine, "usb", None) is not None:
        print("  USB camera:        %s" % engine.usb_camera.describe()["camera"])
        print("  camera check:      http://localhost:%d/usb   (colour + depth side by side)" % a.port)
        print("  dataset folder:    %s" % engine.collector.root)
    print("  on this PC:        http://localhost:%d" % a.port)
    if a.host == "0.0.0.0":
        for ip in lan_addresses():
            print("  from another screen: http://%s:%d" % (ip, a.port))
    print("  engineer page:     http://localhost:%d/engineer" % a.port)
    print("  live vision feed:  http://localhost:%d/vision  (start the agent: vision_agent/README.md)" % a.port)
    if getattr(engine, "collector", None) is not None:
        print("  collect data:      http://localhost:%d/collect" % a.port)
    if engine.source.kind == "robot":
        print("  waiting for the robot on port %d - press Play on test.urp" % a.robot_port)
        if a.mode == "monitor":
            print("  monitor: it looks only between START and STOP: first look after a %.0f s countdown (the arm may go" % a.countdown)
            print("  to its camera pose), then WATCH every %.0f s - the robot refuses if the arm is not already there." % a.every)
            print("  Only PING / LOCATE / WATCH / QUIT are sent. To stop the arm: Stop or E-stop on the tablet.")
        else:
            print("  guided: it NEVER looks by itself: the arm moves only after Look / Removed on the screen and a")
            print("  %.0f s 'Hands out of the tray' countdown (Cancel stops it)." % a.countdown)
            print("  Hand only: only PING / LOCATE / QUIT. Arm guide (your choice): also HOVER / HOME. Stop: tablet.")
    print("Press Ctrl+C to stop.")
    try:
        httpd.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        print("stopping...")
    finally:
        httpd.server_close()
        if engine.camera:
            engine.camera.close()
        if sam is not None:
            sam.close()
        if getattr(engine, "collector", None) is not None:
            engine.collector.shutdown()
        if getattr(engine, "usb_camera", None) is not None:
            engine.usb_camera.close()
        engine.shutdown()
        engine.source.close()
        engine.source.log.close()
        engine.store.close()


if __name__ == "__main__":
    main()
