"""LEGACY: /collect with the robot's Eyes camera (the way it ran before the control page). Kept so that the robot-mode
/collect and its tests still work. The new app is `python -m or_dashboard` (control page + /collect with the USB camera).

    python -m or_dashboard.legacy_robot_collect            the real robot, then press Play on test.urp

Only /collect is served in this mode (/ answers "not available here"). The old main screen, guided mode, SAM and the
sim / replay / pictures sources are gone from the launcher (git tag v3-before-control has them).
"""
import argparse
import datetime
import os
import sys

from . import DATA, REPO, TRAY_BRAIN, camera
from .calib import Calibration
from .server import serve
from .sources import LookLog, RobotSource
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


def build(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.legacy_robot_collect",
                                 description="LEGACY: /collect with the robot's Eyes camera")
    ap.add_argument("--port", type=int, default=8080, help="web page port (default 8080)")
    ap.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = this PC only (default)")
    ap.add_argument("--robot-ip", default=None, help="default: ROBOT_IP from robot/.env, else %s" % ROBOT_IP)
    ap.add_argument("--robot-port", type=int, default=50007)
    ap.add_argument("--dash-port", type=int, default=29999)
    ap.add_argument("--data", default=DATA)
    ap.add_argument("--camera-url", default=None, help="default %s; 'none' = no picture" % camera.DEFAULT_URL)
    ap.add_argument("--camera-every", type=float, default=1.0)
    ap.add_argument("--countdown", type=float, default=3.0)
    ap.add_argument("--every", type=float, default=3.0)
    a = ap.parse_args(argv)

    os.makedirs(a.data, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log = LookLog(os.path.join(a.data, "looks_robot_%s.txt" % stamp))
    ip = a.robot_ip or robot_ip_from_env() or ROBOT_IP
    source = RobotSource(ip, port=a.robot_port, dash_port=a.dash_port, log=log)
    store = Store(os.path.join(a.data, "or_dashboard.sqlite3"))
    from brain import Brain
    tools = os.path.join(TRAY_BRAIN, "tools.json")
    memory = os.path.join(TRAY_BRAIN, "brain_memory.json")

    def make_brain():
        return Brain(tools_path=tools, memory_path=memory if os.path.exists(memory) else None, mode="human")
    from .monitor import Monitor
    engine = Monitor(source, store, names_path=tools, calib=Calibration(os.path.join(a.data, "camera_calib.json")), every=max(1.0, a.every),
                     countdown=max(0.0, a.countdown), z_band=None, auto_start=False, make_brain=make_brain)
    cam_url = a.camera_url or camera.DEFAULT_URL
    if cam_url.lower() != "none":
        engine.camera = camera.CameraFeed(cam_url, every=max(0.1, a.camera_every), log=log)
    from .collect import Collector
    engine.collector = Collector(source, lambda: engine.camera, monitor=engine)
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
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    from ports import PortBusy
    try:
        a, engine, httpd = build(argv)
    except PortBusy as e:
        print(str(e))
        sys.exit(1)
    except OSError as e:
        print("Cannot start: %s" % e)
        sys.exit(1)
    engine.run_forever()
    engine.collector.run_forever()
    if engine.camera:
        engine.camera.start()
    print("LEGACY robot-mode /collect running: http://localhost:%d/collect" % a.port)
    print("  waiting for the robot on port %d - press Play on test.urp. Press Ctrl+C to stop." % a.robot_port)
    try:
        httpd.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        print("stopping...")
    finally:
        httpd.server_close()
        if engine.camera:
            engine.camera.close()
        engine.collector.shutdown()
        engine.shutdown()
        engine.source.close()
        engine.source.log.close()
        engine.store.close()


if __name__ == "__main__":
    main()
