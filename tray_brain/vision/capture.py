"""Collect training pictures in the lab: one LOCATE -> the Eyes picture + what Eyes saw + your label.

    1) python capture.py          2) press Play on test.urp (same as advisor.py; close the OR dashboard first,
                                     it holds the same port, and close the Eyes web page)

Per shot:  type the scene (a = apart, t = touching, o = overlap; Enter = same as last, q = quit)
           -> LOCATE (the arm goes to its camera pose - the only motion) -> the picture is read right AFTER
           the reply (never during Eyes Locate) -> you confirm which tools are really on the tray, and for an
           overlap which one is on top.
Saves vision/dataset/raw/<YYYYMMDD>/<HHMMSS>_<n>.jpg + .json.

SAFETY: same as advisor.py. The robot link is advisor.Robot, every command goes through robot_guard.guarded_send
(PING / LOCATE / QUIT only), and robot_ready() (RUNNING, safety NORMAL, program playing) is checked before each LOCATE.

    python capture.py --fake ..\\..\\data\\tray_photos    dry run: no robot, pictures taken from a folder
"""
import argparse
import datetime
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TRAY = os.path.dirname(HERE)
sys.path.insert(0, TRAY)                                               # advisor, robot_guard, brain
sys.path.insert(0, os.path.join(os.path.dirname(TRAY), "or_dashboard"))  # camera.CameraFeed

from common import EYES_URL, RAW_DIR, SCENES, TYPE_TO_TOOL, save_json  # noqa: E402


def parse_items(lines):
    """'ITEM type=2 reach=ok pose=p[...]' lines -> [{type, reach, pose}] (pose in metres / rotvec, as sent)."""
    import advisor
    out = []
    for line in lines:
        t, p, r = advisor.TYPE_RE.search(line), advisor.POSE_RE.search(line), advisor.REACH_RE.search(line)
        if not t:
            continue
        pose = None
        if p:
            try:
                pose = [float(v) for v in p.group(1).split(",")]
            except ValueError:
                pass
        out.append({"type": int(t.group(1)), "reach": r.group(1) if r else None, "pose": pose, "line": line})
    return out


def parse_types(text):
    return sorted({int(v) for v in text.replace(" ", ",").split(",") if v.strip().isdigit()})


def save_shot(day_dir, n, jpeg, items, final, scene, on_tray, top, when=None):
    """Write <time>_<n>.jpg + .json. Returns the json path."""
    when = when or datetime.datetime.now()
    os.makedirs(day_dir, exist_ok=True)
    stem = "%s_%03d" % (when.strftime("%H%M%S"), n)
    img = None
    if jpeg:
        img = stem + ".jpg"
        with open(os.path.join(day_dir, img), "wb") as f:
            f.write(jpeg)
    meta = {
        "time": when.isoformat(timespec="seconds"),
        "image": img,
        "scene": scene,
        "truth": {"on_tray": [{"type": t, "tool": TYPE_TO_TOOL.get(t, "type%d" % t)} for t in on_tray],
                  "top": top},
        "eyes": {"final": final, "items": items},
    }
    path = os.path.join(day_dir, stem + ".json")
    save_json(path, meta)
    return path


class FakeRobot:
    """Dry run: answers LOCATE with two items, like the real robot's lines."""

    def __init__(self):
        self.sent = []

    def command(self, cmd, timeout=90, quiet=False):
        from robot_guard import is_allowed
        assert is_allowed(cmd), cmd
        self.sent.append(cmd)
        return True, "OK LOCATE items=2", ["ITEM type=1 reach=ok pose=p[0.1, -0.3, 0.008, 0, 0, 1.0]",
                                           "ITEM type=2 reach=ok pose=p[0.15, -0.25, 0.009, 0, 0, 0.5]"]

    def close(self):
        pass


class FakeCamera:
    def __init__(self, folder):
        from common import list_images
        self.files = list_images(folder)
        self.i = 0
        self.jpeg = None

    def grab(self, window=1.5, every=0.1):
        if not self.files:
            return False
        with open(self.files[self.i % len(self.files)], "rb") as f:
            self.jpeg = f.read()
        self.i += 1
        return True

    def latest(self):
        return (self.jpeg, self.i) if self.jpeg else (None, None)


def main(argv=None, inp=input):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--robot-ip", default=None)
    ap.add_argument("--out", default=RAW_DIR)
    ap.add_argument("--camera-url", default=EYES_URL)
    ap.add_argument("--fake", default="", help="dry run: pictures from this folder, no robot")
    a = ap.parse_args(argv)

    import advisor
    ip = a.robot_ip or advisor.read_env(os.path.join(TRAY, ".env")).get("ROBOT_IP", advisor.ROBOT_IP)
    if a.fake:
        robot, cam, ready = FakeRobot(), FakeCamera(a.fake), (lambda: True)
    else:
        from camera import CameraFeed
        cam = CameraFeed(a.camera_url)
        ready = lambda: advisor.robot_ready(ip)  # noqa: E731
        try:
            robot = advisor.Robot(ip, a.port or advisor.LISTEN_PORT)
        except advisor.PortBusy as e:
            print("[STOP] %s  (close the OR dashboard / advisor first)" % e)
            return 2
    day_dir = os.path.join(a.out, datetime.date.today().strftime("%Y%m%d"))
    n = len([f for f in os.listdir(day_dir) if f.endswith(".json")]) if os.path.isdir(day_dir) else 0
    scene = None
    print("Saving to %s   (scenes: a = apart, t = touching, o = overlap)" % day_dir)
    try:
        while True:
            key = inp("\nscene a/t/o%s, q = quit > " % (" (Enter = %s)" % SCENES[scene] if scene else "")).strip().lower()
            if key == "q":
                break
            if key in SCENES:
                scene = key
            elif key or not scene:
                print("type a, t or o")
                continue
            if not ready():
                continue
            ok, final, lines = robot.command("LOCATE", quiet=True)     # robot_guard inside: LOCATE only
            got = cam.grab()                                           # AFTER the reply, never during Eyes Locate
            jpeg, _ = cam.latest() if got else (None, None)
            items = parse_items(lines)
            seen = sorted({it["type"] for it in items})
            print("  robot: %s   Eyes saw types %s   picture: %s" % (final, seen or "none", "yes" if got else "NO"))
            if not got:
                print("  no real frame came (placeholder only) - the shot is saved without a picture; try again")
            t = inp("  on the tray, types (Enter = %s) > " % (",".join(map(str, seen)) or "none")).strip()
            on_tray = parse_types(t) if t else seen
            top = None
            if scene == "o":
                t = inp("  which type is ON TOP (Enter = skip) > ").strip()
                top = int(t) if t.isdigit() else None
            n += 1
            path = save_shot(day_dir, n, jpeg, items, final, SCENES[scene], on_tray, top)
            print("  saved %s" % os.path.basename(path))
    except KeyboardInterrupt:
        print("Ctrl+C")
    except (ConnectionError, TimeoutError, OSError) as e:
        print("[FAIL] link lost: %s - check the tablet" % e)
    finally:
        robot.close()
    print("%d shots in %s" % (n, day_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
