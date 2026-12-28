"""view_test.py - drive the arm between HOME and the fixed view poses A / B2 / C (robot script v10, VIEW#n#) and take pictures.

    python -m or_dashboard.tools.view_test              DRY RUN (default): the moves and their predicted clearances. Sends nothing.
    python -m or_dashboard.tools.view_test --live       the session: close the dashboard first, then press Play on test.urp.
                                                        SPACE in that window = STOP (and the session takes no more moves).
    python -m or_dashboard.tools.view_test --send move A            to the running session: move A | B2 | C | HOME
    python -m or_dashboard.tools.view_test --send stoptest A        move, and send STOP half way (an expected stop)
    python -m or_dashboard.tools.view_test --send spacetest A       move; YOU press SPACE in the window (an expected stop)
    python -m or_dashboard.tools.view_test --send hbtest A          move, and stop the heartbeat early: the robot must stop by itself
    python -m or_dashboard.tools.view_test --send plan A            read only: the speed slider and how long the move should take
    python -m or_dashboard.tools.view_test --send view on|off       at TRAY (= pose C): the "position the tray" page. No moves while open.
    python -m or_dashboard.tools.view_test --send capture NAME      10 still colour + depth pictures
    python -m or_dashboard.tools.view_test --send batch A,HOME,...  at most 12 moves, pictures at every view pose
    python -m or_dashboard.tools.view_test --send status | stop | quit

The arm moves ONLY by HOME and VIEW#n# through the robot link and robot_guard (no joints and no URScript are ever sent).
Any ERR, unexpected joint value, lost link or STOP ends the session: no more moves, no retry.
"""
import argparse
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time

import numpy as np

from .. import paths, viewpose as V
from robot.tcp_offset import ALPHA, A, D, flange_pose

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "robot", "versions", "v10", "setup.script")
OUT = os.path.join(paths.DATA_DIR, "reports", "tray_pose", "visits")
CONTROL_PORT = 8095                     # 127.0.0.1 only
POSES = ("HOME", "A", "B2", "C")        # VIEW#1# = A, VIEW#2# = B2, VIEW#3# = C
TRAY = "C"                              # the pose chosen on 28 Dec 2026


def pose_name(word):
    word = str(word).upper()
    return TRAY if word == "TRAY" else word
NEAR_DEG, ARRIVED_DEG = 1.0, 0.1
STALE_S = 1.0
BATCH_MAX = 12
SCRIPT_SPEED, SCRIPT_ACC = 0.3, 0.3     # rad/s, rad/s^2: the joint move of HOME and VIEW (setup.script), before the speed slider
RIM_ABOVE_TABLE_MM = 58.0               # measured 28 Dec (data/reports/tray_pose)


# ------------------------------------------------------------------------------------------------ the poses and their clearances
def poses(script=SCRIPT, capture=paths.CAPTURE_POSE):
    """{"HOME": deg, "A": deg, "B2": deg, "C": deg}: the view poses from the robot script itself, HOME from capture_pose.json."""
    with open(capture, encoding="utf-8") as f:
        out = {"HOME": [float(v) for v in json.load(f)["joints_deg"]]}
    with open(script, encoding="utf-8") as f:
        text = f.read()
    for n, name in enumerate(POSES[1:], 1):
        m = re.search(r"^global VIEW_Q%d\s*=\s*\[([^\]]*)\]" % n, text, re.M)
        out[name] = [math.degrees(float(v)) for v in m.group(1).split(",")]
    return out


def _frames(q):
    T, out = np.eye(4), [np.zeros(3)]
    for i in range(6):
        ct, st, ca, sa = math.cos(q[i]), math.sin(q[i]), math.cos(ALPHA[i]), math.sin(ALPHA[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct], [st, ct * ca, -ct * sa, A[i] * st], [0, sa, ca, D[i]], [0, 0, 0, 1]])
        out.append(T[:3, 3] * 1000.0)
    return out


def _seg(p, a, b):
    t = np.clip((p - a) @ (b - a) / max(1e-9, (b - a) @ (b - a)), 0, 1)
    return float(np.linalg.norm(p - a - t * (b - a)))


def clearance(a_deg, b_deg, T_fc, table_z, steps=60):
    """Smallest distances (mm) along the joint move a -> b, with a ROUGH model: generous spheres for gripper and camera, thick
    capsules for the arm. The cable and the real D415 mount are not in it."""
    a, b = np.radians(a_deg), np.radians(b_deg)
    out = {"tcp over table": 1e9, "tool over rim": 1e9, "tool-forearm": 1e9, "tool-upper arm": 1e9, "tool-base": 1e9}
    for t in np.linspace(0.0, 1.0, steps + 1):
        q = a + (b - a) * t
        F = flange_pose(q).copy()
        F[:3, 3] *= 1000.0
        R, p = F[:3, :3], F[:3, 3]
        balls = [(p + R @ np.array([0, 0, z]), r) for z, r in ((30, 60), (80, 60), (130, 60), (165, 50), (195, 25))]
        cam = F @ T_fc
        balls += [(cam[:3, 3] + cam[:3, 0] * s - cam[:3, 2] * 15, 30) for s in (-55, 0, 40)]
        f = _frames(q)
        links = (("tool-base", np.zeros(3), np.array([0.0, 0, 150]), 70), ("tool-upper arm", f[1], f[2], 110), ("tool-forearm", f[2], f[3], 75))
        for name, u, v, rad in links:
            out[name] = min(out[name], min(_seg(c, u, v) - r - rad for c, r in balls))
        out["tool over rim"] = min(out["tool over rim"], min(c[2] - r for c, r in balls) - table_z - RIM_ABOVE_TABLE_MM)
        out["tcp over table"] = min(out["tcp over table"], float((F @ np.array([25.0, 0, 200.0, 1.0]))[2]) - table_z)
    return {k: int(round(v)) for k, v in out.items()}


def dry_run(say=print):
    with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
        he = json.load(f)
    T_fc, tz, q = V.flange_cam(he), float(he["table_z_mm"]), poses()
    say("DRY RUN - nothing is sent. Predicted smallest distances in mm along each move (rough model; the robot itself checks TCP >= 200):")
    for a, b in (("HOME", "A"), ("HOME", "B2"), ("HOME", "C"), ("A", "B2"), ("A", "C"), ("B2", "C")):
        say("  %-4s <-> %-3s %s" % (a, b, "  ".join("%s %d" % kv for kv in clearance(q[a], q[b], T_fc, tz).items())))
    for name in POSES:
        say("  %-4s joints %s  <- %s" % (name, [round(v, 2) for v in q[name]], "HOME" if name == "HOME" else "VIEW#%d#" % POSES.index(name)))


def read_slider(ip, port=30004, timeout=3.0):
    """The tablet's speed slider as 0..1 (an RTDE output, read only), or None."""
    from robot.robot_guard import guarded_rtde_send
    from robot.tcp_offset import _rtde_expect, _rtde_packet
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            guarded_rtde_send(s, 86, struct.pack(">H", 2))
            _rtde_expect(s, 86, timeout)
            guarded_rtde_send(s, 79, struct.pack(">d", 10.0) + b"target_speed_fraction")
            if b"DOUBLE" not in _rtde_expect(s, 79, timeout):
                return None
            guarded_rtde_send(s, 83)
            _rtde_expect(s, 83, timeout)
            while True:
                ptype, payload = _rtde_packet(s, timeout)
                if ptype == 85:
                    return struct.unpack(">d", payload[1:9])[0]
    except Exception:                                              # noqa: BLE001  (only information for the operator)
        return None


def seconds_for(a_deg, b_deg, slider):
    """About how long the joint move a -> b takes at the script's speed and acceleration, scaled by the slider (None if unknown)."""
    d = math.radians(max(abs(x - y) for x, y in zip(a_deg, b_deg)))
    t = d / SCRIPT_SPEED + SCRIPT_SPEED / SCRIPT_ACC if d >= SCRIPT_SPEED ** 2 / SCRIPT_ACC else 2.0 * math.sqrt(d / SCRIPT_ACC)
    return None if not slider else round(t / slider, 1)


# ------------------------------------------------------------------------------------------------ the session
def near(q, p, tol):
    return q is not None and max(abs(a - b) for a, b in zip(q, p)) <= tol


def on_home_path(q, pose_table, tol=NEAR_DEG):
    """True when q lies on the joint path HOME <-> A, B2 or C (every joint within tol of one point of it): where a stopped move leaves the
    arm (movej runs all joints together)."""
    if q is None:
        return False
    home = np.array(pose_table["HOME"])
    steps = np.linspace(0.0, 1.0, 2001)[:, None]
    return any(float(np.abs(home + steps * (np.array(pose_table[n]) - home) - np.array(q)).max(axis=1).min()) <= tol for n in POSES[1:])


class Session:
    """One lab session. link: RobotLink, stop: StopChannel, joints(): (six joints in deg, age in s) or None, camera: newest frames."""

    def __init__(self, link, stop, joints, pose_table, camera=None, out=OUT, log=print, sample=None, slider=lambda: None):
        self.link, self.stop_ch, self.joints, self.poses = link, stop, joints, pose_table
        self.camera, self.out, self.log, self.sample = camera, out, log, sample
        self.locked = ""                  # why no more moves are allowed ("" = allowed)
        self.expect = None                # the joints the arm must be at before the next move (None: not known yet)
        self.after_stoptest = False
        self.moving = threading.Lock()
        self.slider = slider
        self.space_armed, self.space_used = False, False
        self.muted = False                 # the heartbeat test only
        self.viewer, self.view_setup = None, None            # the tray view; view_setup = (T_flange_cam, table_z)
        real_send = stop.send
        stop.send = lambda word, quiet=False: False if (word == "HB" and self.muted) else real_send(word, quiet=quiet)

    def lock(self, why):
        if not self.locked:
            self.locked = why
            self.log("SESSION ENDED: %s. No more moves." % why)

    def stop(self, why="STOP"):
        sent = self.stop_ch.send("STOP")
        if why == "SPACE pressed" and self.space_armed:           # the Space test asked for exactly this
            self.space_used = True
            return {"ok": sent, "stop_sent": sent}
        self.lock(why)
        return {"ok": sent, "stop_sent": sent}

    def now(self):
        got = self.joints()
        if got is None or got[1] > STALE_S:
            return None
        return got[0]

    def where(self, q=None):
        q = self.now() if q is None else q
        return next((n for n in POSES if near(q, self.poses[n], NEAR_DEG)), None)

    def status(self):
        q = self.now()
        return {"ok": True, "at": self.where(q), "joints_deg": None if q is None else [round(v, 3) for v in q], "locked": self.locked,
                "robot_linked": self.link.conn is not None, "stop_channel": self.stop_ch.connected(), "script": self.link.version,
                "moving": self.moving.locked(), "slider_percent": self.percent(), "view_open": self.viewer is not None}

    def percent(self):
        s = self.slider()
        return None if s is None else round(100.0 * s)

    def plan(self, to):
        """Read only: what a move to `to` would be."""
        to, q = pose_name(to), self.now()
        if to not in POSES or q is None:
            return {"ok": False, "error": "unknown pose or no joint reading"}
        s = self.slider()
        return {"ok": True, "from": self.where(q) or [round(v, 2) for v in q], "to": to, "slider_percent": self.percent(),
                "about_seconds": seconds_for(q, self.poses[to], s), "seconds_at_100": seconds_for(q, self.poses[to], 1.0)}

    def not_ready(self, to):
        if self.locked:
            return "the session has ended (%s)" % self.locked
        if to not in POSES:
            return "unknown pose %r" % to
        if self.link.conn is None or not self.stop_ch.connected():
            return "the robot is not connected (press Play on test.urp)"
        if "-safestop" not in (self.link.version or ""):          # the v10 with the fixed STOP routine, no other
            return "the robot script is %s: VIEW needs v10 with the STOP fix" % (self.link.version or "unknown")
        q = self.now()
        if q is None:
            return "no fresh joint reading from the robot"
        if self.expect is not None and not near(q, self.expect, NEAR_DEG):
            self.lock("unexpected joint value: %s" % [round(v, 2) for v in q])
            return self.locked
        first_home = to == "HOME" and self.expect is None and on_home_path(q, self.poses)      # the session's first move only
        if self.where(q) is None and not (to == "HOME" and self.after_stoptest) and not first_home:
            return "the arm is not at HOME or a view pose: %s" % [round(v, 2) for v in q]
        return ""

    def move(self, to, stoptest=False, spacetest=False, hbtest=False):
        to = pose_name(to)
        if self.viewer is not None:
            return {"ok": False, "error": "the tray view is open (a person is at the tray): close it first, --send view off"}
        if not self.moving.acquire(blocking=False):
            return {"ok": False, "error": "the arm is already moving"}
        try:
            why = self.not_ready(to)
            if why:
                return {"ok": False, "error": why}
            test = stoptest or spacetest or hbtest
            if test and to == "HOME":
                return {"ok": False, "error": "the STOP tests are made on a move to a view pose"}
            start, target = self.now(), self.poses[to]
            cmd = "HOME" if to == "HOME" else "VIEW#%d#" % POSES.index(to)
            done, planned = threading.Event(), []
            self.space_armed, self.space_used = spacetest, False
            if stoptest:
                threading.Thread(target=self._when, args=(0.5, lambda: self.stop_ch.send("STOP"), start, target, done, planned), daemon=True).start()
            if hbtest:                                    # early, because the robot needs about 2 s to notice the silence
                threading.Thread(target=self._when, args=(0.1, self._mute, start, target, done, planned), daemon=True).start()
            slider = self.percent()
            self.log("-> %s%s, speed slider %s %%" % (cmd, " (STOP test)" if test else "", slider))
            ok, reply = self.link.motion(cmd, timeout=15.0, first_reply_timeout=8.0, keepalive=2.0)
            done.set()
            self.space_armed, self.muted = False, False          # the heartbeat starts again
            time.sleep(1.0 if hbtest else 0.3)
            end = self.now()
            res = {"ok": ok, "to": to, "command": cmd, "reply": reply, "slider_percent": slider,
                   "joints_deg": None if end is None else [round(v, 3) for v in end]}
            how = "STOP sent half way" if stoptest and planned else "SPACE" if self.space_used else "heartbeat stopped" if hbtest and planned else ""
            if test and not ok and reply.startswith("ERR VIEW stopped") and how and end is not None and not self.locked:
                self.expect, self.after_stoptest = end, True
                k = int(np.argmax(np.abs(np.subtract(target, start))))
                res.update(ok=True, stopped_by=how, percent_of_the_way=round(100.0 * (end[k] - start[k]) / (target[k] - start[k])))
                return res
            if stoptest or hbtest or (spacetest and self.space_used):
                self.stop_ch.send("STOP")
                self.lock("the STOP test did not end as expected: %s" % reply)
            elif not ok:
                if "no answer" in reply or "no reply" in reply or "link lost" in reply:
                    self.stop_ch.send("STOP")
                self.lock(reply)
            elif end is None:
                self.lock("lost the joint reading")
            elif not near(end, target, ARRIVED_DEG):
                self.lock("unexpected joint value after %s: %s" % (cmd, [round(v, 3) for v in end]))
            else:
                self.expect, self.after_stoptest = end, False
                res["off_deg"] = round(max(abs(a - b) for a, b in zip(end, target)), 3)
                if spacetest:
                    res["note"] = "no SPACE came: the move finished, the Space test is NOT done"
            res["ok"] = not self.locked
            res["locked"] = self.locked
            return res
        finally:
            self.moving.release()

    def _mute(self):
        self.muted = True

    def _when(self, part, act, start, target, done, planned):
        """Run `act` once the arm has covered `part` of the way (on the joint that moves most)."""
        travel = [t - s for s, t in zip(start, target)]
        k = int(np.argmax(np.abs(travel)))
        while not done.wait(0.02):
            q = self.now()
            if q is not None and abs(q[k] - start[k]) >= part * abs(travel[k]):
                planned.append(True)
                act()
                return

    def view(self, word, port=None):
        """Open or close the "position the tray" page. Only at TRAY, only while nothing moves; no move while it is open."""
        from . import tray_view as TV
        if word == "off":
            viewer, self.viewer = self.viewer, None
            if viewer is not None:
                viewer.close()
            return {"ok": True, "view_open": False}
        if word != "on":
            return {"ok": False, "error": "view on | off"}
        if self.viewer is not None:
            return {"ok": True, "view_open": True, "url": "http://127.0.0.1:%d/" % self.viewer.port}
        if self.camera is None or self.sample is None or self.view_setup is None:
            return {"ok": False, "error": "no camera or calibration in this session"}
        if self.moving.locked():
            return {"ok": False, "error": "the arm is moving"}
        if self.where() != TRAY:
            return {"ok": False, "error": "the tray view is only for the TRAY pose (the arm is at %s)" % self.where()}
        T_fc, table_z = self.view_setup

        def source():
            f, s = self.camera.newest(), self.sample()
            if f is None or s is None:
                return None
            T = V.flange_matrix(s["tcp"], s["offset"]) @ T_fc
            return f.color, TV.analyze(f.color, f.depth_mm, T, f.intr, table_z)

        self.viewer = TV.ViewServer(source, TV.PORT if port is None else port)
        return {"ok": True, "view_open": True, "url": "http://127.0.0.1:%d/" % self.viewer.port}

    def tray_info(self):
        """What the view says right now (for the chat), or None."""
        from . import tray_view as TV
        if self.viewer is None:
            return None
        got = self.viewer.source()
        if got is None:
            return None
        info = got[1]
        return {"ok": True, "tray_ok": info["ok"], "margins_mm": info.get("margins"), "cut": info.get("cut"), "tilt_deg": info.get("tilt_deg"),
                "advice": TV.advice(info)}

    def capture(self, name, n=10):
        if self.camera is None:
            return {"ok": False, "error": "no camera in this session"}
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", str(name)):
            return {"ok": False, "error": "bad name"}
        folder = os.path.join(self.out, str(name))
        if os.path.exists(os.path.join(folder, "meta.json")):
            return {"ok": False, "error": "%s already has pictures" % name}
        os.makedirs(folder, exist_ok=True)
        import cv2
        time.sleep(1.0)                                    # the temporal depth filter forgets the move
        seq, meta, intr = self.camera.newest().seq, [], None
        for k in range(n):
            f = self.camera.wait_new(seq + 8, timeout=10.0)
            s = self.sample() if self.sample else None
            if f is None or s is None:
                return {"ok": False, "error": "no picture or no robot reading"}
            seq, intr = f.seq, f.intr
            cv2.imwrite(os.path.join(folder, "color_%02d.png" % k), f.color)
            cv2.imwrite(os.path.join(folder, "depth_%02d.png" % k), f.depth_mm)
            meta.append({"k": k, "t": f.t, "q_deg": [math.degrees(v) for v in s["q"]], "qd_max": max(abs(v) for v in s["qd"]),
                         "tcp": s["tcp"], "offset": s["offset"]})
        with open(os.path.join(folder, "meta.json"), "w", encoding="utf-8") as fh:
            json.dump({"intrinsics": intr, "frames": meta}, fh, indent=1)
        return {"ok": True, "folder": folder, "frames": n}

    def batch(self, moves, say):
        moves = [m.strip().upper() for m in moves]
        if not 0 < len(moves) <= BATCH_MAX:
            return {"ok": False, "error": "a batch has 1 to %d moves" % BATCH_MAX}
        if any(m not in POSES for m in moves) or any((m == "HOME") != (i % 2 == 1) for i, m in enumerate(moves)) or moves[-1] != "HOME":
            return {"ok": False, "error": "a batch goes view pose, HOME, view pose, HOME ... and ends at HOME"}
        if self.where() != "HOME":
            return {"ok": False, "error": "a batch starts at HOME"}
        seen = {}
        for i, to in enumerate(moves):
            res = self.move(to)
            say(res)
            if not res["ok"]:
                return {"ok": False, "error": "stopped at move %d (%s): %s" % (i + 1, to, res.get("error") or res.get("locked"))}
            if to != "HOME":
                seen[to] = seen.get(to, 0) + 1
                k = seen[to]
                while os.path.exists(os.path.join(self.out, "%s_%d" % (to, k), "meta.json")):
                    k += 1
                got = self.capture("%s_%d" % (to, k))
                say(got)
                if not got["ok"]:
                    self.lock(got["error"])
                    return {"ok": False, "error": got["error"]}
        return {"ok": True, "moves": len(moves)}


# ------------------------------------------------------------------------------------------------ the control socket (this PC only)
def serve(session, port=CONTROL_PORT, quit_evt=None):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", port))
    srv.listen(4)

    def handle(conn):
        with conn, conn.makefile("rw", encoding="utf-8") as f:
            def say(obj):
                try:
                    f.write(json.dumps(obj) + "\n")
                    f.flush()
                except OSError:
                    pass
            try:
                words = json.loads(f.readline())
                what, args = words[0], words[1:]
                if what == "status":
                    out = session.status()
                elif what == "stop":
                    out = session.stop("STOP from the chat")
                elif what in ("move", "stoptest", "spacetest", "hbtest"):
                    out = session.move(args[0], stoptest=what == "stoptest", spacetest=what == "spacetest", hbtest=what == "hbtest")
                elif what == "plan":
                    out = session.plan(args[0])
                elif what == "view":
                    if args[0] == "info":
                        out = session.tray_info() or {"ok": False, "error": "the view is not open"}
                    else:
                        out = session.view(args[0])
                        if out.get("url"):
                            import webbrowser
                            webbrowser.open(out["url"])
                elif what == "capture":
                    out = session.capture(args[0])
                elif what == "batch":
                    out = session.batch(args[0].split(","), say)
                elif what == "quit":
                    out = {"ok": True}
                    quit_evt.set()
                else:
                    out = {"ok": False, "error": "unknown word"}
            except Exception as e:                                # noqa: BLE001  (whatever it was: stop the arm)
                session.stop("error in the tool: %s" % e)
                out = {"ok": False, "error": str(e)}
            session.log(json.dumps(out))
            say(out)

    def accept():
        while True:
            try:
                conn, _ = srv.accept()
            except OSError:
                return
            threading.Thread(target=handle, args=(conn,), daemon=True).start()

    threading.Thread(target=accept, daemon=True, name="view-test-control").start()
    return srv


def send(words, port=CONTROL_PORT):
    with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
        s.settimeout(900)
        f = s.makefile("rw", encoding="utf-8")
        f.write(json.dumps(words) + "\n")
        f.flush()
        ok = False
        for line in f:
            print(line.strip())
            ok = json.loads(line).get("ok", False)
    return 0 if ok else 1


def live(robot_ip):
    from ..arm_move import STOP_PORT, StopChannel
    from ..camera.rtde_pose import RtdePose
    from ..camera.usb_camera import UsbCamera
    from ..robot_link import RobotLink
    say = lambda s: print(time.strftime("%H:%M:%S ") + str(s), flush=True)          # noqa: E731
    link = RobotLink(robot_ip, log=say)
    stop = StopChannel(robot_ip, port=STOP_PORT, log=say)
    if link.port_error or stop.error:
        print("NOT STARTED: close the dashboard first (%s %s)" % (link.port_error, stop.error))
        return 1
    pose = RtdePose(robot_ip, log=say).start()
    cam = UsbCamera(say=lambda s: print(" ", s), mode="color-depth", fps=30, depth_min=0.15, depth_max=1.5)
    cam.open()

    def joints():
        s = pose.latest_sample()
        return None if s is None else ([math.degrees(v) for v in s["q"]], time.time() - s["t"])

    session = Session(link.start(), stop.start(), joints, poses(), camera=cam, log=say, sample=pose.latest_sample,
                      slider=lambda: read_slider(robot_ip))
    with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
        doc = json.load(f)
    session.view_setup = (V.flange_cam(doc), float(doc["table_z_mm"]))
    quit_evt = threading.Event()
    srv = serve(session, quit_evt=quit_evt)
    print("\n  view_test session, LIVE. SPACE = STOP. Press Play on test.urp now. Keep this window in front while the arm moves.\n")
    try:
        import msvcrt
        was = (False, False)
        while not quit_evt.is_set():
            if msvcrt.kbhit() and msvcrt.getwch() == " ":
                session.stop("SPACE pressed")
            linked = (link.conn is not None, stop.connected())
            if was == (True, True) and linked != (True, True):
                session.lock("lost the link to the robot")
            was = linked
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        if session.moving.locked():
            session.stop("the tool is closing")
            time.sleep(0.5)
        session.view("off")
        srv.close()
        link.close()
        stop.close()
        pose.close()
        cam.close()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.tools.view_test")
    ap.add_argument("--live", action="store_true", help="start the session that can MOVE THE ARM (default: dry run)")
    ap.add_argument("--send", nargs="+", metavar="WORD", help="a command for the running session")
    ap.add_argument("--robot-ip", default="192.168.1.2")
    a = ap.parse_args(argv)
    if a.send:
        return send(a.send)
    if a.live:
        return live(a.robot_ip)
    dry_run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
