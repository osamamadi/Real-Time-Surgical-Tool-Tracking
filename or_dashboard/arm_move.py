"""arm_move.py - click on the main page's picture -> the arm goes ABOVE that spot, or PICKS the tool there (robot script v9). THIS MOVES THE ARM.

What the PC does (and what it never does):
    click -> pixel -> camera XYZ (the /calib depth rule: median of a 5x5 window over 10 fresh pictures, no left strip, >= 80 % valid)
          -> base X, Y through data/calib/hand_eye.json  -> "MOVEABOVE#x#y#"  (whole mm, XY ONLY: the robot picks z and orientation)
    plan()    computes and shows the target; sends nothing.
    go()      only after the 3 s countdown, and only if the arm still stands at the capture pose with a fresh picture; sends MOVEABOVE.
    lower()   LOWER, only after the robot answered OK MOVEABOVE.     home()  HOME (never touches the gripper).
    A click on a DETECTED TOOL plans a PICK instead: the grasp point inside its mask (grasp.py), the fixed jaw line, a warning when the tool
          lies along the jaws; go() sends "PICK#x#y#dz#". place() puts the object back (PLACE); gripper() is Open / Close (RELEASE / GRIP).
    stop()    <STOP> on its OWN socket (PC port 50008, robot script v9 connects to it), always allowed, never queued behind a move.
    DRY-RUN is ON at every start: everything is computed and shown, nothing is sent (except STOP, which is harmless).

The limits are ALSO on the robot (setup.script, made from the same hand_eye.json by robot/motion_constants.py): the PC refuses first,
the robot refuses again. The tablet's e-stop is the real safety stop.
"""
import json
import math
import os
import secrets
import socket
import threading
import time

import numpy as np

from robot.motion_constants import ConstantsError, constants
from robot.ports import PortBusy, listen
from robot.robot_guard import SafetyViolation, guarded_stop_send

import re

from . import calib as C
from . import grasp as G
from . import grasp_orientation as O
from . import grasp_point as GP
from . import reach as R
from .camera.pose_gate import joint_diff

STOP_PORT = 50008
COUNTDOWN_S = 3.0                # the target is shown this long, with Cancel, before anything is sent
PLAN_TTL_S = 30.0                # a plan nobody confirmed is forgotten after this
FRESH_S = 2.0                    # camera alive = the newest picture is younger than this. (The table is static and the target is computed at click time:
                                 # what matters at send time is that the arm STILL stands at the capture pose, not that the picture is a few 100 ms old.)
NO_REPLY_S = 5.0                 # the robot says nothing at all after a command (not even STEP): the page goes back to idle and STOP is sent
MOVE_SILENCE_S = 30.0            # a move may take as long as it takes (low speed slider); the robot must not be silent longer than this
HB_EVERY_S = 0.25                # heartbeat on the stop channel: the robot stops a move when it goes silent
NEEDS_SCRIPT = "-move"           # the robot's PING answer must carry this (script v9): older scripts cannot do any of this
NEEDS_PICK = "-pick"             # ... and this for PICK / PLACE
DZ_DEFAULT_MM, DZ_MIN_MM, DZ_MAX_MM = 10, 3, 60     # grasp height above TABLE_Z (the robot clamps to the same range)
SAME_POSE_DEG = 0.01


class ArmError(ValueError):
    pass


# ---------------------------------------------------------------------------------------------------------------- the math
def load_limits(path, capture):
    """data/calib/hand_eye.json -> everything a move needs, or ArmError. Only hand_eye.json counts (the old file has no table
    height, no reference orientation and no tilt check)."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            doc = json.load(f)
    except (OSError, ValueError) as e:
        raise ArmError("no usable calibration: %s (%s)" % (os.path.basename(path), e.__class__.__name__))
    try:
        T = np.array(doc["T_base_cam"], float)
        if T.shape != (4, 4):
            raise ValueError("T_base_cam is not 4x4")
        k = constants(doc)
        cap = doc["capture_pose"]["joints_deg"]
    except (KeyError, TypeError, ValueError, ConstantsError) as e:
        raise ArmError("hand_eye.json is not complete: %s" % e)
    try:
        same = max(abs(a - b) for a, b in zip(cap, capture["joints_deg"])) <= SAME_POSE_DEG
    except (KeyError, TypeError, ValueError):
        same = False
    if not same:
        raise ArmError("hand_eye.json was made at another capture pose than the one saved now")
    b = k["box_m"]
    return {"T": T, "table_z_mm": k["table_z_m"] * 1000.0, "ref_rotvec": k["ref_rotvec"], "saved": doc.get("saved"),
            "box_mm": {"x_lo": b["x_lo"] * 1000.0, "x_hi": b["x_hi"] * 1000.0, "y_lo": b["y_lo"] * 1000.0, "y_hi": b["y_hi"] * 1000.0},
            "n_points": doc.get("n_points"), "max_mm": doc.get("max_mm")}


def base_xy(depths, intr, u, v, T):
    """Pixel (u, v) of the colour picture -> (base [x, y, z] mm, camera [x, y, z] mm, depth facts). `depths`: a list of depth
    pictures (the window of each is pooled). Same rule as /calib (calib.camera_point): refuses the left no-depth strip, an edge,
    and a window with < 80 % valid depth."""
    cam_xyz, facts = C.camera_point(depths, intr, u, v)
    base = T[:3, :3] @ np.array(cam_xyz) + T[:3, 3]
    return [float(x) for x in base], [float(x) for x in cam_xyz], facts


def check_xy(x_mm, y_mm, limits):
    """"" if the (whole-mm) target is inside the allowed box, else why not. The robot checks the same box again."""
    b = limits["box_mm"]
    if not (b["x_lo"] <= x_mm <= b["x_hi"] and b["y_lo"] <= y_mm <= b["y_hi"]):
        return ("target x %d, y %d mm is outside the allowed area (x %.1f ... %.1f, y %.1f ... %.1f mm)"
                % (x_mm, y_mm, b["x_lo"], b["x_hi"], b["y_lo"], b["y_hi"]))
    return ""


def command_xy(x_mm, y_mm):
    return "MOVEABOVE#%d#%d#" % (int(x_mm), int(y_mm))


# ------------------------------------------------------------------------------------------------------------ stop channel
class StopChannel:
    """PC port 50008: the robot (script v9) connects here once at Play. The PC sends `<HB>` every 0.25 s (without it the robot stops a
    move and refuses new ones) and `<STOP>` on demand; the robot answers `STOPPED`. Only robot_guard.guarded_stop_send writes."""

    def __init__(self, robot_ip, port=STOP_PORT, bind="0.0.0.0", log=print, hb_every=HB_EVERY_S):
        self.robot_ip, self.port, self.log, self.hb_every = robot_ip, port, log, hb_every
        self.conn, self.error = None, ""
        self.io = threading.Lock()
        self.stop_evt = threading.Event()
        self.last_stopped = 0.0
        self.hb_sent, self.hb_last, self.hb_max_gap = 0, 0.0, 0.0       # heartbeats actually sent, when the last one left, longest gap since mark()
        self.srv = None
        try:
            self.srv = listen(port, bind)
            self.srv.settimeout(0.5)
        except PortBusy as e:
            self.error = str(e)
            self.log("stop channel: " + self.error)

    def start(self):
        if self.srv is not None:
            threading.Thread(target=self._accept, daemon=True, name="stop-accept").start()
            threading.Thread(target=self._beat, daemon=True, name="stop-heartbeat").start()
        return self

    def connected(self):
        return self.conn is not None

    def _drop(self):
        with self.io:
            if self.conn is not None:
                try:
                    self.conn.close()
                except OSError:
                    pass
            self.conn = None

    def _accept(self):
        while not self.stop_evt.is_set():
            try:
                conn, addr = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            if addr[0] != self.robot_ip:
                self.log("stop channel: refused a connection from %s (not the robot)" % addr[0])
                conn.close()
                continue
            self._drop()
            with self.io:
                self.conn = conn
            self.log("stop channel: the robot connected")
            threading.Thread(target=self._read, args=(conn,), daemon=True, name="stop-read").start()

    def _read(self, conn):
        buf = b""
        conn.settimeout(1.0)
        while not self.stop_evt.is_set() and self.conn is conn:
            try:
                chunk = conn.recv(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").strip()
                self.log("stop channel <- " + text)
                if text.startswith("STOPPED"):
                    self.last_stopped = time.time()
        if self.conn is conn:
            self.log("stop channel: the robot disconnected")
            self._drop()

    def _beat(self):
        while not self.stop_evt.wait(self.hb_every):
            if self.send("HB", quiet=True):
                now = time.time()
                if self.hb_last:
                    self.hb_max_gap = max(self.hb_max_gap, now - self.hb_last)
                self.hb_last = now
                self.hb_sent += 1

    def mark(self):
        """A snapshot to diff against later (heartbeats sent so far); resets the longest-gap figure."""
        self.hb_max_gap = 0.0
        return {"hb_sent": self.hb_sent, "time": time.time()}

    def since(self, mark):
        """What the PC side did since mark(): heartbeats sent, the longest gap between two, whether the channel is still up."""
        return {"connected": self.connected(), "hb_sent": self.hb_sent - mark["hb_sent"], "seconds": round(time.time() - mark["time"], 1),
                "longest_gap_s": round(self.hb_max_gap, 2), "last_hb_age_s": round(time.time() - self.hb_last, 2) if self.hb_last else None}

    def send(self, word, quiet=False):
        """-> True if the word left this PC."""
        with self.io:
            conn = self.conn
            if conn is None:
                return False
            try:
                guarded_stop_send(conn, word)
                return True
            except SafetyViolation:
                raise
            except OSError as e:
                if not quiet:
                    self.log("stop channel: send failed (%s)" % e)
                self.conn = None
                try:
                    conn.close()
                except OSError:
                    pass
                return False

    def close(self):
        self.stop_evt.set()
        self._drop()
        if self.srv is not None:
            try:
                self.srv.close()
            except OSError:
                pass


# ------------------------------------------------------------------------------------------------------------------ the app
class ArmMove:
    def __init__(self, cam, capture, hand_eye_path, robot=None, stop_channel=None, log=print, log_path=None, clock=time.time,
                 countdown_s=COUNTDOWN_S, reach_path=None, tools=None, grasp_path=None):
        """cam: the pose-gated camera. robot: RobotLink or None (None = dry-run only). stop_channel: StopChannel or None.
        tools: () -> the detections the page shows, with their masks (None: every click is a plain move)."""
        self.cam, self.capture, self.path = cam, capture, hand_eye_path
        self.robot, self.stop_ch = robot, stop_channel
        self.log, self.log_path, self.clock, self.countdown_s = log, log_path, clock, countdown_s
        self.lock = threading.RLock()
        self.dry_run = True                       # ALWAYS on at start
        self.plan_ = None
        self.moving = None
        self.can_lower = False
        self.last = None
        self._lim = (None, None, None)            # (mtime key, limits, error)
        self.reach_path = reach_path or os.path.join(os.path.dirname(hand_eye_path), "reach_map.json")
        self._reach = (None, None, None)          # (key, map, shapes in picture pixels)
        self.tools = tools
        self.grasp_path = grasp_path or os.path.join(os.path.dirname(hand_eye_path), "grasp.json")
        self.orient_path = os.path.join(os.path.dirname(hand_eye_path), "orientation.json")     # {"rotate": true} turns the jaws (default: only shown)
        self.held, self.dry_held = False, False   # an object is in the jaws (robot's word) / pretend, while rehearsing in dry-run
        self.grip = None                          # {"pos", "reply", "time"} of the last gripper move
        self.gripping = False                     # an Open / Close is running

    # -- helpers
    def _event(self, event, **kw):
        rec = dict(kw, event=event, time=C.now_iso(), dry_run=self.dry_run)
        self.log("arm: %s %s" % (event, json.dumps(kw, default=str)))
        if self.log_path:
            try:
                os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
                with open(self.log_path, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(rec, default=str) + "\n")
            except OSError:
                pass

    def limits(self):
        """-> (limits or None, error text). Re-read when the file changes."""
        try:
            st = os.stat(self.path)
            key = (st.st_mtime_ns, st.st_size)
        except OSError:
            key = None
        if self._lim[0] != key or key is None:
            try:
                self._lim = (key, load_limits(self.path, self.capture), "")
            except ArmError as e:
                self._lim = (key, None, str(e))
        return self._lim[1], self._lim[2]

    def not_ready(self, word=None):
        """Why a LIVE move (`word`: MOVEABOVE, PICK, ...) cannot be sent right now ([] = it can). Dry-run does not need any of this."""
        why = []
        lim, err = self.limits()
        if lim is None:
            why.append(err)
        if self.robot is None:
            why.append("started with --no-robot: no robot link")
            return why
        st = self.robot.state()
        if not st.get("linked"):
            why.append("the robot is not connected to this PC (press Play on test.urp)")
        elif st.get("playing") is False:
            why.append("the robot program is not playing")
        elif NEEDS_SCRIPT not in (st.get("script") or ""):
            why.append("the robot script is %s: click-to-move needs script v9 (deploy it first)" % (st.get("script") or "unknown"))
        elif word in ("PICK", "PLACE") and NEEDS_PICK not in (st.get("script") or ""):
            why.append("the robot script is %s: PICK / PLACE need the new v9 (deploy it first)" % (st.get("script") or "unknown"))
        if self.stop_ch is None or not self.stop_ch.connected():
            why.append("the STOP channel (port %d) is not connected: STOP would not reach the robot%s"
                       % (STOP_PORT, " (%s)" % self.stop_ch.error if self.stop_ch is not None and self.stop_ch.error else ""))
        return why

    def _gate_and_picture(self):
        """At the capture pose NOW, and the camera is alive (its newest picture younger than FRESH_S). The target is computed from a table that does not move."""
        st = self.cam.pose_status()
        if not st.get("at_pose"):
            raise ArmError("the arm is not at the capture pose (%s): click-to-move only works from there" % (st.get("reason") or "unknown"))
        f = self.cam.newest()
        if f is None:
            raise ArmError("no picture yet")
        alive = getattr(self.cam, "alive", None)
        if alive is not None and not alive():
            raise ArmError("the camera is not streaming")
        age = self.clock() - f.t
        if age > FRESH_S:
            raise ArmError("the camera has delivered no picture for %.1f s (limit %.0f s)" % (age, FRESH_S))
        return f

    # -- 1. plan: show the target, send nothing
    @staticmethod
    def _dz(dz_mm):
        if dz_mm is None or dz_mm == "":
            return DZ_DEFAULT_MM
        v = float(dz_mm)
        if v != int(v) or not DZ_MIN_MM <= v <= DZ_MAX_MM:
            raise ArmError("grasp height must be a whole number of mm from %d to %d" % (DZ_MIN_MM, DZ_MAX_MM))
        return int(v)

    def holding(self):
        return self.dry_held if self.dry_run else self.held

    def plan(self, u, v, source="click", dz_mm=None):
        """Show what a click means: a plain MOVEABOVE, or (on a detected tool) a PICK. Sends nothing."""
        with self.lock:
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving: STOP it or wait")
            lim, err = self.limits()
            if lim is None:
                raise ArmError(err)
            f = self._gate_and_picture()
            h, w = f.depth_mm.shape if f.depth_mm is not None else (480, 640)
            if not (0 <= u < w and 0 <= v < h):
                raise ArmError("that is outside the picture")
        dets = self.tools() if self.tools else []
        det = G.tool_at(dets, u, v)
        cfg, cfg_err = G.settings(self.grasp_path)
        try:
            jaw = G.jaw_direction(lim["ref_rotvec"], cfg["jaw_axis"])
        except ValueError as e:
            raise ArmError(str(e))
        intr = dict(f.intr)
        extra = {"kind": "move"}
        warnings = [cfg_err] if cfg_err else []
        ocfg, oerr = O.settings(self.orient_path)
        if oerr:
            warnings.append(oerr)
        ax = O.tool_axis(det.mask, lim["T"], intr, lim["table_z_mm"]) if det is not None else None         # the tool's long axis (base frame)
        jaw_grasp = O.target_jaw(lim["ref_rotvec"], cfg["jaw_axis"], ax) if (ax is not None and ocfg["rotate"]) else None   # None: the fixed REF jaw line
        refused = ""
        if det is not None:                                        # PICK: the grasp point inside the mask, across the jaw line
            dz = self._dz(dz_mm)
            if self.holding():
                raise ArmError("something is held: Place back or Open first")
            ys, xs = det.mask.nonzero()
            cu, cv = float(xs.mean()), float(ys.mean())
            jpx, ppm = G.jaw_in_picture(cu, cv, lim["T"], intr, lim["table_z_mm"], jaw if jaw_grasp is None else jaw_grasp)
            g = G.grasp_point(det.mask, jpx, ppm, cfg["min_width_mm"], cfg["max_width_mm"])
            extra = {"kind": "pick", "class": det.class_name, "score": round(float(det.score), 2), "dz_mm": dz}
            ring = None
            if GP.handles(det.class_name):                         # ring tools (scissors_small / _large): the class-specific point; every other class keeps G.grasp_point
                ring = GP.select(det.class_name, det.mask, getattr(f, "color", None), jpx, ppm, GP.obstacles_for(det, dets),
                                 None if g is None else (g["u"], g["v"]))
                extra.update(grasp_rule="grasp_point.select", grasp_quality=ring["quality"], grasp_debug=ring["debug"])
                g = {"u": ring["u"], "v": ring["v"], "width_mm": ring["width_mm"]} if ring["ok"] else None
            if g is None:
                u, v = cu, cv
                refused = ring["reject"] if ring is not None else (
                    "no grasp point: the %s is nowhere %d ... %d mm wide across the jaw line" % (det.class_name, cfg["min_width_mm"], cfg["max_width_mm"]))
            else:
                u, v = g["u"], g["v"]
                extra["width_mm"] = round(g["width_mm"], 1)
                angle, ratio = G.long_axis(det.mask, lim["T"], intr, lim["table_z_mm"], jaw)
                extra["axis_deg"] = round(angle) if ratio >= G.ELONGATED else None
                if ratio >= G.ELONGATED and angle < G.ALONG_WARN_DEG:
                    warnings.append("the %s lies ALONG the jaw line (%.0f deg): the fingers may not close on it - turn the tool" % (det.class_name, angle))
        ui, vi = int(round(u)), int(round(v))
        try:
            C._pixel_ok(ui, vi, w, h)                              # the no-depth strip is refused BEFORE waiting for pictures
        except C.CalibError as e:
            raise ArmError(str(e))
        try:
            frames, intr = C.grab_frames(self.cam, gate=self._gate_and_picture_gate)
            depths = [x.depth_mm for x in frames]
            zmask = G.mask_depth_mm(depths, det.mask) if det is not None else None
            if zmask is not None:                                  # a thin or shiny tool: the depth of its WHOLE mask, not of 25 pixels
                cam_xyz = [(ui - intr["ppx"]) / intr["fx"] * zmask, (vi - intr["ppy"]) / intr["fy"] * zmask, zmask]
                base = [float(c) for c in lim["T"][:3, :3] @ np.array(cam_xyz) + lim["T"][:3, 3]]
                facts = {"from": "mask", "z_mm": round(zmask, 1)}
            else:
                base, cam_xyz, facts = base_xy(depths, intr, u, v, lim["T"])
        except C.CalibError as e:
            raise ArmError(str(e))
        x_mm, y_mm = int(round(base[0])), int(round(base[1]))
        orient = self._orientation(det, ax, ocfg, extra, refused, lim, intr, cfg["jaw_axis"], cfg["opening_mm"], x_mm, y_mm, warnings) if det is not None else None
        bad = refused or check_xy(x_mm, y_mm, lim)
        if not bad and orient and orient["rotate"] and orient["refused"]:     # rotation is ON and the arm cannot turn the jaws across this tool here
            bad = orient["refused"]
        now = self.clock()
        rm, _shapes = self.reach_data()
        code = R.lookup(rm, x_mm, y_mm)
        reach = {2: "ok", 1: "lower", 0: "no"}.get(code)
        warn = {"lower": "this spot is only reachable BELOW +100 mm: the robot will use the highest height that works (never below +80 mm)",
                "no": "this spot is probably OUT OF REACH (reach map): the robot will most likely answer ERR unreachable"}.get(reach, "")
        if warn:
            warnings.append(warn)
        command = ("PICK#%d#%d#%d#" % (x_mm, y_mm, extra["dz_mm"])) if extra["kind"] == "pick" else command_xy(x_mm, y_mm)
        if orient and orient["applied"]:
            command += "%d#" % orient["rot_deg"]                         # PICK#x#y#dz#a#: the robot refuses a != 0 unless ROTATE_OK in its script
        with self.lock:
            plan = dict(extra, token=secrets.token_hex(8), pixel=[round(float(u), 1), round(float(v), 1)], source=source,
                        x_mm=x_mm, y_mm=y_mm, cam_mm=[round(float(c), 1) for c in cam_xyz], depth=facts, command=command,
                        above_z_mm=round(lim["table_z_mm"] + 100.0, 1), jaw_axis=cfg["jaw_axis"], orient=orient,
                        jaw_px=G.jaw_line_px(u, v, lim["T"], intr, lim["table_z_mm"], jaw, cfg["opening_mm"]),
                        created=now, not_before=now + self.countdown_s, expires=now + PLAN_TTL_S, countdown_s=self.countdown_s,
                        allowed=not bad, refused=bad, dry_run=self.dry_run, reach=reach, reach_warning=warn, warnings=warnings)
            self.plan_ = plan if not bad else None
            self._event("plan", kind=plan["kind"], cls=plan.get("class"), pixel=plan["pixel"], source=source, x_mm=x_mm, y_mm=y_mm,
                        command=command, allowed=not bad, refused=bad, reach=reach, warnings=warnings, quality=plan.get("grasp_quality"))
            return self._public(plan)           # a refused target is still SHOWN (x, y, marker) - but it has no countdown and cannot be sent

    def _orientation(self, det, ax, ocfg, extra, refused, lim, intr, jaw_axis, opening_mm, x_mm, y_mm, warnings):
        """The jaw orientation for the grasp at (x_mm, y_mm) (the point grasp.py chose is an INPUT here): see grasp_orientation.py. Adds its
        warnings to `warnings`. None when there is no grasp (refused) or the capture joints are unknown."""
        q = (self.capture or {}).get("joints_rad") or [math.radians(v) for v in (self.capture or {}).get("joints_deg", [])]
        if refused or len(q) != 6:
            return None
        o = O.plan(det.mask, lim["T"], intr, lim["table_z_mm"], lim["ref_rotvec"], jaw_axis, opening_mm, (x_mm, y_mm), extra["dz_mm"], q, ocfg, ax)
        if o["applied"]:
            warnings[:] = [w for w in warnings if "ALONG" not in w]       # the jaws will be turned across it
        elif o["rotate"] and not o["reliable"]:
            warnings.append("orientation not used (%s): the jaws stay in the REF orientation" % o["reason"])
        if o["note"]:
            warnings.append(o["note"])
        return o

    def _gate_and_picture_gate(self):
        self._gate_and_picture()

    @staticmethod
    def _public(plan):
        return dict(plan)

    def cancel(self):
        with self.lock:
            had = self.plan_ is not None
            self.plan_ = None
            if had:
                self._event("cancel")
            return had

    # -- 2. go: after the countdown, re-checked, sent
    def go(self, token):
        with self.lock:
            p = self.plan_
            now = self.clock()
            if p is None or not secrets.compare_digest(str(token), p["token"]):
                raise ArmError("no such plan (cancelled, replaced or expired): click the target again")
            if now > p["expires"]:
                self.plan_ = None
                raise ArmError("the plan expired: click the target again")
            if now < p["not_before"]:
                raise ArmError("the %.0f s countdown is not over yet" % self.countdown_s)
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving")
            if p["kind"] == "pick" and self.holding():
                raise ArmError("something is held: Place back or Open first")
            try:
                self._gate_and_picture()                  # the arm must STILL be at the capture pose, with a fresh picture
            except ArmError:
                self.plan_ = None
                raise
            lim, err = self.limits()
            if lim is None:
                self.plan_ = None
                raise ArmError(err)
            bad = check_xy(p["x_mm"], p["y_mm"], lim)
            if bad:
                self.plan_ = None
                raise ArmError(bad)
            self.plan_ = None
            if p["kind"] == "pick":
                info = {k: p.get(k) for k in ("x_mm", "y_mm", "dz_mm", "class", "width_mm", "axis_deg", "pixel")}
                info["rot_deg"] = (p.get("orient") or {}).get("rot_deg") if (p.get("orient") or {}).get("applied") else 0
                return self._start("PICK", p["command"], info)
            return self._start("MOVEABOVE", p["command"], {"x_mm": p["x_mm"], "y_mm": p["y_mm"]})

    def lower(self):
        with self.lock:
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving")
            if not self.can_lower:
                raise ArmError("Lower is only possible after the robot answered OK MOVEABOVE")
            return self._start("LOWER", "LOWER", {})

    def home(self):
        with self.lock:
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving")
            return self._start("HOME", "HOME", {})

    def place(self):
        """Put the held object back where it was picked (the robot refuses unless it stands above that spot)."""
        with self.lock:
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving")
            if not self.holding():
                raise ArmError("nothing is held: Place back is only after a pick")
            return self._start("PLACE", "PLACE", {})

    def gripper(self, word):
        """Open (RELEASE) or Close (GRIP): the fingers only. Any time the arm is not moving."""
        if word not in ("GRIP", "RELEASE"):
            raise ArmError("only GRIP and RELEASE")
        with self.lock:
            if self.moving or self.gripping:
                raise ArmError("the arm or the gripper is moving")
            self.plan_ = None
            if self.dry_run:
                if word == "RELEASE":
                    self.dry_held = False
                self.last = {"cmd": word, "command": word, "ok": True, "dry_run": True,
                             "reply": "DRY RUN: would send %s (nothing was sent)" % word, "time": C.now_iso()}
                self._event("dry_run", command=word)
                return {"sent": False, "dry_run": True, "command": word}
            if self.robot is None:
                raise ArmError("started with --no-robot: use the gripper buttons on the tablet")
            st = self.robot.state()
            if not st.get("linked"):
                raise ArmError("the robot is not connected to this PC (press Play on test.urp)")
            self.gripping = True
            self._event("send", command=word)
        try:
            ok, reply = self.robot.gripper(word)
        except Exception as e:                           # noqa: BLE001
            ok, reply = False, "error: %s" % e
        finally:
            self.gripping = False
        with self.lock:
            self._gripper_reading(reply)
            if ok and word == "RELEASE":
                self.held = False
            self.last = {"cmd": word, "command": word, "ok": bool(ok), "dry_run": False, "reply": reply, "time": C.now_iso()}
            self._event("reply", command=word, ok=bool(ok), reply=reply, pos=None if self.grip is None else self.grip["pos"])
            return {"sent": True, "dry_run": False, "command": word, "reply": reply, "done": bool(ok)}

    def _final_joints(self, reply):
        """HOME says where it ended (` q=j1,...,j6` in degrees): compare with capture_pose.json, the pose the gate checks."""
        m = re.search(r"\bq=(-?[\d.]+(?:e-?\d+)?(?:,-?[\d.]+(?:e-?\d+)?){5})", reply or "")
        try:
            q = [float(v) for v in m.group(1).split(",")]
            d = [abs(joint_diff(a, b)) for a, b in zip(q, self.capture["joints_deg"])]
        except (AttributeError, ValueError, KeyError, TypeError):
            return {}
        worst = max(range(6), key=lambda i: d[i])
        return {"final_q_deg": q, "off_capture_deg": round(d[worst], 3), "off_joint": "J%d" % (worst + 1)}

    def _gripper_reading(self, reply):
        m = re.search(r"\bpos=(\d+)", reply or "")
        if m:
            self.grip = {"pos": int(m.group(1)), "reply": reply, "time": C.now_iso()}

    def _start(self, word, cmd, info):
        """Called with the lock held. Dry-run: show, send nothing. Live: checks, then a worker thread sends and waits."""
        if self.dry_run:
            if word == "PICK":
                self.dry_held = True
            elif word == "PLACE":
                self.dry_held = False
            self.can_lower = word == "MOVEABOVE"
            self.last = {"cmd": word, "command": cmd, "ok": True, "dry_run": True, "reply": "DRY RUN: would send %s (nothing was sent)" % cmd,
                         "time": C.now_iso(), **info}
            self._event("dry_run", command=cmd)
            return {"sent": False, "dry_run": True, "command": cmd}
        why = self.not_ready(word)
        if why:
            self._event("refused", command=cmd, why=why)
            raise ArmError("cannot send: " + "; ".join(why))
        self.moving = {"cmd": word, "command": cmd, "since": self.clock(), "started": False}      # "started" only when the robot says STEP
        self.can_lower = False
        mark = self.stop_ch.mark() if self.stop_ch is not None else None
        self._event("send", command=cmd, stop_channel=None if self.stop_ch is None else self.stop_ch.connected())
        threading.Thread(target=self._work, args=(word, cmd, info, mark), daemon=True, name="arm-move").start()
        return {"sent": True, "dry_run": False, "command": cmd}

    def _on_line(self, line):
        """Every line the robot sends while a move runs: the first STEP means it STARTED."""
        with self.lock:
            if self.moving is not None:
                self.moving.setdefault("lines", []).append(line)
                if line.startswith("STEP"):
                    self.moving["started"] = True

    def _work(self, word, cmd, info, mark):
        try:
            ok, reply = self.robot.motion(cmd, MOVE_SILENCE_S, on_line=self._on_line, first_reply_timeout=NO_REPLY_S)
        except Exception as e:                           # noqa: BLE001
            ok, reply = False, "error: %s" % e
        no_reply = (not ok) and (reply.startswith("no reply") or reply.startswith("no answer"))
        if no_reply:
            self.stop(why="no answer to %s" % cmd)       # unknown state: stop the arm
        with self.lock:
            lines = list((self.moving or {}).get("lines", []))
        step = next((ln for ln in lines if ln.startswith("STEP")), "")
        m = lambda pat, text: (re.search(pat, text).group(1) if re.search(pat, text) else None)           # noqa: E731
        robot_side = {"step": step, "ch": m(r"\bch=(\d+)", step), "hb_age_at_start": m(r"\bhb_age=(\d+)", step), "hb_max": m(r"\bhb_max=(\d+)", reply)}
        pc_side = self.stop_ch.since(mark) if (self.stop_ch is not None and mark is not None) else None
        z = m(r"\bz=(-?[\d.]+)", reply)
        miss = reply.startswith("MISS")
        result = "OK" if ok else ("MISS" if miss else ("NO REPLY" if no_reply else "ERR"))
        held = m(r"\bheld=([01])", reply)
        with self.lock:
            self.moving = None
            self.can_lower = bool(ok and word == "MOVEABOVE")
            if held is not None:
                self.held = held == "1"                      # the robot's own word
            elif word == "PICK" and ok:
                self.held = True
            self._gripper_reading(reply)
            joints = self._final_joints(reply)
            self.last = {"cmd": word, "command": cmd, "ok": bool(ok), "miss": miss, "result": result, "dry_run": False, "reply": reply,
                         "time": C.now_iso(), "z_mm": float(z) if z else None, "no_reply": no_reply, **joints, **info}
            self._event("reply", command=cmd, ok=bool(ok), reply=reply, robot_side=robot_side, pc_side=pc_side, **joints)
            if joints:
                self.log("arm: %s ended at q = %s deg; off capture_pose.json by %.3f deg at most (%s; the pose gate allows 0.1)"
                         % (word, ", ".join("%.3f" % v for v in joints["final_q_deg"]), joints["off_capture_deg"], joints["off_joint"]))
            if word == "PICK":
                pos = m(r"\bpos=(\d+)", reply)
                self._event("pick", cls=info.get("class"), x_mm=info.get("x_mm"), y_mm=info.get("y_mm"), dz_mm=info.get("dz_mm"),
                            pos=None if pos is None else int(pos), result=result, reply=reply, width_mm=info.get("width_mm"),
                            axis_deg=info.get("axis_deg"), rot_deg=info.get("rot_deg"), pixel=info.get("pixel"))
            if pc_side is not None:
                self.log("arm: %s -> %s | robot saw: stop channel open=%s, heartbeat silence at start=%s, worst during the move=%s | PC sent %d heartbeats in %.1f s, longest gap %.2f s"
                         % (cmd, reply, robot_side["ch"], robot_side["hb_age_at_start"], robot_side["hb_max"], pc_side["hb_sent"], pc_side["seconds"], pc_side["longest_gap_s"]))

    # -- STOP: its own channel, never blocked by anything
    def stop(self, why="button"):
        self.plan_ = None                                # (no lock: STOP must never wait for a move that holds it)
        self.can_lower = False
        sent = self.stop_ch.send("STOP") if self.stop_ch is not None else False
        self._event("stop", why=why, sent=sent)
        return {"sent": bool(sent), "error": "" if sent else
                "STOP could not be sent: the stop channel is not connected. USE THE E-STOP ON THE TABLET."}

    def set_dry_run(self, flag):
        with self.lock:
            if not flag:
                why = self.not_ready()
                if why:
                    raise ArmError("cannot leave dry-run: " + "; ".join(why))
            self.dry_run = bool(flag)
            self.plan_ = None
            self.dry_held = False
            self.can_lower = self.can_lower and bool(flag)
            self._event("dry_run_on" if flag else "dry_run_off")
            return self.dry_run

    def reach_data(self):
        """(reach map or None, its shapes in picture pixels or None). Recomputed when the map or hand_eye.json changes."""
        try:
            key = (os.stat(self.reach_path).st_mtime_ns, os.stat(self.path).st_mtime_ns)
        except OSError:
            return None, None
        if self._reach[0] != key:
            m, shapes = R.load_map(self.reach_path), None
            lim, _err = self.limits()
            if m is not None and lim is not None:
                try:
                    with open(self.path, "r", encoding="utf-8") as f:
                        intr = json.load(f)["intrinsics"]
                    shapes = R.picture_shapes(m, lim, intr)
                except (OSError, ValueError, KeyError, TypeError):
                    shapes = None
            self._reach = (key, m, shapes)
        return self._reach[1], self._reach[2]

    # -- what the page shows
    def state(self):
        with self.lock:
            lim, err = self.limits()
            now = self.clock()
            p = self.plan_
            link = None if self.robot is None else self.robot.state()
            why = self.not_ready()
            pick_why = self.not_ready("PICK")
            return {"enabled": lim is not None, "reason": err, "dry_run": self.dry_run, "ready": not why, "not_ready": why,
                    "pick_ready": not pick_why, "holding": self.holding(), "gripper": self.grip, "gripping": self.gripping,
                    "dz_default_mm": DZ_DEFAULT_MM, "dz_range_mm": [DZ_MIN_MM, DZ_MAX_MM],
                    "stop_channel": None if self.stop_ch is None else {"connected": self.stop_ch.connected(), "error": self.stop_ch.error},
                    "robot_script": None if link is None else link.get("script"),
                    "moving": None if not self.moving else dict(self.moving, seconds=round(now - self.moving["since"], 1)),
                    "can_lower": self.can_lower, "plan": None if p is None else dict(self._public(p), remaining_s=round(max(0.0, p["not_before"] - now), 2)),
                    "last": self.last, "countdown_s": self.countdown_s,
                    "limits": None if lim is None else {"box_mm": {k: round(v, 1) for k, v in lim["box_mm"].items()},
                                                        "table_z_mm": round(lim["table_z_mm"], 2), "above_z_mm": round(lim["table_z_mm"] + 100.0, 1),
                                                        "lowest_z_mm": round(lim["table_z_mm"] + 20.0, 1), "saved": lim["saved"],
                                                        "max_mm": lim["max_mm"], "n_points": lim["n_points"]},
                    "no_depth_left_px": C.NO_DEPTH_LEFT_PX, "server_time": now, "reach_available": self.reach_data()[1] is not None,
                    "reach_key": list(self._reach[0]) if self._reach[0] else None}

    # -- HTTP (called by ControlApp for /api/arm/*; local requests only for POST)
    def http_get(self, h, path):
        if path == "/api/arm/state":
            return h._json(self.state())
        if path == "/api/arm/reach":
            _m, shapes = self.reach_data()
            return h._json({"available": shapes is not None, "shapes": shapes, "key": list(self._reach[0]) if self._reach[0] else None})
        return h._send(404, "not found", "text/plain")

    def http_post(self, h, path, body):
        act = path[len("/api/arm/"):]
        try:
            if act == "plan":
                return h._json({"ok": True, "plan": self.plan(float(body["u"]), float(body["v"]), str(body.get("source") or "click")[:20], body.get("dz"))})
            if act == "place":
                return h._json(dict(ok=True, **self.place()))
            if act == "gripper":
                r = self.gripper(str(body.get("word")))
                return h._json(dict(r, ok=r.get("done", True), error="" if r.get("done", True) else r.get("reply", "failed")))
            if act == "go":
                return h._json(dict(ok=True, **self.go(str(body["token"]))))
            if act == "cancel":
                return h._json({"ok": True, "cancelled": self.cancel()})
            if act == "lower":
                return h._json(dict(ok=True, **self.lower()))
            if act == "home":
                return h._json(dict(ok=True, **self.home()))
            if act == "stop":
                r = self.stop()
                return h._json(dict(ok=r["sent"], **r))
            if act == "dry_run":
                if not isinstance(body.get("on"), bool):
                    raise ValueError("on must be true or false")
                if body["on"] is False and body.get("confirm") is not True:
                    raise ArmError("not confirmed")
                return h._json({"ok": True, "dry_run": self.set_dry_run(body["on"])})
            return h._send(404, "not found", "text/plain")
        except ArmError as e:
            return h._json({"ok": False, "error": str(e)})
        except (KeyError, TypeError, ValueError):
            return h._json({"ok": False, "error": "bad request"}, 400)
