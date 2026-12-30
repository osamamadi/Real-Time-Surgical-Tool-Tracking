"""arm_move.py - click on the main page's picture -> the arm PICKS the tool there, PUTS the held one down there, or goes above the spot
(robot script v9). THIS MOVES THE ARM.

The camera is on the wrist: T_base_cam = T_base_flange(at the picture) @ T_flange_cam (viewpose.py), the ONE transform used for every
target, jaw line, tool axis and overlay. By default (FIXED capture-pose mode) a picture counts only if the arm stood still AT THE CAPTURE
POSE; any-pose mode (experimental) accepts any still pose (camera/still_gate.py). In fixed mode a click runs a whole cycle and ends at HOME
(cycle.py); in any-pose mode each click is one command, as before.

What a click means:
    on a detected tool                 -> PICK#x#y#dz#     not while holding: "hand is full"
        grasp point                    ring tools (scissors_small / _large): grasp_point.py; every other class: grasp.py
        gripper turn                   grasp_orientation.py from the tool's axis in the BASE frame; sent as PICK#x#y#dz#a# only when
                                       data/calib/orientation.json says {"rotate": true} (the robot also needs ROTATE_OK = True)
    on an empty spot while holding     -> PLACEAT#x#y#     (put it down there, turned the way it was picked)
    on an empty spot otherwise         -> MOVEABOVE#x#y#   (look closer)
    at the TRAY pose                   -> PICK / PLACEAT / TDIP with the tray's rules: one joint move from TRAY to above the spot, straight down,
                                       open or close, straight up, one joint move back (tray_path.py checks it first; robot script v12)
    X, Y: the camera ray through the pixel. For a tool: at the depth of its mask (at the table plane + a few mm if there is no good depth,
    e.g. closer than ~300 mm). For an empty spot: where the ray meets the table.
    plan() computes and shows the target (including the final wrist path from the arm's LIVE joints); go() sends it after the countdown
    (every plan has the same one: nothing needs a second button, STOP cancels),
    only if the arm still stands where the picture was taken.
    home() / gripper() are the Home and Open / Close buttons. stop() is <STOP> on its OWN socket (port 50008), always allowed.
    Dry run is the DEFAULT (start flag --live to move the arm): everything is computed and shown, nothing is sent (except STOP).

Robot replies (protocol text) go to the log and the console only; the page shows the plain sentence in state()["status"] (plain.py).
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

from robot.motion_constants import ConstantsError, constants, script_value, tcp_error_m
from robot.ports import PortBusy, listen
from robot.robot_guard import SafetyViolation, guarded_stop_send

import re

from . import calib as C
from . import cycle as CY
from . import grasp as G
from . import grasp_orientation as O
from . import rotation_gate as RG
from . import tweezers as TW
from . import grasp_point as GP
from . import plain as P
from . import reach as R
from . import viewpose as V
from .camera.pose_gate import joint_diff

STOP_PORT = 50008
COUNTDOWN_S = 2.0                # the target is shown this long (STOP cancels) before anything is sent
TURN_STEP_DEG, TURN_MAX_DEG = 5, 90      # the round box: how the fingers are turned when there is no room the way they stand
OVER_HOME = "Too far out to go straight to the tray - goes over Home"
TO_TABLE, TO_TRAY = "tray_to_table", "table_to_tray"      # which way the tools go: the switch on the page (cycle.py)
EMPTY_S = 1.5                    # no tool seen in the tray for this long = "Tray is empty"
HOME_WARN_S = 5.0                # the countdown before a HOME that turns wrist 3 a whole turn
PLAN_TTL_S = 30.0                # a plan nobody confirmed is forgotten after this
FRESH_S = 2.0                    # camera alive = the newest still picture is younger than this
ROT_PICK_MAX = 180               # as the robot script: the largest turn a pick may ask for
ROT_PUT_MAX = 270                # as the robot script: the largest turn a put-down may ask for
NO_REPLY_S = 5.0                 # the robot says nothing at all after a command (not even STEP): the page goes back to idle and STOP is sent
MOVE_SILENCE_S = 30.0            # a move may take as long as it takes (low speed slider); the robot must not be silent longer than this
HB_EVERY_S = 0.25                # heartbeat on the stop channel: the robot stops a move when it goes silent
NEEDS_SCRIPT = "-move"           # the robot's PING answer must carry this (script v9): older scripts cannot do any of this
HOME_TAG = re.compile(r"-homeB(\d+)")       # the base joint of the script's HOME, in hundredths of a degree below zero: "-homeB9758" = -97.58 deg (v13 on)
OLD_HOME_DEG = -72.58            # ... of every script without that tag
HOME_TOL_DEG = 0.05
MIXED = "The robot's script and this PC's files don't match - deploy the right script"
NEEDS_PICK = "-pick"             # ... this for PICK ...
NEEDS_PUT = "-put"               # ... and this for PLACEAT
NEEDS_DZ1 = "-dz1"               # ... and this for a grasp height below 3 mm: older scripts clamp it UP to 3 mm without refusing
NEEDS_ROT = "-rot"               # ... and this for anything with a turned gripper
NEEDS_CARRY = "-tray"            # ... this for going to TRAY while holding something ...
NEEDS_OPEN = "-open1"            # ... this for opening the fingers only partly on the table (PICKG / PLACEATG) ...
NEEDS_SHORT = "-short1"          # ... this for going from above a picked tool straight to TRAY ...
NEEDS_TRAY = "-tray2"            # ... and this for working in the tray (script v12: straight from TRAY, no HOME)
from . import finger_fit as FF
from . import blade_grip as BG
from . import stick_grip as SG
from . import grasp_height as GH
from . import tray as TR
from . import tray_depth as TD
from . import tray_path as TP
from . import table_zone as TZ
DZ_DEFAULT_MM, DZ_MIN_MM, DZ_MAX_MM = GH.DEFAULT_MM, GH.MIN_MM, GH.MAX_MM     # LIVE grasp height above TABLE_Z (the robot clamps to the same range); a dry run may plan 0 ... 2 too
TOOL_TOP_MM = 8.0                # a tool's top above the table, when its own depth cannot be used ...
TOOL_TOP_BY_CLASS = {"scissors_small": 4.0, "scissors_large": 4.0, "scissors": 4.0}       # ... thinner: measured 0.4 - 5.4 mm on saved depth
TABLE_HOLE_EXTRA_MM = 2.0        # ring tools aimed without depth: this much more room from the holes (the height is only assumed)
ORIENT_TOL_DEG = math.degrees(script_value("ORIENT_TOL", 0.05))        # the robot's own limit, read from its script
LONG_TURN_DEG = 120.0        # a pick turned more than this: the log says why no shorter way was taken
OTHER_END_MM = 14.0          # a second grasp point stays this far from the tool's ends ...
OTHER_WIDER_MM = 4.0         # ... where the tool is at most this much wider than at the first one
REFUSED_AGAIN_S = 20.0       # the picture of the same refusal at the same place is kept once in this time
EDGE_PX = 2                      # a mask within this of the picture's (or the training crop's) border is cut off
POSE_MAX_AGE_S = 0.5             # a robot position older than this is no robot position
OPEN_POS = 30                    # gripper position below this = "open" (0 open, 255 closed)
MSG_OK_S, MSG_BAD_S = 6.0, 30.0  # how long a status message stays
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
        T_fc = V.flange_cam(doc)
    except (KeyError, TypeError, ValueError, ConstantsError) as e:
        raise ArmError("hand_eye.json is not complete: %s" % e)
    try:
        same = max(abs(a - b) for a, b in zip(cap, capture["joints_deg"])) <= SAME_POSE_DEG
    except (KeyError, TypeError, ValueError):
        same = False
    if not same:
        raise ArmError("hand_eye.json was made at another capture pose than the one saved now")
    b, zone = k["box_m"], TZ.zone()
    if zone:                                                   # robot script v13: the table zone instead of the box around the touched points
        b = {n: v / 1000.0 for n, v in TZ.bounds(zone).items()}
    return {"zone": zone, "T": T, "T_fc": T_fc, "tcp_offset_mm": list(doc.get("tcp_offset_mm") or []), "table_z_mm": k["table_z_m"] * 1000.0, "ref_rotvec": k["ref_rotvec"], "saved": doc.get("saved"),
            "box_mm": {"x_lo": b["x_lo"] * 1000.0, "x_hi": b["x_hi"] * 1000.0, "y_lo": b["y_lo"] * 1000.0, "y_hi": b["y_hi"] * 1000.0},
            "n_points": doc.get("n_points"), "max_mm": doc.get("max_mm")}


def check_xy(x_mm, y_mm, limits):
    """"" if the (whole-mm) target is inside the allowed box, else why not. The robot checks the same box again."""
    if limits.get("zone"):
        return TZ.bad_target(x_mm, y_mm, limits["zone"])
    b = limits["box_mm"]
    if not (b["x_lo"] <= x_mm <= b["x_hi"] and b["y_lo"] <= y_mm <= b["y_hi"]):
        return ("target x %d, y %d mm is outside the allowed area (x %.1f ... %.1f, y %.1f ... %.1f mm)"
                % (x_mm, y_mm, b["x_lo"], b["x_hi"], b["y_lo"], b["y_hi"]))
    return ""


def command_xy(x_mm, y_mm, word="MOVEABOVE"):
    return "%s#%d#%d#" % (word, int(x_mm), int(y_mm))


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
def _deg_of(d):
    return math.degrees(math.atan2(float(d[1]), float(d[0])))


def _turned(d, deg):
    a = math.radians(deg)
    return np.array([math.cos(a) * d[0] - math.sin(a) * d[1], math.sin(a) * d[0] + math.cos(a) * d[1]])


def _both_ways(step, most):
    """step, -step, 2 step, -2 step ... up to most"""
    return [s * k for k in range(step, most + 1, step) for s in (1, -1)]


def name_of(det, held):
    return det.class_name if det is not None else held


class ArmMove:
    def __init__(self, cam, capture, hand_eye_path, robot=None, stop_channel=None, log=print, log_path=None, clock=time.time,
                 countdown_s=COUNTDOWN_S, reach_path=None, tools=None, grasp_path=None, dry_run=True, grip_probe=None, tcp_err=None,
                 sequences=False, destinations_path=None, fresh_tools=None, crop_of=None, classes=(),
                 direction_path=None, refused_dir=None, grip_read=None):
        """grip_read: () -> a reading of the gripper made NOW, like GripperProbe.read_once (grip_probe may be 2 s old). refused_dir: folder for the picture of every refused pick / put-down (refused_pictures.py); None: not kept. direction_path: the file that remembers the switch "Tray -> Table" (the page's default) / "Table -> Tray"; None: the latter, not remembered.
        cam: the still-gated camera (camera/still_gate.py). robot: RobotLink or None. stop_channel: StopChannel or None.
        tools: () -> the detections of the CURRENT view, with their masks. grip_probe: () -> GripperProbe.state() or None.
        dry_run: True unless the caller asks for a live arm. tcp_err: (x, y) m, None = the robot script's TCP_ERR_X / _Y.
        sequences: fixed capture-pose mode - a click runs a whole cycle that ends at HOME (cycle.py). destinations_path: destinations.json.
        fresh_tools: () -> detections of the current view or None if none yet (None: tools). crop_of: frame -> the detector's crop or None."""
        self.cam, self.capture, self.path = cam, capture, hand_eye_path
        self.robot, self.stop_ch = robot, stop_channel
        self.log, self.log_path, self.clock, self.countdown_s = log, log_path, clock, countdown_s
        self.lock = threading.RLock()
        self.dry_run = bool(dry_run)              # live only with the --live start flag
        self.plan_ = None
        self.moving = None
        self.last = None
        self._lim = (None, None, None)            # (mtime key, limits, error)
        self.reach_path = reach_path or os.path.join(os.path.dirname(hand_eye_path), "reach_map.json")
        self._reach = (None, None)                # (mtime key, map)
        self._shade = (None, None)                # (view key, shapes)
        self.tools, self.grip_probe, self.grip_read = tools, grip_probe, grip_read
        self.grasp_path = grasp_path or os.path.join(os.path.dirname(hand_eye_path), "grasp.json")
        self.orient_path = os.path.join(os.path.dirname(hand_eye_path), "orientation.json")     # {"rotate": true} turns the jaws (default: only shown)
        self.tcp_err_mm = tuple(1000.0 * v for v in (tcp_error_m(TR.SCRIPT) if tcp_err is None else tcp_err))
        self.held_info, self.dry_info = {}, {}    # of the held object: {"rot", "dz", "tool_deg", "length_mm"}
        self.sequences, self.crop_of, self.classes = bool(sequences), crop_of, tuple(classes)
        self.destinations_path = destinations_path or os.path.join(os.path.dirname(hand_eye_path), "destinations.json")
        self._fresh = fresh_tools
        self.direction_path, self.direction = direction_path, self._load_direction(direction_path)
        self.known_in_tray = []                           # [(class, outline mm)]: put down there by Auto; an obstacle also when the model does not see it
        self._log_lock = threading.Lock()
        self._cloth = {}                                  # tool -> (where it lay in the tray, mm added there), until it is picked
        self.raise_next = {}                              # tool -> the grasp height of its next automatic try (after "caught more" or a contact)
        self.owner = "manual"                              # who moved the arm last: "manual" or "auto" (control.ControlApp.mode_block)
        self.forced_direction = None                      # the direction of a running Auto; the person's own switch stays as it is
        self.refused_dir, self._last_refused = refused_dir, (None, 0.0)
        self._mask = (None, None)
        self._empty_since = None                          # since when no tool is seen in the tray
        self.pending = None                               # a table pick that went straight to TRAY: its table picture, still to be looked at from HOME
        self.home_warning = None                          # HOME would turn wrist 3 a whole turn: said first, sent only after the countdown
        self.stops = 0                            # STOP presses: a cycle never sends another command after one
        self.cycle = CY.Cycle(self)
        self.held, self.dry_held = False, False   # an object is in the jaws (robot's word) / pretend, in --dry-run
        self.held_name = None                     # which tool
        self.grip = None                          # {"pos", "reply", "time"} of the last gripper move
        self.dry_closed = False
        self.gripping = None                      # "GRIP" / "RELEASE" while it runs
        self.msg = None                           # (text, kind, time): the status line's latest message

    # -- the direction switch
    @staticmethod
    def _load_direction(path):
        if not path:
            return TO_TRAY
        try:
            with open(path, "r", encoding="utf-8") as f:
                return TO_TRAY if json.load(f).get("direction") == TO_TRAY else TO_TABLE
        except (OSError, ValueError, AttributeError):
            return TO_TABLE

    def out(self):
        """True: the tools go from the tray to the table."""
        return self.sequences and (self.forced_direction or self.direction) == TO_TABLE

    def set_direction(self, direction):
        """The switch on the page. Not while the arm moves or holds a tool."""
        if direction not in (TO_TABLE, TO_TRAY):
            raise ArmError("only %s and %s" % (TO_TABLE, TO_TRAY))
        with self.lock:
            if self.busy():
                raise ArmError("the arm or the gripper is moving")
            if self.holding():
                self._refuse("Put the tool down first", "the direction cannot be changed while a tool is held")
            self.plan_ = self.msg = None
            self.direction = direction
            if self.direction_path:
                try:
                    with open(self.direction_path, "w", encoding="utf-8") as f:
                        json.dump({"direction": direction}, f)
                except OSError as e:
                    self.log("arm: the direction is not remembered (%s)" % e)
            self._event("direction", direction=direction)
            return {"direction": direction}

    # -- helpers
    def _event(self, event, **kw):
        rec = dict(kw, event=event, time=C.now_iso(), dry_run=self.dry_run)
        self.log("arm: %s %s" % (event, json.dumps(kw, default=str)))
        if self.log_path:
            try:
                os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
                line = json.dumps(rec, default=str) + "\n"
                with self._log_lock, open(self.log_path, "a", encoding="utf-8") as fh:      # (two threads once wrote into one line)
                    fh.write(line)
            except OSError:
                pass

    def _say(self, text, kind=P.OK):
        self.msg = (text, kind, self.clock())

    def _refuse(self, sentence, detail=None, kind=P.WARN):
        """Show `sentence` on the page, keep the detail for the log, raise."""
        self._say(sentence, kind)
        self._event("refused", why=detail or sentence)
        raise ArmError(detail or sentence)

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

    def not_ready(self, word=None, turned=False, low=False):
        """Why a LIVE move (`word`: MOVEABOVE, PICK, PLACEAT; turned: with a turned gripper) cannot be sent right now ([] = it can)."""
        why = []
        lim, err = self.limits()
        if lim is None:
            why.append(err)
        if self.robot is None:
            why.append("started with --no-robot: no robot link")
            return why
        st = self.robot.state()
        script = st.get("script") or ""
        if not st.get("linked"):
            why.append("the robot is not connected to this PC (press Play on test.urp)")
        elif st.get("playing") is False:
            why.append("the robot program is not playing")
        elif NEEDS_SCRIPT not in script:
            why.append("the robot script is %s: click-to-move needs script v9 (deploy it first)" % (script or "unknown"))
        elif word in ("PICK", "PLACEAT") and NEEDS_PICK not in script:
            why.append("the robot script is %s: PICK needs the new v9 script (deploy it first)" % (script or "unknown"))
        elif word == "TDIP" and "-tray" not in script:
            why.append("the robot script is %s: the tray needs the new script (deploy it first)" % (script or "unknown"))
        elif word == "PLACEAT" and NEEDS_PUT not in script:
            why.append("the robot script is %s: putting down needs the new v9 script (deploy it first)" % (script or "unknown"))
        elif low and NEEDS_DZ1 not in script:
            why.append("the robot script is %s: a grasp height below 3 mm needs the script with the 1 mm floor (deploy it first)" % (script or "unknown"))
        elif turned and NEEDS_ROT not in script:
            why.append("the robot script is %s: a turned gripper needs the new v9 script (deploy it first)" % (script or "unknown"))
        if self.mixed():
            why.append(MIXED)
        if self.stop_ch is None or not self.stop_ch.connected():
            why.append("the STOP channel (port %d) is not connected: STOP would not reach the robot%s"
                       % (STOP_PORT, " (%s)" % self.stop_ch.error if self.stop_ch is not None and self.stop_ch.error else ""))
        return why

    def mixed(self):
        """True: the script on the robot and this PC's calibration were made for different HOME poses. Every position would then be wrong, and
        at TRAY no pose gate would notice it (that pose is the same in both)."""
        script = "" if self.robot is None else self.robot.state().get("script") or ""
        if not script:
            return False                                           # nothing connected yet: not_ready() says that
        if "-tray" in script and TR.floor_differs(script, TR.SCRIPT):         # another TRAY_FLOOR than this PC's: every height in the tray would be wrong
            return True
        tag = HOME_TAG.search(script)
        theirs = OLD_HOME_DEG if tag is None else -int(tag.group(1)) / 100.0
        try:
            return abs(float(self.capture["joints_deg"][0]) - theirs) > HOME_TOL_DEG
        except (KeyError, IndexError, TypeError, ValueError):
            return True

    def _match_or_refuse(self):
        if not self.dry_run and self.mixed():
            self._refuse(MIXED, kind=P.BAD)

    @staticmethod
    def _plain(why):
        return MIXED if MIXED in why else P.not_ready(why)

    # -- the view: where the camera is NOW, from a picture taken while the arm stood still
    def _view(self, lim):
        """-> (frame, T_base_cam), or refuse. The arm must be still, and still where the newest still picture was taken."""
        st = self.cam.status()
        end = time.monotonic() + 0.5                       # a short gap in the pose stream (busy PC) is not motion: wait it out
        while not st["still"] and "readings" in st["reason"] and time.monotonic() < end:
            time.sleep(0.05)
            st = self.cam.status()
        if not st["still"]:
            self._refuse("The arm is moving - wait", "the arm is moving (%s)" % st["reason"])
        if not st["have_pose"]:
            self._refuse("No robot position - targets need the robot", "no robot pose: %s" % st["reason"], P.BAD)
        if not st.get("at_pose", True):
            self._refuse("Not at HOME - press Home", "not at the capture pose (%s)" % st["reason"])
        sample = getattr(self.cam, "current_sample", lambda: None)()
        if sample is not None and self.clock() - sample.get("t", self.clock()) > POSE_MAX_AGE_S:
            self._refuse("No robot position - targets need the robot", "the robot position is stale", P.BAD)
        f = self.cam.newest()
        if f is None or getattr(f, "flange", None) is None:
            self._refuse("No picture yet", "no still picture with a robot pose yet")
        if self._joints(f) is None:
            self._refuse("No robot position - targets need the robot", "no joint positions with this picture", P.BAD)
        alive = getattr(self.cam, "alive", None)
        if alive is not None and not alive():
            self._refuse("The camera is not streaming", kind=P.BAD)
        age = self.clock() - f.t
        if age > FRESH_S:
            self._refuse("The camera has no fresh picture", "no still picture for %.1f s (limit %.0f s)" % (age, FRESH_S), P.BAD)
        if self.cam.moved_since(f):
            self._refuse("The arm is moving - wait", "the arm is not where the newest picture was taken")
        return f, f.flange @ lim["T_fc"]

    def full_frame(self, f):
        """For the detector: True = this picture is not the capture view, so no training crop."""
        lim, _err = self.limits()
        if lim is None or getattr(f, "flange", None) is None:
            return False
        if lim.get("zone"):                                        # the new HOME sees another part of the table than the training pictures: all of it counts
            return True
        return not V.is_capture_view(f.flange @ lim["T_fc"], lim["T"])

    def view(self):
        """What the page says about the view: moving? one short warning?"""
        st = self.cam.status()
        out = {"moving": not st["still"], "have_pose": st["have_pose"], "warning": "" if st["have_pose"] else "no robot position"}
        if st["have_pose"] and st["still"] and self.at_tray():
            return out
        if st["have_pose"] and st["still"] and not st.get("at_pose", True):
            out["warning"] = "not at HOME - press Home to pick"
            return out
        lim, _err = self.limits()
        f = self.cam.newest()
        if lim is not None and st["still"] and f is not None and getattr(f, "flange", None) is not None:
            out["warning"] = V.view_warning(f.flange @ lim["T_fc"], lim["table_z_mm"], lim["T"])
        return out

    # -- 1. plan: show the target, send nothing
    def _dz(self, dz_mm):
        """The grasp height as asked, or a refusal that says why. Never changed silently (grasp_height.py). A dry run accepts 0 ... 2 mm too."""
        r = GH.resolve(dz_mm, self._z_error())
        if not r["valid"]:
            self._refuse(r["status"], r["detail"])
        return r["requested"]

    @staticmethod
    def _low(info):
        """True when this command asks for a grasp height below the old 3 mm floor (needs the script with the 1 mm floor)."""
        dz = (info or {}).get("dz_mm")
        return dz is not None and dz < GH.AMBIGUOUS_BELOW_MM

    def _z_error(self):
        """The calibration's worst z error (hand_eye.json max_z_mm), for the ambiguity text only."""
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                v = json.load(f).get("max_z_mm")
            return float(v) if isinstance(v, (int, float)) else None
        except (OSError, ValueError):
            return None

    def holding(self):
        return self.dry_held if self.dry_run else self.held

    def capture_view(self):
        """{"T", "intr", "table_z_mm"} of the newest still picture (None if there is none)."""
        lim, _err = self.limits()
        f = self.cam.newest()
        if lim is None or f is None or getattr(f, "flange", None) is None:
            return None
        return {"T": f.flange @ lim["T_fc"], "intr": dict(f.intr), "table_z_mm": lim["table_z_mm"]}

    def destinations(self):
        """-> ({class: slots}, error text). Re-read at every use."""
        classes = self.classes or tuple(P.NAMES) + ("stick", "scissors", "tweezers", "round box")
        return CY.load_destinations(self.destinations_path, classes) if self.sequences else ({}, "")

    def fresh_tools(self):
        if self._fresh is not None:
            return self._fresh()
        st = self.cam.status()
        if not st["still"] or not st.get("at_pose", True):
            return None
        return self.tools() if self.tools else []

    def busy(self):
        return bool(self.moving or self.gripping or self.cycle.running())

    def _held(self):
        """What we know about the held object (its turn, grasp height, axis); {} if nothing is held."""
        if not self.holding():
            return {}
        return self.dry_info if self.dry_run else self.held_info

    def _ready_or_refuse(self, word, turned=False):
        """Live: everything the robot would refuse that the PC can already see."""
        if self.dry_run:
            return
        why = self.not_ready(word, turned)
        if not why:
            return
        detail = "cannot send: " + "; ".join(why)
        if self.not_ready():                    # status() says it for as long as it is true, and not a moment longer
            self.msg = None
            self._event("refused", why=detail)
            raise ArmError(detail)
        self._refuse(self._plain(why), detail, P.BAD)

    def _pose_or_refuse(self, lim, frame, held_turn=0):
        """The TCP and the gripper's orientation at the picture (the robot checks both again before it moves). -> the turn the arm
        stands in: 0 (reference orientation) or, when holding a turned object, held_turn."""
        off = getattr(frame, "tcp_offset", None)
        if off is None:
            return 0
        self._tcp_or_refuse(lim, frame)
        tilt = V.tool_tilt_deg(frame.flange, off, lim["ref_rotvec"])
        if tilt <= ORIENT_TOL_DEG:
            return 0
        if held_turn and V.tool_tilt_deg(frame.flange, off, lim["ref_rotvec"], held_turn) <= ORIENT_TOL_DEG:
            return held_turn
        self._refuse("The gripper is turned or tilted - press Home",
                     "tool orientation %.1f deg from the reference (limit %.0f)" % (tilt, ORIENT_TOL_DEG))

    def _true_view(self, lim, frame, T):
        """T_base_cam of a picture taken with a turned wrist, brought into the calibration's frame (viewpose.turned_view_correction). Used for
        EVERYTHING of a plan: the target, the overlay, the neighbours and the check afterwards. (Up to v11 only the target was corrected: at TRAY
        the drawn fingers and the check of the put-down were 35 mm beside it.)"""
        off = getattr(frame, "tcp_offset", None)
        if off is None or self.tcp_err_mm == (0.0, 0.0):
            return T
        T = np.array(T, float)
        T[:2, 3] += V.turned_view_correction(V.tool_turn_deg(frame.flange, off, lim["ref_rotvec"]), self.tcp_err_mm)
        return T

    def _tcp_or_refuse(self, lim, frame):
        """The active TCP must be the calibrated one (heights and turns are only true for it)."""
        off = getattr(frame, "tcp_offset", None)
        want = lim["tcp_offset_mm"]
        if off is not None and len(want) == 3 and P.tcp([v * 1000.0 for v in off[:3]], want):
            self._refuse(P.tcp([v * 1000.0 for v in off[:3]], want),
                         "active TCP %s mm is not the calibrated one %s mm" % ([round(v * 1000.0, 1) for v in off[:3]], want), P.BAD)

    def plan(self, u, v, source="click", dz_mm=None, turn=0, avoid=None, shift_mm=0, put_turn=None, careful=False, announced=None, blade_at=None):
        """What a click means: PICK (on a tool), PLACEAT (empty spot while holding) or MOVEABOVE (empty spot). Sends nothing.
        turn: 180 = the page's Flip 180 is on: a put-down with the handles at the other end.
        Second tries of Auto: avoid = pick turns (deg) not to use again; shift_mm = grab this much farther towards the tip (- : the handles).
        careful = less room to the neighbours (finger_fit.CAREFUL_*), for tools close together when nothing else worked.
        blade_at = scissors / scissors_large only: the share of the length to hold them at (blade_grip.py), None = the first choice.
        announced = when Auto said that this put-down comes: the countdown runs from then on.
        put_turn (round box only, tools/tcp_offset_lab.py): put it down turned exactly this much more than it was picked. Every check stays."""
        stops = self.stops
        turn = 180 if int(turn) else 0
        with self.lock:
            self.plan_ = self.home_warning = None
            if self.busy():
                raise ArmError("the arm or the gripper is moving: STOP it or wait")
            self._match_or_refuse()
            lim, err = self.limits()
            if lim is None:
                self._refuse("Not calibrated - see the log", err, P.BAD)
            tray = self.at_tray()
            area = TR.area() if tray else None
            table_z = lim["table_z_mm"]
            if tray:
                if area is None or not self.sequences:
                    self._refuse("The tray is not set up - see the log", "no tray area in %s" % TR.SCRIPT, P.BAD)
                lim = dict(lim, table_z_mm=lim["table_z_mm"] + TR.LIES_MM)      # everything below is seen on the cloth
            f, T = self._view(lim)
            T = self._true_view(lim, f, T)
            intr = dict(f.intr)
            w, h = int(intr.get("width") or 640), int(intr.get("height") or 480)
            if not (0 <= u < w and 0 <= v < h):
                self._refuse("That is outside the picture")
        dets = self.tools() if self.tools else []
        det = G.tool_at(dets, u, v)
        if det is None and not tray and lim.get("zone"):            # outside the thin line: one answer, whatever a click would mean here
            at = G.table_points(u, v, T, intr, table_z)[0]
            edge = TR.footprint(self._tray_file())
            if TR.in_tray(at[0], at[1], edge, 0.0):
                self._refuse(TZ.OUT + " - press Tray to work in the tray", "x %.0f, y %.0f mm is on the tray" % (at[0], at[1]))
            if TZ.bad_target(at[0], at[1], lim["zone"]):
                self._refuse(TZ.OUT, TZ.bad_target(at[0], at[1], lim["zone"]))
        if det is not None and self.holding():
            self._refuse("Hand is full", "a tool was clicked while holding one")
        kind = "pick" if det is not None else ("place" if self.holding() else "move")
        if self.out() and kind == "move":                           # tray -> table: tools are picked in the tray AND on the table, but no empty moves
            self._refuse("Click a tool in the tray" if tray else "Click a tool, or press Tray", "direction tray -> table: an empty spot was clicked with empty fingers")
        if put_turn is not None and not (kind == "place" and self.held_name == "round box"):
            self._refuse("Only the round box can be put down with a chosen turn", "put_turn without a held round box")
        word = {"pick": "PICK", "place": "PLACEAT", "move": "TDIP" if tray else "MOVEABOVE"}[kind]
        held = dict(self._held()) if kind == "place" else {}
        self._ready_or_refuse(word, bool(held.get("rot")))
        if tray and not self.has_tray():
            self._refuse("The robot needs the new script - redeploy", "the robot script cannot work in the tray from the TRAY pose", P.BAD)
        q_path = self._joints(f)                                   # the arm's joints where it stands: every path starts there
        now_turn = 0                                               # how the gripper is turned there, from REF
        if tray:
            self._tcp_or_refuse(lim, f)
            live = self.joints_now()
            q_path = q_path if live is None else [math.radians(v) for v in live]
            if q_path is None:
                self._refuse("No robot position - targets need the robot", "no joint positions at the tray", P.BAD)
            now_turn = int(round(TP.turn_deg(q_path, lim["ref_rotvec"])))
        arm_turn = 0 if tray else self._pose_or_refuse(lim, f, held.get("rot", 0))
        if self.sequences and (self._turn_off_now(tray) or TR.turn_off(None if q_path is None else [math.degrees(v) for v in q_path],
                                                                       self.tray_deg() if tray else self.home_deg())):
            self._refuse("Press Home first", "wrist 3 stands a whole turn away from the stored pose (W3_BACK was switched): HOME winds it back")
        cfg, cfg_err = G.settings(self.grasp_path)
        ocfg, ocfg_err = O.settings(self.orient_path)
        base_turn = now_turn if tray else 0                         # the gripper's turn when nothing asks for another one
        boxed = name_of(det, self.held_name if kind == "place" else None) == "round box"        # never turned for its own sake
        try:
            jaw = G.jaw_direction(lim["ref_rotvec"], cfg["jaw_axis"])
            if base_turn:
                jaw = _turned(jaw, base_turn)
        except ValueError as e:
            self._refuse("Gripper setting is wrong - see the log", str(e), P.BAD)
        seen_dets = dets                                           # (with the held tool itself, if it hangs in the picture)
        if kind == "place" and (self.out() or not tray):            # the held tool itself may hang into the picture: it is no obstacle
            dets = self._not_the_held_one(dets, f, T, intr, lim, held, now_turn if tray else arm_turn)
        if kind == "place" and tray:
            dets = dets + self._known_there(dets, T, intr, lim["table_z_mm"], (h, w))
        extra = {"kind": kind}
        warnings = [e for e in (cfg_err, ocfg_err) if e]
        rotate_file = bool(ocfg["rotate"])                         # what orientation.json says (the gate report shows it even when verification overrides it)
        unverified = bool(ocfg["rotate"] and not cfg["jaw_axis_verified"])
        if unverified:                                          # the gripper never turns on an ASSUMED jaw axis
            ocfg = dict(ocfg, rotate=False)
            warnings.append("rotation refused: the jaw axis is not verified (grasp.json jaw_axis_verified)")
        refused, sentence = "", ""
        name = self.held_name
        ax = ring = None
        fit = {}                                                   # finger_fit's answer: where between the other tools, and how far open
        if kind == "pick":
            name = det.class_name
            auto_dz = GH.for_class(name)                         # empty field = this tool's own height ...
            if self.raise_next.get(name) is not None:            # ... or, once after "caught more" / a contact, higher
                auto_dz = self.raise_next[name]
                if dz_mm in (None, ""):
                    warnings.append("grasp height %d mm: changed after the failed try" % auto_dz)
            typed = dz_mm not in (None, "") and source != "auto"      # a height a person typed is sent exactly so
            add = self._cloth_add(name, det, dets, f, T, intr, table_z, area) if tray and not typed else 0
            if not typed:                                        # the rules' height + what the cloth is higher there; never under the lowest height
                dz_mm = max(DZ_MIN_MM, min(DZ_MAX_MM, int(auto_dz if dz_mm in (None, "") else dz_mm) + add))
            dz = self._dz(dz_mm)
            extra["floor_add_mm"] = add
            ring_tool, blade = GP.handles(name), None
            shape = GP.largest_blob(det.mask)                    # a mask may carry bits of a neighbour: ONE shape for the axis (and the rings)
            cut = self._cut_off(det.mask, f, w, h)
            ax = O.tool_axis(shape, T, intr, lim["table_z_mm"])                    # the tool's long axis in the BASE frame, from THIS view
            if BG.is_blade_tool(name):                           # held at the blades, the jaws across THEM (the rings pull the whole tool's axis a little)
                mx, my = (float(k.mean()) for k in shape.nonzero()[::-1])
                blade = BG.find(name, shape, getattr(f, "color", None), G.jaw_in_picture(mx, my, T, intr, lim["table_z_mm"], jaw)[1], cut=bool(cut), at=blade_at)
            if blade is not None:
                two = G.table_points([blade["u"], blade["u"] + 40.0 * blade["dir_px"][0]], [blade["v"], blade["v"] + 40.0 * blade["dir_px"][1]], T, intr, lim["table_z_mm"])[:, :2]
                blade["heading_deg"] = _deg_of(two[1] - two[0])
                ax = dict(ax, angle_deg=blade["heading_deg"] % 180.0, reliable=True)
                ring_tool = False
                extra["blade"] = {k: blade[k] for k in ("frac", "taper_mm", "end_by", "width_mm")}
            turned_jaw = None                                    # None: the jaw line as the gripper stands (HOME: REF)
            if ocfg["rotate"] and ax["reliable"] and not boxed:
                turned_jaw = O.target_jaw(lim["ref_rotvec"], cfg["jaw_axis"], ax)
                if turned_jaw is None:                             # (across it at REF)
                    turned_jaw = G.jaw_direction(lim["ref_rotvec"], cfg["jaw_axis"])
            ys, xs = det.mask.nonzero()
            cu, cv = float(xs.mean()), float(ys.mean())
            jpx, ppm = G.jaw_in_picture(cu, cv, T, intr, lim["table_z_mm"], jaw if turned_jaw is None else turned_jaw)
            g = G.grasp_point(det.mask, jpx, ppm, cfg["min_width_mm"], cfg["max_width_mm"])
            extra.update({"class": name, "score": round(float(det.score), 2), "dz_mm": dz, "dz_report": GH.resolve(dz, self._z_error())})
            if extra["dz_report"]["ambiguity"]:
                warnings.append("grasp height %d mm: %s" % (dz, extra["dz_report"]["ambiguity"]))
            axis_px = None
            if blade is not None:
                g = {"u": blade["u"], "v": blade["v"], "width_mm": blade["width_mm"]}
            plain = g                                            # the ordinary point: the fallback for a ring tool that is cut off
            if ring_tool:                                        # class-specific point, judged across the jaw line that WILL be used
                if ax["angle_deg"] is not None:                 # the SAME long axis as the orientation, drawn into this picture
                    p0 = G.table_points(cu, cv, T, intr, lim["table_z_mm"])[0]
                    a_ = math.radians(ax["angle_deg"])
                    axis_px = G.pixel_of(p0 + np.array([10.0 * math.cos(a_), 10.0 * math.sin(a_), 0.0]), T, intr) - np.array([cu, cv])
                ring = GP.select(name, det.mask, getattr(f, "color", None), jpx, ppm, None,           # the other tools: finger_fit, at the real opening
                                 None if g is None else (g["u"], g["v"]), axis_px=axis_px)
                extra.update(grasp_rule="grasp_point.select", grasp_quality=ring["quality"], grasp_debug=ring["debug"])
                g = {"u": ring["u"], "v": ring["v"], "width_mm": ring["width_mm"]} if ring["ok"] else None
                if cut and g is None and plain is not None:      # rings or full length out of view: grasp the visible part instead
                    g, ring = plain, None
            if name == "tweezers" and not cut and not ring_tool and ax["reliable"]:      # joined end vs open tips: grasp near the joined part
                tw = TW.analyze(shape, T, intr, lim["table_z_mm"], cfg["opening_mm"])
                extra["tweezers"] = tw
                if tw["ok"]:
                    tu, tv = int(round(tw["grasp_px"][0])), int(round(tw["grasp_px"][1]))
                    inside = 0 <= tv < shape.shape[0] and 0 <= tu < shape.shape[1] and bool(shape[tv, tu])
                    if ocfg["rotate"] and inside and g is not None:      # the jaws will be turned across the tool: the point is where the pads sit flat on the joined arms
                        g = {"u": float(tu), "v": float(tv), "width_mm": tw["width_mm"]}
                        warnings.append("tweezers: grasp %.0f mm from the joined end (tips start %.0f mm from it)" % (tw["s_from_joined_mm"], tw["split_from_joined_mm"]))
                    elif not ocfg["rotate"]:
                        warnings.append("tweezers: a steadier grasp would be %.0f mm from the joined end (used when rotation is on)" % tw["s_from_joined_mm"])
                else:
                    warnings.append("tweezers: joined end / tips not told apart (%s): the usual grasp point is used" % tw["reason"])
            stick = SG.find(name, shape, T, intr, lim["table_z_mm"]) if ocfg["rotate"] and ax["reliable"] else None      # on its widest stretch (docs/STICK_GRIP.md)
            if stick is not None:
                g = {k: stick[k] for k in ("u", "v", "width_mm")}
                two = G.table_points([stick["thick_px"][0], stick["thin_px"][0]], [stick["thick_px"][1], stick["thin_px"][1]], T, intr, lim["table_z_mm"])[:, :2]
                stick["heading_deg"] = _deg_of(two[1] - two[0])
                extra["stick"] = {k: stick[k] for k in ("from_thick_mm", "taper_mm", "margin")}
            if cut:                                              # a note, never a refusal (the user's choice, 28 Dec 2026)
                extra["cut_note"] = "The %s is not fully in the picture - grabbing the part the camera sees" % P.tool(name)
                warnings.append(extra["cut_note"])
            moved = None
            if shift_mm:                                         # a second try: another place on the tool, by the same rules
                moved = self._other_point(name, shape, det.mask, dets, g, float(shift_mm), T, intr, lim["table_z_mm"], jpx, ppm, axis_px, getattr(f, "color", None),
                                          extra.get("tweezers"), ring, _deg_of(jaw if turned_jaw is None else turned_jaw),
                                          heading=None if stick is None else stick["heading_deg"]) if not cut else None
                g = moved or g
            # how far open, and where along the tool, so that each finger passes beside it and nothing else is touched
            fit = FF.fit_pick(name, shape, [d for d in dets if d is not det], T, intr, lim["table_z_mm"], _deg_of(jaw if turned_jaw is None else turned_jaw), g,
                              color=getattr(f, "color", None), walls=area, keepout=TR.footprint(self._tray_file()),
                              class_info={"tweezers": extra.get("tweezers"), "axis_px": axis_px, "cut": bool(cut) and blade is None,
                                          "blade": None if blade is None else blade["range_px"]}, careful=careful)
            if boxed and not fit["ok"] and ocfg["rotate"]:              # no room the way the fingers stand: the smallest turn that fits
                for k in _both_ways(TURN_STEP_DEG, TURN_MAX_DEG):
                    line = _turned(jaw, k)
                    jpx_, ppm_ = G.jaw_in_picture(cu, cv, T, intr, lim["table_z_mm"], line)
                    g_ = G.grasp_point(det.mask, jpx_, ppm_, cfg["min_width_mm"], cfg["max_width_mm"])
                    fit_ = FF.fit_pick(name, shape, [d for d in dets if d is not det], T, intr, lim["table_z_mm"], _deg_of(line), g_, color=getattr(f, "color", None),
                                       walls=area, keepout=TR.footprint(self._tray_file()), class_info={"cut": bool(cut)}, careful=careful)
                    if fit_["ok"]:
                        fit, g, base_turn = fit_, g_, base_turn + k
                        break
            if blade is None and BG.is_blade_tool(name) and not cut and fit["ok"]:      # never at the wide middle: it slips out there
                fit = dict(fit, ok=False, reason="no free stretch of the blades between %d and %d %% of the length" % tuple(100 * k for k in BG.ALLOWED),
                           sentence="The blades of the %s are not free" % P.tool(name))
            if shift_mm and moved is None and fit["ok"]:
                fit = dict(fit, ok=False, reason="no other grasp point %+.0f mm along the tool" % shift_mm, sentence="No other place to grab the %s" % P.tool(name))
            if careful and fit["ok"]:
                warnings.append("careful pick: %.1f mm to the next tool" % (fit.get("clearance_mm") or 0.0))
            extra.update({k: fit.get(k) for k in ("g", "m", "opening_mm", "clearance_mm", "moved_along_mm", "shift_mm", "neighbour")})
            u, v = (cu, cv) if fit["u"] is None else (fit["u"], fit["v"])
            if not fit["ok"]:
                refused, sentence = fit["reason"] or fit["sentence"], fit["sentence"]
                if g is None and sentence == FF.NO_POINT:            # the class rules know better why
                    if ring is not None:
                        refused, sentence = ring["reject"], P.ring_refused(name, ring["reject"])
                    else:
                        sentence = "No place to grab the %s - move it" % P.tool(name)
                        refused = ("no grasp point: the %s is nowhere %d ... %d mm wide across the jaw line"
                                   % (name, cfg["min_width_mm"], cfg["max_width_mm"]))
            else:
                width = fit["width_mm"] if fit["width_mm"] is not None or g is None else g["width_mm"]
                extra["width_mm"] = None if width is None else round(width, 1)
                angle, ratio = G.long_axis(det.mask, T, intr, lim["table_z_mm"], jaw)
                extra["axis_deg"] = round(angle) if ratio >= G.ELONGATED else None
                if ring is None and ratio >= G.ELONGATED and angle < G.ALONG_WARN_DEG:
                    warnings.append("the %s lies ALONG the jaw line (%.0f deg): the fingers may not close on it - turn the tool" % (name, angle))
        if kind == "pick" and ring_tool and not cfg["jaw_axis_verified"]:          # the ring grasp point is judged across an ASSUMED jaw line
            if self.dry_run:
                warnings.append("jaw axis not verified (grasp.json jaw_axis_verified): a live pick of a ring tool would be refused")
            elif not refused:
                refused, sentence = ("ring tool %s refused live: grasp.json jaw_axis_verified is false (the jaw line it was judged on is unchecked)" % name,
                                     "Jaw axis not checked yet - can't pick a ring tool")
        base, facts = self._target(u, v, T, intr, lim, det, f)
        if ring is not None and facts.get("from") == "table" and not refused:
            need = GP.HOLE_CLEAR_MM + TABLE_HOLE_EXTRA_MM
            clear = fit["hole_clear_mm"] if fit.get("hole_clear_mm") is not None else ring.get("hole_clear_mm") or 0.0      # (a moved point has its own)
            if clear < need:
                refused, sentence = ("no depth, and only %.1f mm from a ring hole (%.0f needed without depth)" % (clear, need),
                                     "No safe grasp without depth - move the %s" % P.tool(name))
        x_mm, y_mm = int(round(base[0])), int(round(base[1]))
        code = R.lookup(self.reach_map(), x_mm, y_mm)
        if not tray and not refused and TR.in_tray(x_mm, y_mm, TR.footprint(self._tray_file()), 0.0):
            refused, sentence = "x %d, y %d mm is on the tray" % (x_mm, y_mm), "That is the tray - press Tray and click there"
        if not tray and not refused:
            refused = check_xy(x_mm, y_mm, lim)
            sentence = (TZ.OUT if lim.get("zone") else "Outside the work area") if refused else ""
        if not tray and not refused and code == 0 and not arm_turn:          # the map is for the reference orientation (a turned put-down: the path check)
            refused, sentence = "x %d, y %d mm is out of reach (reach map)" % (x_mm, y_mm), "Out of reach"

        # ---- the gripper's turn, then the FINAL position + orientation checked along the whole path from the arm's live joints
        orient = way = None
        if kind == "pick":                                         # how it will hang from the fingers (for the put-down and its preview)
            extra["shape"] = TR.shape_of(shape, T, intr, lim["table_z_mm"], u, v)
            extra["heading_deg"] = TR.heading_deg(name, shape, T, intr, lim["table_z_mm"], ring, extra.get("tweezers"))
            if blade is not None:
                extra["heading_deg"] = blade["heading_deg"]
            extra["end_known"] = (ring is None or ring.get("end_known") is not False) and (blade is None or blade["end_by"] != "wider end")        # False: looked at again before it is put down straight
        if kind == "pick" and not refused and not tray and lim.get("zone"):
            polys = list(fit.get("pads_mm") or []) + [TR.turned(extra["shape"], (x_mm, y_mm), 0.0)]
            refused, sentence = TZ.clear_of(fit.get("pads_mm") or [], (x_mm, y_mm), self._reach_out(polys, (x_mm, y_mm)), lim["zone"], self.tcp_err_mm)
        if kind == "pick" and not refused:
            theta = O.turn_for(ax, O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"])) if ocfg["rotate"] and ax["reliable"] and not boxed else base_turn
            way = self._pick_way(tray, q_path, lim, table_z, (x_mm, y_mm), extra["dz_mm"], theta, name, extra["heading_deg"], ocfg, cfg, avoid)
            orient = O.plan(shape, T, intr, lim["table_z_mm"], lim["ref_rotvec"], cfg["jaw_axis"], cfg["opening_mm"], (x_mm, y_mm), extra["dz_mm"],
                            q_path, dict(ocfg, rotate=False) if boxed else ocfg, ax, way=way if ocfg["rotate"] else None)
            if way["deg"] is None:
                refused, sentence = way["why"], way["sentence"]
                if theta and not tray:
                    refused = "the jaws must turn %+d deg to close across the tool, but %s" % (theta, refused)
            elif ocfg["rotate"] or tray:                          # (also when the tool's axis did not decide it: the round box, the tray)
                orient = dict(orient, rot_deg=way["deg"], applied=way["deg"] != 0)
            if orient["applied"]:
                warnings[:] = [w for w in warnings if "ALONG" not in w]           # the jaws will be turned across it
            if orient["rotate"] and not orient["reliable"]:
                warnings.append("orientation not used (%s): the jaws stay as they are" % orient["reason"])
            if ring is not None and orient["applied"] and orient["reliable"] and not refused:       # the point was judged across exactly the line the fingers will close on
                final = G.jaw_in_picture(u, v, T, intr, lim["table_z_mm"], np.array([math.cos(math.radians(orient["jaw_ref_deg"] + orient["rot_deg"])),
                                                                                    math.sin(math.radians(orient["jaw_ref_deg"] + orient["rot_deg"]))]))[0]
                if abs(float(final[0] * jpx[1] - final[1] * jpx[0])) > math.sin(math.radians(0.6)):
                    refused, sentence = "the final jaw line differs from the one the grasp point was judged on", "Something went wrong - see the log"
        rot = orient["rot_deg"] if (orient and orient["applied"]) else 0
        rotation = RG.report(orient, rotate_file, cfg["jaw_axis_verified"], RG.robot_rotate_ok_in_source()) if kind == "pick" else None
        travel = {} if way is None else way.get("travel") or {}         # what wrist 3 will really turn (deg), move by move
        straight = kind == "place" and bool(ocfg["rotate"]) and not boxed       # put down straight, however it lay when it was picked
        picked = held.get("rot", 0)
        first, second = [now_turn if kind == "move" or tray and boxed else arm_turn if boxed else picked], []      # second: handles at the other end
        lies = None
        if kind == "pick":
            first = [rot]
        elif straight:
            if held.get("end_known") is False:                       # picked near the pivot without knowing the handles' end: look at it as it hangs
                seen_deg = self._end_of_the_held_one(seen_dets, f, T, intr, lim, held, now_turn if tray else arm_turn)
                if seen_deg is None:
                    extra["cut_note"] = "Not sure where the handles are - check how it lies"
                else:
                    held.update(heading_deg=seen_deg, end_known=True)
                    self._held_now().update(heading_deg=seen_deg, end_known=True)
            lies = TR.lies_deg(O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"], 0), picked, held.get("heading_deg"))
            seen = T if tray else lim["T"]                              # on the table: up-down as in the HOME picture
            up = TR.up_deg(seen, intr, lim["table_z_mm"], TR.angle_of_tray(self._tray_file()) if tray or lim.get("zone") else None)      # (v13: on the table too along the tray's short side)
            want = int(round(TR.wrap180(up - lies + picked)))
            first, second = [want], [int(TR.wrap180(want + 180))]
            if TR.either_end(name):                                  # tweezers: straight is enough, the end that turns the wrist least
                both = [w + k for w in first + second for k in (0, -360, 360) if abs(w + k) <= ROT_PUT_MAX]
                if turn:                                             # Flip 180: the other end than without it
                    usual = self._put_way(tray, q_path, lim, table_z, kind, (x_mm, y_mm), both, [], arm_turn, max(held.get("dz") or 0, GH.PUT_MIN_MM), held, ocfg, f, 0)[0]
                    first, second = [int(TR.wrap180(usual + 180))], [int(TR.wrap180(usual))]
                else:
                    first, second = both, []
            elif turn:                                               # Flip 180: handles at the top
                first, second = second, first
        elif kind == "place" and tray and turn and not boxed:         # rotation is off: only turned round
            first = [picked + turn]
        elif kind == "place" and boxed:                              # any way round will do: the way the fingers stand, unless there is no room
            first = first + [first[0] + k for k in _both_ways(TURN_STEP_DEG, TURN_MAX_DEG)] if ocfg["rotate"] else first
            if put_turn is not None:
                first = [t for t in (picked + int(put_turn) + k for k in (0, -360, 360)) if abs(t) <= ROT_PUT_MAX]
        path = None if way is None else way.get("path")              # the tray's joint move as tray_path.check() found it
        turn_to, hull = first[0], None
        dz_ = extra.get("dz_mm") if kind == "pick" else max(held.get("dz") or 0, GH.PUT_MIN_MM) if kind == "place" else None

        def lay(t):
            got = lay_(t)
            if got[2] or tray or kind != "place" or not lim.get("zone"):
                return got
            polys = list(got[0].get("pads_mm") or []) + ([got[1]] if got[1] is not None else [])
            detail, sentence_ = TZ.clear_of(polys, (x_mm, y_mm), self._reach_out(polys, (x_mm, y_mm)), lim["zone"], self.tcp_err_mm)
            return got[0], got[1], detail, sentence_

        def lay_(t):
            """Room for the fingers and the held tool, put down turned t. -> (finger_fit's dict, the tool's outline or None, refused, sentence)"""
            by = t - picked + (lies - held["heading_deg"] if straight and held.get("heading_deg") is not None else 0)
            hull_ = TR.turned(held["shape"], (x_mm, y_mm), by) if kind == "place" and held.get("shape") else None
            fit_ = self._room_below(kind, tray, area, (x_mm, y_mm), O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"], t), held, dets, T, intr, lim["table_z_mm"])
            if not fit_["ok"]:
                return fit_, hull_, fit_["reason"] or fit_["sentence"], fit_["sentence"]
            if tray and hull_ is not None:
                if not TR.inside_area([hull_], area):
                    return fit_, hull_, "the held tool would lie over the wall", "The tool would not fit there - too near the wall"
                other = TR.hit([hull_], dets, T, intr, lim["table_z_mm"])
                if other:
                    return fit_, hull_, "the held tool would lie on the " + other, "The tool would land on the %s" % P.tool(other)
            if not tray and hull_ is not None:                       # on the table: not on another tool, not on the tray's rim
                if TR.near_outline([hull_], TR.footprint(self._tray_file())):
                    return fit_, hull_, "the held tool would come within 5 mm of the tray", "The tool would hit the tray - click further away"
                other = TR.hit([hull_], dets, T, intr, lim["table_z_mm"])
                if other:
                    return fit_, hull_, "the held tool would lie on the " + other, "The tool would land on the %s" % P.tool(other)
            return fit_, hull_, "", ""
        if kind != "pick":
            tried = [first] if not boxed or kind == "move" else [[t] for t in first]
            failed = None
            for ways in tried:                                       # (more than one only for the round box: the smallest turn that fits)
                bad = refused
                if failed and lay(ways[0])[2]:                        # (no room there either: the arm's path does not matter)
                    continue
                if not bad:
                    turn_to, path, travel, bad, sentence = self._put_way(tray, q_path, lim, table_z, kind, (x_mm, y_mm), ways, second, arm_turn, dz_, held, ocfg, f, turn)
                fit, hull, room, room_sentence = lay(turn_to)
                if not bad and room:
                    bad, sentence = room, room_sentence
                if not bad or refused:
                    refused = bad
                    break
                failed = failed or (turn_to, path, travel, bad, sentence, fit, hull)
            else:
                turn_to, path, travel, refused, sentence, fit, hull = failed          # nothing fits: show and say it for the way they stand
            extra.update(g=fit["g"], opening_mm=fit.get("opening_mm"), clearance_mm=fit.get("clearance_mm"))
        else:
            turn_to = rot
        if straight and not refused and turn_to not in first and any(abs(TR.wrap180(turn_to - s)) < 1 for s in second):
            extra["cut_note"] = "The wrist cannot turn that far here: handles at the %s" % ("BOTTOM" if turn else "TOP")
        if kind == "place" and not refused and turn_to:
            self._ready_or_refuse(word, True)
        place = None
        if not tray and not refused and kind == "pick" and self.sequences and not self.out():      # (tray -> table: the person clicks where it goes)
            place, refused, sentence = self._destination(lim, f, T, intr, ocfg, cfg, dets, det, ring, orient, name, rot, extra, warnings)
        if kind == "pick" and not refused and way.get("via") == "home" and place is None and not self.out() and self._script_has(NEEDS_SHORT):
            extra["cut_note"] = ". ".join(x for x in (extra.get("cut_note"), OVER_HOME) if x)          # said before the countdown, never decided later
            warnings.append(OVER_HOME + " (%s)" % way.get("why_home"))
        if not refused and kind == "pick" and (rot or (place and place["turn"])):
            self._ready_or_refuse(word, True)

        # tray: always with the opening; table: PICKG / PLACEATG, or (an older script) the old commands, which open fully
        partly = tray or kind == "move" or self._script_has(NEEDS_OPEN)
        if kind == "pick" and not partly and not refused and fit["g"] != 0:
            refused, sentence = "this robot script opens the fingers fully: there is only room for %.0f mm" % fit["opening_mm"], "The robot needs the new script - redeploy"
        if tray:
            command = ("PICK#%d#%d#%d#%d#%d#%d#" % (x_mm, y_mm, extra["dz_mm"], rot, fit["g"], fit["m"] or 0) if kind == "pick" else
                       "PLACEAT#%d#%d#%d#%d#" % (x_mm, y_mm, turn_to, fit["g"]) if kind == "place" else
                       "TDIP#%d#%d#%d#" % (x_mm, y_mm, turn_to))
        elif kind != "move" and partly:
            command = ("PICKG#%d#%d#%d#%d#%d#%d#" % (x_mm, y_mm, extra["dz_mm"], rot, fit["g"], fit["m"] or 0) if kind == "pick" else
                       "PLACEATG#%d#%d#%d#%d#" % (x_mm, y_mm, turn_to, fit["g"]))
        else:
            command = command_xy(x_mm, y_mm, word) if kind != "pick" else "PICK#%d#%d#%d#" % (x_mm, y_mm, extra["dz_mm"])
            if rot:
                command += "%d#" % rot                         # PICK#x#y#dz#a#: the robot refuses a != 0 unless ROTATE_OK in its script
            if kind == "place" and turn_to != held.get("rot", 0):
                command += "%d#" % turn_to                     # without it the robot puts down the way it picked
        along = any("ALONG" in w for w in warnings)
        shown = turn_to
        if kind == "pick" and way is None or way is not None and way["deg"] is None:      # refused: the fingers as they were tried
            shown = int(round(TR.wrap180(_deg_of(jaw if turned_jaw is None else turned_jaw) - O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"], 0))))
        draw = self._draw(kind, lim, intr, T, u, v, cfg, jaw_axis=cfg["jaw_axis"], turn=shown, orient=orient, ring=ring, held=held,
                          along=along, refused=bool(refused))
        if unverified and kind == "pick":
            draw["turn"] = "jaw axis not verified"
        if rotation and orient and orient.get("fingers_px") and not orient["applied"] and orient["reliable"]:
            draw["pads_desired"] = orient["fingers_px"]                # where the pads WOULD be with the turn; "pads" are where they will really be
        draw["pads"] = fit.get("pads_px") or []                  # the fingers at the REAL opening, also when refused: it shows why
        if fit.get("moved_along_mm") or fit.get("shift_mm"):
            draw["contacts"] = []                                # (they belong to the point before it was moved)
        if hull is not None:
            draw["held"] = TR.pixels(hull, T, intr, lim["table_z_mm"])
        tw_ = extra.get("tweezers")
        if tw_ and tw_.get("ok"):
            draw["tweezers"] = {"joined": tw_["joined_px"], "tip": tw_["tip_px"], "grasp": tw_["grasp_px"]}
        if place:
            draw["dest"] = place["pixel"]
            draw["dest_axis"] = place["axis_px"]
        now = self.clock()
        ready_at = now + self.countdown_s if announced is None else max(now, min(now, announced) + self.countdown_s)
        label = (extra.get("cut_note") if kind == "place" else "") or P.countdown("dip" if tray and kind == "move" else kind, name, along)
        with self.lock:
            if self.stops != stops:                               # STOP while this was being worked out: it must not start a countdown
                raise ArmError("stopped")
            before = [{"class": d.class_name, "mask": d.mask, "clicked": d is det} for d in dets if getattr(d, "mask", None) is not None]
            hides = self._hides(f, T, intr, lim, extra, rot, now_turn) if kind == "pick" else None
            plan = dict(extra, tray=tray, path=path, travel=travel, via=None if way is None else way.get("via"), flip=bool(turn) and kind == "place", token=secrets.token_hex(8), pixel=[round(float(u), 1), round(float(v), 1)], source=source,
                        x_mm=x_mm, y_mm=y_mm, depth=facts, command=command, name=name, label=label,
                        jaw_axis=cfg["jaw_axis"], jaw_px=draw["jaw"], place=place,
                        orient=orient, rotation=rotation, rot_deg=rot, turn_deg=turn_to, draw=draw, view={"T": T, "intr": intr, "table_z_mm": lim["table_z_mm"], "before": before, "hides": hides},
                        created=now, not_before=ready_at, expires=now + PLAN_TTL_S, countdown_s=self.countdown_s,
                        allowed=not refused, refused=refused, reach={2: "ok", 1: "lower", 0: "no"}.get(code), warnings=warnings)
            self._event("plan", long_turn_why=(way or {}).get("long_why") or None, kind=kind, cls=plan.get("class"), pixel=plan["pixel"], source=source, x_mm=x_mm, y_mm=y_mm,
                        command=command, allowed=not refused, refused=refused, reach=plan["reach"], warnings=warnings, depth=facts,
                        rot_deg=rot, turn_deg=turn_to, path=path, wrist_travel_deg=travel, via=None if way is None else way.get("via"), opening_mm=extra.get("opening_mm"), clearance_mm=extra.get("clearance_mm"), moved_along_mm=extra.get("moved_along_mm"),
                        shift_mm=extra.get("shift_mm"), quality=plan.get("grasp_quality"), place=None if place is None else place["command"])
            if refused:
                self._say(sentence, P.WARN)
                self._keep_refused(f, dets, det, plan, refused, sentence)
            else:
                self.plan_ = dict(plan, flange=f.flange)
                self.msg = None
            out = dict(plan)
            out.pop("view")                           # matrices are not for the page
            return out                                # a refused target is returned (and shown as a status), never sent

    def _cloth_add(self, name, det, dets, f, T, intr, table_z, area):
        """How much higher than TRAY_PICK_FLOOR the cloth lies around this tool: 0 ... 3 mm, 1 when the depth does not say (tray_depth.py). The same
        number again while the tool lies there: a second try must really be lower. 0 with a script that has no TRAY_PICK_FLOOR."""
        if not area["measured"]:
            return 0
        ys, xs = det.mask.nonzero()
        at = G.table_points(float(xs.mean()), float(ys.mean()), T, intr, table_z)[0][:2]
        old = self._cloth.get(name)
        if old is not None and np.linalg.norm(old[0] - at) <= 20.0:
            return old[1]
        floor = TD.floor_mm(getattr(f, "depth_mm", None), det.mask, [d.mask for d in dets if d is not det and getattr(d, "mask", None) is not None], T, intr, table_z,
                            area, TR.footprint(self._tray_file()))
        add = TD.add_mm(floor, area["pick_floor"])
        self._cloth[name] = (at, add)
        self._event("cloth", cls=name, floor_mm=None if floor is None else round(floor, 1), add_mm=add)
        return add

    def _other_point(self, name, shape, mask, dets, g, shift, T, intr, z, jpx, ppm, axis_px, color, tweezers, ring, jaw_deg, heading=None):
        """The grasp point `shift` mm nearer the tip (- : the handles), or None where the class rules allow none: well inside the tool, no wider
        there (no finger ring), on the joined part of the tweezers, and for ring tools by grasp_point's own tests (distance to the holes)."""
        if g is None or name == "round box":
            return None
        heading = TR.heading_deg(name, shape, T, intr, z, ring, tweezers) if heading is None else heading
        if heading is None:
            return None
        ys, xs = shape.nonzero()
        d = np.array([math.cos(math.radians(heading)), math.sin(math.radians(heading))])
        pts = G.table_points(xs, ys, T, intr, z)[:, :2]
        at = float(G.table_points(g["u"], g["v"], T, intr, z)[0][:2] @ d) + shift
        s, q = pts @ d, pts @ np.array([-d[1], d[0]])
        here = np.abs(s - at) < 2.0
        if at - s.min() < OTHER_END_MM or s.max() - at < OTHER_END_MM or here.sum() < 5:
            return None
        lo, hi = float(q[here].min()), float(q[here].max())
        if hi - lo > (g.get("width_mm") or 0.0) + OTHER_WIDER_MM:
            return None
        if tweezers and tweezers.get("ok") and not 11.0 <= tweezers["s_from_joined_mm"] + shift <= tweezers["split_from_joined_mm"] - 11.0:
            return None
        if name == "scissors":                                     # it has finger rings but no rule of its own: as finger_fit._along
            rings = GP.ring_points(name, mask, color, ppm)
            if rings is None or len(rings) and np.abs(G.table_points(rings[:, 0], rings[:, 1], T, intr, z)[:, :2] @ d - at).min() < FF.FINGER_W / 2 + GP.HOLE_CLEAR_MM:
                return None
        xy = d * at + np.array([-d[1], d[0]]) * (lo + hi) / 2.0
        u, v = (float(k) for k in G.pixel_of([xy[0], xy[1], z], T, intr))
        if GP.handles(name):
            neigh = FF._neighbours(mask > 0, [k for k in dets if getattr(k, "mask", None) is not mask])[0]
            judge = FF._rings(name, mask > 0, color, jpx, ppm, neigh, axis_px)[0]
            r = judge(u, v) if judge else None
            return None if r is None else {"u": float(r[0]), "v": float(r[1]), "width_mm": r[2]}
        return {"u": u, "v": v, "width_mm": hi - lo}

    @staticmethod
    def _reach_out(polys, spot):
        """How far the open fingers (the links stand 22 mm wider than the tips) or the tool reach from the fingers' middle, whichever way they are turned."""
        return max([42.5 + FF.BODY_T] + [math.hypot(float(p[0]) - spot[0], float(p[1]) - spot[1]) for q in polys for p in q])

    def table_mask(self, f):
        """For the detector at HOME: the pixels it may see (table_zone.picture_mask), or None = the whole picture (TRAY, no zone, no pose)."""
        lim, _err = self.limits()
        if lim is None or not lim.get("zone") or getattr(f, "flange", None) is None:
            return None
        T = f.flange @ lim["T_fc"]
        if not V.is_capture_view(T, lim["T"]):
            return None
        key = (lim["saved"], f.color.shape[:2], tuple(np.round(T, 3).ravel()))
        if self._mask[0] != key:
            self._mask = (key, TZ.picture_mask(T, dict(f.intr), lim["table_z_mm"], lim["zone"], TR.footprint(self._tray_file())))
        return self._mask[1]

    def _known_there(self, dets, T, intr, z, size):
        """The tools Auto put into the tray that the model does not see now, as obstacles like the others."""
        import cv2
        from types import SimpleNamespace
        out = []
        for name, outline in self.known_in_tray:
            m = np.zeros(size, np.uint8)
            cv2.fillPoly(m, [np.int32(np.round(TR.pixels(outline, T, intr, z)))], 1)
            m = m > 0
            if m.any() and not any(getattr(d, "mask", None) is not None and (d.mask & m).sum() > 0.3 * min(d.mask.sum(), m.sum()) for d in dets):
                out.append(SimpleNamespace(class_name=name, score=0.0, mask=m, box=None, polygon=[]))
        return out

    def _held_now(self):
        return self.dry_info if self.dry_run else self.held_info

    def _end_of_the_held_one(self, dets, frame, T, intr, lim, held, look_turn):
        """The held tool as it hangs in the picture: which way its tip points, as the angle it had when it was picked. None: still not clear."""
        rest = self._not_the_held_one(dets, frame, T, intr, lim, held, look_turn)
        mine = [d for d in dets if not any(d is k for k in rest)]
        if len(mine) != 1 or not hasattr(GP, "which_end"):
            return None
        end = GP.which_end(self.held_name, mine[0].mask, getattr(frame, "color", None))
        if not end["known"]:
            return None
        p = G.table_points([end["ring_px"][0], end["tip_px"][0]], [end["ring_px"][1], end["tip_px"][1]], T, intr, lim["table_z_mm"])[:, :2]
        return TR.wrap180(_deg_of(p[1] - p[0]) - look_turn + held.get("rot", 0))

    def _keep_refused(self, f, dets, det, plan, reason, sentence):
        """The picture of a refusal, for looking at real cases later. The same refusal at the same place only once in a while."""
        if not self.refused_dir or plan["kind"] not in ("pick", "place"):
            return
        key, now = (plan["name"], sentence, plan["x_mm"] // 10, plan["y_mm"] // 10), self.clock()
        if self._last_refused[0] == key and now - self._last_refused[1] < REFUSED_AGAIN_S:
            return
        self._last_refused = (key, now)
        try:
            from . import refused_pictures
            refused_pictures.save(getattr(f, "color", None), dets, det, plan["pixel"], reason, sentence, folder=self.refused_dir,
                                  extra={k: plan.get(k) for k in ("kind", "class", "name", "command", "x_mm", "y_mm", "tray", "source", "grasp_quality")})
        except Exception as e:                                     # noqa: BLE001 - a picture must never stop a plan
            self.log("arm: the refused picture was not kept (%s)" % e)

    # -- for Auto: places in the tray
    def _tray_view(self):
        """(limits with the tray FLOOR as the plane, T, intr, joints) while the arm stands still at TRAY, else None."""
        lim, _err = self.limits()
        a, f, q = TR.area(), self.cam.newest(), self.joints_now()
        if lim is None or a is None or q is None or not self.at_tray() or f is None or getattr(f, "flange", None) is None or self.cam.moved_since(f):
            return None
        lim = dict(lim, table_z_mm=lim["table_z_mm"] + TR.LIES_MM)
        return lim, self._true_view(lim, f, f.flange @ lim["T_fc"]), dict(f.intr), [math.radians(v) for v in q]

    def slot_pixel(self, xy_mm):
        """Holding, at TRAY: the pixel to click so that the MIDDLE of the held tool comes to lie at xy_mm, put down straight. None: not now."""
        view, held = self._tray_view(), self._held()
        if view is None or not held:
            return None
        lim, T, intr, q = view
        mid = np.zeros(2)
        if held.get("shape") and self.held_name != "round box":
            ref = O.jaw_angle_deg(lim["ref_rotvec"], G.settings(self.grasp_path)[0]["jaw_axis"], 0)
            up, heading, picked = TR.up_deg(T, intr, lim["table_z_mm"], TR.angle_of_tray(self._tray_file())), held.get("heading_deg"), held.get("rot", 0)
            lies = TR.lies_deg(ref, picked, heading)
            d, ways = np.array([math.cos(math.radians(up)), math.sin(math.radians(up))]), []
            for end in ((0.0, 180.0) if TR.either_end(self.held_name) else (0.0,)):
                hull = np.array(TR.turned(held["shape"], (0.0, 0.0), up - (lies if heading is None else heading) + end))
                at = np.zeros(2)
                for axis in (d, np.array([-d[1], d[0]])):
                    k = hull @ axis
                    at = at + axis * (k.min() + k.max()) / 2.0
                ways.append((at, int(round(TR.wrap180(up - lies + picked + end)))))
            if len(ways) > 1:                                      # the end plan() will take: the one that turns the wrist least
                off, dz = lim["tcp_offset_mm"] or (25.0, 0.0, 200.0), max(held.get("dz") or 0, GH.PUT_MIN_MM)
                r = [TP.check(q, lim["ref_rotvec"], np.array(xy_mm) - at, t, lim["table_z_mm"] - TR.LIES_MM, "place", dz, held.get("dz") or 0, off,
                              self.tcp_err_mm) for at, t in ways]
                ways = [ways[min((0, 1), key=lambda k: (not r[k]["ok"], abs(r[k]["w3_turn_deg"] or 0.0)))]]
            mid = ways[0][0]
        u, v = G.pixel_of([xy_mm[0] - mid[0], xy_mm[1] - mid[1], lim["table_z_mm"]], T, intr)
        return float(u), float(v)

    def slot_ok(self, cls, xy_mm):
        """Can the arm put a straight tool of that class down there: path, joint limits, fingers inside the walls? -> (ok, sentence)"""
        view = self._tray_view()
        if view is None:
            return False, "Press Tray in Manual first"
        lim, T, intr, q = view
        a, off = TR.area(), lim["tcp_offset_mm"] or (25.0, 0.0, 200.0)
        ref = O.jaw_angle_deg(lim["ref_rotvec"], G.settings(self.grasp_path)[0]["jaw_axis"], 0)
        up = TR.up_deg(T, intr, lim["table_z_mm"], TR.angle_of_tray(self._tray_file()))
        turns = [int(round(TR.wrap180(up - ref + k))) for k in (90.0, -90.0)] if cls != "round box" else [int(round(TP.turn_deg(q, lim["ref_rotvec"])))]
        said = ""
        for t in turns:
            if not TR.inside_area(TR.pads(xy_mm, ref + t, 70.0 if cls == "round box" else 25.0, a), a):
                said = said or FF.WALL
                continue
            r = TP.check(q, lim["ref_rotvec"], xy_mm, t, lim["table_z_mm"] - TR.LIES_MM, "place", GH.PUT_MIN_MM, GH.PUT_MIN_MM, off, self.tcp_err_mm)
            if r["ok"]:
                return True, ""
            said = said or r["sentence"]
        return False, said

    def outline_of(self, det):
        """A detection of the CURRENT view: its middle and outline in the base frame. None: no mask or no view."""
        m = getattr(det, "mask", None)
        lim, f = self.limits()[0], self.cam.newest()
        if m is None or not m.any() or lim is None or f is None or getattr(f, "flange", None) is None:
            return None
        z = lim["table_z_mm"] + TR.LIES_MM * bool(self.at_tray())
        T, intr = self._true_view(lim, f, f.flange @ lim["T_fc"]), dict(f.intr)
        shape = GP.largest_blob(m)
        ys, xs = shape.nonzero()
        at = G.table_points(float(xs.mean()), float(ys.mean()), T, intr, z)[0][:2]
        hull = np.array(TR.turned(TR.shape_of(shape, T, intr, z, float(xs.mean()), float(ys.mean())), at, 0.0))
        a = math.radians(TR.angle_of_tray(self._tray_file()))
        mid = np.zeros(2)
        for axis in (np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])):
            k = hull @ axis
            mid = mid + axis * (k.min() + k.max()) / 2.0
        return {"class": det.class_name, "xy_mm": [round(float(v), 1) for v in mid], "outline_mm": [[round(float(v), 1) for v in p] for p in hull],
                "heading_deg": TR.heading_deg(det.class_name, shape, T, intr, z)}

    def _tray_file(self):
        return os.path.join(os.path.dirname(self.path), "tray_position.json")

    def home_deg(self):
        """HOME's joints (deg) as the robot really goes to them (W3_BACK: wrist 3 one turn less)."""
        q = self.capture.get("joints_deg")
        return None if not q or len(q) != 6 else TR.wound(q, self._back())

    def tray_deg(self):
        """TRAY's joints (deg), the same way."""
        return TR.joints_deg(back=self._back())

    def _back(self):
        """W3_BACK of the script the robot really runs: only one with -short1 has it. (A dry run sends nothing: the turn the arm stands in.)"""
        if self.dry_run:
            q = self.joints_now()
            return TR.w3_back() and (q is None or q[5] < 90.0)
        return self._script_has(NEEDS_SHORT) and TR.w3_back()

    def home_turn(self):
        """How far HOME would turn wrist 3 from where it is now (deg, whole turns counted); None: not known."""
        q, home = self.joints_now(), self.home_deg()
        return None if q is None or home is None else home[5] - q[5]

    def _pick_way(self, tray, q, lim, table_z, xy_mm, dz_mm, theta, name, heading, ocfg, cfg, avoid=None):
        """Which way round to grab, chosen TOGETHER with the put-down that follows (docs/V12_CONTRACT.md, section 7). The fingers are the same after
        half a turn, so theta and theta +-180 (+-360) are compared by what wrist 3 REALLY turns, move by move: now -> the tool -> TRAY -> down
        straight in the middle of the tray, handles at the bottom -> TRAY. Only ways that pass every check count; one that goes straight to TRAY
        comes before one that has to go over HOME. -> {"deg" (None: impossible), "why", "sentence", "travel", "via" ("tray" / "home" / None),
        "path", + what grasp_orientation.plan() shows}"""
        none = {"q6_start_deg": None, "q6_end_deg": None, "travel_deg": None, "max_joint_deg": None, "height_mm": None, "path": None, "via": None, "travel": {}}
        if q is None:
            return dict(none, deg=None, why="no joint positions with this picture: the path cannot be checked", sentence="No robot position - targets need the robot")
        c, off = TP.constants(), lim["tcp_offset_mm"] or (25.0, 0.0, 200.0)
        theta = int(theta)
        cands = [t for t in dict.fromkeys([theta] + [theta + k for k in ((-180, 180, -360, 360) if theta > 0 else (180, -180, 360, -360))]) if abs(t) <= ROT_PICK_MAX]
        if tray:
            cands = list(dict.fromkeys(int(TR.wrap180(t)) for t in cands))
        elif not ocfg["rotate"]:
            cands = [theta]
        if avoid:                                                  # Auto's second try: really the other way round
            cands = [t for t in cands if all(abs(TR.wrap180(t - k)) > 10.0 for k in avoid)]
            if not cands:
                return dict(none, deg=None, why="every other way round is excluded (avoid %s)" % list(avoid), sentence="No other way round here")
        j_limit = min(ocfg["j_limit_deg"], math.degrees(c["J_LIM"]))
        q_tray = q if tray else [math.radians(v) for v in self.tray_deg() or ()]
        home = self.home_deg()
        to_tray = bool(q_tray) and (tray or self.sequences) and TR.area() is not None and home is not None
        put_dz, jaw_ref, up = max(dz_mm, GH.PUT_MIN_MM), O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"], 0), None
        if to_tray and name != "round box" and ocfg["rotate"]:
            up = self._tray_up(lim, q_tray)
        out, bad, tries = [], None, {}
        for t in cands:
            tries[t] = "out of reach or a joint limit"
            if tray:
                p = TP.check(q, lim["ref_rotvec"], xy_mm, t, table_z, "pick", dz_mm, 0, off, self.tcp_err_mm, c)
                if not p["ok"]:
                    tries[t] = p["detail"]
                    bad = bad or dict(none, deg=None, why=p["detail"], sentence=p["sentence"], path=p)
                    continue
                r = dict(none, q6_start_deg=p["w3_from_deg"], q6_end_deg=p["w3_to_deg"], travel_deg=p["w3_turn_deg"], max_joint_deg=p["max_joint_deg"], height_mm=p["height_mm"],
                         path=p, travel={"pick": abs(p["w3_turn_deg"]), "carry": abs(p["w3_turn_deg"])})
            else:
                p = O.wrist_path(q, lim["ref_rotvec"], xy_mm, table_z, dz_mm, t, j_limit if t else 360.0, back=True, tcp_err_mm=self.tcp_err_mm)
                if not p["ok"]:
                    tries[t] = p["why"]
                    bad = bad or dict(none, deg=None, why=p["why"], sentence="Can't turn the gripper there - move the tool" if t else "Out of reach")
                    continue
                r = dict(none, **{k: p[k] for k in ("q6_start_deg", "q6_end_deg", "travel_deg", "max_joint_deg", "height_mm")}, travel={"pick": p["wound_deg"]})
                if to_tray:
                    way = TP.carry(p["q_above"], q_tray, dz_mm, table_z, off, c)
                    w3 = math.degrees(p["q_above"][5])
                    r["via"] = "tray" if way["ok"] and self._script_has(NEEDS_SHORT) and not self.out() else "home"      # (tray -> table: it stays at the table)
                    r["why_home"] = way["why"]
                    if r["via"] == "home" and abs(w3 - home[5]) > 180.0:           # HOME would wind the wrist more than half a turn: not by surprise
                        tries[t] = "HOME would turn wrist 3 by %.0f deg" % (home[5] - w3)
                        bad = bad or dict(none, deg=None, why="HOME would turn wrist 3 by %.0f deg after a pick turned %+d deg" % (home[5] - w3, t),
                                          sentence="Can't turn the gripper there - move the tool")
                        continue
                    r["travel"]["carry"] = round(abs(way["w3_turn_deg"]) if r["via"] == "tray" else abs(w3 - home[5]) + (0.0 if self.out() else abs(home[5] - math.degrees(q_tray[5]))), 1)
            put_ok = True
            if to_tray and self.out():                             # ... on the TABLE, from HOME
                turned = self._table_put(dict(lim, table_z_mm=table_z), t, name, heading, jaw_ref, put_dz, j_limit) if ocfg["rotate"] else 0.0
                put_ok = turned is not None
                r["travel"]["place"] = round(turned or 0.0, 1)
            elif to_tray:                                            # the put-down it will need (its spot is not known yet: the middle of the tray)
                a = TR.area()
                turn = int(round(TP.turn_deg(q_tray, lim["ref_rotvec"]) if up is None else TR.wrap180(up - TR.lies_deg(jaw_ref, t, heading) + t)))
                ends = [turn] if up is None or not TR.either_end(name) else [turn, int(TR.wrap180(turn + 180))]      # tweezers: whichever end is nearer
                puts = [TP.check(q_tray, lim["ref_rotvec"], ((a["x_lo"] + a["x_hi"]) / 2, (a["y_lo"] + a["y_hi"]) / 2), k, lim["table_z_mm"] - (TR.LIES_MM if tray else 0),
                                 "place", put_dz, put_dz, off, self.tcp_err_mm, c) for k in ends]
                put = min(puts, key=lambda k: (not k["ok"], abs(k["w3_turn_deg"] or 0.0)))
                put_ok = put["ok"]
                r["travel"].update(place=abs(put["w3_turn_deg"] or 0.0), back=abs(put["w3_turn_deg"] or 0.0))
            r["travel"]["total"] = round(sum(r["travel"].values()), 1)
            out.append(((r["via"] == "home", not put_ok, r["travel"]["total"]), dict(r, deg=t, why="", sentence="")))
        if not out:
            return bad
        rank, best = min(out, key=lambda k: k[0])
        return dict(best, long_why=self._why_long(best, rank, out, cands, tries, avoid, TP.turn_deg(q, lim["ref_rotvec"]) if tray else 0.0, tray))

    @staticmethod
    def _why_long(best, rank, out, cands, tries, avoid, now, tray):
        """A pick turned by more than LONG_TURN_DEG from how the gripper stands: why no shorter way was taken (for the log). "" otherwise."""
        size = lambda t: abs(TR.wrap180(t - now)) if tray else abs(t - now)                       # noqa: E731
        if size(best["deg"]) <= LONG_TURN_DEG:
            return ""
        why = []
        for t in (t for t in cands if size(t) < size(best["deg"])):
            other = next((k for k in out if k[1]["deg"] == t), None)
            if other is None:
                why.append("%+d: limit (%s)" % (t, tries.get(t, "?")))
            elif other[0][0] and not rank[0]:
                why.append("%+d: limit (it would have to go over HOME: %s)" % (t, other[1].get("why_home")))
            elif other[0][1] and not rank[1]:
                why.append("%+d: put-down direction (the arm could not put it down straight afterwards)" % t)
            else:
                why.append("%+d: put-down direction (%.0f deg of wrist travel in all, this way %.0f)" % (t, other[0][2], rank[2]))
        if avoid:
            why.append("excluded after a failed try: %s" % list(avoid))
        return "; ".join(why) or "no shorter way closes across the tool"

    def _turn_off_now(self, tray=False):
        """Wrist 3 stands a whole turn away from the stored HOME / TRAY: no job may start (its HOME steps would make that turn by surprise)."""
        return TR.turn_off(self.joints_now(), self.tray_deg() if tray else self.home_deg())

    def _tray_up(self, lim, q_tray):
        """The base direction that is up in the picture at TRAY, along the tray's short side."""
        F = np.array(TP.flange_pose(np.array(q_tray, float)))
        F[:3, 3] *= 1000.0
        intr = {"fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0}       # (a direction at the picture's middle: the exact lens does not matter)
        return TR.up_deg(F @ lim["T_fc"], intr, lim["table_z_mm"], TR.angle_of_tray(self._tray_file()))

    def _put_way(self, tray, q, lim, table_z, kind, xy_mm, first, second, arm_turn, dz_mm, held, ocfg, frame, flipped):
        """The turn of a put-down (or an empty move): exactly one of `first`, the way that turns wrist 3 least; on the TABLE one of `second` (handles
        at the other end) when none of them can be done, in the tray never by itself. -> (turn, path, travel, refused, sentence)."""
        if tray:
            c, off = TP.constants(), lim["tcp_offset_mm"] or (25.0, 0.0, 200.0)
            go = lambda ts: [dict(TP.check(q, lim["ref_rotvec"], xy_mm, t, table_z, kind, dz_mm, held.get("dz") or 0, off, self.tcp_err_mm, c), turn=t)      # noqa: E731
                             for t in dict.fromkeys(int(TR.wrap180(t)) for t in ts)]
            tried = go(first)
            good = [r for r in tried if r["ok"]]
            if good:
                r = min(good, key=lambda k: abs(k["w3_turn_deg"]))
                w = abs(r["w3_turn_deg"])
                return r["turn"], r, {"place": w, "back": w, "total": round(2 * w, 1)}, "", ""
            sentence = tried[0]["sentence"]
            if second and any(r["ok"] for r in go(second)):
                sentence += " - switch Flip 180 off" if flipped else " - try Flip 180"
            return tried[0]["turn"], tried[0], {}, tried[0]["detail"], sentence
        if q is None:
            return first[0], None, {}, "no joint positions with this picture: the path cannot be checked", "No robot position - targets need the robot"
        if kind == "move":
            refused, sentence = self._path_check(lim, frame, ocfg, kind, xy_mm, arm_turn, first[0], dz_mm)
            return first[0], None, {}, refused, sentence
        failed = None
        for ends in (first,) if self.out() and second else (first, second):       # tray -> table: the handles are never turned round silently
            good = []
            for t in dict.fromkeys(w + k for w in ends for k in ((0, -360, 360) if second else (0,)) if abs(w + k) <= ROT_PUT_MAX):
                turning = bool(arm_turn or t)
                r = O.wrist_path(q, lim["ref_rotvec"], xy_mm, lim["table_z_mm"], dz_mm, t, ocfg["j_limit_deg"] if turning else 360.0, deg_from=arm_turn, back=turning,
                                 tcp_err_mm=self.tcp_err_mm)
                if r["ok"]:
                    good.append((r["wound_deg"] + r["wound_back_deg"], t, r))
                else:
                    failed = failed or (t, r["why"], "Can't turn the gripper there - move the tool" if turning else "Out of reach")
            if good:
                total, t, r = min(good, key=lambda k: k[0])
                return t, None, {"place": r["wound_deg"], "back": r["wound_back_deg"], "total": round(total, 1)}, "", ""
        if self.out() and second:
            return failed[0], None, {}, failed[1], "The arm can't put it straight there - click another spot or %s Flip 180" % ("switch off" if flipped else "try")
        return failed[0], None, {}, failed[1], failed[2]

    def _not_the_held_one(self, dets, frame, T, intr, lim, held, look_turn):
        """The detections without the held tool, which hangs into the picture near its lower edge: same class, and mostly where it must be."""
        hides = self._hides(frame, T, intr, lim, dict(held, dz_mm=held.get("dz")), held.get("rot", 0), look_turn)
        with_mask = next((d for d in dets if getattr(d, "mask", None) is not None), None)
        if hides is None or with_mask is None:
            return dets
        zone = CY.hidden_zone(hides, with_mask.mask.shape, T, intr, lim["table_z_mm"])
        return [d for d in dets if d.class_name != self.held_name or getattr(d, "mask", None) is None or (d.mask & zone).sum() < 0.6 * d.mask.sum()]

    def _table_put(self, lim, t, name, heading, jaw_ref, put_dz, j_limit):
        """Tray -> table: what wrist 3 turns to put a tool picked with the turn t down straight, handles at the bottom, from HOME, and back. Its
        spot is not known yet: the middle of the free table. -> deg or None (cannot be done there)."""
        b, edge = lim["box_mm"], TR.footprint(self._tray_file())
        y_lo = b["y_lo"] if edge is None else max(b["y_lo"], float(edge[:, 1].max()))
        spot = ((b["x_lo"] + b["x_hi"]) / 2.0, (y_lo + b["y_hi"]) / 2.0)
        if name == "round box":
            return 0.0
        intr = {"fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0}
        want = int(round(TR.wrap180(TR.up_deg(lim["T"], intr, lim["table_z_mm"], TR.angle_of_tray(self._tray_file()) if lim.get("zone") else None) - TR.lies_deg(jaw_ref, t, heading) + t)))
        ways = [O.wrist_path([math.radians(v) for v in self.home_deg()], lim["ref_rotvec"], spot, lim["table_z_mm"], put_dz, w, j_limit, back=bool(w),
                             tcp_err_mm=self.tcp_err_mm) for w in [e + k for e in ((want, want + 180) if TR.either_end(name) else (want,)) for k in (0, -360, 360)] if abs(w) <= ROT_PUT_MAX]
        return min((r["wound_deg"] + r["wound_back_deg"] for r in ways if r["ok"]), default=None)

    def _cut_off(self, mask, frame, w, h):
        """"" or why the mask is truncated (touching the picture's border, or the training crop the detector saw)."""
        ys, xs = mask.nonzero()
        crop = self.crop_of(frame) if self.crop_of else None
        x0, y0, x1, y1 = crop if crop else (0, 0, w, h)
        if xs.min() < x0 + EDGE_PX or ys.min() < y0 + EDGE_PX or xs.max() >= x1 - EDGE_PX or ys.max() >= y1 - EDGE_PX:
            return "the mask touches the %s border: the tool is cut off" % ("training crop's" if crop else "picture's")
        return ""

    def _destination(self, lim, frame, T, intr, ocfg, cfg, dets, det, ring, orient, name, rot, extra, warnings):
        """The put-down that follows this pick, checked BEFORE anything moves (never pick up what cannot be put down).
        -> (place or None, refused detail or "", sentence)."""
        slots, err = self.destinations()
        if err:
            warnings.append(err)
        if name not in slots:
            return None, "", ""
        z, dz = lim["table_z_mm"], extra["dz_mm"]
        others = [d for d in dets if d is not det]
        slot = CY.free_slot(slots[name], others, T, intr, z)
        if slot is None:
            return None, "every destination for %s has a tool on it" % name, "The destination for the %s is full" % P.tool(name)
        if not CY.slot_in_view(slot, T, intr, z):
            return None, "the destination is outside the capture view: it cannot be checked", "The destination is not in view - fix destinations.json"
        x, y = int(round(slot["x_mm"])), int(round(slot["y_mm"]))
        tool_deg = orient["tool_deg"] if orient and orient["reliable"] else None
        heading = None
        dbg = (ring or {}).get("debug") or {}
        if dbg.get("ring_end") and dbg.get("blade_end"):        # ring tools: which END points where (from the ring end to the tip)
            a = G.table_points([dbg["ring_end"][0], dbg["blade_end"][0]], [dbg["ring_end"][1], dbg["blade_end"][1]], T, intr, z)
            heading = math.degrees(math.atan2(a[1, 1] - a[0, 1], a[1, 0] - a[0, 0])) % 360.0
        turns, want = [rot], slot["axis_deg"]
        if want is not None:
            if ocfg["rotate"] and tool_deg is not None:
                turns = CY.place_turns(rot, tool_deg, heading, want)
            else:
                warnings.append("put down the way it is picked: %s" % ("gripper rotation is off" if not ocfg["rotate"] else "no reliable tool axis"))
        bad = check_xy(x, y, lim)
        if bad:
            return None, "destination: " + bad, "The destination is outside the work area"
        if R.lookup(self.reach_map(), x, y) == 0 and not any(turns):
            return None, "destination x %d, y %d mm is out of reach (reach map)" % (x, y), "The destination is out of reach"
        for turn in turns:                                  # the first way round the arm can do, wrist limits included
            r = O.wrist_path(self._joints(frame), lim["ref_rotvec"], (x, y), z, dz, turn, ocfg["j_limit_deg"] if turn else 360.0, back=bool(turn),
                             tcp_err_mm=self.tcp_err_mm)
            if r["ok"]:
                break
        if not r["ok"]:
            return None, "destination: " + r["why"], "Can't reach the destination turned like that" if turn else "The destination is out of reach"
        lies = None if tool_deg is None else CY.final_axis(tool_deg, rot, turn)
        fit = self._room_below("place", False, None, (x, y), O.jaw_angle_deg(lim["ref_rotvec"], cfg["jaw_axis"], turn), {"width_mm": extra.get("width_mm"), "pos": None}, others, T, intr, z)
        if not fit["ok"]:
            return None, "destination: " + (fit["reason"] or fit["sentence"]), "No room for the fingers at the destination"
        if self._script_has(NEEDS_OPEN):
            command = "PLACEATG#%d#%d#%d#%d#" % (x, y, turn, fit["g"])
        else:
            command = "PLACEAT#%d#%d#" % (x, y) + ("%d#" % turn if turn != rot else "")
        u, v = G.pixel_of([x, y, z], T, intr)
        length = (orient or {}).get("length_mm") or 60.0
        return {"x_mm": x, "y_mm": y, "turn": turn, "command": command, "axis_deg": lies if want is not None and ocfg["rotate"] else None,
                "sorted": True, "pixel": [round(float(u), 1), round(float(v), 1)],
                "axis_px": None if lies is None else O._line_px((x, y), lies, max(length, 30.0), T, intr, z),
                "info": {"x_mm": x, "y_mm": y, "name": name, "class": name, "turn_deg": turn, "g": fit["g"]}}, "", ""

    @staticmethod
    def _joints(frame):
        """The robot's joints (rad) when the picture was taken; the reach / wrist checks start from them."""
        q = getattr(frame, "q", None)
        return None if q is None or len(q) != 6 else list(q)

    def _room_below(self, kind, tray, area, xy, jaw_deg, held, dets, T, intr, z):
        """The fingers over a put-down spot (or the empty test): how far to open there, and is there room. -> finger_fit's dict."""
        edge = TR.footprint(self._tray_file())
        partly = tray or self._script_has(NEEDS_OPEN)
        if kind == "place" and partly:
            pos = held["pos"] if "pos" in held else None if self.dry_run else self.gripper_view().get("pos")
            return FF.fit_release(xy, held.get("width_mm"), pos, dets, T, intr, z, jaw_deg, walls=area, keepout=edge)
        a = area or TR.area() or TR.FINGERS                        # the empty test: the fingers as they are; an older script lets go fully open
        pos = self.gripper_view().get("pos") if tray else 0
        opened = TR.open_at(0 if pos is None else int(pos), a) if tray else a["stroke"]
        polys = TR.pads(xy, jaw_deg, opened, a)
        out = {"ok": True, "g": 0 if pos is None else int(pos), "m": 0, "opening_mm": round(opened, 1), "clearance_mm": None, "reason": "", "sentence": "",
               "pads_px": [TR.pixels(q, T, intr, z) for q in polys]}
        if kind == "move" and not tray:
            return dict(out, pads_px=[])                            # above the table only
        if tray and not TR.inside_area(polys, a):
            return dict(out, ok=False, reason="the fingers would not stay inside the tray floor", sentence=FF.WALL)
        if not tray and TR.near_outline(polys, edge):
            return dict(out, ok=False, reason="the open fingers would come within 5 mm of the tray", sentence=FF.EDGE)
        other = TR.hit(polys, dets, T, intr, z)
        if other:
            return dict(out, ok=False, reason="the fingers would touch the " + other, sentence="The fingers would hit the %s" % P.tool(other))
        return out

    def _hides(self, frame, T, intr, lim, extra, rot, look_turn):
        """The part of the picture the picked tool will hide when the arm looks again from here (HOME / TRAY), hanging from the closed fingers
        as it was gripped: a pixel polygon, or None. What lies under it cannot be judged by eye (cycle.compare)."""
        off = getattr(frame, "tcp_offset", None)
        if off is None or not extra.get("shape"):
            return None
        tcp = frame.flange[:3, :3] @ (np.array(off[:3], float) * 1000.0) + frame.flange[:3, 3]
        a = math.radians(look_turn)
        ex, ey = self.tcp_err_mm
        xy = (tcp[0] - (ex - math.cos(a) * ex + math.sin(a) * ey), tcp[1] - (ey - math.sin(a) * ex - math.cos(a) * ey))      # the jaws' real centre
        z = tcp[2] - (extra.get("dz_mm") or 0)
        pts = TR.turned(extra["shape"], xy, look_turn - rot)
        cam = [T[:3, :3].T @ (np.array([p[0], p[1], z]) - T[:3, 3]) for p in pts]
        if min(c[2] for c in cam) < 50.0:
            return None
        return TR.pixels(pts, T, intr, z)

    def _path_check(self, lim, frame, ocfg, kind, xy_mm, turn_from, turn_to, dz_mm):
        """The FINAL grasp / put-down position with its final orientation, along the whole path the robot takes, from the LIVE joints
        (offline UR3e kinematics; the robot checks again with its own). -> ("", "") or (detail, sentence)."""
        q = self._joints(frame)
        if q is None:
            return "no joint positions with this picture: the path cannot be checked", "No robot position - targets need the robot"
        turning = bool(turn_from or turn_to)
        r = O.wrist_path(q, lim["ref_rotvec"], xy_mm, lim["table_z_mm"], dz_mm, turn_to, ocfg["j_limit_deg"] if turning else 360.0,
                         deg_from=turn_from, back=turning and kind != "move")
        if r["ok"]:
            return "", ""
        return r["why"], "Can't turn the gripper there - move the tool" if turning else "Out of reach"

    def _draw(self, kind, lim, intr, T, u, v, cfg, jaw_axis, turn, orient, ring, held, along, refused):
        """ONE overlay for the page: where (pixel), the tool's axis, the jaw closing line and fingertips AS THE ROBOT WILL USE THEM
        (turn = what it will really do), the expected contacts, and the turn in words."""
        z = lim["table_z_mm"]
        c = [float(x) for x in G.table_points(u, v, T, intr, z)[0][:2]]
        jaw_deg = O.jaw_angle_deg(lim["ref_rotvec"], jaw_axis, turn)
        out = {"at": [round(float(u), 1), round(float(v), 1)], "jaw": O._line_px(c, jaw_deg, cfg["opening_mm"], T, intr, z), "jaw_warn": along,
               "axis": None, "pads": [], "contacts": [], "turn": ""}
        dbg = (ring or {}).get("debug") or {}
        if orient and orient["reliable"]:
            out["axis"] = orient["axis_px"]
        elif dbg.get("axis"):
            out["axis"] = dbg["axis"]
        elif kind == "place" and held.get("tool_deg") is not None:         # how the held tool will lie (same angle as it was picked)
            out["axis"] = O._line_px(c, held["tool_deg"], max(held.get("length_mm") or 30.0, 30.0), T, intr, z)
        if not refused:
            if ring and ring.get("ok"):
                out["pads"], out["contacts"] = dbg.get("pads", []), dbg.get("contacts", [])
            elif kind != "move":
                out["pads"] = O.finger_polygons_px(c, jaw_deg, cfg["opening_mm"], T, intr, z)
        if kind == "pick" and orient and orient["reliable"] and orient.get("theta0_deg"):
            would = orient["rot_deg"] or orient["theta0_deg"]
            out["turn"] = "turn %+d deg" % would + ("" if orient["applied"] else " (rotation off)")
        elif kind == "place" and turn:
            out["turn"] = "turn %+d deg" % turn
        return out

    def _target(self, u, v, T, intr, lim, det, frame=None):
        """Base (x, y, z) mm of pixel (u, v). A tool: along the ray at its mask's depth, when that depth is believable. Otherwise, and
        for an empty spot: where the ray meets the table (a tool: a little above it). -> (xyz, facts)"""
        z_table = lim["table_z_mm"]
        if det is not None:
            try:
                frames, intr2 = C.grab_frames(self.cam, gate=lambda: self._view(lim))
            except C.CalibError as e:
                self._refuse("No fresh picture - try again", str(e))
            if frame is not None and any(V.pose_differs(x.flange, frame.flange, 1.0, 0.2) for x in frames):
                self._refuse("The arm moved - click again", "the depth pictures were not all taken from the same pose")
            zmask = G.mask_depth_mm([x.depth_mm for x in frames], det.mask)
            if zmask is not None:
                cam = np.array([(u - intr2["ppx"]) / intr2["fx"] * zmask, (v - intr2["ppy"]) / intr2["fy"] * zmask, zmask])
                base = T[:3, :3] @ cam + T[:3, 3]
                if z_table - 15.0 <= base[2] <= z_table + 60.0:
                    return [float(c) for c in base], {"from": "mask", "z_mm": round(float(zmask), 1)}
        top = TOOL_TOP_BY_CLASS.get(getattr(det, "class_name", ""), TOOL_TOP_MM) if det is not None else 0.0
        pts, ok = V.rays_to_table([u], [v], T, intr, z_table + top)
        if not ok[0]:
            self._refuse("That spot is not on the table", "the camera ray through this pixel does not meet the table")
        return [float(c) for c in pts[0]], {"from": "table"}

    def cancel(self):
        with self.lock:
            had = self.plan_ is not None or self.home_warning is not None
            self.plan_ = self.home_warning = None
            if had:
                self._event("cancel")
            return had

    # -- 2. go: after the countdown, re-checked, sent
    def go(self, token):
        stops = self.stops                                 # a STOP from here on ends whatever this call starts
        with self.lock:
            p = self.plan_
            now = self.clock()
            if p is None or not secrets.compare_digest(str(token), p["token"]):
                raise ArmError("no such plan (cancelled, replaced or expired): click the target again")
            if now > p["expires"]:
                self.plan_ = None
                self._refuse("Click again", "the plan expired: click the target again")
            if now < p["not_before"]:
                raise ArmError("the %.0f s countdown is not over yet" % self.countdown_s)
            if self.busy():
                raise ArmError("the arm or the gripper is moving")
            self.plan_ = None
            if (p["kind"] == "pick" and self.holding()) or (p["kind"] == "place" and not self.holding()):
                self._refuse("Hand is full" if self.holding() else "Nothing to put down")
            lim, err = self.limits()
            if lim is None:
                self._refuse("Not calibrated - see the log", err, P.BAD)
            f, _T = self._view(lim)                            # the arm must be still ...
            if V.pose_differs(f.flange, p["flange"], 1.0, 0.2):  # ... and where the target was picked from
                self._refuse("The arm moved - click again", "the arm moved between the click and the send")
            bad = "" if p.get("tray") else check_xy(p["x_mm"], p["y_mm"], lim)     # the tray: its own area, checked in plan() and on the robot
            if bad:
                self._refuse(TZ.OUT if lim.get("zone") else "Outside the work area", bad)
            for dz_ in (p.get("dz_mm"), (p.get("place") or {}).get("dz_mm")):        # defence in depth: a plan with a height outside 1 ... 60 is never sent
                if dz_ is not None and not GH.resolve(dz_)["valid"]:
                    self._refuse("Grasp height must be %d to %d mm" % (DZ_MIN_MM, DZ_MAX_MM), "grasp height %s is outside %d ... %d" % (dz_, DZ_MIN_MM, DZ_MAX_MM))
            if not self.dry_run and p["kind"] == "pick" and GP.handles(p.get("class")) and not G.settings(self.grasp_path)[0]["jaw_axis_verified"]:
                self._refuse("Jaw axis not checked yet - can't pick a ring tool", "live ring-tool pick refused: jaw_axis_verified is false in grasp.json")
            word = {"pick": "PICK", "place": "PLACEAT", "move": "TDIP" if p.get("tray") else "MOVEABOVE"}[p["kind"]]
            info = {k: p.get(k) for k in ("x_mm", "y_mm", "dz_mm", "class", "width_mm", "axis_deg", "pixel", "name", "rot_deg", "turn_deg", "shape", "heading_deg", "end_known", "g", "m", "floor_add_mm")}
            o = p.get("orient") or {}
            info.update(tool_deg=o.get("tool_deg") if o.get("reliable") else None, length_mm=o.get("length_mm"), from_tray=bool(p.get("tray")))
            w = p.get("travel") or {}
            info["wrist_planned_deg"] = None if not w else w.get("total") if p["kind"] != "pick" else round(w["pick"] + (w["carry"] if p.get("tray") else 0.0), 1)
            if self.sequences and self._turn_off_now(p.get("tray")):
                self._refuse("Press Home first", "wrist 3 stands a whole turn away from the stored pose: only HOME winds it back, after its warning")
            if not self.sequences or (p["kind"] == "move" and not p.get("tray")):
                return self._start(word, p["command"], info)
            return self._cycle(p, info, stops)

    def _cycle(self, p, info, stops):
        """Fixed mode: a click runs a whole cycle that ends at HOME, or at TRAY in the tray (cycle.py). Called with the lock held."""
        why = self.not_ready("PLACEAT" if p["kind"] == "place" else "TDIP" if p["kind"] == "move" else "PICK", bool(info.get("turn_deg")),
                             self._low(info)) if not self.dry_run else []
        if why:
            self._refuse(self._plain(why), "cannot send: " + "; ".join(why), P.BAD)
        if p.get("tray"):                                       # the robot starts from TRAY and comes back to it by itself: no HOME
            if not self.has_tray():
                self._refuse("The robot needs the new script - redeploy", "the robot script cannot work in the tray from the TRAY pose", P.BAD)
            if p["kind"] == "pick":
                steps, job = ["pick", "verify_tray_pick"] + (["home", "check_held"] if self.out() else []), {"pick": (p["command"], info), "place": None, "pick_pixel": p["pixel"]}
            elif p["kind"] == "place":
                steps = ["place", "verify_tray_place"]
                if not self.out() and self.forced_direction is None and not self._held().get("from_tray"):
                    steps.append("back_home")                # it came from the table: back for the next one, without a click (Auto goes by itself)
                job = {"pick": None, "place": {"command": p["command"], "info": info, "x_mm": p["x_mm"], "y_mm": p["y_mm"], "axis_deg": None}}
            else:
                steps, job = ["dip"], {"pick": None, "place": None, "dip": (p["command"], info)}
        elif p["kind"] == "pick":
            place = p.get("place")
            straight = not place and p.get("via") == "tray" and self._script_has(NEEDS_SHORT)
            steps = ["pick", "home", "verify_pick"] + (["place", "home", "verify_place"] if place else [])
            job = {"pick": (p["command"], info), "place": place, "pick_pixel": p["pixel"], "straight": straight}
            if straight:                                        # from above the tool straight to TRAY; the table is looked at the next time at HOME
                steps = ["pick", "check_grip", "tray", "check_held"]
            elif not place and not self.out() and self.can_carry():
                steps += ["tray", "check_held"]                 # then to the tray, holding it: click there to put it down
            self.cycle.forget(p["pixel"])                       # (this one is taken on purpose: an older table picture must not miss it)
        else:                                                   # holding: the person clicked where it goes
            steps = ["place", "home", "verify_place"] + (["tray"] if self.out() and self._held().get("from_tray") else [])       # tray -> table: back for the next tool, if it came from there
            job = {"pick": None, "place": {"command": p["command"], "info": info, "x_mm": p["x_mm"], "y_mm": p["y_mm"], "axis_deg": None}}
        job.update(steps=steps, name=p["name"], view=p["view"], tray=bool(p.get("tray")), out=self.out())
        self.plan_ = None
        self.cycle.start(job, stops)
        return {"sent": not self.dry_run, "dry_run": self.dry_run, "command": p["command"], "cycle": steps}

    def home(self, token=None):
        """HOME. If it would turn wrist 3 by more than 180 deg (the first HOME after W3_BACK was switched), nothing is sent yet: the answer is a
        warning with a token, and only a second call with that token, after its countdown, sends HOME. STOP and cancel throw it away."""
        stops = self.stops
        with self.lock:
            if self.busy():
                raise ArmError("the arm or the gripper is moving")
            self.plan_ = None
            self._match_or_refuse()
            warned, self.home_warning = self.home_warning, None
            turn = None if self.dry_run else self.home_turn()
            far = turn is not None and abs(turn) > 180.0
            if token is not None or far:
                why = [] if self.dry_run else self.not_ready("HOME")
                if why:
                    self._refuse(self._plain(why), "cannot send: " + "; ".join(why), P.BAD)
            if token is not None:
                now = self.clock()
                if warned is None or not secrets.compare_digest(str(token), warned["token"]) or now > warned["expires"]:
                    self._refuse("Press Home again", "no such HOME warning (stopped, replaced or expired)")
                if now < warned["not_before"]:
                    self.home_warning = warned
                    raise ArmError("the %.0f s countdown is not over yet" % HOME_WARN_S)
            elif far:
                rad = math.radians(abs(turn))
                v, a = script_value("JV_HOME", 0.3, TR.SCRIPT), script_value("JA_HOME", 0.3, TR.SCRIPT)
                seconds = int(round(rad / v + v / a))
                text = "Wrist 3 will make %s (about %d s). Watch the cables, keep STOP ready." % ("one full turn" if abs(turn) > 300.0 else "a turn of %d degrees" % round(abs(turn)), seconds)
                self.home_warning = {"token": secrets.token_hex(8), "text": text, "countdown_s": HOME_WARN_S, "seconds": seconds, "turn_deg": round(turn, 1),
                                     "not_before": self.clock() + HOME_WARN_S, "expires": self.clock() + PLAN_TTL_S}
                self._event("home_warning", turn_deg=round(turn, 1), seconds=seconds)
                if self.stops != stops:
                    self.home_warning = None
                    raise ArmError("stopped")
                return {"sent": False, "dry_run": False, "warning": dict(self.home_warning)}
            if self.stops != stops:
                raise ArmError("stopped")
            if self.pending and self.sequences and not self.dry_run and not self.not_ready("HOME"):
                self.cycle.start({"steps": ["home", "check_table"], "warned": far, "name": self.pending["name"], "pick": None, "place": None, "view": {}}, self.stops)
                return {"sent": True, "dry_run": False, "command": "HOME", "cycle": ["home", "check_table"]}
            return self._start("HOME", "HOME", {"full_turn": True} if far else {})

    # -- the tray: a second view pose (VIEW#3#); a click there picks / places inside the tray (robot script v12)
    def joints_now(self):
        """The six joints in degrees (None without a fresh robot position)."""
        s = getattr(self.cam, "current_sample", lambda: None)()
        return None if s is None or "q" not in s else [math.degrees(v) for v in s["q"]]

    def has_tray(self):
        """True when the robot's script works in the tray straight from the TRAY pose (a dry run: yes)."""
        return self._script_has(NEEDS_TRAY)

    def can_carry(self):
        """True when the robot goes to TRAY holding something (a dry run: yes)."""
        return self._script_has(NEEDS_CARRY)

    def _script_has(self, tag):
        return self.dry_run or (self.robot is not None and tag in (self.robot.state().get("script") or ""))

    def can_flip(self):
        """True while a tool with a direction is held where it can be put down: the page then shows Flip 180."""
        return bool(self.holding() and self.held_name != "round box" and (self.at_tray() or O.settings(self.orient_path)[0]["rotate"]))

    def at_tray(self):
        return TR.near(self.joints_now(), self.tray_deg(), TR.AT_DEG)

    def tray(self):
        """The Tray button: to the TRAY view pose, from HOME (or TRAY), empty or holding. The robot makes the same checks as for HOME."""
        with self.lock:
            if self.busy():
                raise ArmError("the arm or the gripper is moving")
            self.plan_ = self.home_warning = None
            self._match_or_refuse()
            if not self.dry_run:
                q = self.joints_now()
                if self.sequences and TR.near(q, self.capture.get("joints_deg"), TR.NEAR_DEG) and TR.turn_off(q, self.home_deg()):
                    self._refuse("Press Home first", "wrist 3 stands a whole turn away from the stored HOME (W3_BACK was switched)")
                if q is not None and not (TR.near(q, self.capture.get("joints_deg"), TR.NEAR_DEG) or TR.near(q, self.tray_deg(), TR.NEAR_DEG)):
                    self._refuse("Press Home first", "Tray starts only from HOME or TRAY")
                if self.holding() and not self.can_carry():
                    self._refuse("The robot needs the new script - redeploy", "this robot script refuses Tray while holding", P.BAD)
            return self._start("VIEW", TR.COMMAND, {})

    def gripper(self, word, in_cycle=False):
        """Open (RELEASE) or Close (GRIP): the fingers only. Any time the arm is not moving. in_cycle: asked by the running cycle itself."""
        if word not in ("GRIP", "RELEASE"):
            raise ArmError("only GRIP and RELEASE")
        with self.lock:
            if self.moving or self.gripping or (self.cycle.running() and not in_cycle):
                raise ArmError("the arm or the gripper is moving")
            self.plan_ = self.home_warning = None
            if self.dry_run:
                self.dry_closed = word == "GRIP"
                if word == "RELEASE":
                    self.dry_held, self.dry_info = False, {}
                self.last = {"cmd": word, "command": word, "ok": True, "dry_run": True,
                             "reply": "DRY RUN: would send %s (nothing was sent)" % word, "time": C.now_iso()}
                self._say("Gripper closed" if self.dry_closed else "Gripper open")
                self._event("dry_run", command=word)
                return {"sent": False, "dry_run": True, "command": word}
            if self.robot is None:
                self._refuse("Camera only (started with --no-robot)", "started with --no-robot: use the gripper buttons on the tablet")
            st = self.robot.state()
            if not st.get("linked"):
                self._refuse("Robot not connected - press Play on the tablet", "the robot is not connected to this PC (press Play on test.urp)", P.BAD)
            self.gripping = word
            self.msg = None
            self._event("send", command=word)
        try:
            ok, reply = self.robot.gripper(word)
        except Exception as e:                           # noqa: BLE001
            ok, reply = False, "error: %s" % e
        finally:
            self.gripping = None
        with self.lock:
            self._gripper_reading(reply)
            if ok and word == "RELEASE":
                self.held, self.held_info = False, {}
            self.last = {"cmd": word, "command": word, "ok": bool(ok), "dry_run": False, "reply": reply, "time": C.now_iso()}
            self._say(*P.reply(word, "OK " + reply if ok else reply))
            self._event("reply", command=word, ok=bool(ok), reply=reply, pos=None if self.grip is None else self.grip["pos"])
            return {"sent": True, "dry_run": False, "command": word, "reply": reply, "done": bool(ok)}

    def _final_joints(self, word, reply):
        """HOME, VIEW and the tray commands say where they ended (` q=j1,...,j6` in degrees): compare HOME with capture_pose.json, the others with
        the TRAY pose."""
        want, key = (self.capture["joints_deg"], "off_capture_deg") if word == "HOME" else (self.tray_deg(), "off_tray_deg")
        m = re.search(r"\bq=(-?[\d.]+(?:e-?\d+)?(?:,-?[\d.]+(?:e-?\d+)?){5})", reply or "")
        try:
            q = [float(v) for v in m.group(1).split(",")]
            d = [abs(joint_diff(a, b)) for a, b in zip(q, want)]
        except (AttributeError, ValueError, KeyError, TypeError):
            return {}
        worst = max(range(6), key=lambda i: d[i])
        return {"final_q_deg": q, key: round(d[worst], 3), "off_joint": "J%d" % (worst + 1)}

    def _gripper_reading(self, reply):
        m = re.search(r"\bpos=(\d+)", reply or "")
        if m:
            self.grip = {"pos": int(m.group(1)), "reply": reply, "time": C.now_iso()}

    def grip_now(self):
        """The gripper's position read right now; the last known one when that fails; None: not known."""
        if self.dry_run:
            return None
        if self.grip_read is not None:
            try:
                g = self.grip_read()
                if g and g.get("known") and g.get("position") is not None:
                    return int(g["position"])
            except (OSError, ValueError) as e:
                self.log("arm: the gripper could not be read now (%s)" % e)
        return self.gripper_view()["pos"]

    def gripper_view(self):
        """-> {"closed": True / False / None (unknown), "pos"}."""
        if self.dry_run:
            return {"closed": self.dry_closed, "pos": None}
        pos = None
        g = self.grip_probe() if self.grip_probe else None
        if g and g.get("known"):
            pos = g.get("position")
        elif self.grip is not None:
            pos = self.grip["pos"]
        return {"closed": None if pos is None else pos >= OPEN_POS, "pos": pos}

    def _start(self, word, cmd, info):
        """Called with the lock held. Dry-run: show, send nothing. Live: checks, then a worker thread sends and waits."""
        name = info.get("name") or self.held_name
        if self.dry_run:
            if word == "PICK":
                self.dry_held, self.held_name, self.dry_closed = True, info.get("class"), True
                self.dry_info = {"rot": info.get("rot_deg") or 0, "dz": info.get("dz_mm"), "tool_deg": info.get("tool_deg"), "length_mm": info.get("length_mm"),
                                 "width_mm": info.get("width_mm"), "shape": info.get("shape"), "heading_deg": info.get("heading_deg"), "end_known": info.get("end_known"), "from_tray": info.get("from_tray")}
            elif word == "PLACEAT":
                self.dry_held, self.dry_closed, self.dry_info = False, False, {}
            self.last = {"cmd": word, "command": cmd, "ok": True, "dry_run": True, "reply": "DRY RUN: would send %s (nothing was sent)" % cmd,
                         "time": C.now_iso(), **info}
            self._say(*P.reply(word, "OK " + word, name))
            self._event("dry_run", command=cmd)
            return {"sent": False, "dry_run": True, "command": cmd}
        why = self.not_ready(word, bool(info.get("turn_deg")), self._low(info))
        if why:
            self._refuse(self._plain(why), "cannot send: " + "; ".join(why), P.BAD)
        self.moving = {"cmd": word, "command": cmd, "name": name, "full_turn": bool(info.get("full_turn")), "since": self.clock(), "started": False}      # "started" only when the robot says STEP
        self.msg = None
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
            name = (self.moving or {}).get("name") or self.held_name
            try:
                if held is not None:
                    self.held = held == "1"                      # the robot's own word
                elif word == "PICK" and ok:
                    self.held = True
                if word == "PICK" and self.held:
                    self.held_name = info.get("class")
                    rot = m(r"\brot=(-?\d+)", reply)                      # the robot's own word for how it is turned
                    self.held_info = {"rot": int(rot) if rot else 0, "dz": info.get("dz_mm"), "tool_deg": info.get("tool_deg"), "length_mm": info.get("length_mm"),
                                      "width_mm": info.get("width_mm"), "shape": info.get("shape"), "heading_deg": info.get("heading_deg"),
                                      "end_known": info.get("end_known"), "from_tray": info.get("from_tray"), "floor_add_mm": info.get("floor_add_mm")}
                    self._cloth.pop(self.held_name, None)
                    pos = m(r"\bpos=(\d+)", reply)
                    if pos:
                        self.held_info["pos"] = int(pos)
                elif not self.held:
                    self.held_info = {}
                self._gripper_reading(reply)
                if ok and word == "PLACEAT":                     # the robot opened the fingers after the pick's reading
                    self.grip = {"pos": info.get("g") or 0, "reply": reply, "time": C.now_iso()}
                joints = self._final_joints(word, reply)
                self.last = {"cmd": word, "command": cmd, "ok": bool(ok), "miss": miss, "result": result, "dry_run": False, "reply": reply,
                             "time": C.now_iso(), "z_mm": float(z) if z else None, "no_reply": no_reply, **joints, **info}
                self._say(*P.reply(word, reply, name))
                self._event("reply", command=cmd, ok=bool(ok), reply=reply, robot_side=robot_side, pc_side=pc_side, **joints)
                w3 = m(r"\bw3=(-?[\d.]+,-?[\d.]+,-?[\d.]+)", reply)
                if w3:                                                     # wrist 3 at the start, at the spot, at the end: what it really turned
                    a, b, c = (float(v) for v in w3.split(","))
                    done = round(abs(b - a) + abs(c - b), 1)
                    self._event("wrist", command=cmd, w3_deg=[a, b, c], measured_deg=done, planned_deg=info.get("wrist_planned_deg"))
                    self.log("arm: %s: wrist 3 %.1f -> %.1f -> %.1f deg, %.0f deg of turning (planned %s)" % (word, a, b, c, done, info.get("wrist_planned_deg")))
                if joints:
                    self.log("arm: %s ended at q = %s deg; off %s by %.3f deg at most (%s; /calib allows 0.1)"
                             % (word, ", ".join("%.3f" % v for v in joints["final_q_deg"]), "capture_pose.json" if "off_capture_deg" in joints else "the TRAY pose",
                                joints.get("off_capture_deg", joints.get("off_tray_deg")), joints["off_joint"]))
                if word == "PICK":
                    pos = m(r"\bpos=(\d+)", reply)
                    self._event("pick", cls=info.get("class"), x_mm=info.get("x_mm"), y_mm=info.get("y_mm"), dz_mm=info.get("dz_mm"), floor_add_mm=info.get("floor_add_mm"),
                                pos=None if pos is None else int(pos), result=result, reply=reply, width_mm=info.get("width_mm"),
                                axis_deg=info.get("axis_deg"), rot_deg=info.get("rot_deg"), pixel=info.get("pixel"))
                if pc_side is not None:
                    self.log("arm: %s -> %s | robot saw: stop channel open=%s, heartbeat silence at start=%s, worst during the move=%s | PC sent %d heartbeats in %.1f s, longest gap %.2f s"
                             % (cmd, reply, robot_side["ch"], robot_side["hb_age_at_start"], robot_side["hb_max"], pc_side["hb_sent"], pc_side["seconds"], pc_side["longest_gap_s"]))
            finally:
                self.moving = None                               # last: whoever waits for the move reads `last` and `held` without the lock

    # -- STOP: its own channel, never blocked by anything
    def stop(self, why="button"):
        self.plan_ = self.home_warning = None            # (no lock: STOP must never wait for a move that holds it)
        if why == "button":
            self.stops += 1
        sent = self.stop_ch.send("STOP") if self.stop_ch is not None else False
        self._say("Stopped" if sent else "STOP not sent - use the e-stop on the tablet", P.WARN if sent else P.BAD)
        self._event("stop", why=why, sent=sent)
        return {"sent": bool(sent), "error": "" if sent else
                "STOP could not be sent: the stop channel is not connected. USE THE E-STOP ON THE TABLET."}

    # -- the reach shading: what the arm cannot reach, drawn into the CURRENT view
    def reach_map(self):
        try:
            key = os.stat(self.reach_path).st_mtime_ns
        except OSError:
            return None
        if self._reach[0] != key:
            self._reach = (key, R.load_map(self.reach_path))
        return self._reach[1]

    def _shade_key(self):
        """-> (key, T_base_cam, intr, limits) of the current still view, or None."""
        lim, _err = self.limits()
        f = self.cam.newest()
        if lim is None or f is None or getattr(f, "flange", None) is None or not self.cam.status()["still"]:
            return None
        T = f.flange @ lim["T_fc"]
        try:
            mtime = os.stat(self.reach_path).st_mtime_ns
        except OSError:
            mtime = 0
        key = "%s|%s|%s|%s" % (mtime, lim["saved"], ",".join("%.0f" % v for v in T[:3, 3]), ",".join("%.2f" % v for v in T[:3, :3].ravel()))
        return key, T, dict(f.intr), lim

    def shading(self):
        """-> {"available", "key", "line": the border of the usable table, closed lines in pixels; nothing at TRAY or without a zone}. No shading."""
        k = self._shade_key()
        if k is None:
            return {"available": False, "key": None, "line": []}
        key, T, intr, lim = k
        if self._shade[0] != key:
            line = [] if self.at_tray() or not lim.get("zone") else TZ.border_px(T, intr, lim["table_z_mm"], lim["zone"], TR.footprint(self._tray_file()))
            self._shade = (key, {"available": True, "key": key, "line": line})
        return self._shade[1]

    # -- what the page shows
    def status(self):
        """The ONE status line, in plain words. -> {"text", "kind": "ok" | "busy" | "warn" | "bad"}"""
        def line(text, kind):
            return {"text": ("Dry run - " + text) if self.dry_run else text, "kind": kind}
        mv, p, now = self.moving, self.plan_, self.clock()
        if mv and mv.get("full_turn"):
            return line("Going home - wrist 3 is making a full turn, watch the cables", P.BUSY)
        if self.home_warning and now < self.home_warning["expires"]:
            return line("Wrist 3 is about to make a full turn", P.WARN)
        if self.cycle.running():
            return line(self.cycle.status_text(), P.BUSY)
        if mv:
            return line(P.doing(mv["cmd"], mv.get("name")), P.BUSY)
        if self.gripping:
            return line(P.doing(self.gripping), P.BUSY)
        if p and now < p["not_before"] + 3.0:
            return line(p["label"], P.BUSY)
        if self.msg and not (self.out() and self.msg[1] == P.OK and not self.dry_run) and now - self.msg[2] < (MSG_OK_S if self.msg[1] == P.OK else MSG_BAD_S):
            text = self.msg[0]
            if self.out() and text == "Stopped":                  # nothing goes on by itself: say what the person does now
                text += " - " + self._next_step(self.cam.status(), now)[0]
            return line(text, self.msg[1])
        lim, _err = self.limits()
        if lim is None:
            return line("Not calibrated - see the log", P.BAD)
        if not self.dry_run:
            why = self.not_ready()
            if why:
                return line(self._plain(why), P.BAD)
        st = self.cam.status()
        if not st["have_pose"]:
            return line("No robot position", P.BAD)
        if self.out():
            return line(*self._next_step(st, now))
        if st["still"] and self.at_tray():
            return line("Holding %s - click a free spot in the tray" % P.tool(self.held_name) if self.holding() else "At the tray - click a tool", P.OK)
        if st["still"] and not st.get("at_pose", True):
            return line("Holding %s - press Home" % P.tool(self.held_name) if self.holding() else "Not at HOME - press Home", P.WARN)
        if self.holding():
            return line("Holding %s" % P.tool(self.held_name), P.OK)
        return line("Ready", P.OK)

    def _lies_in_tray(self, det):
        """False for a tool beside the tray that the picture shows too (its middle is off the tray)."""
        lim, f, m = self.limits()[0], self.cam.newest(), getattr(det, "mask", None)
        edge = TR.footprint(self._tray_file())
        if m is None or not m.any() or edge is None or lim is None or f is None or getattr(f, "flange", None) is None:
            return True
        ys, xs = m.nonzero()
        at = G.table_points(float(xs.mean()), float(ys.mean()), self._true_view(lim, f, f.flange @ lim["T_fc"]), dict(f.intr), lim["table_z_mm"])[0]
        return TR.in_tray(at[0], at[1], edge, 0.0)

    def _next_step(self, st, now):
        """Tray -> table: what the person does next. -> (text, kind)"""
        tool, tray = P.tool(self.held_name), self.at_tray()
        if not st["still"]:
            return "Wait - the arm is moving", P.BUSY
        if self.holding():
            if tray:
                return "Holding %s - press Home, or click in the tray to put it back" % tool, P.OK
            if not self._held().get("from_tray") and st.get("at_pose", True):
                return "Holding %s - click where to put it, or press Tray" % tool, P.OK
            return ("Holding %s - click where to put it" % tool, P.OK) if st.get("at_pose", True) else ("Holding %s - press Home" % tool, P.WARN)
        if not tray:
            return ("Press Tray to start, or click a tool on the table", P.OK) if st.get("at_pose", True) else ("Press Home first", P.WARN)
        dets = self.fresh_tools()
        if dets is None or any(self._lies_in_tray(d) for d in dets):
            self._empty_since = None
            return "Click a tool in the tray", P.OK
        self._empty_since = self._empty_since or now
        return ("Tray is empty - done", P.OK) if now - self._empty_since >= EMPTY_S else ("Looking at the tray...", P.BUSY)

    def state(self):
        with self.lock:
            lim, err = self.limits()
            now = self.clock()
            p = self.plan_
            link = None if self.robot is None else self.robot.state()
            why = self.not_ready()
            k = self._shade_key()
            plan = None
            if p is not None:
                plan = {x: y for x, y in p.items() if x not in ("flange", "view")}
                plan["remaining_s"] = round(max(0.0, p["not_before"] - now), 2)
            return {"present": True, "enabled": lim is not None, "reason": err, "dry_run": self.dry_run, "ready": not why, "not_ready": why, "grip_ok": all(w == MIXED for w in why),
                    "status": self.status(), "view": self.view(), "holding": self.holding(), "held_turn": self._held().get("rot", 0),
                    "gripper": self.gripper_view(),
                    "gripping": bool(self.gripping), "at_tray": self.at_tray(), "dz_default_mm": DZ_DEFAULT_MM, "dz_range_mm": [DZ_MIN_MM, DZ_MAX_MM],
                    "cycle": self.cycle.step or None, "cycle_result": self.cycle.result, "fixed": self.sequences,
                    "owner": self.owner, "direction": self.direction, "can_switch": self.sequences and not self.busy() and not self.holding(),
                    "can_flip": self.can_flip(), "stop_channel": None if self.stop_ch is None else {"connected": self.stop_ch.connected(), "error": self.stop_ch.error},
                    "robot_script": None if link is None else link.get("script"),
                    "moving": None if not self.moving else dict(self.moving, seconds=round(now - self.moving["since"], 1)),
                    "plan": plan, "last": self.last, "countdown_s": self.countdown_s, "reach_key": None if k is None else k[0]}

    # -- HTTP (called by ControlApp for /api/arm/*; local requests only for POST)
    def http_get(self, h, path):
        if path == "/api/arm/state":
            return h._json(self.state())
        if path == "/api/arm/reach":
            return h._json(self.shading())
        return h._send(404, "not found", "text/plain")

    def http_post(self, h, path, body):
        act = path[len("/api/arm/"):]

        def answer(d, code=200):
            return h._json(dict(d, status=self.status()), code)
        try:
            if act == "plan":
                p = self.plan(float(body["u"]), float(body["v"]), str(body.get("source") or "click")[:20], body.get("dz"), int(body.get("turn") or 0),
                              put_turn=None if body.get("put_turn") is None else int(body["put_turn"]))
                return answer({"ok": True, "plan": p})
            if act == "gripper":
                r = self.gripper(str(body.get("word")))
                return answer(dict(r, ok=r.get("done", True), error="" if r.get("done", True) else r.get("reply", "failed")))
            if act == "go":
                return answer(dict(ok=True, **self.go(str(body["token"]))))
            if act == "cancel":
                return answer({"ok": True, "cancelled": self.cancel()})
            if act == "home":
                return answer(dict(ok=True, **self.home(body.get("token"))))
            if act == "tray":
                return answer(dict(ok=True, **self.tray()))
            if act == "direction":
                return answer(dict(ok=True, **self.set_direction(str(body.get("direction")))))
            if act == "stop":
                r = self.stop()
                return answer(dict(ok=r["sent"], **r))
            return h._send(404, "not found", "text/plain")
        except ArmError as e:
            return answer({"ok": False, "error": str(e)})
        except (KeyError, TypeError, ValueError):
            return answer({"ok": False, "error": "bad request"}, 400)
