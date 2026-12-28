"""robot_guard.py - the ONLY way the PC programs may write to the robot socket.

Always allowed: PING, LOCATE, QUIT. LOCATE moves the arm to its camera capture pose (Eyes Locate).

Arm guide (OR dashboard, explicit "Arm guide" mode, robot script v3 confirmed) may also send - and only when the
caller passes allow_arm=True:
    HOME                      back to the camera pose
    HOVER#k#L<n>#             stop ABOVE tool k (1..10) of look n (the robot refuses a look that is not its latest)
    PLACE#s#                  stop ABOVE place slot s (1..8)   (stage 1: no slots are deployed, the robot refuses)
Monitor mode (OR dashboard, --mode monitor) may also send - only with allow_watch=True, never with allow_arm:
    WATCH                     a LOCATE the robot refuses unless the arm is ALREADY at the camera pose (no travel)
    SNAP                      (v5) a clean picture (Eyes task "clean"): same refusal, the tool list is not touched

Gripper test (robot/gripper_test.py, script v8) may also send - and only with allow_gripper=True, never together
with allow_watch:
    HOME                      back to the camera pose
    GRIP / RELEASE            close / open the fingers (no arm motion)
    NUDGE#a#mm#               a = x, y or z (base frame), mm = -20..20 without 0
    PICKTEST#n#               pick the tool at taught spot n (1..5) and put it back

Click-to-move (robot script v9, or_dashboard/arm_move.py) may also send - only with allow_motion=True, never together with any
other allow_*:
    MOVEABOVE#x#y#            x, y whole millimetres in the base frame (no orientation, no z: the robot decides both)
    LOWER                     straight down from the above-point to TABLE_Z + 20 mm (the robot refuses anything lower)
    PICK#x#y#dz#              one-click pick: dz = grasp height above TABLE_Z in whole mm (the guard only lets 1..60 through and the robot REFUSES anything else, it never clamps)
    PICK#x#y#dz#a#            the same with the gripper turned by a whole degrees from REF about the table normal (the robot refuses a != 0
                              unless ROTATE_OK is True in its script)
    PLACEAT#x#y#              put the held object down at x, y (whole mm), at the height it was picked, turned as it was picked
    PICK#x#y#dz#a#g#          in the TRAY (dz above its floor), g = gripper position to open to. v12: from the TRAY pose and back to it (v11: from HOME)
    PICK#x#y#dz#a#g#m#        v12: ... m = the lowest gripper position accepted after closing (0 = any): lower = "caught more than one"
    PLACEAT#x#y#a#g#          put down in the TRAY, open to g (v12: from the TRAY pose and back to it)
    PICKG#x#y#dz#a#g#m#       v12: PICK on the TABLE, opening only to g, with the check m (always 6 numbers)
    PLACEATG#x#y#a#g#         v12: PLACEAT on the TABLE, opening only to g (always 4 numbers)
    TDIP#x#y#a#               empty test descent into the tray (v12: the same)
    PLACEAT#x#y#a#            the same, put down with the gripper turned a degrees (the object's final angle; needs ROTATE_OK)
    VIEW#n#                   v10: go to fixed camera view pose n (1..3); the joints are written in the robot script, the PC cannot send any
    HOME                      up to TABLE_Z + 100 mm if lower, then the capture pose (never touches the gripper)
STOP never goes through guarded_send: it has its own socket (guarded_stop_send below: only the words STOP and HB).

Exact whole-string match (regular expressions anchored at both ends). MOVE, POINT, lower case, extra characters,
anything else: refused here, before a byte leaves the PC.

On the wire every command is framed as <WORD> + newline. The v3 robot script reads exactly what is between < and >
(no substring matching any more); the older scripts still find LOCATE / PING / QUIT inside the frame.
"""
import re
import struct

ALLOWED_COMMANDS = frozenset({"PING", "LOCATE", "QUIT"})
ARM_PATTERNS = (re.compile(r"\AHOME\Z"),
                re.compile(r"\AHOVER#([1-9]|10)#L[1-9][0-9]{0,5}#\Z"),
                re.compile(r"\APLACE#[1-8]#\Z"))
MOTION_PATTERNS = (re.compile(r"\AMOVEABOVE#-?[0-9]{1,4}#-?[0-9]{1,4}#\Z"),
                   re.compile(r"\ATDIP#-?[0-9]{1,4}#-?[0-9]{1,4}#-?[0-9]{1,3}#\Z"),            # v11: the empty descent into the tray
                   re.compile(r"\APICK#-?[0-9]{1,4}#-?[0-9]{1,4}#([1-9]|[1-5][0-9]|60)#(-?[0-9]{1,3}#([0-9]{1,3}#){0,2})?\Z"),       # 5 / 6 numbers: in the tray
                   re.compile(r"\APLACEAT#-?[0-9]{1,4}#-?[0-9]{1,4}#(-?[0-9]{1,3}#([0-9]{1,3}#)?)?\Z"),
                   re.compile(r"\APICKG#-?[0-9]{1,4}#-?[0-9]{1,4}#([1-9]|[1-5][0-9]|60)#-?[0-9]{1,3}#[0-9]{1,3}#[0-9]{1,3}#\Z"),   # v12: the table, opening to g
                   re.compile(r"\APLACEATG#-?[0-9]{1,4}#-?[0-9]{1,4}#-?[0-9]{1,3}#[0-9]{1,3}#\Z"),
                   re.compile(r"\AVIEW#[123]#\Z"),                     # v10: a fixed view pose by number, never joints
                   re.compile(r"\A(LOWER|HOME)\Z"))
STOP_WORDS = ("STOP", "HB")                  # HB = heartbeat of the stop channel (robot v9 stops a move when it goes silent)
GRIPPER_PATTERNS = (re.compile(r"\A(HOME|GRIP|RELEASE)\Z"),
                    re.compile(r"\ANUDGE#[xyz]#-?([1-9]|1[0-9]|20)#\Z"),
                    re.compile(r"\APICKTEST#[1-5]#\Z"))


# Control page, stage 1: the PC may READ the Robotiq driver (robot_ip:63352) with `GET <word>` and nothing else.
# `SET` (which moves the fingers) is not here and can not be sent through this function.
GRIPPER_READ_WORDS = ("ACT", "STA", "FLT", "POS", "OBJ", "PRE")


# RTDE (port 30004), READ ONLY: protocol version, set up OUTPUTS, start, pause. SETUP_INPUTS (73) and every other packet
# type are refused, so nothing can ever be written into the robot program through RTDE from here.
RTDE_READ_ONLY_TYPES = {86: "REQUEST_PROTOCOL_VERSION", 79: "SETUP_OUTPUTS", 83: "START", 80: "PAUSE"}


class SafetyViolation(Exception):
    pass


def is_allowed(cmd, allow_arm=False, allow_watch=False, allow_gripper=False, allow_motion=False):
    if not isinstance(cmd, str):
        return False
    if cmd in ALLOWED_COMMANDS:
        return True
    if allow_motion:
        return not (allow_arm or allow_watch or allow_gripper) and any(p.match(cmd) for p in MOTION_PATTERNS)
    if allow_gripper:
        return not allow_watch and any(p.match(cmd) for p in GRIPPER_PATTERNS)
    if allow_watch and allow_arm:
        return False                     # a mode is either watching or guiding, never both
    if allow_watch:
        return cmd in ("WATCH", "SNAP")
    return bool(allow_arm) and any(p.match(cmd) for p in ARM_PATTERNS)


def guarded_send(conn, cmd, log=None, allow_arm=False, allow_watch=False, allow_gripper=False, allow_motion=False):
    """Send one command to the robot, or refuse (print an error, raise SafetyViolation) and send nothing."""
    if not is_allowed(cmd, allow_arm, allow_watch, allow_gripper, allow_motion):
        msg = "SAFETY GUARD: refused to send %r - only PING, LOCATE, QUIT%s are allowed" % (
            cmd, " and HOME / HOVER#k#L<n># / PLACE#s#" if allow_arm else "")
        print("[ERROR] " + msg)
        if log is not None:
            log("[ERROR] " + msg)
        raise SafetyViolation(msg)
    conn.sendall(("<%s>\n" % cmd).encode("ascii"))


def guarded_stop_send(conn, word, log=None):
    """The ONLY write to the stop channel (robot v9, PC port 50008): `<STOP>` or `<HB>`, nothing else."""
    if word not in STOP_WORDS:
        msg = "SAFETY GUARD: refused to send %r on the stop channel - only %s" % (word, " / ".join(STOP_WORDS))
        print("[ERROR] " + msg)
        if log is not None:
            log("[ERROR] " + msg)
        raise SafetyViolation(msg)
    conn.sendall(("<%s>\n" % word).encode("ascii"))


def guarded_gripper_get(conn, word, log=None):
    """Ask the Robotiq driver for one value (read only): sends `GET <word>`. Any other word raises SafetyViolation."""
    if word not in GRIPPER_READ_WORDS:
        msg = "SAFETY GUARD: refused to send gripper word %r - only GET %s" % (word, "/".join(GRIPPER_READ_WORDS))
        print("[ERROR] " + msg)
        if log is not None:
            log("[ERROR] " + msg)
        raise SafetyViolation(msg)
    conn.sendall(("GET %s\n" % word).encode("ascii"))


def guarded_rtde_send(conn, ptype, payload=b"", log=None):
    """Send one RTDE packet (size uint16 incl. header, type uint8, payload) - only the read-only types above."""
    if ptype not in RTDE_READ_ONLY_TYPES:
        msg = "SAFETY GUARD: refused to send RTDE packet type %r - only %s are allowed" % (
            ptype, ", ".join("%d %s" % kv for kv in sorted(RTDE_READ_ONLY_TYPES.items())))
        print("[ERROR] " + msg)
        if log is not None:
            log("[ERROR] " + msg)
        raise SafetyViolation(msg)
    conn.sendall(struct.pack(">HB", 3 + len(payload), ptype) + payload)
