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

Exact whole-string match (regular expressions anchored at both ends). MOVE, POINT, lower case, extra characters,
anything else: refused here, before a byte leaves the PC.

On the wire every command is framed as <WORD> + newline. The v3 robot script reads exactly what is between < and >
(no substring matching any more); the older scripts still find LOCATE / PING / QUIT inside the frame.
"""
import re

ALLOWED_COMMANDS = frozenset({"PING", "LOCATE", "QUIT"})
ARM_PATTERNS = (re.compile(r"\AHOME\Z"),
                re.compile(r"\AHOVER#([1-9]|10)#L[1-9][0-9]{0,5}#\Z"),
                re.compile(r"\APLACE#[1-8]#\Z"))


class SafetyViolation(Exception):
    pass


def is_allowed(cmd, allow_arm=False, allow_watch=False):
    if not isinstance(cmd, str):
        return False
    if cmd in ALLOWED_COMMANDS:
        return True
    if allow_watch and allow_arm:
        return False                     # a mode is either watching or guiding, never both
    if allow_watch:
        return cmd in ("WATCH", "SNAP")
    return bool(allow_arm) and any(p.match(cmd) for p in ARM_PATTERNS)


def guarded_send(conn, cmd, log=None, allow_arm=False, allow_watch=False):
    """Send one command to the robot, or refuse (print an error, raise SafetyViolation) and send nothing."""
    if not is_allowed(cmd, allow_arm, allow_watch):
        msg = "SAFETY GUARD: refused to send %r - only PING, LOCATE, QUIT%s are allowed" % (
            cmd, " and HOME / HOVER#k#L<n># / PLACE#s#" if allow_arm else "")
        print("[ERROR] " + msg)
        if log is not None:
            log("[ERROR] " + msg)
        raise SafetyViolation(msg)
    conn.sendall(("<%s>\n" % cmd).encode("ascii"))
