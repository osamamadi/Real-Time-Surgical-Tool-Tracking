"""plain.py - every sentence the main page's status line can show. Robot protocol text never reaches the page (it stays in the log
and the console); this module turns it into plain words."""
import re

NAMES = {"scissors_large": "large scissors", "scissors_small": "small scissors", "round box": "round box"}

OK, BUSY, WARN, BAD = "ok", "busy", "warn", "bad"


def tool(name):
    return NAMES.get(name, name or "tool")


def doing(cmd, name=None):
    """While the arm (or gripper) is busy."""
    return {"PICK": "Picking %s..." % tool(name), "PLACEAT": "Placing %s..." % tool(name), "MOVEABOVE": "Moving there...",
            "HOME": "Going home...", "VIEW": "Going to the tray...", "TDIP": "Testing the descent...", "GRIP": "Closing...", "RELEASE": "Opening..."}.get(cmd, "Working...")


def countdown(kind, name=None, along=False):
    """While the target is shown (STOP cancels). along: the tool lies along the jaw line (the line on the picture turns orange)."""
    text = {"pick": "Picking %s" % tool(name), "place": "Placing %s" % tool(name), "move": "Moving there", "dip": "Empty test"}.get(kind, "Moving")
    return text + " - lies along the jaws, may miss" if along and kind == "pick" else text


def ring_refused(name, why):
    """grasp_point.select's reject reason (technical) -> one plain sentence."""
    w = why or ""
    for part, text in (("has to be turned", "Turn the %s across the jaw line"),
                       ("another tool is in the way", "The %s are blocked - move the tools apart"),
                       ("no safe grasp", "No safe grasp on the %s - move or turn them"),
                       ("no colour picture", "No picture to find the %s' rings"),
                       ("ring end", "Can't tell which end of the %s has the rings - move them")):
        if part in w:
            return text % tool(name)
    return "The %s are not clear enough to grasp - move them" % tool(name)


def holding(name):
    return "Holding %s - click an empty spot to put it down" % tool(name)


def done(cmd, name=None):
    """After a successful command (None = fall back to the idle text)."""
    return {"PLACEAT": "Placed", "HOME": "At home", "VIEW": "At the tray", "TDIP": "Descent done", "MOVEABOVE": "Ready", "GRIP": "Gripper closed", "RELEASE": "Gripper open"}.get(cmd)


# (part of the robot's reply, what the page says, kind); the first match wins
_ERRORS = (
    ("caught_more", "Caught more than one", WARN),
    ("not_back_at_tray", "The arm did not get back to the tray view - check it", BAD),
    ("not_at_tray", "Not at the tray - press Tray", WARN),
    ("wrist_turn_too_big", "The wrist can't turn that far there", WARN),                 # before "turn_"
    ("joint_limit", "The arm can't turn that far there", WARN),
    ("tray_wall", "Too close to the tray wall", WARN),
    ("bad_opening", "Can't open the fingers like that - see the log", WARN),
    ("tray_travel_height", "Out of reach over the tray", WARN),
    ("tray needs robot script", "The robot needs the new script - redeploy", BAD),
    ("not_at_home_or_a_view_pose", "Press Home first", WARN),
    ("holding_object", "Empty the gripper first", WARN),
    ("rotation_disabled", "Gripper rotation is off on the robot", WARN),
    ("needs a newer robot script", "The robot needs the new script - redeploy", BAD),
    ("rotation_too_big", "Can't turn the gripper that far", WARN),
    ("turn_", "Can't turn the gripper there - move the tool", WARN),                 # before "unreachable": turn_unreachable_turned
    ("no grasp point", "No grasp point - turn the tool across the jaw line", WARN),
    ("unreachable", "Out of reach", WARN),
    ("start_outside_box", "The arm is outside the work area - press Home", WARN),
    ("outside_zone", "Out of reach", WARN),
    ("outside_box", "Outside the work area", WARN),
    ("orientation_not_ref", "The gripper is turned or tilted - press Home", WARN),
    ("start_z_outside_limits", "The arm is outside its height limits - press Home", WARN),
    ("below_z_limit", "Too low for that - press Home", WARN),
    ("above_z_limit", "Too high for that - press Home", WARN),
    ("no_stop_channel", "Stop channel not connected - press Stop and then Play on the tablet", BAD),
    ("stop_channel_silent", "Stop channel lost - press Stop and then Play on the tablet", BAD),
    ("busy", "The robot is busy", WARN),
    ("not_activated", "Gripper not activated - activate it on the tablet", BAD),
    ("gripper_not_activated", "Gripper not activated - activate it on the tablet", BAD),
    ("gripper_fault", "Gripper fault - check it on the tablet", BAD),
    ("fault=", "Gripper fault - check it on the tablet", BAD),
    ("no_gripper_driver", "Gripper not found - check it on the tablet", BAD),
    ("active_tcp_is_not_the_calibrated_one", "Wrong TCP on the robot - choose grip_cam_pen on the tablet", BAD),
    ("already_holding", "Hand is full", WARN),
    ("nothing_held", "Nothing to put down", WARN),
    ("contact", "Touched something - stopped and lifted", BAD),
    ("force_sensor", "Force sensor not reading zero - make sure the gripper touches nothing", BAD),
    ("joint_path_too_low", "Home blocked - lift the arm with the tablet first", BAD),
    ("not_at_capture_pose", "Home did not arrive - press Home again", WARN),
    ("not_at", "The arm did not arrive - check it, then try again", BAD),
    ("stopped", "Stopped", WARN),
    ("unknown_command", "The robot needs the new script - redeploy", BAD),
    ("bad_arguments", "The robot needs the new script - redeploy", BAD),
    ("no reply", "The robot did not answer - STOP sent", BAD),
    ("no answer", "The robot did not answer - STOP sent", BAD),
    ("link lost", "Lost the robot connection", BAD),
    ("not connected", "Robot not connected - press Play on the tablet", BAD),
)


def reply(cmd, text, name=None):
    """A robot reply (or an error text) -> (sentence, kind). MISS and successful replies are included."""
    t = text or ""
    if t.startswith("MISS"):
        return "Missed - nothing in the gripper", WARN
    if t.startswith("OK"):
        if cmd == "PICK":
            return holding(name), OK
        return done(cmd, name) or "Ready", OK
    if "joint_path_too_low" in t and cmd not in ("HOME", "MOVEABOVE"):
        return "The arm would pass too low over the tray rim there", WARN
    for part, sentence, kind in _ERRORS:
        if part in t:
            return sentence, kind
    return "Something went wrong - see the log", BAD


def not_ready(reasons):
    """Why a live move cannot be sent right now (arm_move.not_ready()'s texts) -> one plain sentence."""
    joined = " ".join(reasons)
    if "no-robot" in joined:
        return "Camera only (started with --no-robot)"
    if "not connected to this PC" in joined:
        return "Robot not connected - press Play on the tablet"
    if "not playing" in joined:
        return "Robot program stopped - press Play on the tablet"
    if "script" in joined:
        return "The robot needs the new script - redeploy"
    if "STOP channel" in joined:
        return "Stop channel not connected - press Stop and then Play on the tablet"
    if "calib" in joined.lower() or "hand_eye" in joined:
        return "Not calibrated - see the log"
    return "Not ready - see the log"


def tcp(offset_mm, want_mm, tol=0.5):
    """The active TCP (mm) against the calibrated one -> "" or the sentence."""
    if offset_mm is None:
        return ""
    if max(abs(a - b) for a, b in zip(offset_mm, want_mm)) > tol:
        return "Wrong TCP on the robot - choose grip_cam_pen on the tablet"
    return ""


def clean(text):
    """A safety net: no robot protocol text in anything the page shows."""
    return not re.search(r"(OK |ERR |MISS |MOVEABOVE|PICK#|PLACEAT|hb_max|held=|STEP )", text or "")
