"""rotation_gate.py - ONE honest answer to "why does the gripper not turn?": every gate in the rotation pipeline, whether it is open,
and whether a closed gate is INTENTIONAL (a safety default that waits for a lab measurement) or a PROBLEM (data / geometry / reach).
PC only; nothing here sends anything and nothing here opens a gate.

Pipeline (docs/V11_ORIENTATION_HEIGHT_TILT.md has the long version):
    tool axis (mask -> table plane, BASE frame)  ->  desired closing axis = tool axis + 90 deg (mod 180)
    -> turn theta = closing - jaw line at REF  ->  reach of the turned pose along the whole path (IK, wrist-3 limit)
    -> command PICK#x#y#dz#a#  ->  robot: ROTATE_OK, REF orientation checks, mv_follow
Gates that must ALL be open for a turn to be sent:
    G1 the tool axis is reliable          (data: PROBLEM if closed)
    G2 a turn is needed (>= 5 deg)        (information)
    G3 data/calib/orientation.json {"rotate": true}      (INTENTIONAL default: false)
    G4 data/calib/grasp.json jaw_axis_verified: true      (INTENTIONAL default: false; the real fingers were never checked)
    G5 the turned pose is reachable along the path        (geometry: PROBLEM if closed)
    G6 robot script ROTATE_OK = True                      (INTENTIONAL default: False; the PC cannot read it - the robot answers
                                                           `ERR PICK rotation_disabled` BEFORE anything moves)
"""
import math
import os
import re

ROBOT_SOURCE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot", "versions", "v9", "setup.script")


def closing_axis_deg(tool_deg):
    """The finger closing line for a tool whose long axis is tool_deg: perpendicular to it, modulo 180. 0 -> 90, 30 -> 120, 45 -> 135, 90 -> 0."""
    return (float(tool_deg) + 90.0) % 180.0


def robot_rotate_ok_in_source(path=ROBOT_SOURCE):
    """True / False: the ROTATE_OK constant in the script SOURCE in this repository (NOT necessarily what is deployed). None: not found."""
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            m = re.search(r"^global\s+ROTATE_OK\s*=\s*(True|False)", f.read(), re.M)
    except OSError:
        return None
    return None if m is None else m.group(1) == "True"


def _gate(key, label, ok, text, intentional=False):
    return {"key": key, "label": label, "ok": ok, "text": text, "intentional": bool(intentional)}


def report(orient, rotate_file, jaw_verified, robot_flag):
    """orient: the grasp_orientation.plan() dict (None when there is no pick plan). rotate_file: orientation.json says rotate (bool).
    jaw_verified: grasp.json jaw_axis_verified. robot_flag: ROTATE_OK from the script source (True / False / None).
    -> {state: "off_for_move" | "not_needed" | "enabled" | "blocked", reason, tool_deg, closing_deg, jaw_ref_deg, planned_deg, jaw_after_deg, gates: [...]}"""
    out = {"state": "n/a", "reason": "", "tool_deg": None, "closing_deg": None, "jaw_ref_deg": None, "planned_deg": 0, "jaw_after_deg": None,
           "gates": [], "blocked_by": None, "intentional": None}
    if not orient:
        return out
    g = out["gates"]
    out["tool_deg"] = orient.get("tool_deg")
    out["jaw_ref_deg"] = orient.get("jaw_ref_deg")
    g.append(_gate("axis", "Tool axis found", bool(orient["reliable"]),
                   "length %s mm, width %s mm" % (orient["length_mm"], orient["width_mm"]) if orient["reliable"] else orient["reason"]))
    if orient["reliable"]:
        out["closing_deg"] = orient["closing_deg"]
        planned = orient["rot_deg"] if orient["rot_deg"] else orient.get("theta0_deg", 0)
        out["planned_deg"] = int(planned)
        if orient["jaw_ref_deg"] is not None:
            out["jaw_after_deg"] = round((orient["jaw_ref_deg"] + planned) % 180.0, 1)
        need = bool(orient.get("theta0_deg"))
        g.append(_gate("needed", "A turn is needed", need, "turn %+d deg" % orient.get("theta0_deg", 0) if need else "already across the REF jaws (within 5 deg)"))
    g.append(_gate("file", "orientation.json: rotate", bool(rotate_file), "on" if rotate_file else
                   "false or file absent - the page only SHOWS the turn (default, set by hand after the lab checks)", intentional=True))
    g.append(_gate("jaw", "Jaw axis verified on the real fingers", bool(jaw_verified), "grasp.json jaw_axis_verified is true" if jaw_verified else
                   "grasp.json jaw_axis_verified is false: nobody has compared the drawn jaw line with the real fingers yet", intentional=True))
    if orient["reliable"] and orient.get("theta0_deg"):
        ok = not orient["refused"]
        g.append(_gate("reach", "Turned pose reachable on the whole path", ok, "wrist 3 %s deg at the end" % (orient.get("wrist") or {}).get("q6_end_deg")
                       if ok else orient["refused"]))
    g.append(_gate("robot", "Robot script ROTATE_OK", None if robot_flag is not False else False,
                   ("the PC cannot read the deployed flag; source copy: %s" % {True: "True", False: "False", None: "not found"}[robot_flag]) +
                   ("; with False the robot refuses `rotation_disabled` before anything moves" if robot_flag is not True else ""),
                   intentional=robot_flag is False))
    closed = [x for x in g if x["ok"] is False and x["key"] != "needed"]
    if orient["reliable"] and not orient.get("theta0_deg"):
        out["state"], out["reason"] = "not_needed", "the tool already lies across the REF jaws: no turn"
    elif closed:
        first = closed[0]
        out.update(state="blocked", blocked_by=first["key"], intentional=first["intentional"],
                   reason="%s: %s" % (first["label"], first["text"]) + (" (intentional safety default, not a bug)" if first["intentional"] else ""))
    else:
        out["state"], out["reason"] = "enabled", "all PC gates are open; the robot's own ROTATE_OK check still decides"
    return out
