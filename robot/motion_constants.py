"""motion_constants.py - the numbers the robot script v9 hard-codes for the click-to-move commands, made from data/calib/hand_eye.json.

The limits must live ON THE ROBOT (setup.script), not only in Python, so they are copied into the script at deploy time:

    TABLE_Z            mean base Z of the calibration's robot points (the fingertip height when it touches the table), metres
    REF_RX/RY/RZ       the tool orientation of robot point 1 (rotation vector, rad): every move uses exactly this orientation
    BOX_X_LO..BOX_Y_HI the XY bounding box of the calibration's robot points + 30 mm: no target outside it, ever
    CAP_Q              the capture pose joints (rad): HOME goes there. Taken from data/calib/capture_pose.json - the file the pose gate compares
                       with - and refused if hand_eye.json was made at another pose
    TCP_OFF            the active TCP offset of the calibration (x y z, m): TABLE_Z is only true for THIS tool tip; the robot refuses to
                       move if its active TCP differs by more than 0.5 mm

    .venv\\Scripts\\python -m robot.motion_constants              print the block
    .venv\\Scripts\\python -m robot.motion_constants --check      is the block in robot/versions/v9/setup.script the same? (exit 1 if not)
    .venv\\Scripts\\python -m robot.motion_constants --write      rewrite that block in place (nothing is sent to the robot)

The PC (or_dashboard/arm_move.py) uses the same function for its own copy of the limits, so PC and robot cannot disagree.
"""
import argparse
import json
import math
import os
import re
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
HAND_EYE = os.path.join(REPO, "data", "calib", "hand_eye.json")
SETUP = os.path.join(REPO, "robot", "versions", "v9", "setup.script")
CAPTURE = os.path.join(REPO, "data", "calib", "capture_pose.json")
SAME_POSE_DEG = 0.01
# Grasp height (PICK#x#y#dz#): whole mm above TABLE_Z. ONE source for the PC, the guard and the tests; setup.script DZ_PICK_MIN / DZ_PICK_MAX
# must equal these (test_pick_v9 checks it). Min 1 mm = the clearance measured in the lab on 22 Dec 2026 (0 mm is NOT acceptable).
PICK_DZ_MIN_MM = 1
PICK_DZ_MAX_MM = 60
PICK_DZ_DEFAULT_MM = 3
PICK_DZ_OLD_MIN_MM = 3      # a script WITHOUT "-dz1" in its version clamps anything lower up to 3: the PC must not send 1 or 2 to it
MARGIN_MM = 30.0
BEGIN = "# BEGIN HAND_EYE CONSTANTS"
END = "# END HAND_EYE CONSTANTS"


class ConstantsError(ValueError):
    pass


def constants(doc, margin_mm=MARGIN_MM, capture=None):
    """-> dict of the numbers (metres / radians) from a hand_eye.json document. Raises ConstantsError if the file lacks something.
    capture: the capture_pose.json document; its joints become CAP_Q (the calibration must have been made at that pose)."""
    try:
        pts = [p["robot_mm"] for p in doc["points"]]
        ref = [float(v) for v in doc["reference_orientation"]["rotvec"]]
        table = float(doc["table_z_mm"])
        q = [float(v) for v in doc["capture_pose"]["joints_rad"]]
        tcp = [float(v) for v in doc["tcp_offset_mm"]]
    except (KeyError, TypeError, ValueError) as e:
        raise ConstantsError("hand_eye.json is missing %s" % e)
    if len(pts) < 6 or len(ref) != 3 or len(q) != 6 or len(tcp) != 3:
        raise ConstantsError("hand_eye.json: need >= 6 points, a 3-number reference rotation, 6 capture joints and a 3-number TCP offset")
    if capture is not None:
        try:
            deg = [float(v) for v in capture["joints_deg"]]
            same = len(deg) == 6 and max(abs(a - b) for a, b in zip(deg, doc["capture_pose"]["joints_deg"])) <= SAME_POSE_DEG
        except (KeyError, TypeError, ValueError):
            raise ConstantsError("capture_pose.json has no 6 joints_deg")
        if not same:
            raise ConstantsError("hand_eye.json was made at another capture pose than capture_pose.json: calibrate again (or restore the pose)")
        q = [math.radians(v) for v in deg]
    xs, ys = [float(p[0]) for p in pts], [float(p[1]) for p in pts]
    lo = lambda v: math.floor(v * 10.0 + 1e-9) / 10.0            # noqa: E731   outward to 0.1 mm
    hi = lambda v: math.ceil(v * 10.0 - 1e-9) / 10.0             # noqa: E731
    return {"table_z_m": round(table / 1000.0, 5), "ref_rotvec": [round(v, 4) for v in ref],
            "box_m": {"x_lo": round(lo(min(xs) - margin_mm) / 1000.0, 4), "x_hi": round(hi(max(xs) + margin_mm) / 1000.0, 4),
                      "y_lo": round(lo(min(ys) - margin_mm) / 1000.0, 4), "y_hi": round(hi(max(ys) + margin_mm) / 1000.0, 4)},
            "capture_q_rad": [round(v, 8) for v in q], "tcp_off_m": [round(v / 1000.0, 5) for v in tcp], "saved": doc.get("saved")}


def script_value(name, default, path=SETUP):
    """The number a `global NAME = ...` line of the robot script sets (the PC reads limits there so the two can never disagree)."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            m = re.search(r"^global %s\s*=\s*(-?\d+(?:\.\d+)?(?:[eE]-?\d+)?)" % name, f.read(), re.M)
    except OSError:
        m = None
    return float(m.group(1)) if m else default


def tcp_error_m(path=SETUP):
    """(TCP_ERR_X, TCP_ERR_Y) of the robot script, in metres: (real jaw centre) - (TCP point) in the REF orientation. 0 = not measured.
    ONE source: the robot uses it for turned picks / put-downs, the PC for pictures taken with a turned wrist."""
    return script_value("TCP_ERR_X", 0.0, path), script_value("TCP_ERR_Y", 0.0, path)


def block(c):
    b = c["box_m"]
    lines = [BEGIN + " (generated by python -m robot.motion_constants --write from data/calib/hand_eye.json saved %s)" % c["saved"],
             "global TABLE_Z  = %s            # m, the fingertip's base Z when it touches the table" % c["table_z_m"],
             "global REF_RX   = %s" % c["ref_rotvec"][0],
             "global REF_RY   = %s" % c["ref_rotvec"][1],
             "global REF_RZ   = %s            # the ONLY orientation any move uses (robot point 1 of the calibration)" % c["ref_rotvec"][2],
             "global BOX_X_LO = %s" % b["x_lo"],
             "global BOX_X_HI = %s" % b["x_hi"],
             "global BOX_Y_LO = %s" % b["y_lo"],
             "global BOX_Y_HI = %s            # XY bounding box of the calibration's robot points + 30 mm (m)" % b["y_hi"],
             "global CAP_Q    = [%s]   # the capture pose (rad): capture_pose.json" % ", ".join(repr(v) for v in c["capture_q_rad"]),
             "global TCP_OFF  = [%s]   # the active TCP offset the calibration was made with (m)" % ", ".join(repr(v) for v in c["tcp_off_m"]),
             END]
    return "\n".join(lines)


def block_in(text):
    m = re.search(re.escape(BEGIN) + r".*?" + re.escape(END), text, re.S)
    return m.group(0) if m else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--hand-eye", default=HAND_EYE)
    ap.add_argument("--setup", default=SETUP)
    ap.add_argument("--capture", default=CAPTURE)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    with open(a.hand_eye, encoding="utf-8") as f:
        doc = json.load(f)
    with open(a.capture, encoding="utf-8") as f:
        c = constants(doc, capture=json.load(f))
    want = block(c)
    if not (a.check or a.write):
        print(want)
        return 0
    with open(a.setup, encoding="utf-8", newline="") as f:
        raw = f.read()
    crlf = "\r\n" in raw                                        # the script files are CRLF like the rest of robot/versions
    text = raw.replace("\r\n", "\n")
    have = block_in(text)
    if have is None:
        print("no '%s' block in %s" % (BEGIN, a.setup))
        return 1
    if a.check:
        print("OK: the constants block in %s matches %s" % (a.setup, a.hand_eye) if have == want else
              "DIFFERENT: the block in %s is not what %s gives. Run --write." % (a.setup, a.hand_eye))
        return 0 if have == want else 1
    out = text.replace(have, want)
    with open(a.setup, "w", encoding="utf-8", newline="") as f:
        f.write(out.replace("\n", "\r\n") if crlf else out)
    print("rewrote the constants block in %s" % a.setup)
    return 0


if __name__ == "__main__":
    sys.exit(main())
