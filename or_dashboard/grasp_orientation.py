"""grasp_orientation.py - which way the jaws must close on a detected tool, and what the gripper has to turn (PC only; nothing here touches the robot).

The grasp POINT (x, y) comes from grasp.py and is an INPUT here: this module never moves it. It only decides the ANGLE.

    1. The tool's long axis: PCA of the mask's pixels laid on the table plane (through the calibration, so in the BASE frame, not the picture's).
    2. The jaws must close ACROSS it: closing direction = long axis + 90 deg.
    3. The gripper turns about the TABLE NORMAL through the TCP (the grasp position stays where it is). The orientation sent to the robot is
       R = Rz(theta) * R_REF (matrices; theta is never added to the rotation vector's rz). theta = 0 is the REF orientation that already grasps.
       theta > 0 turns the jaws counter-clockwise seen from above. The jaw line at REF is the tool axis `jaw_axis` (grasp.json), seen from above.
    4. The two fingers are the same (180 deg symmetry): theta and theta -+ 180 close along the same line. theta is taken in (-90, 90] from REF,
       and the half-turn-away grasp is used only when the first would run wrist 3 into its limit (no cable wind-up) or is not reachable.
       Wrist 3 is the joint that turns: with the tool pointing down, wrist 3 changes by about -theta (checked offline, UR3e nominal kinematics).
    5. Reach is checked at the ROTATED pose, along the whole path the robot will take (up / down, across, turn on the spot, down, lift):
       numeric IK (robot/tools/ur3e_ik.py, nominal kinematics: about 1-2 mm) followed sample by sample, so a change of configuration or a
       joint beyond `j_limit_deg` shows up. The robot checks the same again with its own kinematics (PICK#x#y#dz#a#).

Unreliable axes (a short or cut-off mask, a round tool) give NO rotation: the jaws stay in the REF orientation, as before.
Settings: data/calib/orientation.json  {"rotate": true}  (default false: the page then only SHOWS what it would do; the command stays PICK#x#y#dz#).
"""
import json
import math

import numpy as np

from . import grasp as G
from robot.tcp_offset import rotvec_to_matrix

DEFAULTS = {"rotate": False, "j_limit_deg": 350.0}   # the UR3e's joints stop at +-360 deg: stay 10 deg inside
MIN_PIXELS = 150            # a mask smaller than this has no trustworthy axis
MIN_LENGTH_MM = 25.0        # ... and neither has a tool shorter than this
MIN_ELONGATION = G.ELONGATED     # length / width below this: no long axis
MIN_TURN_DEG = 5.0          # a tool already this close to across the REF jaws is not worth a turn (the pads are 22 mm wide); the TCP risk grows with the turn
EDGE_PX = 2                 # a mask within this of the picture's border is cut off: its axis is not the tool's
H_ABOVE_MM = (100.0, 95.0, 90.0, 85.0, 80.0)   # the robot goes above the spot at +100 mm, else 5 mm lower (never below +80), as the script
LIFT_MM = 50.0
STEP_MAX_RAD = 0.6          # joints may change this much between two samples; more = the arm changed its configuration
FINGER_W_MM, FINGER_T_MM = 22.0, 8.0   # a 2F-85 pad: about 22 mm wide; drawn 8 mm thick, outside the open jaws


def settings(path):
    """DEFAULTS, overridden by data/calib/orientation.json where it has valid values. -> (dict, error text or "")."""
    out = dict(DEFAULTS)
    if not path:
        return out, ""
    try:
        with open(path, "r", encoding="utf-8") as f:
            doc = json.load(f)
    except FileNotFoundError:
        return out, ""
    except (OSError, ValueError):
        return out, "orientation.json is unreadable: rotation stays off"
    bad = []
    for k, v in (doc if isinstance(doc, dict) else {}).items():
        if k == "rotate" and isinstance(v, bool):
            out[k] = v
        elif k == "j_limit_deg" and isinstance(v, (int, float)) and not isinstance(v, bool) and 180 <= v <= 359:
            out[k] = float(v)
        else:
            bad.append(k)
    return out, ("orientation.json: ignored %s" % ", ".join(bad)) if bad else ""


# ------------------------------------------------------------------------------------------------ angles and rotations
def wrap90(deg):
    """An angle (any) as its equivalent in (-90, 90]: the jaws are symmetric, a line has no direction."""
    a = (float(deg) + 90.0) % 180.0 - 90.0           # [-90, 90)
    return 90.0 if a == -90.0 else a


def rot_z(deg):
    """3x3 rotation about the base z axis (the table normal), counter-clockwise seen from above."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotated_matrix(ref_rotvec, deg):
    """The tool orientation turned by `deg` about the table normal: Rz(deg) * R_REF. Matrices, never rz + deg."""
    return rot_z(deg) @ rotvec_to_matrix(ref_rotvec)


def jaw_angle_deg(ref_rotvec, axis, deg=0.0):
    """The jaw closing line seen from above, as an angle in the base frame (0 = base x, counter-clockwise), after turning `deg`."""
    d = G.jaw_direction(ref_rotvec, axis)
    return math.degrees(math.atan2(d[1], d[0])) + deg


def rotation_for(tool_deg, jaw_ref_deg):
    """The turn theta in (-90, 90] after which the jaw line is across (perpendicular to) a tool whose long axis points at tool_deg."""
    return wrap90(tool_deg + 90.0 - jaw_ref_deg)


def turn_for(ax, jaw_ref_deg):
    """The first-choice turn in whole degrees (0 inside the dead zone or for an unreliable axis): the jaws of this tool close along jaw_ref + this."""
    if not ax["reliable"]:
        return 0
    t = rotation_for(ax["angle_deg"], jaw_ref_deg)
    return 0 if abs(t) < MIN_TURN_DEG else int(round(t))


def target_jaw(ref_rotvec, axis, ax):
    """Unit vector (x, y) of the jaw line AFTER the first-choice turn: what grasp.grasp_point must be given when the jaws will be turned
    (the point is then where the tool is narrow across the TURNED jaws; the half-turn-away grasp closes on the same line). None = REF."""
    jaw_ref = jaw_angle_deg(ref_rotvec, axis)
    t = turn_for(ax, jaw_ref)
    if t == 0:
        return None
    a = math.radians(jaw_ref + t)
    return np.array([math.cos(a), math.sin(a)])


# ------------------------------------------------------------------------------------------------ 1. the tool's long axis
def tool_axis(mask, T, intr, table_z_mm, max_points=4000):
    """-> dict: angle_deg (long axis in the BASE frame, 0 ... 180, counter-clockwise from base x), length_mm, width_mm, elongation, pixels,
    reliable, reason. T = T_base_cam of the picture the mask comes from (the capture pose, or any still pose once the live-pose camera lands)."""
    ys, xs = np.nonzero(mask)
    out = {"pixels": int(xs.size), "reliable": False, "reason": "", "angle_deg": None, "length_mm": None, "width_mm": None, "elongation": None}
    if xs.size < MIN_PIXELS:
        out["reason"] = "the mask is only %d pixels (at least %d needed)" % (xs.size, MIN_PIXELS)
        return out
    h, w = mask.shape
    pts = G.table_points(xs[::max(1, xs.size // max_points)], ys[::max(1, xs.size // max_points)], T, intr, table_z_mm)[:, :2]
    d = pts - pts.mean(axis=0)
    ev, vec = np.linalg.eigh(d.T @ d / len(d))
    major = vec[:, 1]
    a, b = d @ major, d @ vec[:, 0]
    q = lambda v: float(np.percentile(v, 99.5) - np.percentile(v, 0.5))          # noqa: E731  ignore a stray pixel at each end
    out.update(angle_deg=round(math.degrees(math.atan2(major[1], major[0])) % 180.0, 2), length_mm=round(q(a), 1), width_mm=round(q(b), 1),
               elongation=round(math.sqrt(max(ev[1], 1e-9) / max(ev[0], 1e-9)), 2))
    if xs.min() <= EDGE_PX or ys.min() <= EDGE_PX or xs.max() >= w - 1 - EDGE_PX or ys.max() >= h - 1 - EDGE_PX:
        out["reason"] = "the mask touches the picture's edge: the tool is cut off"
    elif out["length_mm"] < MIN_LENGTH_MM:
        out["reason"] = "the tool is only %.0f mm long (at least %.0f mm needed for an axis)" % (out["length_mm"], MIN_LENGTH_MM)
    elif out["elongation"] < MIN_ELONGATION:
        out["reason"] = "the tool is too round for an axis (length / width %.1f, at least %.1f needed)" % (out["elongation"], MIN_ELONGATION)
    else:
        out["reliable"] = True
    return out


# ------------------------------------------------------------------------------------------------ 3. reach of the rotated pose
def _kin():
    from robot.tools import ur3e_ik as K                              # offline IK: only imported when a rotation is checked
    return K


def _target(ref_R, deg, xyz_m, K):
    """The flange pose (4x4) that puts the TCP at xyz_m with the jaws turned by deg."""
    tcp = np.eye(4)
    tcp[:3, :3] = rot_z(deg) @ ref_R
    tcp[:3, 3] = xyz_m
    off = np.eye(4)
    off[:3, 3] = K.TCP[:3]
    return tcp @ np.linalg.inv(off)


def wrist_path(q_start, ref_rotvec, xy_mm, table_z_mm, dz_mm, deg, j_limit_deg=DEFAULTS["j_limit_deg"], heights=H_ABOVE_MM,
               deg_from=0.0, back=False, tcp_err_mm=(0.0, 0.0)):
    """Follow the path the robot takes (from the arm's LIVE start joints: up / down at its x y, across at the above height, turn on the spot,
    down to the grasp, lift - and, `back`, up and turned back to REF) with the IK, sample by sample. deg_from: the turn the arm stands in now
    (0, or that of a held tool). dz_mm None: only above the spot (no descent). -> {"ok", "why", "q6_start_deg", "q6_end_deg", "travel_deg"
    (wrist 3 from the start joints to the end of the path, the trip to the spot included), "max_joint_deg", "height_mm", "q_above" (the joints
    above the spot, turned, rad), "wound_deg" / "wound_back_deg" (all the turning of wrist 3 on the way to the spot / from it to the end)}.
    tcp_err_mm: the jaws' real centre minus the TCP at REF: a turned gripper's TCP goes beside the spot (the script's at_turn).
    A joint beyond the limit or a jump between two samples (another configuration) fails it."""
    K = _kin()
    ref_R = rotvec_to_matrix(ref_rotvec)
    q0 = np.asarray(q_start, float)
    lim = math.radians(j_limit_deg)
    start = K.flange_pose(q0)
    off = np.eye(4)
    off[:3, 3] = K.TCP[:3]
    here = (start @ off)[:3, 3]                                            # the TCP at the start (m)
    # the arm stands at deg_from (REF, or the turn of a held tool): the first IK sample must agree with the start joints
    why = ""
    x, y = xy_mm[0] / 1000.0, xy_mm[1] / 1000.0
    ex, ey = tcp_err_mm[0] / 1000.0, tcp_err_mm[1] / 1000.0

    def at(deg_, z):
        c_, s_ = math.cos(math.radians(deg_)), math.sin(math.radians(deg_))
        return np.array([x + ex - c_ * ex + s_ * ey, y + ey - s_ * ex - c_ * ey, z])
    for h in heights:
        ph = (table_z_mm + h) / 1000.0
        # (from, to, samples, what): straight down / up, across, turn on the spot
        legs = [((deg_from, here), (deg_from, np.array([here[0], here[1], ph])), 4, ""), ((deg_from, np.array([here[0], here[1], ph])), (deg_from, at(deg_from, ph)), 8, "")]
        if deg != deg_from:
            legs.append(((deg_from, None), (deg, None), max(3, int(math.ceil(abs(deg - deg_from) / 10.0))), ""))
        legs[-1] = legs[-1][:3] + ("above",)
        if dz_mm is not None:
            gz = (table_z_mm + dz_mm) / 1000.0
            legs += [((deg, at(deg, ph)), (deg, at(deg, gz)), 4, "spot"), ((deg, at(deg, gz)), (deg, at(deg, gz + LIFT_MM / 1000.0)), 2, "")]      # down, lift
            if back and deg != 0:
                legs += [((deg, at(deg, gz + LIFT_MM / 1000.0)), (deg, at(deg, ph)), 3, ""), ((deg, None), (0.0, None), max(3, int(math.ceil(abs(deg) / 10.0))), "")]   # up, turn back
        q, worst, why = q0.copy(), 0.0, ""
        q_above, wound, wound_to = None, 0.0, 0.0
        for (a0, p0), (a1, p1), n, what in legs:
            for k in range(1, n + 1):
                f = k / float(n)
                turn = a0 + (a1 - a0) * f
                qn, ok = K.solve(_target(ref_R, turn, at(turn, ph) if p0 is None else p0 + (p1 - p0) * f, K), q)
                if not ok:
                    why = "the arm cannot reach x %.0f y %.0f mm with the jaws turned %+.0f deg" % (xy_mm[0], xy_mm[1], deg)
                elif float(np.max(np.abs(qn - q))) > STEP_MAX_RAD:
                    why = "the arm would have to change its configuration to turn the jaws %+.0f deg here" % deg
                elif float(np.max(np.abs(qn))) > lim:
                    j = int(np.argmax(np.abs(qn)))
                    why = "joint %d would reach %.0f deg (limit %.0f deg): turning the jaws %+.0f deg here winds it up" % (j + 1, math.degrees(abs(qn[j])), j_limit_deg, deg)
                if why:
                    break
                wound += abs(float(qn[5] - q[5]))
                q, worst = qn, max(worst, float(np.max(np.abs(qn))))
            if why:
                break
            if what == "above":
                q_above = [float(v) for v in q]
            if what == "spot" or dz_mm is None:
                wound_to = wound
        if not why:
            return {"ok": True, "why": "", "q6_start_deg": round(math.degrees(q0[5]), 1), "q6_end_deg": round(math.degrees(q[5]), 1),
                    "travel_deg": round(math.degrees(q[5] - q0[5]), 1), "max_joint_deg": round(math.degrees(worst), 1), "height_mm": h,
                    "q_above": q_above, "wound_deg": round(math.degrees(wound_to), 1), "wound_back_deg": round(math.degrees(wound - wound_to), 1)}
        if "winds it up" in why:
            break                                                          # (lower down does not help)
    return {"ok": False, "why": why, "q6_start_deg": round(math.degrees(q0[5]), 1), "q6_end_deg": None, "travel_deg": None, "max_joint_deg": None, "height_mm": None}


def choose(q_start, ref_rotvec, xy_mm, table_z_mm, dz_mm, theta0, j_limit_deg=DEFAULTS["j_limit_deg"]):
    """theta0 (in (-90, 90]) if the arm can do it, else the half-turn-away grasp (theta0 - 180 * sign). -> dict of wrist_path + "deg" (int, whole degrees)."""
    first = int(round(theta0))
    alt = first - 180 if first > 0 else first + 180
    r1 = wrist_path(q_start, ref_rotvec, xy_mm, table_z_mm, dz_mm, first, j_limit_deg)
    if r1["ok"]:
        return dict(r1, deg=first, tried=[first])
    r2 = wrist_path(q_start, ref_rotvec, xy_mm, table_z_mm, dz_mm, alt, j_limit_deg)
    if r2["ok"]:
        return dict(r2, deg=alt, tried=[first, alt], why="turn %+d deg is not possible (%s): the half-turn-away grasp %+d deg closes on the same line" % (first, r1["why"], alt))
    return dict(r1, deg=None, tried=[first, alt], why="%s; the half-turn-away %+d deg: %s" % (r1["why"], alt, r2["why"]))


# ------------------------------------------------------------------------------------------------ 5. what the page draws
def _line_px(c_mm, ang_deg, length_mm, T, intr, z):
    d = np.array([math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))]) * (length_mm / 2.0)
    return [[round(float(v), 1) for v in G.pixel_of([c_mm[0] + s * d[0], c_mm[1] + s * d[1], z], T, intr)] for s in (-1, 1)]


def finger_polygons_px(c_mm, jaw_deg, opening_mm, T, intr, z):
    """Both finger pads of the OPEN gripper centred on c_mm with the jaws closing along jaw_deg: two quads of pixels (the robot opens fully first)."""
    d = np.array([math.cos(math.radians(jaw_deg)), math.sin(math.radians(jaw_deg))])
    n = np.array([-d[1], d[0]])
    polys = []
    for s in (-1, 1):
        inner, outer = s * opening_mm / 2.0, s * (opening_mm / 2.0 + FINGER_T_MM)
        corners = [(inner, -FINGER_W_MM / 2), (outer, -FINGER_W_MM / 2), (outer, FINGER_W_MM / 2), (inner, FINGER_W_MM / 2)]
        polys.append([[round(float(v), 1) for v in G.pixel_of([c_mm[0] + a * d[0] + b * n[0], c_mm[1] + a * d[1] + b * n[1], z], T, intr)] for a, b in corners])
    return polys


def plan(mask, T, intr, table_z_mm, ref_rotvec, jaw_axis, opening_mm, xy_mm, dz_mm, q_start, cfg=None, ax=None, way=None):
    """The orientation for a grasp at xy_mm (whole mm: the point grasp.py chose, rounded as it will be sent). ax: tool_axis() if already done.
    way: the turn if the caller has chosen it already ({"deg": whole degrees or None, "why", "q6_..."}), else choose(). -> a dict for the page and the log:
    reliable / reason, tool_deg (long axis, base frame), closing_deg, rot_deg (what the gripper turns, whole degrees; 0 = REF), wrist
    (q6 start / end / turn), applied (the command carries the angle), refused (why a rotation is needed but impossible), and the overlay pixels."""
    cfg = cfg or dict(DEFAULTS)
    ax = ax or tool_axis(mask, T, intr, table_z_mm)
    out = {"rotate": bool(cfg["rotate"]), "reliable": ax["reliable"], "reason": ax["reason"], "tool_deg": ax["angle_deg"],
           "length_mm": ax["length_mm"], "width_mm": ax["width_mm"], "elongation": ax["elongation"], "jaw_ref_deg": None, "closing_deg": None,
           "rot_deg": 0, "wrist": None, "applied": False, "refused": "", "note": "", "axis_px": None, "close_px": None, "center_px": None, "fingers_px": None}
    jaw_ref = jaw_angle_deg(ref_rotvec, jaw_axis)
    out["jaw_ref_deg"] = round(jaw_ref, 2)
    z = table_z_mm
    c = (float(xy_mm[0]), float(xy_mm[1]))
    out["center_px"] = [round(float(v), 1) for v in G.pixel_of([c[0], c[1], z], T, intr)]
    if not ax["reliable"]:
        out["fingers_px"] = finger_polygons_px(c, jaw_ref, opening_mm, T, intr, z)             # the jaws stay at REF
        return out
    theta0 = turn_for(ax, jaw_ref)                                          # whole degrees, 0 = leave the jaws at REF
    out["closing_deg"] = round((ax["angle_deg"] + 90.0) % 180.0, 2)
    out["theta0_deg"] = theta0
    pick = way if way is not None else choose(q_start, ref_rotvec, c, table_z_mm, dz_mm, theta0, cfg["j_limit_deg"]) if theta0 != 0 else \
        {"ok": True, "deg": 0, "why": "", "q6_start_deg": None, "q6_end_deg": None, "travel_deg": None}
    if pick["deg"] is None:
        out["refused"] = "the jaws must turn %+.0f deg to close across the tool, but %s" % (theta0, pick["why"])
        out["fingers_px"] = finger_polygons_px(c, jaw_ref + theta0, opening_mm, T, intr, z)
    else:
        out["rot_deg"] = int(pick["deg"])
        out["note"] = pick["why"] if pick["why"] else ""
        out["wrist"] = {k: pick.get(k) for k in ("q6_start_deg", "q6_end_deg", "travel_deg", "max_joint_deg", "height_mm")}
        out["applied"] = bool(cfg["rotate"]) and out["rot_deg"] != 0
        out["fingers_px"] = finger_polygons_px(c, jaw_ref + out["rot_deg"], opening_mm, T, intr, z)
    close_deg = jaw_ref + (out["rot_deg"] if pick["deg"] is not None else theta0)
    out["axis_px"] = _line_px(c, ax["angle_deg"], max(ax["length_mm"], 30.0), T, intr, z)
    out["close_px"] = _line_px(c, close_deg, opening_mm, T, intr, z)
    return out
