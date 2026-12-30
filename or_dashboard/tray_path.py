"""tray_path.py - the ONE joint move of a tray PICK / PLACEAT / TDIP, checked on the PC before anything is sent (docs/V12_CONTRACT.md, section 3).
Nothing here touches the robot; the robot computes the same again with its own kinematics and refuses by itself.

    from the arm's joints (at TRAY) -> the pose above the spot (100 mm above the table, 5 mm lower each try, never below TRAY_UP):
    the same configuration, wrist 3 the short way round inside J_LIM -> straight down -> straight up -> the same joint move back.

Checked: the arm stays on its side (shoulder, elbow, wrist 2), every joint within J_LIM all the way, wrist 3 turns at most W3_MAX, and at every
sample of the joint move the lowest point of the fingers / the held tool is JP_CLEAR above the tray's rim, on the way out AND on the way
back (a pick comes back holding). The constants are read from the robot's script (tray.SCRIPT), so PC and robot cannot disagree.
Kinematics: nominal UR3e (about 1-2 mm).
"""
import math

import numpy as np

from robot.motion_constants import script_value
from robot.tcp_offset import flange_pose, matrix_to_rotvec, rotvec_to_matrix

from . import tray as TR

SAMPLES = 40                # steps of the joint move that are looked at (the contract asks for 21 points or more)
STEP_M = 0.005              # the straight way down is followed with the kinematics in steps of this
UPPER_ARM_M, FOREARM_M = 0.24355, 0.2132
_DEFAULTS = {"TRAY_RIM": 0.0574, "JP_CLEAR": 0.020, "JP_R_OPEN": 0.055, "JP_R_HELD": 0.110, "W3_MAX": 3.5, "J_LIM": 6.10, "J_STEP": 0.6,
             "DZ_ABOVE": 0.100, "DZ_STEP": 0.005, "TRAY_UP": 0.090, "TRAY_DIP": 0.020}
TOO_LOW, LIMIT, WRIST, REACH = "joint_path_too_low", "joint_limit", "wrist_turn_too_big", "unreachable"
SENTENCES = {TOO_LOW: "The arm would pass too low over the tray rim there", LIMIT: "The arm can't turn that far there",
             WRIST: "The wrist can't turn that far there", REACH: "Out of reach over the tray"}
PICKED_HIGH = "Grasp height too big for the tray - use a smaller one"
HANGS_LOW = "The tool hangs too low to cross the tray rim"


def constants(path=None):
    c = {k: script_value(k, v, path or TR.SCRIPT) for k, v in _DEFAULTS.items()}
    floor = script_value("TRAY_FLOOR", None, path or TR.SCRIPT)                # no default: the floor's height is only known from the script
    return dict(c, TRAY_FLOOR=floor, TRAY_PICK_FLOOR=script_value("TRAY_PICK_FLOOR", floor, path or TR.SCRIPT))      # (v15 on; before, picks count from TRAY_FLOOR)


def _offset(offset_mm):
    off = np.eye(4)
    off[:3, 3] = np.asarray(offset_mm, float) / 1000.0
    return off


def turn_deg(q, ref_rotvec):
    """How far the gripper is turned about the table normal from REF with these joints (deg, -180 ... 180)."""
    R = flange_pose(np.asarray(q, float))[:3, :3] @ rotvec_to_matrix(ref_rotvec).T
    return math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))


def _rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _nearest_turn(value, near, limit=1e9):
    """`value` by whole turns, inside +-limit, as near to `near` as possible (None: no such value)."""
    k0 = round((near - value) / (2.0 * math.pi))
    every = [value + 2.0 * math.pi * (k0 + k) for k in range(-2, 3)]
    return min((v for v in every if abs(v) <= limit), key=lambda v: abs(v - near), default=None)


def _out(q):
    """How far the arm reaches out from its shoulder: the sign says which side it is on."""
    return UPPER_ARM_M * math.cos(q[1]) + FOREARM_M * math.cos(q[1] + q[2])


def _same_side(q, q0):
    wrap = lambda v: _nearest_turn(v, 0.0)                               # noqa: E731
    return _out(q) * _out(q0) > 0 and wrap(q[2]) * wrap(q0[2]) > 0 and wrap(q[4]) * wrap(q0[4]) > 0


def _ik(K, T_flange, near):
    """The solution nearest `near` (every joint by whole turns to the nearest value), or None: as the robot's own kinematics answers."""
    near = np.asarray(near, float)
    every = [near + (q - near + math.pi) % (2.0 * math.pi) - math.pi for q in K.closed_form(T_flange)]
    return min(every, key=lambda q: float(np.linalg.norm(q - near)), default=None)


def carry(q_above, q_tray, hang_mm, table_z_mm, tcp_offset_mm=(25.0, 0.0, 200.0), c=None):
    """The joint move from above a picked table tool straight to TRAY (VIEW#3# after a PICKG; the script's carry_check). q_*: joints (rad).
    -> {"ok", "why", "w3_turn_deg", "clearance_mm"}"""
    c = c or constants()
    a, b = np.asarray(q_above, float), np.asarray(q_tray, float)
    out = {"ok": False, "why": "", "w3_turn_deg": round(math.degrees(b[5] - a[5]), 1), "clearance_mm": None}
    if abs(b[5] - a[5]) > c["W3_MAX"]:
        return dict(out, why=WRIST)
    if not (_out(a) * _out(b) > 0 and a[2] * b[2] > 0 and a[4] * b[4] > 0):
        return dict(out, why=REACH + " (other arm side)")
    line, off = [a + (b - a) * k / SAMPLES for k in range(SAMPLES + 1)], _offset(tcp_offset_mm)
    if max(float(np.max(np.abs(q))) for q in line) > c["J_LIM"]:
        return dict(out, why=LIMIT)
    low = min(_lowest(q, off, hang_mm / 1000.0, c["JP_R_HELD"]) for q in line) - table_z_mm / 1000.0 - c["TRAY_RIM"]
    out["clearance_mm"] = round(1000.0 * low, 1)
    return dict(out, ok=low >= c["JP_CLEAR"], why="" if low >= c["JP_CLEAR"] else TOO_LOW)


def _lowest(q, off, hang_m, radius_m):
    """The lowest point (base z, m) of what hangs from the flange with these joints: the fingertips / held tool of a tilted tool."""
    T = flange_pose(q) @ off
    down = max(-1.0, min(1.0, -float(T[2, 2])))                       # the tool's axis against straight down
    return float(T[2, 3]) - hang_m - radius_m * math.sqrt(1.0 - down * down)


def check(q_now, ref_rotvec, xy_mm, deg, table_z_mm, kind, dz_mm=None, held_dz_mm=0.0, tcp_offset_mm=(25.0, 0.0, 200.0), tcp_err_mm=(0.0, 0.0), c=None):
    """q_now: the arm's joints (rad). xy_mm: where the fingers' centre goes, base frame; deg: the gripper's turn from REF. table_z_mm: the TABLE
    (not the tray floor). kind: "pick" (out empty, back holding), "place" (out holding, back empty), "move" (the empty test, both ways empty).
    dz_mm: how far above the tray FLOOR the straight way down ends (None for the test: TRAY_DIP). held_dz_mm: the height the held tool was
    picked at = how far it hangs below the fingertips' point. -> {"ok", "why" (contract word), "detail", "sentence", "clearance_mm" (the
    lowest point of the whole joint move above the rim), "lowest_mm" (above the table), "w3_from_deg", "w3_to_deg", "w3_turn_deg",
    "max_joint_deg", "height_mm", "q_above_deg"}."""
    from robot.tools import ur3e_ik as K
    c = c or constants()
    q0 = np.asarray(q_now, float)
    off = _offset(tcp_offset_mm)
    out = {"ok": False, "why": "", "detail": "", "sentence": "", "clearance_mm": None, "lowest_mm": None, "w3_from_deg": round(math.degrees(q0[5]), 1),
           "w3_to_deg": None, "w3_turn_deg": None, "max_joint_deg": None, "height_mm": None, "q_above_deg": None}

    def no(why, detail, sentence=None):
        return dict(out, why=why, detail="%s: %s" % (why, detail), sentence=sentence or SENTENCES[why])

    if c["TRAY_FLOOR"] is None:
        return no(REACH, "the robot script does not say how high the tray's floor is")
    table = table_z_mm / 1000.0
    e = np.array([tcp_err_mm[0], tcp_err_mm[1], 0.0]) / 1000.0            # as the robot's at_turn(): the jaws' real centre stays on the spot
    xy = np.array([xy_mm[0] / 1000.0, xy_mm[1] / 1000.0, 0.0]) + (np.eye(3) - _rz(deg)) @ e
    R_to = _rz(deg) @ rotvec_to_matrix(ref_rotvec)

    def flange_at(z):
        T = np.eye(4)
        T[:3, :3] = R_to
        T[:3, 3] = [xy[0], xy[1], z]
        return T @ np.linalg.inv(off)

    # the seed: the joints it stands in, the wrist already turned (else the solver may end on the arm's other side, contract section 3)
    seed = q0.copy()
    seed[5] += float(matrix_to_rotvec(flange_pose(q0)[:3, :3].T @ R_to)[2])
    q1 = height = None
    h = c["DZ_ABOVE"]
    while h >= c["TRAY_UP"] - 1e-9 and q1 is None:
        q1, height = _ik(K, flange_at(table + h), seed), h
        h -= c["DZ_STEP"]
    if q1 is None:
        return no(REACH, "no solution above x %.0f y %.0f mm turned %+.0f deg" % (xy_mm[0], xy_mm[1], deg))
    for i in range(5):
        q1[i] = _nearest_turn(q1[i], q0[i])
    w3 = _nearest_turn(q1[5], q0[5], c["J_LIM"])
    q1[5] = w3
    out.update(w3_to_deg=round(math.degrees(w3), 1), w3_turn_deg=round(math.degrees(w3 - q0[5]), 1), height_mm=round(1000.0 * height),
               q_above_deg=[round(math.degrees(v), 2) for v in q1])
    if abs(w3 - q0[5]) > c["W3_MAX"]:
        return no(WRIST, "wrist 3 would turn %.0f deg (limit %.0f)" % (math.degrees(w3 - q0[5]), math.degrees(c["W3_MAX"])))
    if not _same_side(q1, q0):
        return no(REACH, "(other arm side)")

    empty, holding = (0.0, c["JP_R_OPEN"]), (max(0.0, float((dz_mm if kind == "pick" else held_dz_mm) or 0.0)) / 1000.0, c["JP_R_HELD"])
    ways = {"pick": (empty, holding), "place": (holding, empty)}.get(kind, (empty, empty))
    line = [q0 + (q1 - q0) * k / SAMPLES for k in range(SAMPLES + 1)]      # the way back is the same line the other way
    worst = max(float(np.max(np.abs(q))) for q in line)
    out["max_joint_deg"] = round(math.degrees(worst), 1)
    if worst > c["J_LIM"]:
        return no(LIMIT, "a joint would reach %.0f deg (limit %.0f)" % (math.degrees(worst), math.degrees(c["J_LIM"])))
    lowest = min(_lowest(q, off, hang, r) for q in line for hang, r in ways)
    need = table + c["TRAY_RIM"] + c["JP_CLEAR"]
    out.update(clearance_mm=round(1000.0 * (lowest - table - c["TRAY_RIM"]), 1), lowest_mm=round(1000.0 * (lowest - table), 1))
    if lowest < need:
        only_the_hang = min(_lowest(q, off, 0.0, r) for q in line for _hang, r in ways) >= need
        return no(TOO_LOW, "the lowest point would be %.0f mm above the rim (%.0f needed)" % (out["clearance_mm"], 1000.0 * c["JP_CLEAR"]),
                  (PICKED_HIGH if kind == "pick" else HANGS_LOW) if only_the_hang else None)

    end = table + c["TRAY_PICK_FLOOR" if kind == "pick" else "TRAY_FLOOR"] + (c["TRAY_DIP"] if dz_mm is None else dz_mm / 1000.0)      # straight down (and up again: the same way)
    steps = max(2, int(math.ceil((table + height - end) / STEP_M)))
    q = q1
    for k in range(1, steps + 1):
        qn = _ik(K, flange_at(table + height + (end - table - height) * k / steps), q)
        if qn is not None:
            qn[5] = _nearest_turn(qn[5], q[5])
        if qn is None or float(np.max(np.abs(qn - q))) > c["J_STEP"]:
            return no(REACH, "the straight way down cannot be followed")
        if float(np.max(np.abs(qn))) > c["J_LIM"]:
            return no(LIMIT, "a joint would pass its limit on the way down")
        q = qn
    out.update(ok=True, max_joint_deg=max(out["max_joint_deg"], round(math.degrees(float(np.max(np.abs(q)))), 1)))
    return out
