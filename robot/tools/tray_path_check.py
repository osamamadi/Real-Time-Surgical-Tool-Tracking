"""tray_path_check.py - the one joint move of a tray pick / put-down (TRAY -> above the spot and back), checked OFFLINE. Sends nothing.

A grid of 8 x 7 spots over the area where the open fingers fit, the gripper straight in the tray picture and flipped, with the UR3e's NOMINAL
kinematics (1-2 mm off the robot's own) and the numbers of robot/versions/v12/setup.script. The rule is docs/V12_CONTRACT.md section 3; next
to it the REAL lowest fingertip corner is worked out from the finger outline (the rule measures from the TCP, 25 mm beside the jaw centre).

    .venv\\Scripts\\python -m robot.tools.tray_path_check            (a few seconds)
"""
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from robot.tcp_offset import flange_pose, matrix_to_rotvec, pose_to_matrix, rotvec_to_matrix     # noqa: E402
from robot.tools import ur3e_ik as K                                                             # noqa: E402

SETUP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "versions", "v12", "setup.script")
TRAY_ANGLE = 2.02                       # deg, data/calib/tray_position.json
STRAIGHT, FLIPPED = 90, -90             # the turn a from REF: the tool along the tray's short side (exactly 89.9 and -90.1)
SAMPLES = 20


def load(path=SETUP):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    c = {k: float(v) for k, v in re.findall(r"^global (\w+)\s*=\s*(-?\d+(?:\.\d+)?)\s*(?:#.*)?$", text, re.M)}
    for name in ("VIEW_Q3", "CAP_Q"):
        c[name] = np.array([float(v) for v in re.search(r"^global %s\s*=\s*\[([^\]]*)\]" % name, text, re.M).group(1).split(",")])
    return c


def at_turn(c, x, y, z, deg):
    """As at_turn in setup.script: the TCP pose that has the jaw centre at x y, turned deg from REF."""
    a = math.radians(deg)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
    e = np.array([c["TCP_ERR_X"], c["TCP_ERR_Y"], 0.0])
    p = np.array([x, y, z]) + e - Rz @ e
    R = Rz @ rotvec_to_matrix([c["REF_RX"], c["REF_RY"], c["REF_RZ"]])
    return list(p) + list(matrix_to_rotvec(R))


def target(c, x, y, deg, q0, naive=False):
    """Joints above the spot, or (None, why). The IK is asked near the current joints WITH WRIST 3 ALREADY TURNED (as tray_above in the script):
    near the plain current joints a flipped put-down gets the arm's other shoulder side at about half of the spots (naive=True shows it)."""
    h, why = c["DZ_ABOVE"], "unreachable"
    now = flange_pose(q0)[:3, :3]
    while h >= c["TRAY_UP"] - 1e-6:
        pose = at_turn(c, x, y, c["TABLE_Z"] + h, deg)
        seed = np.array(q0, float)
        if not naive:
            seed[5] += matrix_to_rotvec(now.T @ rotvec_to_matrix(pose[3:]))[2]            # how far the tool turns about its own axis
        q = K.nearest(pose, seed)
        if q is not None:
            turns = [q[5] + 2 * math.pi * k for k in range(-2, 3) if abs(q[5] + 2 * math.pi * k) <= c["J_LIM"]]
            q[5] = min(turns, key=lambda v: abs(v - q0[5]))
            if abs(q[5] - q0[5]) > c["W3_MAX"]:
                return None, "wrist_turn_too_big"
            return q, h
        h -= c["DZ_STEP"]
    return None, why


def path(c, qa, qb):
    """Along the joint move, per sample: TCP height above the table, tilt (rad), the lowest corner of the wide open fingers above the table (m)."""
    off, out = pose_to_matrix(K.TCP), []
    half, w = c["TRAY_STROKE"] / 2 + c["FINGER_T"], c["FINGER_W"] / 2
    for k in range(SAMPLES + 1):
        T = flange_pose(qa + (qb - qa) * k / SAMPLES) @ off
        corners = [T @ np.array([-K.TCP[0] + s * half, t * w, 0.0, 1.0]) for s in (-1, 1) for t in (-1, 1)]
        out.append((T[2, 3] - c["TABLE_Z"], math.acos(max(-1.0, min(1.0, -T[2, 2]))), min(p[2] for p in corners) - c["TABLE_Z"]))
    return out


def lowest(rows, radius):
    return min(z - radius * math.sin(t) for z, t, _f in rows)


def seconds(d, v, a):
    return d / v + v / a if d > v * v / a else 2 * math.sqrt(d / a)


def same_side(q, q0):
    """True: the arm keeps its shoulder, elbow and wrist side (as in the script)."""
    out = lambda v: 0.24355 * math.cos(v[1]) + 0.2132 * math.cos(v[1] + v[2])          # noqa: E731   how far the arm reaches out, signed
    return out(q) * out(q0) > 0 and q[2] * q0[2] > 0 and q[4] * q0[4] > 0


def grid(c, nx=8, ny=7, opening=None):
    """The jaw centres where the fingers (opening in m, None = fully open), closing along the tray's long side, stay inside the floor area."""
    h, w, a = (c["TRAY_STROKE"] if opening is None else opening) / 2 + c["FINGER_T"], c["FINGER_W"] / 2, math.radians(TRAY_ANGLE)
    ex, ey = h * math.cos(a) + w * math.sin(a), h * math.sin(a) + w * math.cos(a)
    return [(x, y) for x in np.linspace(c["TRAY_X_LO"] + ex, c["TRAY_X_HI"] - ex, nx) for y in np.linspace(c["TRAY_Y_LO"] + ey, c["TRAY_Y_HI"] - ey, ny)]


def study(c, deg, opening=None):
    q0, need = c["VIEW_Q3"], c["TRAY_RIM"] + c["JP_CLEAR"]
    res = {"deg": deg, "n": 0, "bad": [], "w3": [], "h": [], "tcp": [], "tilt": [], "open": [], "held": [], "finger": [], "t": [], "other": 0.0, "joints": 0.0,
           "home": [], "wrong": 0}
    cap = c["CAP_Q"]
    for x, y in grid(c, opening=opening):
        q, h = target(c, x, y, deg, q0)
        if q is None or max(abs(q)) > c["J_LIM"]:
            res["bad"].append((round(x * 1000), round(y * 1000), h if q is None else "joint_limit"))
            continue
        if not same_side(q, q0):
            res["bad"].append((round(x * 1000), round(y * 1000), "other side"))
            continue
        res["wrong"] += not same_side(target(c, x, y, deg, q0, naive=True)[0], q0)
        rows = path(c, q0, q)
        for k in range(0, 11):                                               # a STOP anywhere on the way, then HOME: from there straight to the capture joints
            at = q0 + (q - q0) * k / 10.0
            res["home"].append(min(r[0] for r in path(c, at, cap)))
        res["n"] += 1
        res["h"].append(h)
        res["w3"].append(math.degrees(q[5]))
        res["other"] = max(res["other"], math.degrees(max(abs(q[:5] - q0[:5]))))
        res["joints"] = max(res["joints"], math.degrees(max(abs(q))))
        res["tcp"].append(min(r[0] for r in rows))
        res["tilt"].append(math.degrees(max(r[1] for r in rows)))
        res["finger"].append(min(r[2] for r in rows))
        res["open"].append(lowest(rows, c["JP_R_OPEN"]))
        res["held"].append(lowest(rows, c["JP_R_HELD"]))
        res["t"].append(seconds(max(abs(q - q0)), c["JV_HOME"], c["JA_HOME"]))
    res["max_hang"] = min(res["held"]) - need if res["held"] else None
    return res


def main():
    c = load()
    need = (c["TRAY_RIM"] + c["JP_CLEAR"]) * 1000
    print("grid 8 x 7, the lowest point must stay %.1f mm above the table (rim + %.0f)" % (need, c["JP_CLEAR"] * 1000))
    for name, deg, op in (("straight", STRAIGHT, None), ("flipped", FLIPPED, None), ("straight, 25 mm open (reaches nearer the walls)", STRAIGHT, 0.025),
                          ("flipped, 25 mm open", FLIPPED, 0.025)):
        r = study(c, deg, op)
        mm = lambda v: 1000.0 * min(v)                                               # noqa: E731
        print("\n%s (a = %d): %d of 56 reachable directly; refused: %s" % (name, deg, r["n"], r["bad"] or "none"))
        print("  the plain IK nearest the current joints takes the arm's OTHER SIDE at %d spots" % r["wrong"])
        print("  above-height used %.0f..%.0f mm; wrist 3 %.1f..%.1f deg; largest change of another joint %.1f; largest |joint| %.1f deg"
              % (1000 * min(r["h"]), 1000 * max(r["h"]), min(r["w3"]), max(r["w3"]), r["other"], r["joints"]))
        print("  lowest TCP %.1f mm; largest tilt %.2f deg; lowest corner of the open fingers (true outline) %.1f mm" % (mm(r["tcp"]), max(r["tilt"]), mm(r["finger"])))
        print("  rule, empty: %.1f mm (spare %.1f)" % (mm(r["open"]), mm(r["open"]) - need))
        for hang in (2, 10, 20):
            print("  rule, held, hang %2d mm: %.1f mm (spare %.1f)" % (hang, mm(r["held"]) - hang, mm(r["held"]) - hang - need))
        print("  largest hang that passes at every spot: %.1f mm" % (1000 * r["max_hang"]))
        print("  one joint move: %.1f..%.1f s (%.2f rad/s, %.2f rad/s^2)" % (min(r["t"]), max(r["t"]), c["JV_HOME"], c["JA_HOME"]))
        print("  HOME after a STOP anywhere on it: the TCP stays %.1f mm above the table (%d starts)" % (mm(r["home"]), len(r["home"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
