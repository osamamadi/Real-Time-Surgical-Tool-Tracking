"""How far wrist 3 turns to bring a tool from the table into the tray, handles at the bottom: v11 against v12. Kinematics only: nothing is sent.

    .venv\\Scripts\\python -m or_dashboard.tools.wrist_travel              the tips point the way of the angle (0 = base +x)
    .venv\\Scripts\\python -m or_dashboard.tools.wrist_travel --reversed   ... the other way (tool lying at the same angle, handles swapped)

The tool lies at the middle of the picture at HOME and goes to the middle of the tray. Columns: pick (HOME -> the tool), carry (-> TRAY), place (-> the spot), back
(-> TRAY), the sum. v11: HOME after the pick, before and after the put-down; across at the straight turn, then turned on the spot; the first way round
the wrist can do. v12: arm_move's own choice (_pick_way), W3_BACK off and on.
"""
import argparse
import json
import math
import os
import types

import numpy as np

from robot.tcp_offset import flange_pose, pose_to_matrix, rotvec_to_matrix
from robot.tools import ur3e_ik as K

from .. import arm_move as AM
from .. import grasp as G
from .. import grasp_orientation as O
from .. import paths
from .. import tray as TR
from .. import tray_path as TP
from .. import viewpose as V

ANGLES = (0, 20, 45, 70, 90, 110, 135, 160)
DZ_MM = 2


def make_arm(back):
    with open(os.path.join(paths.CALIB_DIR, "capture_pose.json"), encoding="utf-8") as f:
        cap = json.load(f)
    cam = types.SimpleNamespace(current_sample=lambda: None)
    arm = AM.ArmMove(cam, cap, os.path.join(paths.CALIB_DIR, "hand_eye.json"), log=lambda s: None, log_path=None, dry_run=True, sequences=True)
    arm._back = lambda: back
    return arm


def spots(arm, lim):
    """-> the middle of the table picture at HOME, the middle of the tray."""
    F = np.array(flange_pose([math.radians(v) for v in arm.capture["joints_deg"]]))
    F[:3, 3] *= 1000.0
    with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
        intr = json.load(f)["intrinsics"]
    p, a = V.rays_to_table([320.0], [240.0], F @ lim["T_fc"], intr, lim["table_z_mm"])[0][0], TR.area()
    return (float(p[0]), float(p[1])), ((a["x_lo"] + a["x_hi"]) / 2, (a["y_lo"] + a["y_hi"]) / 2)


def turn_wrist(ref, q, legs, limit):
    """Follow legs [((x, y, z) mm, deg), ...] of straight moves / turns on the spot. -> (joints at the end or None, all the turning of wrist 3 in deg)."""
    R, total, q = rotvec_to_matrix(ref), 0.0, np.array(q, float)
    p, d = legs[0]
    for p1, d1 in legs[1:]:
        n = max(8, int(abs(d1 - d) / 5))
        for k in range(1, n + 1):
            f = k / n
            c, s = math.cos(math.radians(d + (d1 - d) * f)), math.sin(math.radians(d + (d1 - d) * f))
            T = np.eye(4)
            T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ R
            T[:3, 3] = (np.array(p, float) + (np.array(p1, float) - np.array(p, float)) * f) / 1000.0
            qn = TP._ik(K, T @ np.linalg.inv(pose_to_matrix(K.TCP)), q)
            if qn is None or np.max(np.abs(qn - q)) > O.STEP_MAX_RAD or np.max(np.abs(qn)) > limit:
                return None, None
            total += abs(math.degrees(qn[5] - q[5]))
            q = qn
        p, d = p1, d1
    return q, total


def v11(arm, lim, a_xy, b_xy, heading):
    """v11's rules, with its HOME detours (its stored wrist is the +285 one). -> dict or None (refused)."""
    home, trayq = [math.radians(v) for v in arm.capture["joints_deg"]], [math.radians(v) for v in TR.joints_deg(back=False)]
    ref, z, limit = lim["ref_rotvec"], lim["table_z_mm"], math.radians(O.DEFAULTS["j_limit_deg"])
    start = (np.array(flange_pose(home)) @ pose_to_matrix(K.TCP))[:3, 3] * 1000.0
    jaw_ref, h = O.jaw_angle_deg(ref, "x", 0), z + 100.0
    theta = O.turn_for({"reliable": True, "angle_deg": heading % 180.0}, jaw_ref)
    up_there = (start[0], start[1], h)
    for a in (theta, theta - 180 if theta > 0 else theta + 180):
        q, pick = turn_wrist(ref, home, [(tuple(start), 0), (up_there, 0), ((*a_xy, h), 0), ((*a_xy, h), a)], limit)
        if q is not None:
            break
    if q is None:
        return None
    w = math.degrees
    detour = abs(w(home[5] - trayq[5]))
    carry = abs(w(home[5] - q[5])) + detour
    want = int(round(TR.wrap180(arm._tray_up(lim, trayq) - TR.lies_deg(jaw_ref, a, heading) + a)))
    spread = lambda t: [t + k for k in (0, -360, 360) if abs(t + k) <= AM.ROT_PUT_MAX]                      # noqa: E731
    for t in spread(want) + spread(int(TR.wrap180(want + 180))):
        q, place = turn_wrist(ref, home, [(tuple(start), 0), (up_there, 0), (up_there, t), ((*b_xy, h), t)], limit)
        if q is not None:
            place += detour
            back = abs(w(home[5] - q[5])) + detour
            return {"a": a, "put": t, "pick": pick, "carry": carry, "place": place, "back": back, "total": pick + carry + place + back,
                    "note": "" if t in spread(want) else "handles at the TOP"}
    return None


def v12(arm, lim, a_xy, heading):
    q = [math.radians(v) for v in arm.home_deg()]
    ocfg, cfg = {"rotate": True, "j_limit_deg": O.DEFAULTS["j_limit_deg"]}, {"jaw_axis": "x"}
    theta = O.turn_for({"reliable": True, "angle_deg": heading % 180.0}, O.jaw_angle_deg(lim["ref_rotvec"], "x", 0))
    r = arm._pick_way(False, q, lim, lim["table_z_mm"], a_xy, DZ_MM, theta, "stick", heading, ocfg, cfg)
    if r["deg"] is None:
        return None
    return dict(r["travel"], a=r["deg"], note=" over HOME" if r["via"] == "home" else "")


def rows(reverse=False):
    off, on = make_arm(False), make_arm(True)
    lim = off.limits()[0]
    a_xy, b_xy = spots(off, lim)
    out = []
    for angle in ANGLES:
        heading = TR.wrap180(angle + (180 if reverse else 0))
        out.append((angle, v11(off, lim, a_xy, b_xy, heading), v12(off, lim, a_xy, heading), v12(on, lim, a_xy, heading)))
    return a_xy, b_xy, out


def cell(r):
    return "%-39s" % "refused" if r is None else "%5d |%4.0f %4.0f %4.0f %4.0f = %4.0f%-5s" % (r["a"], r["pick"], r["carry"], r["place"], r["back"], r["total"], r["note"] and " *")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--reversed", action="store_true", help="the tips point the other way")
    a_xy, b_xy, out = rows(ap.parse_args().reversed)
    print("table (%.0f, %.0f) -> tray (%.0f, %.0f) mm; degrees of wrist 3. turn | pick carry place back = total" % (a_xy + b_xy))
    print("%5s  %-39s%-39s%-39s" % ("tool", "v11", "v12, W3_BACK OFF", "v12, W3_BACK ON"))
    for angle, *rs in out:
        print("%5d  %s" % (angle, "".join(cell(r) for r in rs)))
        for name, r in zip(("v11", "OFF", "ON"), rs):
            if r and r["note"]:
                print("         * %s: %s" % (name, r["note"].strip()))


if __name__ == "__main__":
    main()
