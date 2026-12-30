"""reach_map.py - which table positions can MOVEABOVE reach? OFFLINE, PC only, sends nothing.

For a grid over the allowed box (hand_eye.json: bbox of the calibration points + 30 mm) it asks the UR3e inverse kinematics (nominal DH, TCP 25/0/200,
orientation REF) whether the TCP can stand there at TABLE_Z + 100 mm and at TABLE_Z + 80 mm, following ONE continuous joint solution from the
capture pose (what a straight `movel` needs), and writes data/calib/reach_map.json. The dashboard shades the unreachable area of the picture.
A pick also goes straight down to the grasp height: every code needs the TCP reachable at TABLE_Z + 5 mm there too.
Codes: 2 = reachable at +100 mm; 1 = only lower (the robot then uses the highest height that works, down to +80 mm); 0 = not reachable.
Nominal kinematics are good to ~1-2 mm, so cells right at an edge can be wrong in either direction: the robot's own check decides.

    .venv\\Scripts\\python -m robot.tools.reach_map            (about a minute)
"""
import collections
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from robot import motion_constants as MC                       # noqa: E402
from robot.tools import ur3e_ik as K                           # noqa: E402

STEP_MM = 10.0
HEIGHTS_MM = (100.0, 80.0)
GRASP_MM = 5.0                  # the default grasp height: the low end of a pick / put-down


def _level(he, ref, box, step, dz_mm, cap_q, cap_xy):
    table = float(he["table_z_mm"]) / 1000.0
    z = table + dz_mm / 1000.0
    xs = np.arange(box["x_lo"], box["x_hi"] + 1e-9, step / 1000.0)
    ys = np.arange(box["y_lo"], box["y_hi"] + 1e-9, step / 1000.0)
    ok = np.zeros((len(xs), len(ys)), bool)
    q_at = {}
    i0 = int(np.argmin(np.abs(xs - cap_xy[0])))
    j0 = int(np.argmin(np.abs(ys - cap_xy[1])))
    rng = np.random.default_rng(3)

    def try_cell(i, j, q_from, max_step_deg=25.0):
        Tt = K.tcp_to_flange([xs[i], ys[j], z] + ref)
        for attempt in range(3):
            seed = q_from if attempt == 0 else q_from + rng.normal(0, 0.15 * attempt, 6)
            q, good = K.solve(Tt, seed)
            if good:
                q = K.turns(q, q_from)
                if np.all(np.abs(q) <= K.LIM) and np.max(np.abs(q - q_from)) < math.radians(max_step_deg):     # one continuous branch
                    return q
        return None
    # the first cell is straight down from the capture pose (leg 1): any solution family near the capture joints, nearest first
    near = K.reachable([xs[i0], ys[j0], z] + ref, near=cap_q, seeds=80)
    q0 = near[0] if near and np.max(np.abs(near[0] - cap_q)) < math.radians(200) else None
    if q0 is None:
        return xs, ys, ok, z
    ok[i0, j0], q_at[(i0, j0)] = True, q0
    todo = collections.deque([(i0, j0)])
    tried = set()
    while todo:
        i, j = todo.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < len(xs) and 0 <= b < len(ys) and (a, b) not in q_at and (a, b) not in tried:
                q = try_cell(a, b, q_at[(i, j)])
                if q is None:
                    tried.add((a, b))
                else:
                    ok[a, b], q_at[(a, b)] = True, q
                    todo.append((a, b))
    return xs, ys, ok, z


def _line_ok(ok, i0, j0, i1, j1):
    n = max(abs(i1 - i0), abs(j1 - j0), 1)
    return all(ok[int(round(i0 + (i1 - i0) * k / n)), int(round(j0 + (j1 - j0) * k / n))] for k in range(n + 1))


def build(he, step_mm=STEP_MM, log=print, zone=False):
    """zone: over the table zone of the newest script (robot/tools/make_home.py) instead of the old box."""
    k = MC.constants(he)
    ref = k["ref_rotvec"]
    box = {n: v for n, v in k["box_m"].items()}
    if zone:
        from robot.tools import make_home as H
        box = {"x_lo": -H.ZONE["R_MAX"] / 1000.0, "x_hi": H.ZONE["X_HI"] / 1000.0, "y_lo": H.ZONE["Y_LO"] / 1000.0, "y_hi": H.ZONE["Y_HI"] / 1000.0}
    cap_q = np.array(he["capture_pose"]["joints_rad"], float)
    cap_xy = he["capture_pose"]["tcp_pose"][:2]
    grids = []
    for dz in HEIGHTS_MM:
        xs, ys, ok, z = _level(he, ref, box, step_mm, dz, cap_q, cap_xy)
        i0, j0 = int(np.argmin(np.abs(xs - cap_xy[0]))), int(np.argmin(np.abs(ys - cap_xy[1])))
        path = np.zeros_like(ok)
        for i in range(len(xs)):
            for j in range(len(ys)):
                path[i, j] = ok[i, j] and _line_ok(ok, i0, j0, i, j)              # straight across from where the arm stands (leg 2)
        grids.append(path)
        log("  +%d mm: %d of %d cells reachable by a straight move from the capture position" % (dz, path.sum(), path.size))
    _xs, _ys, low, _z = _level(he, ref, box, step_mm, GRASP_MM, cap_q, cap_xy)        # straight down there (no sideways move at this height)
    log("  +%d mm: %d cells reachable (grasp height)" % (GRASP_MM, low.sum()))
    code = np.where(grids[0] & low, 2, np.where(grids[1] & low, 1, 0))
    return {"saved": he.get("saved"), "built": __import__("datetime").datetime.now().isoformat(timespec="seconds"), "step_mm": step_mm,
            "x0_mm": round(float(xs[0]) * 1000, 1), "y0_mm": round(float(ys[0]) * 1000, 1), "nx": int(len(xs)), "ny": int(len(ys)),
            "heights_mm": list(HEIGHTS_MM), "grasp_mm": GRASP_MM, "code": code.astype(int).tolist(),
            "note": "2 = reachable at +100 mm, 1 = only lower (down to +80 mm), 0 = not reachable; nominal UR3e kinematics, TCP 25/0/200, REF orientation"}


def ascii_map(m):
    rows = []
    for j in range(m["ny"] - 1, -1, -1):
        rows.append("y%6.0f " % (m["y0_mm"] + j * m["step_mm"]) + "".join({2: "#", 1: "+", 0: "."}[m["code"][i][j]] for i in range(m["nx"])))
    return "\n".join(rows) + "\n        x from %.0f to %.0f mm; # reachable at +100, + only lower, . not reachable" % (m["x0_mm"], m["x0_mm"] + (m["nx"] - 1) * m["step_mm"])


def main(argv=None):
    he_path = os.path.join(MC.REPO, "data", "calib", "hand_eye.json")
    out = os.path.join(MC.REPO, "data", "calib", "reach_map.json")
    with open(he_path, encoding="utf-8") as f:
        he = json.load(f)
    print("building the reach map from %s (saved %s) ..." % (he_path, he.get("saved")))
    m = build(he)
    with open(out + ".tmp", "w", encoding="utf-8") as f:
        json.dump(m, f)
    os.replace(out + ".tmp", out)
    print(ascii_map(m))
    print("written", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
