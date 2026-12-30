"""make_home.py - the new HOME: the old one with ONLY the base joint turned by HOME_TURN_DEG. Writes everything that belongs to it, once.

    .venv\\Scripts\\python -m robot.tools.make_home --script                 robot/versions/v12 -> robot/versions/v13 (refuses when v13 exists)
    .venv\\Scripts\\python -m robot.tools.make_home --calib data\\calib       the calibration files (the old ones go to <calib>/backup_old_home/)

Nothing is sent to the robot. The camera height and tilt stay, so no new calibration is needed: everything is turned about the base z axis.

THE COORDINATES. The calibration touched points with the fingertips, so its x, y are "TCP numbers in the REF orientation": a thing at X in the real
world has the numbers X - e, e = TCP_ERR. REF turns with HOME, e turns with it (R e), so the same thing now has the numbers X - R e. For everything that
does NOT turn with the arm (the tray, its slots) the numbers therefore move by e - R e, about (+10.7, -2.0) mm. Without that every tray pick
would be 11 mm off.
"""
import argparse
import datetime
import json
import math
import os
import re
import shutil
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
from robot.tcp_offset import matrix_to_rotvec, rotvec_to_matrix      # noqa: E402

HOME_TURN_DEG = -25.0                       # THE angle: the only place it is written
OLD_BASE_DEG = -72.58
VERSIONS = os.path.join(REPO, "robot", "versions")
# The target zone on the table (mm, base frame), measured by the user: the page and the robot both read it from the script.
ZONE = {"R_MIN": 150, "R_MAX": 480, "X_HI": -60, "Y_HI": 415, "Y_LO": -81}      # Y_LO: the old box's limit (nothing behind the tray)
EDGE_Y = 455                                # the table's edge ...
METAL = (14, 24, 309, 419)                  # ... and the metal part (x from, to, y from, to), height unknown
METAL_ROOM = 40
TRAVEL = 50                                 # the TCP itself may be this far outside the zone: a turned hand stands beside the fingers' middle
RIM_ROOM = 16                               # robot side: half a finger's width + 5 mm


def rz(deg=HOME_TURN_DEG):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def turned_rotvec(v, deg=HOME_TURN_DEG):
    r = matrix_to_rotvec(rz(deg) @ rotvec_to_matrix(list(v)))
    return [round(float(k), 6) for k in r]


def turned_xy(xy, deg=HOME_TURN_DEG):
    return [float(v) for v in (rz(deg) @ np.array([xy[0], xy[1], 0.0]))[:2]]


def shift_mm(err_mm, deg=HOME_TURN_DEG):
    """How the numbers of a thing that stays where it is change: e - R e."""
    return [float(a - b) for a, b in zip(err_mm, turned_xy(err_mm, deg))]


def value(text, name):
    return float(re.search(r"^global %s\s*=\s*(-?[\d.]+)" % name, text, re.M).group(1))


def tag(base_deg):
    return "-homeB%d" % round(-100.0 * base_deg)


# ------------------------------------------------------------------------------------------------ the script
ZONE_CODE = '''
# v13: is the target (x, y) on the usable part of the TABLE? "" or the reason. Not asked for tray commands (they have their own limits).
def zone_limit(zo_x, zo_y):
  if tz[0] == 1:
    return ""
  end
  zo_r = sqrt(zo_x * zo_x + zo_y * zo_y)
  if zo_r < ZONE_R_MIN or zo_r > ZONE_R_MAX or zo_x > ZONE_X_HI or zo_y > ZONE_Y_HI or zo_y < ZONE_Y_LO:
    return "outside_zone"
  end
  if zo_x > ZONE_TRAY_X_LO and zo_x < ZONE_TRAY_X_HI and zo_y > ZONE_TRAY_Y_LO and zo_y < ZONE_TRAY_Y_HI:
    return "outside_zone (that is the tray)"
  end
  return ""
end

# a target: the zone, then the limits every pose has
def target_limit(tl_x, tl_y):
  tl_r = zone_limit(tl_x, tl_y)
  if tl_r != "":
    return tl_r
  end
  return mv_limit(p[tl_x, tl_y, Z_ABOVE, 0, 0, 0], 1)
end
'''


def script(old, corners_mm):
    """v12's setup.script -> v13's (text with \\n). corners_mm: the tray's outer corners in the OLD numbers."""
    def put(text, pattern, new):
        out, n = re.subn(pattern, lambda m: new(m) if callable(new) else new, text, flags=re.M)
        if n != 1:
            raise ValueError("%d places for %r" % (n, pattern))
        return out
    base = OLD_BASE_DEG + HOME_TURN_DEG
    err = [1000.0 * value(old, "TCP_ERR_X"), 1000.0 * value(old, "TCP_ERR_Y")]
    new_err, move = turned_xy(err), shift_mm(err)
    ref = turned_rotvec([value(old, "REF_RX"), value(old, "REF_RY"), value(old, "REF_RZ")])
    s = put(old, r'^(global VERSION = "[^"]*)"', lambda m: m.group(1) + tag(base) + '"')
    for name, v in zip(("REF_RX", "REF_RY", "REF_RZ"), ref):
        s = put(s, r"^(global %s   = )-?[\d.]+" % name, lambda m, v=v: m.group(1) + repr(v))
    box = {"X_LO": -(ZONE["R_MAX"] + TRAVEL), "X_HI": ZONE["X_HI"] + TRAVEL, "Y_LO": ZONE["Y_LO"] - TRAVEL, "Y_HI": ZONE["Y_HI"] + TRAVEL}
    for name, v in box.items():
        s = put(s, r"^(global BOX_%s = )-?[\d.]+" % name, lambda m, v=v: m.group(1) + repr(v / 1000.0))
    s = put(s, r"# XY bounding box of the calibration's robot points \+ 30 mm \(m\)", "# v13: around the ZONE below + %d mm: only for the way there (m)" % TRAVEL)
    s = put(s, r"^(global CAP_Q    = \[)(-?[\d.]+)", lambda m: m.group(1) + repr(round(float(m.group(2)) + math.radians(HOME_TURN_DEG), 8)))
    for name, v in zip(("X", "Y"), new_err):
        s = put(s, r"^(global TCP_ERR_%s = )-?[\d.]+" % name, lambda m, v=v: m.group(1) + repr(round(v / 1000.0, 6)))
    for name, k in (("X_LO", 0), ("X_HI", 0), ("Y_LO", 1), ("Y_HI", 1)):
        s = put(s, r"^(global TRAY_%s  = )(-?[\d.]+)" % name, lambda m, k=k: m.group(1) + repr(round(float(m.group(2)) + move[k] / 1000.0, 5)))
    c = np.array(corners_mm, float) + np.array(move)
    corner = lambda v: round(float(v) / 1000.0, 4)                                     # noqa: E731
    zone = ["# v13: the TABLE ZONE (base, m): a target must lie in it (docs: robot/tools/make_home.py). The page reads the same numbers from here.",
            "global ZONE_R_MIN = %r      # from the base axis" % (ZONE["R_MIN"] / 1000.0), "global ZONE_R_MAX = %r" % (ZONE["R_MAX"] / 1000.0),
            "global ZONE_X_HI = %r" % (ZONE["X_HI"] / 1000.0), "global ZONE_Y_HI = %r" % (ZONE["Y_HI"] / 1000.0), "global ZONE_Y_LO = %r" % (ZONE["Y_LO"] / 1000.0),
            "global ZONE_TRAY_X_LO = %r      # the tray and room for the fingers beside it" % corner(c[:, 0].min() - RIM_ROOM),
            "global ZONE_TRAY_X_HI = %r" % corner(c[:, 0].max() + RIM_ROOM), "global ZONE_TRAY_Y_LO = %r" % corner(c[:, 1].min() - RIM_ROOM),
            "global ZONE_TRAY_Y_HI = %r" % corner(c[:, 1].max() + RIM_ROOM),
            "global ZONE_EDGE_Y = %r      # the table's edge and the metal part beside it: only the page uses these (it knows the tools' shapes)" % (EDGE_Y / 1000.0),
            "global ZONE_METAL_X_LO = %r" % (METAL[0] / 1000.0), "global ZONE_METAL_X_HI = %r" % (METAL[1] / 1000.0),
            "global ZONE_METAL_Y_LO = %r" % (METAL[2] / 1000.0), "global ZONE_METAL_Y_HI = %r" % (METAL[3] / 1000.0),
            "global ZONE_METAL_ROOM = %r" % (METAL_ROOM / 1000.0)]
    s = put(s, r"^# END HAND_EYE CONSTANTS$", "# END HAND_EYE CONSTANTS\n\n" + "\n".join(zone))
    s = put(s, r"^# every pose along the straight line a -> b \(11 samples\)", lambda m: ZONE_CODE.lstrip("\n") + "\n" + m.group(0))
    s, n = re.subn(r"mv_limit\(p\[(\w+), (\w+), Z_ABOVE, 0, 0, 0\], 1\)", r"target_limit(\1, \2)", s)
    if n != 7:                                  # 6 in the commands, 1 in target_limit itself
        raise ValueError("%d target checks found, 7 expected" % n)
    return s.replace("  return target_limit(tl_x, tl_y)", "  return mv_limit(p[tl_x, tl_y, Z_ABOVE, 0, 0, 0], 1)")


def write_script(old="v12", new="v13", folder=VERSIONS, tray_position=None):
    src, dst = os.path.join(folder, old), os.path.join(folder, new)
    if os.path.exists(dst):
        raise SystemExit("%s exists already: nothing written" % dst)
    with open(tray_position or os.path.join(REPO, "data", "calib", "tray_position.json"), encoding="utf-8") as f:
        tray = json.load(f)
    if tray.get("home_turn_deg"):
        raise SystemExit("tray_position.json is already in the new numbers: use the old one (backup_old_home)")
    with open(os.path.join(src, "setup.script"), encoding="utf-8", newline="") as f:
        text = script(f.read().replace("\r\n", "\n"), tray["corners_mm"])
    shutil.copytree(src, dst)
    with open(os.path.join(dst, "setup.script"), "w", encoding="utf-8", newline="") as f:
        f.write(text.replace("\n", "\r\n"))
    return dst


# ------------------------------------------------------------------------------------------------ the calibration files
def turn_pose(p):
    """[x y z rx ry rz] (any length unit)."""
    if not p:
        return p
    x, y = turned_xy(p[:2])
    return [round(float(x), 6), round(float(y), 6)] + [p[2]] + turned_rotvec(p[3:6])


def turn_capture(c):
    q = [round(c["joints_deg"][0] + HOME_TURN_DEG, 4)] + list(c["joints_deg"][1:])
    rad = [round(c["joints_rad"][0] + math.radians(HOME_TURN_DEG), 6)] + list(c["joints_rad"][1:])
    return dict(c, joints_deg=q, joints_rad=rad, tcp_pose=turn_pose(c["tcp_pose"]), home_turn_deg=HOME_TURN_DEG)


def turn_hand_eye(d):
    """The whole calibration turned as one piece: camera, touched points, REF. T_flange_cam and table_z_mm stay."""
    M = np.eye(4)
    M[:3, :3] = rz()
    out = dict(d, T_base_cam=[[round(float(v), 6) for v in r] for r in M @ np.array(d["T_base_cam"], float)], capture_pose=turn_capture(d["capture_pose"]), home_turn_deg=HOME_TURN_DEG,
               home_turn_note="turned by robot/tools/make_home.py from the calibration of %s" % d.get("saved"))
    ref = d["reference_orientation"]
    out["reference_orientation"] = dict(ref, rotvec=turned_rotvec(ref["rotvec"]))
    pts = []
    for p in d["points"]:
        x, y = turned_xy(p["robot_mm"][:2])
        q = dict(p, robot_mm=[round(float(x), 2), round(float(y), 2), p["robot_mm"][2]])
        if p.get("joints_deg"):
            q["joints_deg"] = [round(p["joints_deg"][0] + HOME_TURN_DEG, 3)] + list(p["joints_deg"][1:])
        if p.get("tool_rotvec"):
            q["tool_rotvec"] = turned_rotvec(p["tool_rotvec"])
        for k in ("tcp_pose", "flange_pose"):
            q[k] = turn_pose(p.get(k))
        pts.append(q)
    out["points"] = pts
    return out


def move_tray(d, move):
    m = lambda p: [round(float(p[0] + move[0]), 1), round(float(p[1] + move[1]), 1)]                 # noqa: E731
    return dict(d, corners_mm=[m(p) for p in d["corners_mm"]], centre_mm=m(d["centre_mm"]), home_turn_deg=HOME_TURN_DEG,
                coordinates=str(d.get("coordinates", "")) + "; moved by (%.1f, %.1f) mm for the new HOME (make_home.py)" % tuple(move))


def move_slots(d, move):
    slots = {}
    for c, s in d["slots"].items():
        slots[c] = dict(s, x_mm=round(s["x_mm"] + float(move[0]), 1), y_mm=round(s["y_mm"] + float(move[1]), 1),
                        outline_mm=[[round(float(p[0] + move[0]), 1), round(float(p[1] + move[1]), 1)] for p in s["outline_mm"]])
    return dict(d, slots=slots, home_turn_deg=HOME_TURN_DEG)


def write_calib(folder, err_mm, reach=True, log=print):
    names = ["hand_eye.json", "capture_pose.json", "tray_position.json", "tray_slots.json"]
    docs = {}
    for n in names:
        with open(os.path.join(folder, n), encoding="utf-8") as f:
            docs[n] = json.load(f)
    if any(d.get("home_turn_deg") for d in docs.values()) or abs(docs["capture_pose.json"]["joints_deg"][0] - OLD_BASE_DEG) > 0.01:
        raise SystemExit("%s already belongs to another HOME: nothing written" % folder)
    move = shift_mm(err_mm)
    new = {"hand_eye.json": turn_hand_eye(docs["hand_eye.json"]), "capture_pose.json": turn_capture(docs["capture_pose.json"]),
           "tray_position.json": move_tray(docs["tray_position.json"], move), "tray_slots.json": move_slots(docs["tray_slots.json"], move)}
    keep = os.path.join(folder, "backup_old_home")
    os.makedirs(keep, exist_ok=False)
    for n in names + ["reach_map.json", "calib_session.json", "grasp.json", "orientation.json"]:
        if os.path.exists(os.path.join(folder, n)):
            shutil.copy2(os.path.join(folder, n), os.path.join(keep, n))
    if reach:
        from robot.tools import reach_map
        new["reach_map.json"] = reach_map.build(new["hand_eye.json"], log=log, zone=True)
    for n, d in new.items():
        with open(os.path.join(folder, n + ".new"), "w", encoding="utf-8") as f:
            json.dump(d, f, indent=None if n == "reach_map.json" else 1)
    for n in new:                                                # all of them, or (an error above) none
        os.replace(os.path.join(folder, n + ".new"), os.path.join(folder, n))
    session = os.path.join(folder, "calib_session.json")         # half-done /calib points of the OLD pose: a "Fit" with them would mix the two (copy: backup_old_home)
    if os.path.exists(session):
        os.remove(session)
    log("written: %s; the old files are in %s (%s)" % (", ".join(new), keep, datetime.datetime.now().isoformat(timespec="seconds")))
    return move


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--script", action="store_true")
    ap.add_argument("--calib")
    a = ap.parse_args(argv)
    if a.script:
        print("written: %s" % write_script())
    if a.calib:
        with open(os.path.join(VERSIONS, "v12", "setup.script"), encoding="utf-8") as f:
            text = f.read()
        write_calib(a.calib, [1000.0 * value(text, "TCP_ERR_X"), 1000.0 * value(text, "TCP_ERR_Y")])
    return 0


if __name__ == "__main__":
    sys.exit(main())
