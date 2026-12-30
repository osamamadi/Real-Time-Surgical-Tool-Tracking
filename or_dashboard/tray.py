"""tray.py - the taped tray and the TRAY view pose (chosen 28 Dec 2026), for the dashboard.

The pose is the robot script's VIEW#3# (read from the script, the PC never sends joints). The tray's place is
data/calib/tray_position.json, in the same coordinates as HOME's.
"""
import json
import math
import os
import re

import cv2
import numpy as np

from robot import current

from . import grasp as G
from . import paths
from .camera.pose_gate import joint_diff
from .tools import tray_view as TV

COMMAND = "VIEW#3#"
AT_DEG = 0.1                 # as HOME's pose gate
NEAR_DEG = 1.0               # the robot's own VIEW starts only within this of HOME or a view pose
GUARD_MM = 30.0              # no TABLE target within this of the tray's outer corners (inside it: only from the TRAY view, with the tray rules)
SCRIPT = current.SETUP
POSITION = os.path.join(paths.CALIB_DIR, "tray_position.json")


def joints_deg(script=SCRIPT, back=None):
    """The TRAY pose's six joints, or None. back: wrist 3 one full turn less (None: as W3_BACK in the script file says)."""
    try:
        with open(script, encoding="utf-8") as f:
            m = re.search(r"^global VIEW_Q3\s*=\s*\[([^\]]*)\]", f.read(), re.M)
        q = [math.degrees(float(v)) for v in m.group(1).split(",")]
    except (OSError, AttributeError, ValueError):
        return None
    return wound(q, w3_back(script) if back is None else back) if len(q) == 6 else None


def w3_back(script=SCRIPT):
    """W3_BACK of the robot script: True = wrist 3 of all stored poses is one full turn less (docs/V12_CONTRACT.md, section 7)."""
    try:
        with open(script, encoding="utf-8") as f:
            return re.search(r"^global W3_BACK\s*=\s*True\b", f.read(), re.M) is not None
    except OSError:
        return False


def wound(q_deg, back):
    """A stored pose's joints (deg) as the robot really goes to them. The pictures and the pose checks do not care, the wrist's travel does."""
    return list(q_deg[:5]) + [q_deg[5] - 360.0] if back else list(q_deg)


def turn_off(q_deg, pose_deg):
    """True when wrist 3 stands a whole turn away from the stored pose (after W3_BACK was switched): only HOME winds it back."""
    return q_deg is not None and pose_deg is not None and abs(q_deg[5] - pose_deg[5]) > 180.0


def near(q_deg, pose_deg, tol):
    return q_deg is not None and pose_deg is not None and max(abs(joint_diff(a, b)) for a, b in zip(q_deg, pose_deg)) <= tol


def footprint(path=POSITION):
    """The tray's outer corners on the table [[x, y] x 4] mm, or None when no tray has been saved."""
    try:
        with open(path, encoding="utf-8") as f:
            c = np.array(json.load(f)["corners_mm"], np.float32)
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return c if c.shape == (4, 2) else None


def in_tray(x_mm, y_mm, corners, margin=GUARD_MM):
    """True when (x, y) is on the tray or within `margin` of it."""
    return corners is not None and cv2.pointPolygonTest(corners.reshape(-1, 1, 2), (float(x_mm), float(y_mm)), True) >= -margin


def inside_picture_tray(color, point):
    """True when the pixel lies inside the tray's outline in this picture (no outline found: False)."""
    cnt = TV.tray_outline(color)
    return cnt is not None and cv2.pointPolygonTest(cnt, (float(point[0]), float(point[1])), False) >= 0


# -- picking and placing INSIDE the tray (robot script v12). All lengths in mm, base frame.
NEIGHBOUR_MM = 2.0          # room kept to another tool
PICK_ROOM_MM = 16.0         # v11's fixed rule (this much wider than the tool, at least MIN_OPEN_MM), kept ONLY for the before / after comparison of
MIN_OPEN_MM = 25.0          # tools/finger_fit_report.py: how far the fingers open is decided by finger_fit.py
G_WIDE, G_SHUT = 3.0, 230.0  # gripper positions: still fully open / the fingers meet (docs/V12_CONTRACT.md, section 4)


def area(script=SCRIPT):
    """The tray floor area and finger sizes, as the robot script has them (the robot checks them again), or None."""
    try:
        with open(script, encoding="utf-8") as f:
            c = dict(re.findall(r"^global (TRAY_\w+|FINGER_\w|RQ_\w+)\s*=\s*(-?[\d.]+)", f.read(), re.M))
        k = {n: 1000.0 * float(c[n]) for n in ("TRAY_X_LO", "TRAY_X_HI", "TRAY_Y_LO", "TRAY_Y_HI", "TRAY_FLOOR", "TRAY_STROKE", "FINGER_T", "FINGER_W")}
    except (OSError, KeyError, ValueError):
        return None
    return {"x_lo": k["TRAY_X_LO"], "x_hi": k["TRAY_X_HI"], "y_lo": k["TRAY_Y_LO"], "y_hi": k["TRAY_Y_HI"],
            "floor": k["TRAY_FLOOR"], "pick_floor": 1000.0 * float(c["TRAY_PICK_FLOOR"]) if "TRAY_PICK_FLOOR" in c else k["TRAY_FLOOR"],
            "measured": "TRAY_PICK_FLOOR" in c, "stroke": k["TRAY_STROKE"], "finger_t": k["FINGER_T"], "finger_w": k["FINGER_W"],
            "g_wide": float(c.get("RQ_WIDE", G_WIDE)), "g_shut": float(c.get("RQ_SHUT", G_SHUT))}


# -- the heights in the tray. What the robot counts from is in ITS script only: TRAY_FLOOR (put-downs, the empty test) and, from v15 on, TRAY_PICK_FLOOR
# (picks); area()["floor"], area()["pick_floor"], tray_path.constants(). Where the cloth really lies is LIES_MM: the plane tools in the tray are looked at on.
LIES_MM = 5.0                               # mm above the table (30 Dec 2026, depth pictures: median 4.9); tray_position.json has the measured number
PICK_TAG = re.compile(r"-pickfloor(\d+)")   # a script with TRAY_PICK_FLOOR says it in its VERSION, in tenths of a mm: "-pickfloor40" = 4 mm
OLD_FLOOR_MM = 8.0                          # ... every tray script without that tag (v11 - v14) picks from here


def pick_floor_of_version(version):
    """The floor picks count from (mm) in the script that has this VERSION text (what the robot answers)."""
    m = PICK_TAG.search(version or "")
    return OLD_FLOOR_MM if m is None else int(m.group(1)) / 10.0


def floor_differs(version, script=SCRIPT):
    """True: the robot runs a script that picks from ANOTHER floor height than this PC works with."""
    a = area(script)
    return bool(version) and a is not None and abs(pick_floor_of_version(version) - a["pick_floor"]) > 0.05


def note_differs(path=POSITION):
    """True: the measured number written down in tray_position.json does not fit LIES_MM."""
    try:
        with open(path, encoding="utf-8") as f:
            return abs(float(json.load(f)["floor_above_table_mm"]) - LIES_MM) > 0.15
    except (OSError, ValueError, KeyError, TypeError):
        return True


def opening(width_mm, room_mm, a):
    """v11's rule -> (gripper position 0..255, the opening in mm it gives) for a tool `width_mm` wide."""
    mm = min(a["stroke"], max(MIN_OPEN_MM, (40.0 if width_mm is None else width_mm) + room_mm))
    wide, shut = a.get("g_wide", G_WIDE), a.get("g_shut", G_SHUT)
    g = 0 if mm >= a["stroke"] else max(0, int(math.floor(shut - mm * (shut - wide) / a["stroke"])))
    return g, open_at(g, a)


def open_at(pos, a):
    """The opening in mm at gripper position `pos`."""
    wide, shut = a.get("g_wide", G_WIDE), a.get("g_shut", G_SHUT)
    return max(0.0, min(a["stroke"], a["stroke"] * (shut - pos) / (shut - wide)))


def pads(c, jaw_deg, opening_mm, a):
    """The two fingertips, opened to opening_mm, seen from above: two 4-corner polygons."""
    d = np.array([math.cos(math.radians(jaw_deg)), math.sin(math.radians(jaw_deg))])
    n = np.array([-d[1], d[0]])
    out = []
    for s in (-1.0, 1.0):
        near_, far = s * opening_mm / 2.0, s * (opening_mm / 2.0 + a["finger_t"])
        out.append([np.array(c) + p * d + q * n for p, q in ((near_, -a["finger_w"] / 2), (far, -a["finger_w"] / 2), (far, a["finger_w"] / 2), (near_, a["finger_w"] / 2))])
    return out


def inside_area(polys, a):
    return all(a["x_lo"] <= p[0] <= a["x_hi"] and a["y_lo"] <= p[1] <= a["y_hi"] for q in polys for p in q)


def shape_of(mask, T, intr, z_mm, u, v):
    """The outline of a tool (its convex hull) on the plane z_mm, relative to the point under pixel (u, v): where it will hang from."""
    ys, xs = mask.nonzero()
    step = max(1, len(xs) // 1500)
    pts = G.table_points(xs[::step], ys[::step], T, intr, z_mm)[:, :2] - G.table_points(u, v, T, intr, z_mm)[0][:2]
    hull = cv2.convexHull(np.float32(pts)).reshape(-1, 2)
    return [[round(float(x), 1), round(float(y), 1)] for x, y in hull]


def turned(shape, xy, deg):
    """That outline at xy, turned `deg` counter-clockwise seen from above."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [np.array([xy[0] + c * x - s * y, xy[1] + s * x + c * y]) for x, y in shape]


def pixels(poly, T, intr, z_mm):
    return [[round(float(v), 1) for v in G.pixel_of([p[0], p[1], z_mm], T, intr)] for p in poly]


def hit(polys, dets, T, intr, z_mm):
    """The class of the first detected tool that one of the polygons would touch, or None."""
    for d in dets:
        mask = getattr(d, "mask", None)
        if mask is None:
            continue
        zone = np.zeros(mask.shape, np.uint8)
        for q in polys:
            cv2.fillPoly(zone, [np.int32(np.round(pixels(q, T, intr, z_mm)))], 1)
        a_ = G.table_points(0, 0, T, intr, z_mm)[0]
        b_ = G.table_points(20, 0, T, intr, z_mm)[0]
        grow = max(1, int(round(NEIGHBOUR_MM * 20.0 / max(1e-6, float(np.linalg.norm(b_[:2] - a_[:2]))))))
        near_ = cv2.dilate(mask.astype(np.uint8), np.ones((2 * grow + 1, 2 * grow + 1), np.uint8))
        if np.any(near_ & zone):
            return d.class_name
    return None


# -- putting down STRAIGHT: up-down in the picture, handles / rings at the bottom, tips at the top
FINGERS = {"stroke": 85.0, "finger_t": 10.0, "finger_w": 22.0}      # when the robot script cannot be read
EDGE_ROOM_MM = 5.0                                                  # table picks / put-downs: the open fingers stay this far off the tray


# Which end of a tool must lie at the bottom of the picture. "either": straight is enough, whichever end is up - never a half turn for it.
ENDS = {"stick": "either end", "scissors": "handles bottom", "scissors_large": "handles bottom", "scissors_small": "handles bottom",
        "tweezers": "either end", "round box": "either end"}


def either_end(name):
    return ENDS.get(name) == "either end"


def wrap180(deg):
    d = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def _deg(v):
    return math.degrees(math.atan2(v[1], v[0]))


def heading_deg(name, mask, T, intr, z_mm, ring=None, tweezers=None):
    """The direction from the handle / ring end to the tip (base frame, deg), or None (the round box, or no tool shape)."""
    if name == "round box":
        return None

    def between(a, b):
        p = G.table_points([a[0], b[0]], [a[1], b[1]], T, intr, z_mm)[:, :2]
        return _deg(p[1] - p[0])
    dbg = (ring or {}).get("debug") or {}
    if dbg.get("ring_end") and dbg.get("blade_end"):
        return between(dbg["ring_end"], dbg["blade_end"])
    tw = tweezers or {}
    if tw.get("ends_known") and tw.get("joined_px") and tw.get("tip_px"):
        return between(tw["joined_px"], tw["tip_px"])
    ys, xs = mask.nonzero()
    if len(xs) < 10:
        return None
    step = max(1, len(xs) // 3000)
    pts = G.table_points(xs[::step], ys[::step], T, intr, z_mm)[:, :2]
    pts = pts - pts.mean(0)
    axes = np.linalg.svd(pts, full_matrices=False)[2]
    s, n = pts @ axes[0], pts @ axes[1]
    length = s.max() - s.min()
    ends = [s < s.min() + 0.3 * length, s > s.max() - 0.3 * length]
    if name == "tweezers":                                  # the joined end (the handle) is the NARROW one: the tips are apart
        handle = 0 if np.ptp(n[ends[0]]) < np.ptp(n[ends[1]]) else 1
    else:                                                   # rings, a knife's grip: the end with more tool in it
        handle = 0 if ends[0].sum() > ends[1].sum() else 1
    return _deg(axes[0] if handle == 0 else -axes[0])


def up_deg(T, intr, z_mm, tray_angle=None):
    """"Up in the picture" as a base direction; in the tray: along its short side (the saved angle), the way that points up."""
    a, b = G.table_points([320.0, 320.0], [300.0, 180.0], T, intr, z_mm)[:, :2]
    up = _deg(b - a)
    if tray_angle is None:
        return up
    return min((90.0 + tray_angle, -90.0 + tray_angle), key=lambda c: abs(wrap180(c - up)))


def lies_deg(jaw_ref, pick_turn, heading):
    """Gripped, the tool lines up with the finger pads: across the closing direction. -> which way its tip then points."""
    both = [jaw_ref + pick_turn + 90.0, jaw_ref + pick_turn - 90.0]
    return both[0] if heading is None else min(both, key=lambda c: abs(wrap180(c - heading)))


def angle_of_tray(path=POSITION):
    try:
        with open(path, encoding="utf-8") as f:
            return float(json.load(f)["angle_deg"])
    except (OSError, ValueError, KeyError, TypeError):
        return 0.0


def near_outline(polys, corners, mm=EDGE_ROOM_MM):
    """True when a finger outline comes within `mm` of the tray's outer edge (or is over it)."""
    if corners is None:
        return False
    cnt = corners.reshape(-1, 1, 2)
    for q in polys:
        for a, b in zip(q, q[1:] + q[:1]):
            for t in np.linspace(0.0, 1.0, int(np.linalg.norm(b - a) / 2.0) + 2):
                p = a + (b - a) * t
                if cv2.pointPolygonTest(cnt, (float(p[0]), float(p[1])), True) > -mm:
                    return True
    return False
