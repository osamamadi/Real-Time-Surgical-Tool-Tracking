"""table_zone.py - the usable part of the TABLE at HOME (robot script v13 on). The numbers are in the robot script (ZONE_*, written by
robot/tools/make_home.py); the robot checks the target with the same ones. An older script has none: zone() is None and the old XY box counts.

  - bad_target(): may the fingers' middle go there?
  - clear_of(): do fingers and tool stay on the table and off the metal part beside it? (only the page knows the tool's shape)
  - picture_mask(): what the detector may see at HOME; border_px(): the one thin line on the page
"""
import math
import re

import cv2
import numpy as np

from robot import current

from . import tray as TR
from . import viewpose as V

OUT = "Out of reach"
NEAR_EDGE = "Too close to the table edge"
NEAR_METAL = "Too close to the metal part beside the table"
SEE_MM = 40.0                 # the detector sees this much more than the zone: a tool may stick out of it
SEE_TRAY_MM = 12.0            # ... but the tray (its rim stands up and hides a strip beside it) never


def zone(path=current.SETUP):
    """{"r_min", "r_max", "x_hi", "y_hi", "y_lo", "edge_y", "metal": (x0, x1, y0, y1), "metal_room"} in mm, or None (a script without it)."""
    try:
        with open(path, encoding="utf-8") as f:
            c = {k: 1000.0 * float(v) for k, v in re.findall(r"^global ZONE_(\w+)\s*=\s*(-?[\d.]+)", f.read(), re.M)}
        return {"r_min": c["R_MIN"], "r_max": c["R_MAX"], "x_hi": c["X_HI"], "y_hi": c["Y_HI"], "y_lo": c["Y_LO"], "edge_y": c["EDGE_Y"],
                "metal": (c["METAL_X_LO"], c["METAL_X_HI"], c["METAL_Y_LO"], c["METAL_Y_HI"]), "metal_room": c["METAL_ROOM"]}
    except (OSError, KeyError, ValueError):
        return None


def bounds(z):
    return {"x_lo": -z["r_max"], "x_hi": z["x_hi"], "y_lo": z["y_lo"], "y_hi": z["y_hi"]}


def bad_target(x, y, z):
    """"" or why (x, y) is no target. (The tray itself is asked for elsewhere: its real outline.)"""
    r = math.hypot(x, y)
    if r < z["r_min"] or r > z["r_max"]:
        return "x %d, y %d mm is %.0f mm from the base axis (%.0f ... %.0f)" % (x, y, r, z["r_min"], z["r_max"])
    if x > z["x_hi"] or y > z["y_hi"] or y < z["y_lo"]:
        return "x %d, y %d mm is outside the table zone (x at most %.0f, y %.0f ... %.0f)" % (x, y, z["x_hi"], z["y_lo"], z["y_hi"])
    return ""


def _gap(p, rect):
    x0, x1, y0, y1 = rect
    return math.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1))


def clear_of(polys, spot, radius, z, err_mm=(0.0, 0.0)):
    """The fingers' and the tool's outlines (polys) at the spot; radius: how far anything reaches from the fingers' middle while the hand turns there.
    Judged in the calibration's numbers AND in the real world (they differ by the fingertip error): the stricter one counts. -> (detail, sentence)"""
    for off in ((0.0, 0.0), tuple(err_mm)):
        top = max([float(p[1]) for q in polys for p in q] or [spot[1]]) + off[1]
        if top > z["edge_y"]:
            return "something would reach y %.0f mm, the table ends at %.0f" % (top, z["edge_y"]), NEAR_EDGE
        gap = _gap((spot[0] + off[0], spot[1] + off[1]), z["metal"]) - radius
        if gap < z["metal_room"]:
            return "%.0f mm to the metal part (%.0f needed)" % (gap, z["metal_room"]), NEAR_METAL
    return "", ""


def _outside(xy, corners, grow):
    """Which of the points lie at least `grow` mm outside the tray's outline."""
    c = np.asarray(corners, float)
    if cv2.contourArea(np.float32(c), True) < 0:
        c = c[::-1]
    e = np.roll(c, -1, 0) - c
    n = np.stack([e[:, 1], -e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
    if float((c.mean(0) - c[0]) @ n[0]) > 0:
        n = -n
    return np.max(np.stack([(xy - k) @ m for k, m in zip(c, n)]), axis=0) > grow


def picture_mask(T, intr, table_z, z, corners, grow=SEE_MM, tray_grow=SEE_TRAY_MM):
    """bool H x W: the pixels whose table point is in the zone (grown), before the table's edge and beside the tray."""
    w, h = int(intr.get("width") or 640), int(intr.get("height") or 480)
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    p, ahead = V.rays_to_table(u.ravel(), v.ravel(), T, intr, table_z)
    r = np.hypot(p[:, 0], p[:, 1])
    ok = ahead & (r >= z["r_min"] - grow) & (r <= z["r_max"] + grow) & (p[:, 0] <= z["x_hi"] + grow) & (p[:, 1] <= min(z["edge_y"], z["y_hi"] + grow)) & (p[:, 1] >= z["y_lo"] - grow)
    if corners is not None:
        ok &= _outside(p[:, :2], corners, tray_grow)
    return ok.reshape(h, w)


def border_px(T, intr, table_z, z, corners):
    """The border of the zone in this view: [[[u, v], ...], ...], a closed line for each part."""
    m = np.uint8(picture_mask(T, intr, table_z, z, corners, grow=0.0, tray_grow=16.0))      # (half a finger and 5 mm)
    cnts = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    return [[[int(a), int(b)] for a, b in cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2)] for c in cnts if cv2.contourArea(c) > 400]
