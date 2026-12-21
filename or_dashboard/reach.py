"""reach.py - the reach map of click-to-move (data/calib/reach_map.json, built offline by `python -m robot.tools.reach_map`) in picture pixels.

The page shades what MOVEABOVE cannot reach BEFORE you click: red = not reachable, orange = only at a lower height (the robot then uses the highest
height that works, never below TABLE_Z + 80 mm), grey = outside the allowed area. The map comes from nominal UR3e kinematics (about 1-2 mm), so cells
right at an edge can be wrong: the robot's own check always decides, and a click there is only WARNED about.
"""
import json
import os

import numpy as np


def load_map(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            m = json.load(f)
        code = np.array(m["code"], int)
        if code.shape != (m["nx"], m["ny"]):
            return None
        m["_code"] = code
        return m
    except (OSError, ValueError, KeyError, TypeError):
        return None


def lookup(m, x_mm, y_mm):
    """2 = reachable at +100 mm, 1 = only lower, 0 = not reachable, None = no map or outside it."""
    if m is None:
        return None
    i = int(round((x_mm - m["x0_mm"]) / m["step_mm"]))
    j = int(round((y_mm - m["y0_mm"]) / m["step_mm"]))
    if not (0 <= i < m["nx"] and 0 <= j < m["ny"]):
        return None
    return int(m["_code"][i, j])


def _px(T, intr, table_z_mm, x, y):
    base = np.array([x, y, table_z_mm], float)
    cam = T[:3, :3].T @ (base - T[:3, 3])                 # base = R cam + t  ->  cam = R^T (base - t)
    z = cam[2]
    return [round(float(cam[0] / z * intr["fx"] + intr["ppx"]), 1), round(float(cam[1] / z * intr["fy"] + intr["ppy"]), 1)]


def picture_shapes(m, limits, intr):
    """-> {"red": [[u0, v0, ... u3, v3], ...], "orange": [...], "box": [[u, v] x 4]} : the cells (and the allowed box) at table height, as quads in picture pixels."""
    T, tz = limits["T"], limits["table_z_mm"]
    h = m["step_mm"] / 2.0
    out = {"red": [], "orange": []}
    for i in range(m["nx"]):
        for j in range(m["ny"]):
            c = int(m["_code"][i, j])
            if c == 2:
                continue
            x, y = m["x0_mm"] + i * m["step_mm"], m["y0_mm"] + j * m["step_mm"]
            quad = [v for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h)) for v in _px(T, intr, tz, x + dx, y + dy)]
            out["red" if c == 0 else "orange"].append(quad)
    b = limits["box_mm"]
    out["box"] = [_px(T, intr, tz, x, y) for x, y in ((b["x_lo"], b["y_lo"]), (b["x_hi"], b["y_lo"]), (b["x_hi"], b["y_hi"]), (b["x_lo"], b["y_hi"]))]
    return out
