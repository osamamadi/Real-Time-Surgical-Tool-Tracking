"""reach.py - the reach map of click-to-move (data/calib/reach_map.json, built offline by `python -m robot.tools.reach_map`).

A click in a cell the map calls unreachable is refused before anything moves; the page shades those cells in whatever the camera sees now
(viewpose.shade). Codes: 2 = reachable at +100 mm, 1 = only lower (the robot then uses the highest height that works, never below
TABLE_Z + 80 mm), 0 = not reachable. The map comes from nominal UR3e kinematics (about 1-2 mm); the robot's own check is the last word.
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
