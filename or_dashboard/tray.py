"""tray.py - the taped tray and the TRAY view pose (chosen 28 Dec 2026), for the dashboard.

The pose is robot script v10's VIEW#3# (read from the script, the PC never sends joints). The tray's place is
data/calib/tray_position.json, in the same coordinates as HOME's.
"""
import json
import math
import os
import re

import cv2
import numpy as np

from . import paths
from .camera.pose_gate import joint_diff
from .tools import tray_view as TV

COMMAND = "VIEW#3#"
AT_DEG = 0.1                 # as HOME's pose gate
NEAR_DEG = 1.0               # the robot's own VIEW starts only within this of HOME or a view pose
GUARD_MM = 30.0              # no pick / place / move-above target within this of the tray's outer corners (tray picking is not built yet)
SCRIPT = os.path.join(paths.REPO, "robot", "versions", "v10", "setup.script")
POSITION = os.path.join(paths.CALIB_DIR, "tray_position.json")


def joints_deg(script=SCRIPT):
    """The TRAY pose's six joints, or None."""
    try:
        with open(script, encoding="utf-8") as f:
            m = re.search(r"^global VIEW_Q3\s*=\s*\[([^\]]*)\]", f.read(), re.M)
        q = [math.degrees(float(v)) for v in m.group(1).split(",")]
    except (OSError, AttributeError, ValueError):
        return None
    return q if len(q) == 6 else None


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
