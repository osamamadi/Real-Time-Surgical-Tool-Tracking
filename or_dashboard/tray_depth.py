"""tray_depth.py - how high the tray's cloth lies right around a tool, from ONE depth picture taken at TRAY: the free cloth beside the tool against the bare
table around the tray in the same picture (the camera's own height error is in both and goes out). The cloth is not flat (30 Dec 2026: 3-4 mm in the middle and
on the left, about 6 mm near the top and bottom edges), TRAY_PICK_FLOOR of the robot script is one number.

add_mm() is what the grasp height of a tray pick gets on top: 0 to +3 mm, +1 when the depth does not say. Never less than 0: a wrong reading can only make
the first try higher, and the force guard stays as it is."""
import cv2
import numpy as np

from . import grasp as G

NEAR_MM, FAR_MM = 6.0, 30.0       # the cloth between these distances from the tool ...
OTHER_MM = 6.0                    # ... and at least this far from every other one (the depth is smeared at edges)
WALL_MM = 4.0                     # ... and from the edge of the free floor area
TABLE_MM = 6.0                    # the table: at least this far outside the tray's rim (its picture is seen from above: the rim hides a little)
MIN_CLOTH, MIN_TABLE = 150, 1500  # good depth readings needed
SPREAD_MM = 6.0                   # the cloth's middle half may differ by this much, else it is not a floor that is seen
LOW_MM, HIGH_MM = -2.0, 14.0      # a floor outside this is a wrong reading
ADD_MAX_MM, ADD_UNKNOWN_MM = 3, 1


def _grown(mask, px):
    k = 2 * max(1, int(round(px))) + 1
    return cv2.dilate(np.uint8(mask), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))) > 0


def _polygon(shape, corners, T, intr, z):
    m = np.zeros(shape, np.uint8)
    cv2.fillPoly(m, [np.int32(np.round([G.pixel_of([p[0], p[1], z], T, intr) for p in corners]))], 1)
    return m > 0


def _plane(x, y, z):
    """z = a x + b y + c through the table, outliers dropped (things lying beside the tray). -> (a, b, c) or None."""
    keep = np.abs(z - np.median(z)) < 15.0
    for limit in (6.0, 3.0, 3.0):
        if keep.sum() < MIN_TABLE:
            return None
        A = np.c_[x[keep], y[keep], np.ones(int(keep.sum()))]
        k = np.linalg.lstsq(A, z[keep], rcond=None)[0]
        keep = np.abs(z - (k[0] * x + k[1] * y + k[2])) < limit
    return k if keep.sum() >= MIN_TABLE else None


def floor_mm(depth_mm, tool, others, T, intr, table_z, area, corners):
    """The cloth around `tool` (mask), mm above the table; None: no good depth there. T: camera in the base (mm); area: tray.area(); corners: the rim's outer
    corners (tray.footprint())."""
    if depth_mm is None or area is None or corners is None or depth_mm.shape != tool.shape:
        return None
    d = depth_mm.astype(np.float64)
    vs, us = np.indices(d.shape, dtype=np.float64)
    cam = np.stack([(us - intr["ppx"]) / intr["fx"] * d, (vs - intr["ppy"]) / intr["fy"] * d, d], -1)
    base, good = cam @ T[:3, :3].T + T[:3, 3], d > 0
    ppm = intr["fx"] / max(1.0, float(T[2, 3] - table_z))
    everything = tool.copy()
    for m in others:
        everything |= m
    free = np.array([[area["x_lo"], area["y_lo"]], [area["x_hi"], area["y_lo"]], [area["x_hi"], area["y_hi"]], [area["x_lo"], area["y_hi"]]])
    inside = ~_grown(~_polygon(d.shape, free, T, intr, table_z), WALL_MM * ppm)
    cloth = good & inside & _grown(tool, FAR_MM * ppm) & ~_grown(tool, NEAR_MM * ppm)
    for m in others:
        cloth &= ~_grown(m, OTHER_MM * ppm)
    # the rim stands higher, so it covers a little more of the table than its corners say: both outlines
    rim = _polygon(d.shape, corners, T, intr, table_z) | _polygon(d.shape, corners, T, intr, table_z + 60.0)
    table = good & ~_grown(rim, TABLE_MM * ppm) & ~_grown(everything, OTHER_MM * ppm)
    if cloth.sum() < MIN_CLOTH or table.sum() < MIN_TABLE:
        return None
    k = _plane(*(base[..., i][table] for i in range(3)))
    if k is None:
        return None
    h = base[..., 2][cloth] - (k[0] * base[..., 0][cloth] + k[1] * base[..., 1][cloth] + k[2])
    lo, mid, hi = np.percentile(h, [25, 50, 75])
    return float(mid) if hi - lo <= SPREAD_MM and LOW_MM <= mid <= HIGH_MM else None


def add_mm(floor, pick_floor_mm):
    """What the grasp height gets on top, whole mm."""
    return ADD_UNKNOWN_MM if floor is None else int(min(ADD_MAX_MM, max(0, round(floor - pick_floor_mm))))
