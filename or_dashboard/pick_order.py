"""pick_order.py - which tool to take first: the one that stands HIGHEST above the table (brain/: top tool first).

Only advice for the page (a "1" on that tool). It sends nothing and refuses nothing. Height = the 90th percentile of the
mask's depth points in the robot base frame, minus TABLE_Z. Flat tools differ by little (camera noise is about 2 mm), so
`level` says when the choice is not clear.
"""
import numpy as np

MIN_PIXELS = 30             # fewer depth readings than this: no height for that tool
LEVEL_MM = 4.0              # the next tool is this close: "about level"
KEEP_MM = 3.0               # the tool marked last time keeps the mark unless another is higher by more than this (no flicker)
BELIEVABLE_MM = (-20.0, 150.0)


def height_mm(mask, depth_mm, T, intr, table_z_mm):
    """Height of the tool's top above the table, mm; None without enough believable depth."""
    if mask is None or depth_mm is None or depth_mm.shape != mask.shape:
        return None
    ys, xs = mask.nonzero()
    z = depth_mm[ys, xs].astype(np.float64)
    ok = z > 0
    if ok.sum() < MIN_PIXELS:
        return None
    z = z[ok]
    x = (xs[ok] - intr["ppx"]) / intr["fx"] * z
    y = (ys[ok] - intr["ppy"]) / intr["fy"] * z
    base_z = T[2, 0] * x + T[2, 1] * y + T[2, 2] * z + T[2, 3]
    h = float(np.percentile(base_z, 90)) - table_z_mm
    return h if BELIEVABLE_MM[0] <= h <= BELIEVABLE_MM[1] else None


def _middle(mask):
    """A pixel of the mask, the one nearest its centre."""
    ys, xs = mask.nonzero()
    i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))
    return [int(xs[i]), int(ys[i])]


def first(tools, depth_mm, T, intr, table_z_mm, previous=None):
    """-> {"at": [u, v], "class", "height_mm", "level"} of the tool to take first, or None. previous: the last answer."""
    rows = []
    for t in tools:
        h = height_mm(t.mask, depth_mm, T, intr, table_z_mm)
        if h is not None:
            rows.append((h, t))
    if not rows:
        return None
    rows.sort(key=lambda r: -r[0])
    pick = rows[0]
    if previous:
        u, v = previous["at"]
        for r in rows:
            m = r[1].mask
            if r[1].class_name == previous["class"] and m[v, u] and r[0] >= rows[0][0] - KEEP_MM:
                pick = r
                break
    others = [h for h, t in rows if t is not pick[1]]
    return {"at": _middle(pick[1].mask), "class": pick[1].class_name, "height_mm": int(round(max(0.0, pick[0]))),
            "level": bool(others and pick[0] - max(others) < LEVEL_MM)}
