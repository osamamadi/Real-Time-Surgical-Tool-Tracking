"""grasp.py - where the fixed jaws close on a detected tool (PC only, pure geometry; nothing here touches the robot).

The gripper never turns (no Rz), so the JAW CLOSING LINE is fixed: the tool-frame axis the fingers move along, in the REF orientation,
drawn on the table. A grasp point is a pixel INSIDE the tool's mask where the tool is at least 3 mm thick along that line and where, over the
width of the finger pads, it spans no more than 70 mm along that line (the 2F-85 opens ~85). Of those, the closest to the mask's centroid (a ring
handle's centroid is in the hole, not on the tool), then centred between the two edges so both fingers meet the tool at once.

Which tool axis the fingers close along is a mechanical fact the calibration cannot know: default "y", override in data/calib/grasp.json
({"jaw_axis": "x"}). CHECK IT: at the capture pose the gripper stands in the REF orientation, so the drawn line must be parallel to the
direction the real fingers close.
"""
import json
import math

import numpy as np

# jaw_axis_verified: true only after a person has checked on the real fingers that they close along jaw_axis. The gripper never turns without it.
DEFAULTS = {"jaw_axis": "y", "jaw_axis_verified": False, "min_width_mm": 3.0, "max_width_mm": 70.0, "opening_mm": 85.0}
ALONG_WARN_DEG = 30.0            # a tool whose long axis is within this of the jaw line lies ALONG the jaws: warn
ELONGATED = 2.0                  # length / width below this: no meaningful long axis (a round box)
RUN_GAP_PX = 2.0                 # a gap larger than this along the jaw line ends the tool's width there
GRIP_PX_RADIUS = 4               # a click this close to a mask still means that tool
PAD_HALF_MM = 10.0               # half the band over which the width between the fingers is measured (a 2F-85 pad is about 22 mm wide)


def settings(path):
    """DEFAULTS, overridden by data/calib/grasp.json where it has valid values. -> (dict, error text or "")."""
    out = dict(DEFAULTS)
    if not path:
        return out, ""
    try:
        with open(path, "r", encoding="utf-8") as f:
            doc = json.load(f)
    except FileNotFoundError:
        return out, ""
    except (OSError, ValueError):
        return out, "grasp.json is unreadable: the defaults are used"
    bad = []
    for k, v in (doc if isinstance(doc, dict) else {}).items():
        if k == "jaw_axis" and v in ("x", "y"):
            out[k] = v
        elif k == "jaw_axis_verified" and isinstance(v, bool):
            out[k] = v
        elif k in ("min_width_mm", "max_width_mm", "opening_mm") and isinstance(v, (int, float)) and 0 < v <= 200:
            out[k] = float(v)
        else:
            bad.append(k)
    return out, ("grasp.json: ignored %s" % ", ".join(bad)) if bad else ""


def jaw_direction(ref_rotvec, axis):
    """Unit vector (x, y) in the base frame: the tool axis `axis` ("x" / "y") at the REF orientation, seen from above."""
    from robot.tcp_offset import rotvec_to_matrix
    v = rotvec_to_matrix(ref_rotvec)[:, 0 if axis == "x" else 1]
    n = math.hypot(v[0], v[1])
    if n < 0.5:
        raise ValueError("the jaw axis points up or down in the REF orientation")
    return np.array([v[0] / n, v[1] / n])


# ------------------------------------------------------------------------------------------------ picture <-> table plane
def table_points(us, vs, T, intr, z_mm):
    """Base (x, y, z) in mm of the points where the camera rays of pixels (us, vs) cross the plane base z = z_mm. -> n x 3."""
    us, vs = np.atleast_1d(np.asarray(us, float)), np.atleast_1d(np.asarray(vs, float))
    rays = np.stack([(us - intr["ppx"]) / intr["fx"], (vs - intr["ppy"]) / intr["fy"], np.ones_like(us)], axis=1)
    d = rays @ T[:3, :3].T                                        # ray directions in the base frame
    s = (z_mm - T[2, 3]) / d[:, 2]
    return d * s[:, None] + T[:3, 3]


def pixel_of(base_xyz, T, intr):
    """The pixel a base point (mm) is seen at."""
    cam = T[:3, :3].T @ (np.asarray(base_xyz, float) - T[:3, 3])
    return np.array([cam[0] / cam[2] * intr["fx"] + intr["ppx"], cam[1] / cam[2] * intr["fy"] + intr["ppy"]])


def jaw_in_picture(u, v, T, intr, table_z_mm, jaw_xy):
    """At pixel (u, v): the jaw line's direction in the picture (unit du, dv) and the pixels per mm along it."""
    p = table_points(u, v, T, intr, table_z_mm)[0]
    q = pixel_of(p + np.array([jaw_xy[0] * 10.0, jaw_xy[1] * 10.0, 0.0]), T, intr)
    d = q - np.array([u, v], float)
    n = float(np.linalg.norm(d))
    return d / n, n / 10.0


def jaw_line_px(u, v, T, intr, table_z_mm, jaw_xy, length_mm):
    """The two ends (pixels) of the jaw line of length `length_mm` centred on pixel (u, v)."""
    p = table_points(u, v, T, intr, table_z_mm)[0]
    h = np.array([jaw_xy[0], jaw_xy[1], 0.0]) * (length_mm / 2.0)
    return [[round(float(c), 1) for c in pixel_of(p - h, T, intr)], [round(float(c), 1) for c in pixel_of(p + h, T, intr)]]


# ------------------------------------------------------------------------------------------------ the mask
def tool_at(dets, u, v, radius=GRIP_PX_RADIUS):
    """The detection whose mask covers pixel (u, v) (within `radius` px); the smallest one if several. None if none."""
    u, v = int(round(u)), int(round(v))
    best = None
    for d in dets:
        m = getattr(d, "mask", None)
        if m is None:
            continue
        h, w = m.shape
        if not m[max(0, v - radius):min(h, v + radius + 1), max(0, u - radius):min(w, u + radius + 1)].any():
            continue
        area = int(m.sum())
        if best is None or area < best[0]:
            best = (area, d)
    return None if best is None else best[1]


def grasp_point(mask, jaw_px, px_per_mm, min_mm=DEFAULTS["min_width_mm"], max_mm=DEFAULTS["max_width_mm"]):
    """-> {"u", "v", "width_mm"} : see the module text. None if no pixel of the mask is min_mm ... max_mm wide along the jaw line."""
    ys, xs = np.nonzero(mask)
    if xs.size == 0:
        return None
    du, dv = float(jaw_px[0]), float(jaw_px[1])
    a = xs * du + ys * dv                                          # position along the jaw line
    b = -xs * dv + ys * du                                         # ... and across it (which strip the pixel is in)
    k = np.round(b).astype(int)
    order = np.lexsort((a, k))
    a_s, k_s = a[order], k[order]
    new = np.ones(a_s.size, bool)
    new[1:] = (k_s[1:] != k_s[:-1]) | (np.diff(a_s) > RUN_GAP_PX)
    starts = np.nonzero(new)[0]
    ids = np.cumsum(new) - 1
    a_min = np.minimum.reduceat(a_s, starts)
    a_max = np.maximum.reduceat(a_s, starts)
    # The fingers are pads, not lines: the width that must fit between them is the extent of the tool within a band of +-PAD_HALF_MM
    # around the strip (else a partial strip at the very edge of a long or wide tool looks narrow).
    strips = {}
    for r, st in enumerate(starts):
        strips.setdefault(int(k_s[st]), []).append(r)
    half = max(1, int(round(PAD_HALF_MM * px_per_mm)))
    lo, hi = a_min.copy(), a_max.copy()
    for r, st in enumerate(starts):
        for d in range(1, half + 1):                                       # strip by strip outwards, growing the same stretch of tool
            for j in (int(k_s[st]) - d, int(k_s[st]) + d):
                for o in strips.get(j, ()):
                    if a_max[o] >= lo[r] - RUN_GAP_PX and a_min[o] <= hi[r] + RUN_GAP_PX:
                        lo[r], hi[r] = min(lo[r], a_min[o]), max(hi[r], a_max[o])
    own = (a_max - a_min + 1.0) / px_per_mm                           # the tool's thickness in this strip: enough to hold on to ...
    span = (hi - lo + 1.0) / px_per_mm                                # ... and the room the two pads need: within the opening
    ok = (own >= min_mm) & (span <= max_mm)
    cand = np.nonzero(ok[ids])[0]                                  # indices into the SORTED pixels
    if cand.size == 0:
        return None
    cx, cy = float(xs.mean()), float(ys.mean())
    sx, sy = xs[order][cand], ys[order][cand]
    i = cand[int(np.argmin((sx - cx) ** 2 + (sy - cy) ** 2))]
    run = ids[i]
    am, bm = (a_min[run] + a_max[run]) / 2.0, float(b[order][i])   # centred between the two edges along the jaw line
    return {"u": float(am * du - bm * dv), "v": float(am * dv + bm * du), "width_mm": float(own[run]), "span_mm": float(span[run])}


def long_axis(mask, T, intr, table_z_mm, jaw_xy, max_points=2000):
    """-> (angle in degrees between the tool's long axis and the jaw line, length / width ratio). Angle 0 = along the jaws."""
    ys, xs = np.nonzero(mask)
    if xs.size < 10:
        return 90.0, 1.0
    step = max(1, xs.size // max_points)
    pts = table_points(xs[::step], ys[::step], T, intr, table_z_mm)[:, :2]
    pts -= pts.mean(axis=0)
    w, vec = np.linalg.eigh(pts.T @ pts / len(pts))
    major = vec[:, 1]
    ratio = math.sqrt(max(w[1], 1e-9) / max(w[0], 1e-9))
    c = abs(float(major[0] * jaw_xy[0] + major[1] * jaw_xy[1]))
    return math.degrees(math.acos(min(1.0, c))), ratio


def mask_depth_mm(frames_depth, mask, min_values=30):
    """Median valid depth over the mask's pixels, pooled over the pictures (None if fewer than `min_values` readings)."""
    vals = [d[mask] for d in frames_depth if d is not None and d.shape == mask.shape]
    if not vals:
        return None
    a = np.concatenate(vals).astype(np.float64)
    a = a[a > 0]
    return float(np.median(a)) if a.size >= min_values else None
