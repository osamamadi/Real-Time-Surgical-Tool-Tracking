"""blade_grip.py - where "scissors" and "scissors_large" are held: on the blade side (the user's lab result, 30 Dec 2026: at the wide middle they slipped out
4 of 4 times, 52 mm further along they were held).

Measured from the ring end along the tool: START of the length, never outside ALLOWED nor in the last TIP_MM. Inside that the place where the two sides run most
parallel over the pads' width, a little nearer START rather than further. Which end has the rings: grasp_point's own answer, and when that is not clear the
wider end. All the other tools do not come here."""
import math

import numpy as np

from . import grasp_point as GP
from . import ring_templates as RT

TOOLS = ("scissors", "scissors_large")
START = 0.62
ALLOWED = (0.55, 0.72)
TIP_MM = 25.0
NEAR = 0.025                  # another try (67 %, 57 %) looks this far around its own place
AWAY_COST = 0.06              # mm of taper that one mm away from the start is worth
LOCAL_MM = 24.0               # the direction of the blades is measured this far to both sides
TAPER_MAX_MM = 4.0            # more than this over the pads, or wider than WIDE_MM: no blade lies there (a neighbour in the mask, the rings)
WIDE_MM = 17.0
BEND_MAX_DEG = 12.0           # they never point further away from the whole tool than this


def is_blade_tool(name):
    return name in TOOLS


def _edges(s, t, at, half):
    """Lines through both sides of the tool within `half` of `at`: (taper mm over the pads, wander mm, middle, width, slope of the middle line), None: a hole there."""
    lo, hi, xs = [], [], np.arange(at - half, at + half + 0.1, 1.0)
    for x in xs:
        row = t[np.abs(s - x) <= 0.75]
        if row.size < 2:
            return None
        lo.append(float(row.min()))
        hi.append(float(row.max()))
    a, b = np.polyfit(xs - at, lo, 1), np.polyfit(xs - at, hi, 1)
    wander = max(float(np.ptp(np.array(lo) - np.polyval(a, xs - at))), float(np.ptp(np.array(hi) - np.polyval(b, xs - at))))
    return abs(b[0] - a[0]) * GP.PAD_WIDTH_MM, wander, (a[1] + b[1]) / 2.0, float(b[1] - a[1]), (a[0] + b[0]) / 2.0


def find(name, mask, color, ppm, cut=False, at=None):
    """at: None = the first try, else the share of the length to try (0.67, 0.57). -> None (no such tool shape: the old rules go on), or
    {"u", "v", "width_mm", "frac", "taper_mm", "ring_px", "tip_px", "dir_px" (along the blades, to the tip), "range_px": [from, to], "end_by"}"""
    if not is_blade_tool(name) or not mask.any() or not ppm:
        return None
    mask = GP.largest_blob(mask > 0)
    fr = GP._frame(name, mask, GP.find_holes(mask, color, ppm) or [], ppm)
    if "error" in fr:
        return None
    a, c, by = np.array(fr["a"], float), np.array(fr["c"], float), fr["how"] or "wider end"
    ys, xs = np.nonzero(mask)
    p = np.stack([xs, ys], 1).astype(float) - c
    if not fr["known"]:                                       # the wide end is the ring end
        s, t = p @ a, p @ np.array([-a[1], a[0]])
        q = 0.25 * np.ptp(s)
        if np.ptp(t[s < s.min() + q]) < np.ptp(t[s > s.max() - q]):
            a = -a
    b = np.array([-a[1], a[0]])
    s, t = p @ a / ppm, p @ b / ppm
    s0, s1 = float(s.min()), float(s.max())
    tpl = RT.get(name)
    length = float(tpl["length_mm"]) if cut and tpl and s1 - s0 < 0.85 * tpl["length_mm"] else s1 - s0       # (cut off: the tool's own length)
    end = min(s1, s0 + length)
    lo, hi = s0 + ALLOWED[0] * length, min(s0 + ALLOWED[1] * length, end - TIP_MM)
    want = s0 + (START if at is None else at) * length
    a_, b_ = (lo, hi) if at is None else (max(lo, want - NEAR * length), min(hi, want + NEAR * length))
    best = None
    for x in np.arange(a_, b_ + 0.01, 1.0):
        e = _edges(s, t, x, GP.PAD_WIDTH_MM / 2.0)
        if e is None or not GP.MIN_GRIP_MM <= e[3] <= WIDE_MM or e[0] > TAPER_MAX_MM:
            continue
        cost = e[0] + e[1] + AWAY_COST * abs(x - want)
        if best is None or cost < best[0]:
            best = (cost, x, e)
    if best is None:
        return None
    _cost, x, e = best
    far = _edges(s, t, x, min(LOCAL_MM, end - x - 2.0))
    slope = (far or e)[4]
    if abs(math.degrees(math.atan(slope))) > BEND_MAX_DEG:
        slope = 0.0
    px = lambda along, across: [float(v) for v in c + (a * along + b * across) * ppm]                          # noqa: E731
    d = a + b * slope
    return {"u": px(x, e[2])[0], "v": px(x, e[2])[1], "width_mm": e[3], "frac": round((x - s0) / length, 3), "taper_mm": round(e[0], 1), "ring_px": px(s0, 0.0), "tip_px": px(end, 0.0),
            "dir_px": [float(v) for v in d / np.hypot(*d)], "range_px": [px(lo, 0.0), px(hi, 0.0)], "end_by": by}
