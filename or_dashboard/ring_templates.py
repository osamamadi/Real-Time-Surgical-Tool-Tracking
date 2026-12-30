"""ring_templates.py - the shape of each of our 6 tools (data/calib/tool_templates.json), so that the ring end and the ring zone are known without seeing
the ring holes. PC only, pure geometry.

A template, all in mm from the HANDLE end (the ring end of the scissors):
  length_mm    the whole tool
  widths_mm    how wide the (filled) outline is at BINS places from the handle end to the tip
  ring_zone    [0, to]: where the finger rings and their holes are (`to`: the farthest in any clear picture), null without rings
  gap_zone     [from, to]: the open V between the shanks, null when there is none
  pivot_mm     the place the grasp aims at
  grasp_zone   [from, to]: where the middle of the finger pads may stand (stick, tweezers, round box: where the usual rule puts it)
Made from saved pictures by  python -m or_dashboard.tools.ring_end_report templates.
"""
import json
import os

import numpy as np

from . import paths

FILE = os.path.join(paths.CALIB_DIR, "tool_templates.json")
BINS = 40
RATIO_MIN = 1.3              # the wider end third must be this much wider than the other one
FIT_MAX = 0.30               # the outline may differ this much from the template (mean difference / mean width) ...
FIT_BETTER = 2.0             # ... and must differ this many times more the wrong way round
_cache = {}


def load(path=None):
    """-> {class: template}; {} when the file is missing or unreadable (then only the widths of the two ends decide)."""
    path = path or FILE
    try:
        stamp = os.path.getmtime(path)
        if _cache.get(path, (None,))[0] != stamp:
            with open(path, encoding="utf-8") as f:
                doc = json.load(f)["tools"]
            _cache[path] = (stamp, {k: v for k, v in doc.items() if isinstance(v, dict) and len(v.get("widths_mm") or ()) == BINS})
        return _cache[path][1]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}


def get(name):
    return load().get(name)


def widths(s, t, ppm):
    """The outline's width (mm) in BINS equal slices along s, from the smallest s to the largest."""
    lo, hi = float(s.min()), float(s.max())
    i = np.clip(((s - lo) / max(hi - lo, 1e-9) * BINS).astype(int), 0, BINS - 1)
    a, b = np.full(BINS, np.inf), np.full(BINS, -np.inf)
    np.minimum.at(a, i, t)
    np.maximum.at(b, i, t)
    w = np.where(np.isfinite(a), b - a + 1.0, 0.0)
    return w / ppm


def end_by_shape(name, s, t, ppm):
    """Which end of the axis is the handle / ring end, from the outline alone. s, t: the mask's pixels along and across the long axis.
    -> (-1 the end with the small s, +1 the other one, 0 not clear; a dict of numbers for the log).
    Two looks must agree: the end third that is clearly wider, and the tool's template, which must fit well one way round and badly the other."""
    w = widths(s, t, ppm)
    n = BINS // 3
    a, b = float(np.max(w[:n])), float(np.max(w[-n:]))
    ratio = max(a, b) / max(min(a, b), 1e-6)
    by_width = 0 if ratio < RATIO_MIN else (-1 if a > b else 1)
    info = {"ratio": round(ratio, 2), "fit": None, "fit_other_way": None}
    tpl = get(name)
    if tpl is None:
        return by_width, info
    want = np.array(tpl["widths_mm"], float)
    e = [float(np.mean(np.abs(v - want)) / np.mean(want)) for v in (w, w[::-1])]
    best, other = min(e), max(e)
    info.update(fit=round(best, 3), fit_other_way=round(other, 3))
    by_fit = 0 if best > FIT_MAX or other < FIT_BETTER * best else (-1 if e[0] < e[1] else 1)
    return (by_width if by_width == by_fit else 0), info
