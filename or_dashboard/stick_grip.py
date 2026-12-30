"""stick_grip.py - where the stick is held first: on its widest stretch, not at its middle (docs/STICK_GRIP.md).

The stick (a scalpel handle) is NOT symmetric: it is widest 45-70 mm from its thick end and gets narrower from there to both ends. At the old point (the
middle of the mask's area, about 72 mm) the sides already run together under the 22 mm wide pads; at START_MM they are parallel. The same rule on the table
and in the tray, whichever end is up: the shape itself says which end is the thick one (the template of ring_templates.py laid over it both ways round).
None = not sure (too much of it covered, a plain bar, both ways fit alike, or narrower there than at the middle): the old point stays."""
import numpy as np

from . import grasp as G
from . import grasp_point as GP
from . import ring_templates as RT

NAME = "stick"
GRIP = "wide"                 # the memory rows of Auto say so (auto_memory.py): tries at the old middle say nothing about this point
START_MM = 60.0               # from the thick end; held there on 30 Dec 2026 (61 mm), slipped at 71, 71, 72 and 84 mm
MIN_LENGTH_MM = 120.0         # of its 161 mm: with less in view the ends are mixed up too often
MARGIN = 1.25                 # the other way round must fit this much worse
FIT_MAX_MM = 1.6              # rms difference to the template's widths
END_MM = 25.0                 # never nearer to an end of what is seen
NARROWER_MM = 1.0             # narrower than the old middle by more than this: the ends were mixed up
STEP_MM = 4.0
OFF_COST = 0.03               # when a mask is short, it is the thin tip that is missing, unless the widths clearly say otherwise


def is_stick(name):
    return name == NAME


def _edges(s, t, at, half=GP.PAD_WIDTH_MM / 2.0):
    """The stick under the pads at `at`: (mean width, middle across, taper mm), None: nothing there."""
    xs = np.arange(at - half, at + half + 0.1, 1.0)
    rows = [t[np.abs(s - x) <= 0.75] for x in xs]
    if any(r.size < 2 for r in rows):
        return None
    lo, hi = np.array([r.min() for r in rows]), np.array([r.max() for r in rows])
    return float((hi - lo).mean()), float((hi + lo).mean() / 2.0), float(abs(np.polyfit(xs, hi - lo, 1)[0]) * 2.0 * half)


def _thick_end(widths, length, tpl):
    """widths: every STEP_MM from one end of the visible piece. -> (is that the thick end?, how far into the stick the piece begins (mm), margin, rms mm), None."""
    ref = np.asarray(tpl["widths_mm"], float)
    at = (np.arange(len(ref)) + 0.5) * tpl["length_mm"] / len(ref)
    x = (np.arange(len(widths)) + 0.5) * STEP_MM
    best = {}
    for first, w in ((True, widths), (False, widths[::-1])):
        for off in np.arange(0.0, max(0.0, tpl["length_mm"] - length) + 2.1, 2.0):
            r = np.interp(x + off, at, ref)
            k = float(w @ r / (r @ r))                          # (masks are drawn a little fatter or thinner from day to day)
            e = float(np.sqrt(np.mean((w - k * r) ** 2))) / max(k, 0.1)
            if first not in best or e + OFF_COST * off < best[first][0] + OFF_COST * best[first][1]:
                best[first] = (e, float(off))
    first = best[True][0] <= best[False][0]
    return first, best[first][1], best[not first][0] / max(best[first][0], 1e-6), best[first][0]


def find(name, mask, T, intr, z_mm):
    """-> {"u", "v", "width_mm", "from_thick_mm", "taper_mm", "margin", "thick_px", "thin_px"} or None (the old rules go on)."""
    tpl = RT.get(NAME) if is_stick(name) else None
    if tpl is None or mask is None or not np.any(mask):
        return None
    ys, xs = GP.largest_blob(np.asarray(mask) > 0).nonzero()
    p = G.table_points(xs, ys, T, intr, z_mm)[:, :2]
    c = p.mean(0)
    d = np.linalg.svd((p - c)[::max(1, len(p) // 3000)], full_matrices=False)[2][0]
    n = np.array([-d[1], d[0]])
    s, t = (p - c) @ d, (p - c) @ n
    s0, length = float(s.min()), float(np.ptp(s))
    if length < MIN_LENGTH_MM or length > 1.15 * tpl["length_mm"]:
        return None
    widths = []
    for k in range(int(length // STEP_MM)):
        row = t[np.abs(s - s0 - (k + 0.5) * STEP_MM) <= 1.5]
        if row.size < 2:
            return None                                        # a hole in the mask
        widths.append(float(np.ptp(row)))
    first, off, margin, rms = _thick_end(np.array(widths), length, tpl)
    if margin < MARGIN or rms > FIT_MAX_MM:
        return None
    sign, thick = (1.0, s0) if first else (-1.0, s0 + length)
    if not END_MM <= START_MM - off <= length - END_MM:
        return None
    at = thick + sign * (START_MM - off)
    here, middle = _edges(s, t, at), _edges(s, t, 0.0)
    if here is None or middle is not None and here[0] < middle[0] - NARROWER_MM:
        return None

    def px(along, across=0.0):
        return [float(v) for v in G.pixel_of([*(c + d * along + n * across), z_mm], T, intr)]
    u, v = px(at, here[1])
    return {"u": u, "v": v, "width_mm": here[0], "from_thick_mm": START_MM, "taper_mm": round(here[2], 1), "margin": round(margin, 2),
            "thick_px": px(thick), "thin_px": px(thick + sign * length)}
