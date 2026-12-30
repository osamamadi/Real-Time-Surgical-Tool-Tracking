"""finger_fit.py - how far to open the fingers, and where, to pick ONE tool when another lies close beside it (PC only, pure geometry).

The turn of the gripper is an INPUT (jaw_deg, the closing line in the base frame) and never changed here. Everything is worked out on the floor
plane z_mm in the JAW FRAME: p = along the closing line, q = along the finger pads, mm, origin = the start point. There the two open fingers and the
strip between them (which the closing fingers sweep) are ONE upright rectangle: (opening + 2 * FINGER_T) long, FINGER_W wide.

fit_pick():
  1. at the start point: fully open first, then 1 mm narrower each time, down to the tool's extent over the pad band + SIDE_ROOM_MM each side. The
     widest opening that leaves PREFER_MM to every other tool wins; if none does, the one that leaves the most, and at least NEIGHBOUR_MM.
  2. other points along the tool, nearest first, by the class rules: ring tools where grasp_point's own tests pass, tweezers on the joined part only,
     the others where the tool is thick enough, the pads lie flat and no finger ring is near.
  3. the start point shifted along the closing line, at most SHIFT_MAX_MM.
  4. nothing: refused, with the neighbour and the measured gap.
Walls and rim: the tips stay inside the tray floor (TRAY) or EDGE_ROOM_MM off the tray (TABLE). From BODY_ABOVE_MM above the tips the finger links are
wider: they may not reach the rim (tools are under 20 mm high and meet only the tips).

IN THE TRAY pass T with arm_move's turned-view correction added to T[:2, 3]: walls / keepout are in the corrected frame, the mask comes through T.
"""
import math
import os
import re

import cv2
import numpy as np

from robot import current

from . import grasp as G
from . import grasp_point as GP
from . import tray as TR
from . import tweezers as TW

SCRIPT = current.SETUP
# ---- the fingers (ASSUMED 2F-85 values, not measured on this gripper; the tips are the same numbers as in the robot script)
FINGER_W = 22.0            # one fingertip across the closing direction
FINGER_T = 10.0            # ... and along it, outside the opening
BODY_ABOVE_MM = 44.0       # from here up (above the fingertips) the finger links count: their lowest pin is 51 mm above the tips ...
BODY_T = 32.0              # ... and 25 mm outside the pad's face (public 2F-85 robot model), + 7 mm for its radius
BODY_W = 27.0
RIM_LIP_MM = 4.0           # the tray wall is higher than BODY_ABOVE_MM only this far in from its outer edge (depth picture at TRAY, 28 Dec 2026)
# ---- the room
SIDE_ROOM_MM = 4.0         # between the tool and each open finger, at least
NEIGHBOUR_MM = 2.0         # between a finger (or the strip it sweeps) and another tool, at least ...
CAREFUL_SIDE_MM = 1.0         # Auto's last try for tools close together: this much room to the tool itself ...
CAREFUL_GAP_MM = 0.5          # ... and to the neighbour. More than 0: a finger is never sent down onto another tool
PREFER_MM = 4.0            # ... and this much where an opening allows it
SHIFT_MAX_MM = 5.0
ALONG_STEP_MM = 2.0
ALONG_EXTRA_MM = 6.0       # look this much farther along the tool for a point that leaves PREFER_MM
FLAT_MM = 3.0              # another point: each edge of the tool may wander this much under the pads
MORE_TOL_MM = 7.0          # closed this much wider than the tool's extent over the pads = caught more than one (good picks so far: up to 5.9)
RELEASE_ROOM_MM = 14.0     # to let go: this much wider than the tool (7 mm each side) ...
RELEASE_MIN_MM = 4.0       # ... and at least this much
RELEASE_OPEN_MM = 25.0     # never less than this when there is room
MIN_PIECE_MM2 = 30.0       # smaller loose bits of the clicked tool's mask are noise
RES = 0.5                  # mm per cell of the jaw frame
FAR = 99.0

TOO_CLOSE = "Too close - no room for the fingers"
WALL = "The fingers would hit the tray wall"
EDGE = "Too close to the tray for the fingers"
NO_POINT = "No safe place to grab it"


# ------------------------------------------------------------------------------------------------ the gripper's scale
def _scale(script=SCRIPT):
    """(position fully open, position closed, stroke mm) as the robot script has them."""
    try:
        with open(script, encoding="utf-8") as f:
            c = dict(re.findall(r"^global (RQ_WIDE|RQ_SHUT|TRAY_STROKE)\s*=\s*([\d.]+)", f.read(), re.M))
        return float(c["RQ_WIDE"]), float(c["RQ_SHUT"]), 1000.0 * float(c["TRAY_STROKE"])
    except (OSError, KeyError, ValueError):
        return 3.0, 230.0, 85.0


WIDE, SHUT, STROKE = _scale()


def open_mm(g):
    """The opening in mm at gripper position g."""
    return min(STROKE, max(0.0, STROKE * (SHUT - float(g)) / (SHUT - WIDE)))


def g_for(mm):
    """The position that opens at least mm (0 = fully open)."""
    if mm >= STROKE:
        return 0
    return int(max(0, min(SHUT, math.floor(SHUT - max(0.0, mm) * (SHUT - WIDE) / STROKE + 1e-6))))


# ------------------------------------------------------------------------------------------------ the jaw frame
def _ok_mask(m):
    return isinstance(m, np.ndarray) and m.ndim == 2 and m.size > 0


class _Frame:
    """The floor plane seen along the closing line: p (columns) = along it, q (rows) = along the pads."""

    def __init__(self, xy, jaw_deg, T, intr, z_mm):
        a = math.radians(jaw_deg)
        self.o, self.d, self.n = np.array(xy, float)[:2], np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        self.T, self.intr, self.z = T, intr, z_mm
        K = np.array([[intr["fx"], 0, intr["ppx"]], [0, intr["fy"], intr["ppy"]], [0, 0, 1.0]])
        self.H = K @ T[:3, :3].T @ np.array([[1, 0, -T[0, 3]], [0, 1, -T[1, 3]], [0, 0, z_mm - T[2, 3]]], float)       # base x y 1 -> pixel

    def pq(self, xy):
        e = np.asarray(xy, float)[..., :2] - self.o
        return np.stack([e @ self.d, e @ self.n], axis=-1)

    def xy(self, p, q):
        return self.o + p * self.d + q * self.n

    def px(self, p, q):
        x, y = self.xy(p, q)
        return G.pixel_of([x, y, self.z], self.T, self.intr)

    def from_px(self, u, v):
        return self.pq(G.table_points(u, v, self.T, self.intr, self.z)[0])

    def window(self, p0, p1, q0, q1):
        self.p0, self.q0 = math.floor(p0), math.floor(q0)
        self.size = (int((math.ceil(p1) - self.p0) / RES) + 1, int((math.ceil(q1) - self.q0) / RES) + 1)
        cell = np.array([[self.d[0] * RES, self.n[0] * RES, 0], [self.d[1] * RES, self.n[1] * RES, 0], [0, 0, 1.0]])
        cell[:2, 2] = self.xy(self.p0, self.q0)
        self.M = self.H @ cell                                                                                          # cell -> pixel

    def warp(self, mask):
        return cv2.warpPerspective(mask.astype(np.uint8), self.M, self.size, flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) > 0

    def col(self, p):
        return int(round((p - self.p0) / RES))

    def row(self, q):
        return int(round((q - self.q0) / RES))


def _neighbours(mask, others):
    """The detections that are OTHER tools (as grasp_point.obstacles_for: a second name for the same tool is none). -> (list, unusable)"""
    out, bad = [], 0
    for o in others or []:
        m = getattr(o, "mask", None)
        if not _ok_mask(m) or (mask is not None and m.shape != mask.shape):
            bad += 1
            continue
        m = m > 0
        size = int(m.sum())
        if size and not (mask is not None and int((mask & m).sum()) > 0.5 * min(int(mask.sum()), size)):
            out.append((m, getattr(o, "class_name", "tool")))
    return out, bad


class _Room:
    """How far the fingers may reach out from a point (p, q): other tools, walls, rim."""

    def __init__(self, frame, neighbours, walls, keepout, gap=NEIGHBOUR_MM):
        self.f, self.gap = frame, gap
        self.maps = [(frame.warp(m), c) for m, c in neighbours]
        self.maps = [(m, c) for m, c in self.maps if m.any()]
        if self.maps:
            free = np.uint8(~np.any([m for m, _ in self.maps], axis=0))
            dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * RES
            k = np.ones((2 * int(round(FINGER_W / 2 / RES)) + 1, 1), np.uint8)
            self.band = cv2.erode(dist, k, borderType=cv2.BORDER_CONSTANT, borderValue=FAR)     # the smallest distance over the pads' width
        else:
            self.band = None
        self.walls, self.corners = walls, None
        if keepout is not None:
            c = np.asarray(keepout, float).reshape(-1, 2)
            if cv2.contourArea(np.float32(c), True) < 0:
                c = c[::-1]
            e = np.roll(c, -1, 0) - c
            nrm = np.stack([e[:, 1], -e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
            if float((c.mean(0) - c[0]) @ nrm[0]) > 0:
                nrm = -nrm
            self.corners, self.normals = c, nrm                                                  # outward normals of the tray's outer edge

    def clearance(self, p, q, e):
        """The smallest distance to another tool when the fingers reach out to +-e (mm, an array)."""
        e = np.atleast_1d(np.asarray(e, float))
        if self.band is None:
            return np.full(e.shape, FAR)
        r, c = self.f.row(q), self.f.col(p)
        if not 0 <= r < self.band.shape[0]:
            return np.full(e.shape, FAR)
        line, n = self.band[r], self.band.shape[1]
        i = np.arange(int(math.ceil(e.max() / RES)) + 1)
        a, b = c - i, c + i
        v = np.minimum(np.where((a >= 0) & (a < n), line[np.clip(a, 0, n - 1)], FAR), np.where((b >= 0) & (b < n), line[np.clip(b, 0, n - 1)], FAR))
        return np.minimum(FAR, np.minimum.accumulate(v)[np.ceil(e / RES - 1e-6).astype(int)])

    def reach(self, p, q):
        """-> (how far the TIPS may reach out before a wall or the tray, mm, "wall" / "edge")."""
        c = self.f.xy(p, q)
        d, n = self.f.d, self.f.n
        best, why = 1e3, "edge"

        def inside(nrm, dist, w):                                 # the rectangle must stay on the inner side of a line `dist` away
            return (dist - w / 2.0 * abs(float(n @ nrm))) / max(1e-9, abs(float(d @ nrm))) if dist > w / 2.0 * abs(float(n @ nrm)) else -1.0
        if self.walls is not None:
            w = self.walls
            why = "wall"
            for nrm, dist in (((1, 0), w["x_hi"] - c[0]), ((-1, 0), c[0] - w["x_lo"]), ((0, 1), w["y_hi"] - c[1]), ((0, -1), c[1] - w["y_lo"])):
                best = min(best, inside(np.array(nrm, float), dist, FINGER_W))
        if self.corners is None:
            return best, why
        if self.walls is not None:                                # in the tray: the links stay off the rim
            for k, nrm in zip(self.corners, self.normals):
                best = min(best, inside(nrm, float((k - c) @ nrm) - RIM_LIP_MM, BODY_W) - (BODY_T - FINGER_T))
            return best, why
        for ext, w, off in ((0.0, FINGER_W, TR.EDGE_ROOM_MM), (BODY_T - FINGER_T, BODY_W, 0.0)):         # on the table: tips and links stay off the tray
            free = -1.0
            for k, nrm in zip(self.corners, self.normals):
                dist = float((c - k) @ nrm) - off
                free = max(free, inside(nrm, dist, w))
            rel = self.f.pq(self.corners) - np.array([p, q])
            if rel[:, 1].min() >= w / 2.0 + off or rel[:, 1].max() <= -w / 2.0 - off:
                free = 1e3                                        # the tray lies beside the whole rectangle
            free = max(free, rel[:, 0].min() - off, -rel[:, 0].max() - off)
            best = min(best, free - ext)
        return best, why

    def widest(self, p, q, need, top=STROKE):
        """The opening for a point: (g, opening mm, clearance mm), or None. need = the smallest opening allowed, top = the widest tried."""
        wide = self.reach(p, q)[0]
        gs, mm = [], top
        while mm >= need - 1e-6:
            gs.append(g_for(mm))
            mm -= 1.0
        gs.append(g_for(need))
        w = np.array([open_mm(g) for g in gs])
        ok = (w / 2.0 + FINGER_T <= wide + 1e-6) & (w >= need - 1e-6)
        if need > STROKE or not ok.any():
            return None
        c = self.clearance(p, q, w / 2.0 + FINGER_T)
        c[~ok] = -1.0
        goal = min(PREFER_MM, float(c.max()))
        if goal < self.gap:
            return None
        i = int(np.argmax(c >= goal - 1e-6))
        return gs[i], float(w[i]), float(c[i])

    def nearest(self, p, q, e):
        """Which other tool stands in the way when the fingers reach to +-e: (class, its distance from p along the closing line) or (None, None)."""
        best = (None, None)
        r, h = self.f.row(q), int(round((FINGER_W / 2 + NEIGHBOUR_MM) / RES))
        for m, cls in self.maps:
            ps = np.flatnonzero(m[max(0, r - h):max(0, r + h + 1)].any(axis=0)) * RES + self.f.p0 - p
            if ps.size and np.abs(ps).min() <= e + NEIGHBOUR_MM + 1.0 and (best[1] is None or np.abs(ps).min() < abs(best[1])):
                best = (cls, float(ps[np.argmin(np.abs(ps))]))
        return best


# ------------------------------------------------------------------------------------------------ the clicked tool
class _Tool:
    """The clicked tool in the jaw frame: per row (0.5 mm) its first and last p over the whole pad band."""

    def __init__(self, frame, mask):
        g = np.uint8(frame.warp(mask))
        n, lbl, st, _ = cv2.connectedComponentsWithStats(g, connectivity=8)
        if n > 2:
            big = st[1:, cv2.CC_STAT_AREA].max()
            for i in range(1, n):
                if st[i, cv2.CC_STAT_AREA] < min(big, MIN_PIECE_MM2 / RES / RES):
                    g[lbl == i] = 0
        self.f, self.g = frame, g > 0
        k = np.ones((2 * int(round(FINGER_W / 2 / RES)) + 1, 1), np.uint8)
        self.cols = np.arange(g.shape[1]) * RES + frame.p0
        self.bandmask = cv2.dilate(np.uint8(self.g), k) > 0
        self.has = self.g.any(axis=1)
        self.lo = np.where(self.has, self.cols[np.argmax(self.g, axis=1)], np.nan)
        self.hi = np.where(self.has, self.cols[g.shape[1] - 1 - np.argmax(self.g[:, ::-1], axis=1)], np.nan)

    def span(self, q):
        """(first, last) p of the tool over the pads' width around q, or None."""
        r = self.f.row(q)
        if not 0 <= r < self.bandmask.shape[0]:
            return None
        i = np.flatnonzero(self.bandmask[r])
        return (float(self.cols[i[0]]) - RES / 2, float(self.cols[i[-1]]) + RES / 2) if i.size else None

    def rows(self):
        i = np.flatnonzero(self.has)
        return (i[0] * RES + self.f.q0, i[-1] * RES + self.f.q0) if i.size else None

    def flat(self, q, limit):
        """The pads would lie on the tool over their whole width, and its edges wander no more than `limit`."""
        r, h = self.f.row(q), int(round(FINGER_W / 2 / RES))
        if r - h < 0 or r + h + 1 > self.has.size:
            return False
        s = slice(r - h, r + h + 1)
        return bool(self.has[s].mean() >= GP.COVER_MIN) and not (np.nanmax(self.lo[s]) - np.nanmin(self.lo[s]) > limit or np.nanmax(self.hi[s]) - np.nanmin(self.hi[s]) > limit)

    def width(self, q):
        r = self.f.row(q)
        return float(self.hi[r] - self.lo[r] + RES) if 0 <= r < self.has.size and self.has[r] else None


def _rings(name, mask, color, jpx, ppm, neighbours, axis_px):
    """For a ring tool: grasp_point's own judge as a function (u, v) -> None or (u, v, width, hole clearance), and its pivot pixel."""
    out = {"debug": {}, "reject": ""}
    block = np.any([m for m, _ in neighbours], axis=0) if neighbours else None
    ctx = GP._prepare(name, mask, color, jpx, ppm, block, out, axis_px)
    if ctx is None or out["tilt_deg"] > GP.MAX_TILT_DEG:
        return None, None, out["reject"] or "the jaws are not across the tool"
    ctx["block"] = None                                            # the other tools are checked here, at the real opening

    def judge(u, v):
        why, r, clear, pc = GP._judge(np.array([u, v], float), ctx)
        return None if why is not None else (float(pc[0]), float(pc[1]), float(r["h_mm"]), clear)
    return judge, out["debug"]["pivot"], ""


def _along(name, tool, frame, mask, color, neighbours, jaw_deg, start_q, info, blind):
    """The other points along the tool that the class rules allow, nearest to the start first: a generator of (p, q, width, hole clearance)."""
    ends = tool.rows()
    if ends is None:
        return
    lo, hi = ends[0] + FINGER_W / 2, ends[1] - FINGER_W / 2
    qs = [start_q + s * k * ALONG_STEP_MM for k in range(0 if blind else 1, int((ends[1] - ends[0]) / ALONG_STEP_MM) + 2) for s in ((1, -1) if k else (1,))]
    ys, xs = np.nonzero(mask)
    jpx, ppm = G.jaw_in_picture(float(xs.mean()), float(ys.mean()), frame.T, frame.intr, frame.z, frame.d)
    limit, holes, judge = FLAT_MM, None, None
    if info.get("blade"):                                          # blade_grip.py: only on that stretch of the blades
        two = sorted(frame.from_px(*k)[1] for k in info["blade"])
        lo, hi = max(lo, two[0]), min(hi, two[1])
    elif GP.handles(name):
        judge = info.get("judge")
        if judge is None:
            return
        lo, hi = lo + GP.TIP_MARGIN_MM, hi - GP.TIP_MARGIN_MM
    elif name == "tweezers":
        tw = info.get("tweezers") or {}
        if not tw.get("ends_known") or not tw.get("joined_px") or not tw.get("tip_px"):
            return                                                 # which end is joined is not known: only the given point
        a, b = frame.from_px(*tw["joined_px"])[1], frame.from_px(*tw["tip_px"])[1]
        L, split = float(tw["length_mm"]), float(tw["split_from_joined_mm"])
        s = 1.0 if b > a else -1.0
        near, far = a + s * TW.FRACTIONS[0] * L, a + s * (split - FINGER_W / 2)
        if (far - near) * s < 0:
            return
        lo, hi = max(lo, min(near, far)), min(hi, max(near, far))
        limit = 2.0 * TW.FLAT_MM
    elif name == "scissors":                                       # it has finger rings too, but no rule of its own in grasp_point
        pts = GP.ring_points(name, mask, color, ppm)                # the holes that are seen, else the template's ring zone
        if pts is None:
            return
        holes = [np.array([frame.from_px(u, v) for u, v in pts[::7]])]
    for q in qs:
        if not lo <= q <= hi:
            continue
        s = tool.span(q)
        if s is None or s[1] - s[0] > G.DEFAULTS["max_width_mm"]:
            continue
        p = (s[0] + s[1]) / 2.0
        if judge is not None:
            yield p, q, None, judge
            continue
        w = tool.width(q)
        if w is None or w < G.DEFAULTS["min_width_mm"] or not tool.flat(q, limit):
            continue
        if holes and any(np.abs(h[:, 1] - q).min() < FINGER_W / 2 + GP.HOLE_CLEAR_MM for h in holes if len(h)):
            continue
        yield p, q, w, None


# ------------------------------------------------------------------------------------------------ the two answers
def _result(frame, p, q, g, opening, clearance, jaw_deg, **kw):
    xy = frame.xy(p, q)
    pads = TR.pads(xy, jaw_deg, opening, {"finger_t": FINGER_T, "finger_w": FINGER_W})
    u, v = frame.px(p, q)
    out = {"ok": True, "u": float(u), "v": float(v), "width_mm": None, "g": int(g), "m": 0, "opening_mm": round(opening, 1), "clearance_mm": round(clearance, 1),
           "moved_along_mm": 0.0, "shift_mm": 0.0, "pads_mm": [[[round(float(c[0]), 1), round(float(c[1]), 1)] for c in poly] for poly in pads],
           "pads_px": [TR.pixels(poly, frame.T, frame.intr, frame.z) for poly in pads], "reason": "", "sentence": "", "neighbour": None}
    out.update(kw)
    return out


def _nothing(start, sentence, reason):
    s = start or {}
    return {"ok": False, "u": s.get("u"), "v": s.get("v"), "width_mm": s.get("width_mm"), "g": 0, "m": 0, "opening_mm": STROKE, "clearance_mm": 0.0,
            "moved_along_mm": 0.0, "shift_mm": 0.0, "pads_mm": [], "pads_px": [], "reason": reason, "sentence": sentence, "neighbour": None, "how": "none"}


def _why_not(room, frame, p, q, span, need, jaw_deg, **kw):
    """The refusal at a point: what is in the way at the smallest opening."""
    e = need / 2.0 + FINGER_T
    wide, kind = room.reach(p, q)
    clear = float(room.clearance(p, q, e)[0])
    cls = None
    if clear < NEIGHBOUR_MM:
        cls, at = room.nearest(p, q, e)
        gap = 0.0 if at is None else max(0.0, at - span[1] if at > 0 else span[0] - at)
        sentence = TOO_CLOSE
        reason = "the %s is %.0f mm beside it, a finger needs %.0f mm (%.0f + %.0f thick + %.0f)" % (cls or "next tool", gap, SIDE_ROOM_MM + FINGER_T + NEIGHBOUR_MM,
                                                                                                  SIDE_ROOM_MM, FINGER_T, NEIGHBOUR_MM)
        kw["gap_mm"] = round(gap, 1)
    elif e > wide:
        sentence = WALL if kind == "wall" else EDGE
        reason = "the fingers reach %.0f mm out, %.0f mm are free before the %s" % (e, max(0.0, wide), "tray wall / rim" if kind == "wall" else "tray")
    else:
        sentence, reason = NO_POINT, "%.0f mm over the pads: wider than the open gripper" % (span[1] - span[0])
    return _result(frame, p, q, g_for(need), open_mm(g_for(need)), clear, jaw_deg, ok=False, sentence=sentence, reason=reason, neighbour=cls, **kw)


def fit_pick(name, mask, others, T, intr, z_mm, jaw_deg, start, color=None, walls=None, keepout=None, class_info=None, careful=False):
    """careful: the smaller room of CAREFUL_*; walls and rim as always. Contract section 5. start None (or without u, v): the class rules found no point (e.g. a neighbour "blocks" the fully open pads): the search
    then begins at a ring tool's pivot, else at the mask's middle. Extra keys: span_mm (the tool's extent over the pads), hole_clear_mm (ring tools,
    moved points; None at the start), how ("start" / "along" / "shift")."""
    info = dict(class_info or {})
    if not _ok_mask(mask) or not (mask > 0).any():
        return _nothing(start, NO_POINT, "no usable mask of the clicked tool")
    mask = mask > 0
    T = np.asarray(T, float)
    neigh, bad = _neighbours(mask, others)
    note = "%d detection(s) without a usable mask not checked" % bad if bad else ""
    ys, xs = np.nonzero(mask)
    blind = not start or start.get("u") is None or start.get("v") is None
    a = math.radians(jaw_deg)
    jaw = np.array([math.cos(a), math.sin(a)])
    if GP.handles(name) and not info.get("cut") and not info.get("blade"):
        jpx, ppm = G.jaw_in_picture(float(xs.mean()), float(ys.mean()), T, intr, z_mm, jaw)
        made = []

        def judge(u, v):                                           # made on first use: finding the holes takes a few ms
            if not made:
                made.append(_rings(name, mask, color, jpx, ppm, neigh, info.get("axis_px")))
            return made[0][0](u, v) if made[0][0] else None
        info["judge"] = judge
        if blind:
            judge(0.0, 0.0)
            if made[0][0] is None:
                return _nothing(start, NO_POINT, made[0][2])
            start = {"u": made[0][1][0], "v": made[0][1][1], "width_mm": None}
    if start is None or start.get("u") is None or start.get("v") is None:
        start = {"u": float(xs.mean()), "v": float(ys.mean()), "width_mm": None}
    frame = _Frame(G.table_points(start["u"], start["v"], T, intr, z_mm)[0], jaw_deg, T, intr, z_mm)
    step = max(1, xs.size // 3000)
    pq = frame.pq(G.table_points(np.r_[xs[::step], xs.min(), xs.max(), xs[0], xs[-1]], np.r_[ys[::step], ys[xs.argmin()], ys[xs.argmax()], ys[0], ys[-1]], T, intr, z_mm))
    edge = STROKE / 2 + FINGER_T + SHIFT_MAX_MM + 5.0
    frame.window(min(-5.0, pq[:, 0].min()) - edge, max(5.0, pq[:, 0].max()) + edge, min(-5.0, pq[:, 1].min()) - 20.0, max(5.0, pq[:, 1].max()) + 20.0)
    tool, room = _Tool(frame, mask), _Room(frame, neigh, walls, keepout, CAREFUL_GAP_MM if careful else NEIGHBOUR_MM)
    side = CAREFUL_SIDE_MM if careful else SIDE_ROOM_MM
    need_at = lambda p, s: 2.0 * max(s[1] - p, p - s[0]) + 2.0 * side                                         # noqa: E731

    def done(p, q, fit, s, width, how, **kw):
        g, opening, clear = fit
        cls = room.nearest(p, q, opening / 2.0 + FINGER_T + PREFER_MM)[0] if clear <= 2 * PREFER_MM else None
        return _result(frame, p, q, g, opening, clear, jaw_deg, width_mm=None if width is None else round(float(width), 1), m=g_for(s[1] - s[0] + MORE_TOL_MM),
                       span_mm=round(s[1] - s[0], 1), moved_along_mm=round(abs(q), 1), shift_mm=round(p, 1) if how == "shift" else 0.0, how=how, reason=note, neighbour=cls, **kw)

    s0 = tool.span(0.0)
    if s0 is None:
        return _nothing(start, NO_POINT, "the start point is not on the tool")
    if not blind:                                                  # 1. the given point
        fit = room.widest(0.0, 0.0, need_at(0.0, s0))
        if fit:
            return done(0.0, 0.0, fit, s0, start.get("width_mm"), "start", hole_clear_mm=None)
    if not info.get("cut"):                                        # 2. along the tool (cut off: the rest of it is not known)
        found = []
        for p, q, w, judge in _along(name, tool, frame, mask, color, neigh, jaw_deg, 0.0, info, blind):
            if found and abs(q) > abs(found[0][1]) + ALONG_EXTRA_MM:
                break
            s, hole = tool.span(q), None
            fit = room.widest(p, q, need_at(p, s))
            if fit is None:
                continue
            if judge is not None:                                  # a ring tool: grasp_point's tests, and its middle between the contacts
                r = judge(*frame.px(p, q))
                if r is None:
                    continue
                p, w, hole = float(frame.from_px(r[0], r[1])[0]), r[2], r[3]
                fit = room.widest(p, q, need_at(p, s))
                if fit is None:
                    continue
            found.append((p, q, fit, s, w, hole))
            if fit[2] >= PREFER_MM:
                break
        if found:
            p, q, fit, s, w, hole = max(found, key=lambda k: (min(PREFER_MM, k[2][2]), -abs(k[1])))
            return done(p, q, fit, s, w, "along", hole_clear_mm=None if hole is None else round(hole, 1))
    if not blind:                                                  # 3. sideways
        for k in range(1, int(SHIFT_MAX_MM / RES) + 1):
            tries = [(room.widest(x, 0.0, need_at(x, s0)), x) for x in (k * RES, -k * RES)]
            tries = [t for t in tries if t[0]]
            if tries:
                fit, x = max(tries, key=lambda t: t[0][2])
                return done(x, 0.0, fit, s0, start.get("width_mm"), "shift", hole_clear_mm=None)
    mid = (s0[0] + s0[1]) / 2.0                                    # 4. no: said for the start point, at its best place across the tool
    at = max(-SHIFT_MAX_MM, min(SHIFT_MAX_MM, mid))
    out = _why_not(room, frame, at, 0.0, s0, min(STROKE, need_at(at, s0)), jaw_deg, span_mm=round(s0[1] - s0[0], 1), how="none")
    if out["sentence"] == NO_POINT and s0[1] - s0[0] + 2 * SIDE_ROOM_MM <= STROKE:
        out["reason"] = "the class rules allow no point here" if blind else "an open finger would land on the tool itself (%.0f mm over the pads, off the point's middle)" % (s0[1] - s0[0])
    out.update(u=float(start["u"]), v=float(start["v"]), width_mm=start.get("width_mm"))
    if note:
        out["reason"] += "; " + note
    return out


def fit_release(xy_mm, width_mm, held_pos, others, T, intr, z_mm, jaw_deg, walls=None, keepout=None):
    """Contract section 5: how far to open to let a held tool go at xy_mm. Never narrower than the tool (its mask can be wider than where it is held:
    a cup) and always wider than the fingers stand now."""
    T = np.asarray(T, float)
    neigh, bad = _neighbours(None, others)
    frame = _Frame(np.asarray(xy_mm, float), jaw_deg, T, intr, z_mm)
    edge = STROKE / 2 + FINGER_T + 10.0
    frame.window(-edge, edge, -20.0, 20.0)
    room = _Room(frame, neigh, walls, keepout)
    held = open_mm(held_pos) if held_pos is not None else 0.0
    base = max(held, float(width_mm or 0.0))
    need = min(STROKE, base + RELEASE_MIN_MM)
    fit = room.widest(0.0, 0.0, need, min(STROKE, max(RELEASE_OPEN_MM, base + RELEASE_ROOM_MM)))
    note = "%d detection(s) without a usable mask not checked" % bad if bad else ""
    if fit is None:
        out = _why_not(room, frame, 0.0, 0.0, (-base / 2, base / 2), need, jaw_deg)
    else:
        out = _result(frame, 0.0, 0.0, fit[0], fit[1], fit[2], jaw_deg, reason=note)
        if held_pos is not None and fit[0] >= held_pos:
            out.update(ok=False, sentence=TOO_CLOSE, reason="the fingers stand fully open already (position %s)" % held_pos)
    out["width_mm"] = width_mm
    return out
