"""grasp_point.py - the class-specific grasp POINT for the ring tools (scissors_small, scissors_large). PC only, pure geometry; nothing
here touches the robot, the calibration or the gripper orientation.

WHY IT EXISTS.  grasp.grasp_point() is class-blind: it takes the mask pixel closest to the mask centroid (then centres it between the two
mask edges along the jaw line).  For a ring tool that is wrong in two ways:
  1. A YOLO mask is a FILLED blob: the two finger-ring holes (and the V-shaped gap between the shanks of an open pair) are "tool".  The
     centroid of such a blob lies in a hole / in the gap, i.e. in AIR, and the rule then snaps to the nearest mask pixel - a ring wall.
  2. Nothing looks at what the two finger pads will touch.  A pad is 22 mm wide; at a point near the rings, one pad lands on a ring wall,
     the other on the shank, the tool twists and slides.
So here the holes are found again from the colour picture (table colour inside the mask), and the point is chosen so that BOTH pads
close on solid metal with nothing else (ring, hole, another tool) inside the strip they sweep.

THE MODEL (all numbers are ASSUMED Robotiq 2F-85 catalogue values - not measured on this robot; change the constants after measuring):
  PAD_WIDTH_MM  22   width of one finger pad (along the pad, i.e. across the closing direction)
  OPENING_MM    85   stroke of the open gripper ("open 3" is taken as fully open; the real opening at position 3 is NOT verified)
  OPEN_CLEAR_MM  5   room kept free on each side of the open gripper (so the usable room between the pads is 75 mm)
The finger THICKNESS (how far the finger body reaches outwards from the pad) is unknown and is not used.

THE RULE (select()):
  - long axis, ring end (where the ring holes are) and blade end, from the SHAPE first (the clearly wider end, checked against
    the tool's template, ring_templates.py); ring holes seen in the picture confirm it. Holes and shape contradict each other, or neither is
    clear: the end is NOT known ("end_known" False) and the point must then be safe for both ends
  - fewer than 2 ring holes seen: the ring zone comes from the template, so the fingers stay as far from the rings as when they are seen
  - pivot: the apex of the V-gap between the shanks if there is one, else 40 % of the length from the ring end (measured on both
    classes; the real screw cannot be seen in the mask)
  - every position along the axis is tried.  The two pads are swept in along the CLOSING direction over the pad width; for each of the
    pad's lines the first thing hit from each side must be the tool's own solid material.  A position is rejected when
        the pads would not both land on the tool (overhang past the tip / another tool in the way)  -> "no_contact" / "blocked"
        the contact surfaces are not flat over the pad width (corner contact, rings, taper)           -> "not_flat"
        the gap between the contacts is not solid (hole, V-gap)                                       -> "hollow"
        a ring hole or the V-gap is closer than HOLE_CLEAR_MM to the pad strip                         -> "hole_near"
        the tool is thinner than MIN_GRIP_MM or wider than the usable room                             -> "thin" / "wide"
  - the best survivor is the one nearest the pivot (stability), with the flattest, most solid, most hole-free contact.
select() returns the point, a quality 0..1, a reject reason ("" when a point was found) and everything the overlay draws.
"""
import math

import numpy as np

from . import ring_templates as RT

HANDLES = ("scissors_small", "scissors_large")
# length of each tool as this pipeline measures it on the saved capture-view pictures (median of clean detections; NOT measured with a ruler)
CLASS_LENGTH_MM = {"scissors_small": 129.0, "scissors_large": 164.0}
LENGTH_TOL = 0.15                # a detection more than 15 % off is cut off, hidden or merged with a neighbour
AXIS_AGREE_DEG = 5.0             # the long axis from the table projection (given) and from the picture must agree this well
ONE_RING_QUALITY = 0.6           # only one finger ring seen: the ring end is less certain
PLATEAU = 0.03                   # quality this close to the best counts as equal: then the point nearest the pivot wins (stable between views)
NEIGHBOUR_MM = 2.0               # room kept to other tools

# ---- the gripper (ASSUMED 2F-85 catalogue values; see above)
PAD_WIDTH_MM = 22.0
OPENING_MM = 85.0
OPEN_CLEAR_MM = 5.0
# ---- the rule
MIN_GRIP_MM = 4.0                # thinner than this between the pads: nothing to hold
FLAT_TOL_MM = 3.0                # the contact surface may deviate this much over the pad width
SOLID_MIN = 0.85                 # share of solid pixels between the two contacts (mean over the pad's lines)
SOLID_LINE_MIN = 0.60            # ... and on the worst line
COVER_MIN = 0.95                 # share of the pad's lines that touch the tool on BOTH sides
NOT_THE_TOOL = 1.0               # an outline this far from the template (ring_templates "fit") is bits of several tools: its holes prove nothing
HOLE_CLEAR_MM = 6.0              # a hole may not come closer than this to the pad strip (position error budget: calibration 2.3 mm, mask 1.5 mm)
TIP_MARGIN_MM = 3.0              # the pad strip ends this far before the tool's end
MAX_TILT_DEG = 10.0              # closing direction vs the perpendicular to the long axis
PIVOT_FRAC = 0.40                # the pivot's distance from the ring end as a share of the length (measured on both classes)
PIVOT_SIGMA_MM = 12.0            # quality falls to 61 % this far from the pivot
STEP_PX = 0.5                    # sampling step along a pad line
# ---- finding the holes in the picture
SEED_DE, GROW_DE = 9.0, 24.0     # CIE-Lab distance to the colour of the table CLOSE BY (brightness evened out): a sure hole pixel / the most that still belongs
LOCAL_MM = 12.0                  # "close by": the table's colour is averaged over about this distance
SHADES = (-10.0, -20.0, 10.0)    # inside a ring the table may be this much darker (shadow) or lighter: looked for only in round, closed holes
WALL_DL = 10.0                   # ... whose rim is at least this much darker or lighter than the hole
MIN_HOLE_MM2 = 12.0
RING_SURE_MM2 = 80.0             # only a ring this big tells which end is which (a shiny spot on the 9 mm blade is smaller)
BLACK = 8.0                      # a table darker than this (of 255): the camera shows nothing
RING_MAX_MM2 = 600.0             # bigger than any finger ring of ours (about 300): the finder has taken metal for table
RING_MIN_MM2 = 40.0              # a hole this big and round is a finger ring; a long thin one is the V-gap between the shanks
RING_ROUND = 0.55                # minor / major axis of a ring hole (measured: rings 0.77-0.99, the V-gap 0.29-0.39)


def handles(class_name):
    return class_name in HANDLES


def obstacles_for(det, dets, ppm=None, grow_mm=NEIGHBOUR_MM):
    """Mask of every OTHER detection (the pads may not touch it), grown by grow_mm (ppm = pixels per mm; None: 3 px); a detection that
    covers the same tool under another class name (overlap > 50 % of the smaller mask) is not an obstacle. None if there is none."""
    grow_px = 3 if ppm is None else max(1, int(round(grow_mm * ppm)))
    own = det.mask
    out = None
    for o in dets:
        m = getattr(o, "mask", None)
        if o is det or m is None or m.shape != own.shape:
            continue
        if int((own & m).sum()) > 0.5 * min(int(own.sum()), int(m.sum())):
            continue
        out = m.copy() if out is None else (out | m)
    if out is None:
        return None
    import cv2
    k = np.ones((2 * grow_px + 1, 2 * grow_px + 1), np.uint8)
    return cv2.dilate(out.astype(np.uint8), k) > 0


def usable_mm():
    return OPENING_MM - 2.0 * OPEN_CLEAR_MM


# ------------------------------------------------------------------------------------------------ holes
def find_holes(mask, image_bgr, ppm, obstacles=None):
    """The holes of a tool whose mask is filled: -> list of {"mask", "area_mm2", "kind" ("ring" / "gap"), "centroid"}; [] if none; None if
    the table colour cannot be estimated (no picture).  A hole is a stretch of the mask that has the colour of the table around the tool."""
    if image_bgr is None:
        return None
    import cv2
    mu = mask.astype(np.uint8)
    k_out = 2 * max(2, int(round(15 * ppm))) + 1
    k_in = 2 * max(1, int(round(3 * ppm))) + 1
    band = (cv2.dilate(mu, np.ones((k_out, k_out), np.uint8)) > 0) & ~(cv2.dilate(mu, np.ones((k_in, k_in), np.uint8)) > 0)
    if obstacles is not None:
        band &= ~(cv2.dilate(obstacles.astype(np.uint8), np.ones((k_in, k_in), np.uint8)) > 0)
    if int(band.sum()) < 200 or float(np.median(image_bgr[band])) < BLACK:
        return None
    ys, xs = np.nonzero(mask)                                    # only the tool's surroundings: faster
    pad = k_out
    y0, y1, x0, x1 = max(0, ys.min() - pad), ys.max() + pad + 1, max(0, xs.min() - pad), xs.max() + pad + 1
    part, inside, near = image_bgr[y0:y1, x0:x1], mask[y0:y1, x0:x1], band[y0:y1, x0:x1]
    diff = _from_table(part, near, ppm)
    out = _holes_at(diff, inside, ppm)
    for shade in SHADES:                                         # a ring whose inside is in shadow, or lit differently
        d = diff.copy()
        d[..., 0] -= shade
        for h in _holes_at(d, inside, ppm):
            if h["kind"] != "ring" or not RING_SURE_MM2 <= h["area_mm2"] <= RING_MAX_MM2 or any((h["mask"] & o["mask"]).any() for o in out if o["kind"] == "ring"):
                continue
            grown = cv2.dilate(h["mask"].astype(np.uint8), np.ones((2 * max(1, int(round(1.5 * ppm))) + 1,) * 2, np.uint8)) > 0
            rim = grown & ~h["mask"]
            if (rim & ~inside).any() or abs(float(np.median(d[..., 0][rim]) - np.median(d[..., 0][h["mask"]]))) < WALL_DL:
                continue                                         # open to the outside, or no rim: not a hole
            out.append(h)
    for h in out:
        full = np.zeros(mask.shape, bool)
        full[y0:y1, x0:x1] = h["mask"]
        h["mask"] = full
        h["centroid"] = [h["centroid"][0] + float(x0), h["centroid"][1] + float(y0)]
    return out


def _from_table(bgr, near, ppm):
    """The picture as the Lab difference to the table CLOSE BY (near: pixels that are table), brightness evened out, so that a dim picture, a warmer
    lamp or a shadow across the tool changes little."""
    import cv2
    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    k = 0.25                                                     # the table changes slowly: worked out on a small picture
    small = cv2.resize(lab, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    w = (cv2.resize(near.astype(np.float32), (small.shape[1], small.shape[0]), interpolation=cv2.INTER_AREA) > 0.99).astype(np.float32)
    if w.sum() < 10:
        return lab - np.median(lab[near], axis=0)
    blur = lambda a: cv2.GaussianBlur(a, (0, 0), LOCAL_MM * ppm * k, borderType=cv2.BORDER_CONSTANT)          # noqa: E731
    med = np.median(small[w > 0], axis=0)
    for _ in range(2):                                           # the second time without what is not table (marks, edges)
        n = blur(w) + 1e-4
        bg = (blur(small * w[..., None]) + 1e-4 * med) / n[..., None]
        w = w * (np.linalg.norm(small - bg, axis=2) < 15.0)
    bg = cv2.resize(bg, (lab.shape[1], lab.shape[0]), interpolation=cv2.INTER_LINEAR)
    gain = np.clip(128.0 / np.maximum(bg[..., :1], 1.0), 0.6, 2.5)
    return (lab - bg) * gain


def _holes_at(diff, mask, ppm):
    """The stretches of the mask that look like the table next to it (diff: _from_table)."""
    import cv2
    de = np.linalg.norm(diff, axis=2)
    seed = cv2.morphologyEx((mask & (de < SEED_DE)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    n, lbl, st, _ = cv2.connectedComponentsWithStats(seed.astype(np.uint8), connectivity=4)
    min_px = MIN_HOLE_MM2 * ppm * ppm
    seeds = np.zeros(mask.shape, bool)
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] >= min_px:
            seeds |= lbl == i
    if not seeds.any():
        return []
    reach = max(2, int(round(2.5 * ppm)))                        # the dark rim of the hole is not table-coloured: grow over it, a little
    grown = cv2.dilate(seeds.astype(np.uint8), np.ones((2 * reach + 1, 2 * reach + 1), np.uint8)) > 0
    allowed = mask & (de < GROW_DE) & grown
    n, lbl, st, cen = cv2.connectedComponentsWithStats((allowed | seeds).astype(np.uint8), connectivity=4)
    out = []
    for i in range(1, n):
        area_mm2 = st[i, cv2.CC_STAT_AREA] / (ppm * ppm)
        if area_mm2 < MIN_HOLE_MM2:
            continue
        m = lbl == i
        ys, xs = np.nonzero(m)
        ev = np.linalg.eigvalsh(np.cov(np.stack([xs, ys]).astype(float)))
        round_ = math.sqrt(max(ev[0], 1e-9) / max(ev[1], 1e-9))
        kind = "ring" if (area_mm2 >= RING_MIN_MM2 and round_ >= RING_ROUND) else "gap"
        out.append({"mask": m, "area_mm2": float(area_mm2), "kind": kind, "centroid": [float(cen[i][0]), float(cen[i][1])],
                    "roundness": float(round_)})
    return out


# ------------------------------------------------------------------------------------------------ the tool's own frame
def _frame(name, mask, holes, ppm, axis_px=None):
    """Long axis a (unit, from the ring end towards the blade tip), its normal b, the centre c, the lengths in mm and which end has the rings.
    The shape comes first; ring holes confirm it; both rings seen at one end decide when the shape is not clear. They contradict each other, or neither is clear:
    "known" False (a then points either way). -> dict, or {"error": text}."""
    ys, xs = np.nonzero(mask)
    if xs.size < 200:
        return {"error": "mask too small"}
    pts = np.stack([xs, ys], axis=1).astype(float)
    c = pts.mean(axis=0)
    ev, V = np.linalg.eigh(np.cov((pts - c).T))
    a = V[:, 1]
    elong = math.sqrt(max(ev[1], 1e-9) / max(ev[0], 1e-9))
    if elong < 1.6:
        return {"error": "no long axis (elongation %.1f)" % elong}
    if axis_px is not None:                       # ONE long axis for the grasp point and the orientation (projected from the table)
        g = np.array([float(axis_px[0]), float(axis_px[1])])
        g /= max(float(np.hypot(*g)), 1e-9)
        off = math.degrees(math.acos(min(1.0, abs(float(g @ a)))))
        if off > AXIS_AGREE_DEG:
            return {"error": "the long axis is ambiguous (two measurements differ by %.0f deg)" % off}
        a = g if float(g @ a) >= 0 else -g
    s = (pts - c) @ a
    b = np.array([-a[1], a[0]])
    t = (pts - c) @ b
    side, shape = RT.end_by_shape(name, s, t, ppm)                # -1: the rings are at the small s, +1: at the large s, 0: not clear
    lo, hi = float(s.min()), float(s.max())
    tpl = RT.get(name)
    reach = (tpl["ring_zone"][1] if tpl and tpl.get("ring_zone") else 0.35 * (hi - lo) / ppm) * ppm
    at = {-1: [], 1: []}                                          # the ring holes at each end; a round spot in the middle is no finger ring
    for h in holes or []:
        if h["kind"] == "ring" and RING_SURE_MM2 <= h["area_mm2"] <= RING_MAX_MM2:
            hy, hx = np.nonzero(h["mask"])
            sh = (np.stack([hx, hy], axis=1) - c) @ a             # ALL of it lies in the ring zone, else it is (also) metal
            if sh.max() - lo <= reach + 4.0 * ppm:
                at[-1].append(h)
            elif hi - sh.min() <= reach + 4.0 * ppm:
                at[1].append(h)
    how = ""
    if side:
        if len(at[side]) > len(at[-side]):
            how = "both"
        elif not at[side] and not at[-side]:
            how = "shape"
        else:
            side = 0                                              # the holes say the other end: never a guess
    elif sorted((len(at[-1]), len(at[1])))[0] == 0 and len(at[-1]) + len(at[1]) >= 2 and (shape["fit"] or 0.0) <= NOT_THE_TOOL:      # (one ring alone was wrong in 1 of 8 such saved pictures)
        side, how = (-1 if at[-1] else 1), "holes"
    rings = sorted(at[side], key=lambda h: -h["area_mm2"])[:2] if side else []
    if side > 0:                                                  # make a point from the ring end to the tip
        a, s = -a, -s
    b = np.array([-a[1], a[0]])
    s0 = float(s.min())
    return {"a": a, "b": b, "c": c, "s0": s0, "L_mm": float((s.max() - s0) / ppm), "how": how, "known": bool(side), "elongation": float(elong),
            "rings": len(rings), "ring_holes": rings, "shape": shape}


def _pivot(fr, holes, ppm):
    """(pivot position in mm from the ring end, how it was found)."""
    L = fr["L_mm"]
    prior = PIVOT_FRAC * L
    gaps = [h for h in (holes or []) if h["kind"] == "gap"]
    if gaps:
        g = max(gaps, key=lambda h: h["area_mm2"])
        ys, xs = np.nonzero(g["mask"])
        sg = ((np.stack([xs, ys], axis=1) - fr["c"]) @ fr["a"] - fr["s0"]) / ppm
        apex = float(sg.max())
        if abs(apex - prior) <= 0.12 * L:
            return apex, "gap apex"
    return prior, "%.0f %% of the length" % (PIVOT_FRAC * 100)


# ------------------------------------------------------------------------------------------------ one position
def _lookup(arr, x, y):
    h, w = arr.shape
    xi, yi = np.rint(x).astype(int), np.rint(y).astype(int)
    ok = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
    out = np.zeros(x.shape, bool)
    out[ok] = arr[yi[ok], xi[ok]]
    return out


def _contacts(P0, d, e, solid, block, ppm, half_room_px, pad_px):
    """Sweep the two pads in along `d` over the pad width (lines through P0 + e*u, u in the pad). -> dict of the contact geometry."""
    us = np.arange(-pad_px / 2.0, pad_px / 2.0 + 0.5, max(1.0, ppm))            # one line per mm
    qs = np.arange(-half_room_px, half_room_px + STEP_PX, STEP_PX)
    X = P0[0] + e[0] * us[:, None, None] + d[0] * qs[None, None, :]
    Y = P0[1] + e[1] * us[:, None, None] + d[1] * qs[None, None, :]
    X, Y = X[:, 0, :], Y[:, 0, :]
    sol = _lookup(solid, X, Y)
    blk = _lookup(block, X, Y) if block is not None else np.zeros_like(sol)
    anyhit = sol | blk
    has = anyhit.any(axis=1)
    last = qs.size - 1 - np.argmax(anyhit[:, ::-1], axis=1)                      # first thing hit from the + side
    first = np.argmax(anyhit, axis=1)                                            # ... and from the - side
    ok_both = has & (last > first)
    res = {"lines": int(us.size), "cover": float(ok_both.mean())}
    if not ok_both.any():
        res["fail"] = "no_contact"
        return res
    idx = np.arange(us.size)
    blocked = ok_both & (~sol[idx, last] | ~sol[idx, first])
    if blocked.any():
        res["fail"] = "blocked"
        return res
    qp, qm = qs[last][ok_both], qs[first][ok_both]
    res.update(q_plus=qs[last], q_minus=qs[first], valid=ok_both, us=us)
    res["spread_mm"] = float(max(np.ptp(qp), np.ptp(qm)) / ppm)
    res["h_mm"] = float(np.mean(qp - qm) / ppm)
    cs = np.cumsum(sol, axis=1)
    frac = []
    for j in np.nonzero(ok_both)[0]:
        n_in = last[j] - first[j] + 1
        frac.append((cs[j, last[j]] - (cs[j, first[j] - 1] if first[j] > 0 else 0)) / max(1, n_in))
    res["solid_mean"], res["solid_min"] = float(np.mean(frac)), float(np.min(frac))
    res["q_mid"] = float(np.mean((qp + qm) / 2.0))
    return res


def _judge(P0, ctx):
    """One position: -> (why it is rejected or None, contact geometry, clearance to the nearest hole in mm, the chord's middle point)."""
    d, e, ppm = ctx["d"], ctx["e"], ctx["ppm"]
    r = _contacts(P0, d, e, ctx["solid"], ctx["block"], ppm, ctx["room_px"], ctx["pad_px"])
    why = None
    if "fail" in r:
        why = r["fail"]
    elif r["h_mm"] < MIN_GRIP_MM:
        why = "thin"
    elif r["h_mm"] > usable_mm():
        why = "wide"
    elif r["cover"] < COVER_MIN:
        why = "no_contact"
    elif r["spread_mm"] > FLAT_TOL_MM:
        why = "not_flat"
    elif r["solid_mean"] < SOLID_MIN or r["solid_min"] < SOLID_LINE_MIN:
        why = "hollow"
    if "q_mid" not in r:
        return why, r, None, None
    Pc = P0 + d * r["q_mid"]
    hp = ctx["hp"]
    hole_clear = 99.0
    if hp.size:
        eps = np.abs((hp - Pc) @ e)
        sel = np.abs((hp - Pc) @ d) <= ctx["room_px"]
        if sel.any():
            hole_clear = float((eps[sel].min() - ctx["pad_px"] / 2.0) / ppm)
    if why is None and hole_clear < HOLE_CLEAR_MM:
        why = "hole_near"
    if why is None and ctx["zone"] is not None:
        along = float(((P0 - ctx["c"]) @ ctx["a"] - ctx["s0"]) / ppm)
        if not ctx["zone"][0] <= along <= ctx["zone"][1]:
            why = "off_zone"
    return why, r, hole_clear, Pc


# ------------------------------------------------------------------------------------------------ the selection
def _r1(p):
    return [round(float(p[0]), 1), round(float(p[1]), 1)]


def largest_blob(mask):
    """The biggest connected piece of a mask (a detection sometimes carries stray fragments of a neighbour)."""
    import cv2
    n, lbl, st, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if n <= 2:
        return mask
    return lbl == 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))


def _prepare(class_name, mask, image_bgr, closing_px, ppm, obstacles, out, axis_px=None):
    """Everything select() and check_point() share: holes, the tool's frame, pivot, closing direction, solid material.
    -> context dict, or None with out["reject"] set."""
    dbg = out["debug"]
    mask = largest_blob(mask) if mask.any() else mask
    if class_name not in HANDLES:
        out["reject"] = "class %s is not handled here" % class_name
        return None
    holes = find_holes(mask, image_bgr, ppm, obstacles)
    out["holes_found"] = None if holes is None else len(holes)
    if holes is None:
        out["reject"] = "no colour picture (or no table around the tool) to find the ring holes: a ring tool is not grasped blind"
        return None
    fr = _frame(class_name, mask, holes, ppm, axis_px)
    if "error" in fr:
        out["reject"] = fr["error"]
        return None
    a, b, c, s0, L = fr["a"], fr["b"], fr["c"], fr["s0"], fr["L_mm"]
    out["end_known"], tpl = fr["known"], RT.get(class_name)
    if tpl is None and not fr["rings"]:
        out["reject"] = "ring end not reliable: no finger-ring holes seen and no template of the %s (tool_templates.json)" % class_name
        return None
    want = CLASS_LENGTH_MM.get(class_name)
    if want and abs(L - want) > LENGTH_TOL * want:
        out["reject"] = "the %s measures %.0f mm instead of about %.0f: cut off, hidden or merged with another tool" % (class_name, L, want)
        return None
    tip, ring = c + a * (s0 + L * ppm), c + a * s0
    holes = _real_holes(fr, holes, mask, tpl, ppm)
    piv_mm, piv_how = _pivot(fr, holes, ppm) if fr["known"] else (L / 2.0, "the middle: the ring end is not known")
    pivot = c + a * (s0 + piv_mm * ppm)
    dbg.update(axis=[_r1(ring), _r1(tip)], ring_end=_r1(ring) if fr["known"] else None, blade_end=_r1(tip) if fr["known"] else None, pivot=_r1(pivot), pivot_how=piv_how, length_mm=round(L, 1),
               ends_from=fr["how"], rings_seen=fr["rings"], shape=fr["shape"], holes=[{"kind": h["kind"], "area_mm2": round(h["area_mm2"]), "centroid": _r1(h["centroid"])} for h in (holes or [])])
    if closing_px is None:
        d = b.copy()
    else:
        d = np.array([float(closing_px[0]), float(closing_px[1])])
        d /= max(float(np.hypot(*d)), 1e-9)
    e = np.array([-d[1], d[0]])
    out["tilt_deg"] = round(math.degrees(math.acos(min(1.0, abs(float(d @ b))))), 1)
    dbg["closing"] = [round(float(d[0]), 4), round(float(d[1]), 4)]
    solid, hole_any = mask.copy(), np.zeros(mask.shape, bool)
    for h in holes or []:
        solid &= ~h["mask"]
        hole_any |= h["mask"]
    ys, xs = np.nonzero(solid)
    if xs.size < 200:
        out["reject"] = "nothing solid is left in the mask once the holes are taken out (the tool has the colour of the table?)"
        return None
    sp = np.stack([xs, ys], axis=1).astype(float)
    import cv2                                                    # two pixels (1.5 mm) more: in other light the seen edge of a hole is that far off
    hy, hx = np.nonzero(cv2.dilate(hole_any.astype(np.uint8), np.ones((5, 5), np.uint8)))
    hp = np.stack([hx, hy], axis=1).astype(float)
    zone = None
    if tpl is not None and fr["rings"] == 2 and tpl.get("gap_zone") and not any(h["kind"] == "gap" for h in holes):       # only the V is not seen
        hp = np.concatenate([hp, _template_holes(fr, holes, dict(tpl, ring_zone=None), ppm)])
        dbg["zones_from"] = "template (the V)"
    if fr["rings"] < 2 and tpl is not None:                       # the rings are not (all) seen: they are where the template has them
        hp = np.concatenate([hp, _template_holes(fr, holes, tpl, ppm)])
        zone = tpl["grasp_zone"] if fr["known"] else None
        dbg["zones_from"] = "template"
    return {"known": fr["known"], "zone": zone, "rings": fr["rings"], "d": d, "e": e, "a": a, "b": b, "c": c, "s0": s0, "L": L, "piv_mm": piv_mm, "ppm": ppm, "holes": holes, "hole_any": hole_any,
            "solid": solid, "block": None if obstacles is None else (obstacles & ~mask),
            "hp": hp, "s_all": ((sp - c) @ a - s0) / ppm, "t_all": (sp - c) @ b,
            "room_px": usable_mm() / 2.0 * ppm + 8 * ppm, "pad_px": PAD_WIDTH_MM * ppm}


def _real_holes(fr, holes, mask, tpl, ppm):
    """The holes without what is metal: beyond the rings and the V, where the outline is no wider than the closed tool, there is no air - what looks like
    the table there is a shiny or badly lit blade. End not known: only what lies in the ring zone of either end can be a hole."""
    if tpl is None:
        return holes
    ring, gap, L = tpl["ring_zone"][1] + 4.0, tpl.get("gap_zone"), fr["L_mm"]
    ys, xs = np.nonzero(mask)
    p = np.stack([xs, ys], axis=1) - fr["c"]
    s, t = (p @ fr["a"] - fr["s0"]) / ppm, p @ fr["b"] / ppm
    k = np.clip(s.astype(int), 0, int(L))                         # 1 mm slices of the tool
    lo, hi = np.full(int(L) + 1, np.inf), np.full(int(L) + 1, -np.inf)
    np.minimum.at(lo, k, t)
    np.maximum.at(hi, k, t)
    at = np.arange(int(L) + 1) + 0.5
    want = np.array(tpl["widths_mm"], float)[np.clip((at / L * RT.BINS).astype(int), 0, RT.BINS - 1)]
    if fr["known"]:
        metal = (at > (gap[1] + 8.0 if gap else ring)) & (at < L - 15.0) & (hi - lo <= want + 3.0)     # (the last bit of the large scissors is an open loop)
    else:
        metal = (at > ring) & (at < L - ring)
    if not metal.any():
        return holes
    out = []
    for h in holes:
        hy, hx = np.nonzero(h["mask"])
        sh = ((np.stack([hx, hy], axis=1) - fr["c"]) @ fr["a"] - fr["s0"]) / ppm
        air = ~metal[np.clip(sh.astype(int), 0, int(L))]
        if air.all():
            out.append(h)
        elif air.sum() / (ppm * ppm) >= MIN_HOLE_MM2:
            m = np.zeros(mask.shape, bool)
            m[hy[air], hx[air]] = True
            out.append(dict(h, mask=m, area_mm2=float(air.sum() / (ppm * ppm)), centroid=[float(hx[air].mean()), float(hy[air].mean())]))
    return out


def _template_holes(fr, holes, tpl, ppm):
    """Points (px) all over the ring zone, and the V between the shanks when it is not seen; at BOTH ends when the ring end is not known."""
    half = max(tpl["widths_mm"]) / 2.0
    zones = [z for z in (tpl.get("ring_zone"), None if fr["known"] and any(h["kind"] == "gap" for h in holes) else tpl.get("gap_zone")) if z]
    s, t = [], []
    for z0, z1 in zones:
        S, T = np.meshgrid(np.r_[np.arange(z0, z1, 1.0), z1], np.arange(-half, half + 1.0, 2.0))
        s.append(S.ravel())
        t.append(T.ravel())
        if not fr["known"]:
            s.append(fr["L_mm"] - S.ravel())
            t.append(T.ravel())
    if not s:
        return np.zeros((0, 2))
    s, t = np.concatenate(s) * ppm + fr["s0"], np.concatenate(t) * ppm
    return fr["c"] + s[:, None] * fr["a"] + t[:, None] * fr["b"]


def _pads(Pc, d, e, ppm, qp, qm):
    """Fingertip boxes (drawn: pad width x 8 mm, the real finger thickness is unknown) at contact distances qp / qm (px along d from Pc)."""
    half = e * (PAD_WIDTH_MM / 2.0 * ppm)
    thick = d * (8.0 * ppm)
    cp, cm = Pc + d * qp, Pc + d * qm
    boxes = [[(cp - half), (cp + half), (cp + half + thick), (cp - half + thick)], [(cm - half), (cm + half), (cm + half - thick), (cm - half - thick)]]
    return [_r1(cp), _r1(cm)], [[_r1(v) for v in b] for b in boxes]


def select(class_name, mask, image_bgr, closing_px, ppm, obstacles=None, old_point=None, axis_px=None):
    """The grasp point of a ring tool.

    mask      bool H x W, the detection's (filled) mask          image_bgr  the colour picture (finds the holes); None -> weaker rule
    closing_px (du, dv) unit vector in the picture: the direction the fingers move along (None: perpendicular to the long axis)
    ppm       pixels per mm at the tool                           obstacles  bool H x W, the OTHER tools' masks (the pads may not touch them)
    old_point (u, v) of the point grasp.grasp_point chose (only carried through for the overlay)
    axis_px   (du, dv) the tool's long axis as measured on the table (grasp_orientation): used instead of the picture's own, which must agree

    -> dict: ok, u, v, quality (0..1), reject ("" if ok), width_mm (between the pads), end_known (False: the point is near the middle and safe
    whichever end has the rings; look again before putting it down), plus the overlay's data under "debug"."""
    out = {"ok": False, "class": class_name, "u": None, "v": None, "quality": 0.0, "reject": "", "width_mm": None, "end_known": False,
           "assumed": {"pad_width_mm": PAD_WIDTH_MM, "opening_mm": OPENING_MM, "open_clear_mm": OPEN_CLEAR_MM,
                       "source": "Robotiq 2F-85 catalogue values, NOT measured on this robot"}}
    out["debug"] = dbg = {"old": None if old_point is None else _r1(old_point)}
    ctx = _prepare(class_name, mask, image_bgr, closing_px, ppm, obstacles, out, axis_px)
    if ctx is None:
        return out
    d, e, a, b, c, s0, L, piv_mm = ctx["d"], ctx["e"], ctx["a"], ctx["b"], ctx["c"], ctx["s0"], ctx["L"], ctx["piv_mm"]
    if out["tilt_deg"] > MAX_TILT_DEG:
        out["reject"] = ("closing direction is %.0f deg off the perpendicular to the %s's long axis (limit %.0f): the fingers would close "
                         "along / diagonally to it - the gripper has to be turned (orientation is not decided here)"
                         % (out["tilt_deg"], class_name, MAX_TILT_DEG))
        return out
    s_all, t_all = ctx["s_all"], ctx["t_all"]
    com_mm = float(s_all.mean())
    cands, fails = [], {}
    for sc in np.arange(PAD_WIDTH_MM / 2.0, L - PAD_WIDTH_MM / 2.0 - TIP_MARGIN_MM + 1e-6, 1.0):
        near = np.abs(s_all - sc) <= 3.0
        if near.sum() < 5:
            continue
        t0 = float((t_all[near].min() + t_all[near].max()) / 2.0)
        P0 = c + a * (s0 + sc * ctx["ppm"]) + b * t0
        why, r, hole_clear, Pc = _judge(P0, ctx)
        if why is not None:
            fails[why] = fails.get(why, 0) + 1
            continue
        q_flat = max(0.0, 1.0 - r["spread_mm"] / FLAT_TOL_MM)
        q_solid = max(0.0, min(1.0, (r["solid_mean"] - SOLID_MIN) / (1.0 - SOLID_MIN)))
        q_hole = max(0.0, min(1.0, (hole_clear - HOLE_CLEAR_MM) / 10.0))
        q_piv = math.exp(-0.5 * ((sc - piv_mm) / PIVOT_SIGMA_MM) ** 2)
        q_com = math.exp(-0.5 * ((sc - com_mm) / 30.0) ** 2)
        q = 0.45 * (q_flat + q_solid + q_hole) / 3.0 + 0.40 * q_piv + 0.15 * q_com
        cands.append({"sc": sc, "q": q, "Pc": Pc, "r": r, "hole_clear": hole_clear, "parts": [q_flat, q_solid, q_hole, q_piv, q_com]})
    dbg["candidates_tried"] = int(sum(fails.values()) + len(cands))
    dbg["rejected_by"] = dict(sorted(fails.items(), key=lambda kv: -kv[1]))
    if not cands and not ctx["known"]:
        out["reject"] = "ring end not clear, and no point along the %s is safe for both ends" % class_name
        return out
    if not cands:
        top = ", ".join("%s (%d)" % kv for kv in sorted(fails.items(), key=lambda kv: -kv[1])[:3])
        out["reject"] = ("no safe grasp on the %s: all %d positions along it fail - %s. %s" % (
            class_name, dbg["candidates_tried"], top or "nothing to try", _words(fails)))
        return out
    top = max(k["q"] for k in cands)
    best = min((k for k in cands if k["q"] >= top - PLATEAU), key=lambda k: (abs(k["sc"] - piv_mm), -k["q"]))
    Pc, r = best["Pc"], best["r"]
    ppm = ctx["ppm"]
    u0 = int(np.argmin(np.abs(r["us"])))
    quality = float(best["q"]) * (1.0 if ctx["rings"] == 2 else ONE_RING_QUALITY)
    out.update(ok=True, u=float(Pc[0]), v=float(Pc[1]), quality=round(quality, 3), width_mm=round(r["h_mm"], 1),
               along_mm=round(best["sc"], 1), pivot_offset_mm=round(best["sc"] - piv_mm, 1), spread_mm=round(r["spread_mm"], 2),
               solid=round(r["solid_mean"], 3), hole_clear_mm=round(best["hole_clear"], 1), com_offset_mm=round(best["sc"] - com_mm, 1))
    contacts, pads = _pads(Pc, d, e, ppm, float(r["q_plus"][u0]) - r["q_mid"], float(r["q_minus"][u0]) - r["q_mid"])
    dbg.update(point=_r1(Pc), contacts=contacts, pads=pads,
               closing_line=[(Pc - d * (OPENING_MM / 2.0 * ppm)).round(1).tolist(), (Pc + d * (OPENING_MM / 2.0 * ppm)).round(1).tolist()],
               parts=dict(zip(("flat", "solid", "hole_clear", "pivot", "com"), [round(x, 2) for x in best["parts"]])))
    return out


def check_point(class_name, mask, image_bgr, closing_px, ppm, point, obstacles=None):
    """Judge ANY point (e.g. the one the old rule chose) with the same pad model, closing direction as given (None: perpendicular).
    -> {"ok", "reject" (the first failing test, "" if none), "on_hole", "hole_clear_mm", "spread_mm", "solid", "width_mm", "along_mm"}"""
    out = {"ok": False, "class": class_name, "reject": "", "end_known": False, "debug": {}}
    ctx = _prepare(class_name, mask, image_bgr, closing_px, ppm, obstacles, out)
    if ctx is None:
        return out
    pt = np.array([float(point[0]), float(point[1])])
    along = float(((pt - ctx["c"]) @ ctx["a"] - ctx["s0"]) / ppm)
    h, w = mask.shape
    iu, iv = int(round(pt[0])), int(round(pt[1]))
    inside = 0 <= iv < h and 0 <= iu < w
    out.update(along_mm=round(along, 1), pivot_offset_mm=round(along - ctx["piv_mm"], 1),
               in_mask=bool(inside and mask[iv, iu]), on_hole=bool(inside and ctx["hole_any"][iv, iu]),
               on_solid=bool(inside and ctx["solid"][iv, iu]))
    why, r, hole_clear, _Pc = _judge(pt, ctx)
    if why is None and out["tilt_deg"] > MAX_TILT_DEG:
        why = "tilt"
    if "q_plus" in r:                                               # the pads where the contact would really be
        u0 = int(np.argmin(np.abs(r["us"])))
        contacts, pads = _pads(pt + ctx["d"] * r["q_mid"], ctx["d"], ctx["e"], ppm, float(r["q_plus"][u0]) - r["q_mid"], float(r["q_minus"][u0]) - r["q_mid"])
        out["debug"].update(point=_r1(pt + ctx["d"] * r["q_mid"]), contacts=contacts, pads=pads)
    else:                                                           # no contact found: show the pads 5 mm from the point, only to show WHERE
        contacts, pads = _pads(pt, ctx["d"], ctx["e"], ppm, 5.0 * ppm, -5.0 * ppm)
        out["debug"].update(point=_r1(pt), pads=pads)
    out["debug"]["closing_line"] = [(pt - ctx["d"] * (OPENING_MM / 2.0 * ppm)).round(1).tolist(), (pt + ctx["d"] * (OPENING_MM / 2.0 * ppm)).round(1).tolist()]
    out.update(ok=why is None, reject=why or "", hole_clear_mm=None if hole_clear is None else round(hole_clear, 1),
               spread_mm=round(r["spread_mm"], 2) if "spread_mm" in r else None, solid=round(r["solid_mean"], 3) if "solid_mean" in r else None,
               width_mm=round(r["h_mm"], 1) if "h_mm" in r else None)
    return out


def which_end(name, mask, color=None, axis_px=None, ppm=None):
    """Which end of a tool with finger rings has them, in any picture (also when it hangs from the fingers).
    ppm None: the scale is taken from the tool's known length, so a cut-off tool is not noticed by its length; the shape alone then counts only when
    the mask ends inside the picture. -> {"known", "ring_px", "tip_px" (middles of the two ends, None when not known), "by": "shape"/"holes"/"both"/""}"""
    no = {"known": False, "ring_px": None, "tip_px": None, "by": ""}
    tpl = RT.get(name)
    if not isinstance(mask, np.ndarray) or mask.ndim != 2 or not mask.any() or not (tpl or {}).get("ring_zone"):
        return no
    mask = largest_blob(mask > 0)
    ys, xs = np.nonzero(mask)
    pts = np.stack([xs, ys], axis=1).astype(float)
    pts -= pts.mean(axis=0)
    long_px = float(np.ptp(pts @ np.linalg.eigh(np.cov(pts.T))[1][:, 1])) if xs.size > 2 else 0.0
    scale = ppm or long_px / tpl["length_mm"]
    if scale < 0.3:
        return no
    fr = _frame(name, mask, find_holes(mask, color, scale) or [], scale, axis_px)
    if "error" in fr or not fr["known"]:
        return no
    h, w = mask.shape
    whole = xs.min() > 1 and ys.min() > 1 and xs.max() < w - 2 and ys.max() < h - 2 and abs(fr["L_mm"] - tpl["length_mm"]) <= LENGTH_TOL * tpl["length_mm"]
    if not whole and fr["rings"] < 2:
        return no
    ring = fr["c"] + fr["a"] * fr["s0"]
    return {"known": True, "ring_px": _r1(ring), "tip_px": _r1(ring + fr["a"] * fr["L_mm"] * scale), "by": fr["how"]}


def ring_points(name, mask, color, ppm, axis_px=None):
    """For a tool with finger rings but no rule of its own here ("scissors"): the pixels (n x 2) the finger pads must stay HOLE_CLEAR_MM away from. The
    ring holes that are seen, and the template's ring zone when fewer than two are (at both ends when the end is not clear).
    None: not known (no picture, no axis) - then no other point along the tool may be chosen."""
    holes = find_holes(mask, color, ppm)
    if holes is None:
        return None
    pts = [np.argwhere(h["mask"])[:, ::-1].astype(float) for h in holes if h["kind"] == "ring"]
    tpl, fr = RT.get(name), _frame(name, mask, holes, ppm, axis_px)
    if "error" in fr:
        return None
    if fr["rings"] < 2:
        if not (tpl or {}).get("ring_zone"):
            return np.concatenate(pts) if pts else None
        pts.append(_template_holes(fr, holes, dict(tpl, gap_zone=None), ppm))
    return np.concatenate(pts)


def _words(fails):
    mean = {"hole_near": "a ring hole / the gap between the shanks is inside or next to the pad strip",
            "not_flat": "the pads would not lie flat on the edges (taper, rings, corner contact)",
            "hollow": "there is air between the two contacts", "no_contact": "the pad strip leaves the tool",
            "blocked": "another tool is in the way", "off_zone": "outside the good stretch of this tool", "thin": "the tool is too thin to hold", "wide": "the tool is wider than the open gripper"}
    if not fails:
        return ""
    k = max(fails.items(), key=lambda kv: kv[1])[0]
    return "Main cause: %s." % mean.get(k, k)


# ------------------------------------------------------------------------------------------------ the picture
def draw_overlay(image_bgr, result, old_point=None, title=None, scale=3, crop=None):
    """BGR picture with the debug layer drawn: the mask's outline is NOT drawn here (pass an image that already has it).
    Colours: old point = red ring, new point = green cross, pivot = magenta, ring end = orange, blade end = cyan, fingertips = green boxes,
    closing line = white, expected contact points = yellow dots.  crop = (x0, y0, x1, y1) in picture pixels."""
    import cv2
    img = image_bgr.copy()
    x0, y0 = 0, 0
    if crop is not None:
        x0, y0, x1, y1 = [int(v) for v in crop]
        img = img[y0:y1, x0:x1]
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)

    def P(p):
        return (int(round((p[0] - x0) * scale)), int(round((p[1] - y0) * scale)))
    dbg = result.get("debug", {})
    op = old_point if old_point is not None else dbg.get("old")
    if dbg.get("axis"):
        cv2.line(img, P(dbg["axis"][0]), P(dbg["axis"][1]), (200, 200, 200), 1, cv2.LINE_AA)
    if dbg.get("ring_end"):
        cv2.circle(img, P(dbg["ring_end"]), 6, (0, 140, 255), 2, cv2.LINE_AA)
        cv2.circle(img, P(dbg["blade_end"]), 6, (255, 255, 0), 2, cv2.LINE_AA)
    if dbg.get("pivot"):
        cv2.drawMarker(img, P(dbg["pivot"]), (255, 0, 255), cv2.MARKER_DIAMOND, 16, 2, cv2.LINE_AA)
    for h in dbg.get("holes", []):
        cv2.circle(img, P(h["centroid"]), 3, (60, 60, 255) if h["kind"] == "ring" else (255, 120, 60), -1, cv2.LINE_AA)
    if dbg.get("closing_line"):
        cv2.line(img, P(dbg["closing_line"][0]), P(dbg["closing_line"][1]), (255, 255, 255), 1, cv2.LINE_AA)
    for pad in dbg.get("pads", []):
        cv2.polylines(img, [np.array([P(p) for p in pad], np.int32)], True, (0, 220, 0), 2, cv2.LINE_AA)
    for cp in dbg.get("contacts", []):
        cv2.circle(img, P(cp), 4, (0, 230, 255), -1, cv2.LINE_AA)
    if op is not None:
        cv2.circle(img, P(op), 11, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.putText(img, "old", (P(op)[0] + 12, P(op)[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
    if result.get("ok"):
        p = P((result["u"], result["v"]))
        cv2.drawMarker(img, p, (0, 255, 0), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        cv2.putText(img, "new", (p[0] + 12, p[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
    if title:
        cv2.putText(img, title, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img
