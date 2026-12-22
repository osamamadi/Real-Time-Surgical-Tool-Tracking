"""tweezers.py - where to grasp a pair of tweezers: near the JOINED end, never on the open tips (PC only, nothing is sent).

Tweezers are two thin arms joined at one end (the "spring" end) and apart at the other (the tips). From the mask laid on the table plane:

    1. long axis (PCA, base frame); s = position along it, t = across it, both in mm.
    2. for every 1 mm slice: how many separate runs of mask there are across the tool (1 = joined / closed, 2 = two arms with a gap).
       The end where the slices split into 2 runs is the TIPS; the other end is the JOINED end. No split anywhere (closed tweezers, or the
       gap is not visible) = the ends are NOT known: no advice, the usual grasp point stays.
    3. candidates every 2 mm between 12 % and 70 % of the length from the joined end, each scored on
         balance      distance from the middle of the mask's area (the balance point of a uniform tool)        weight 0.40
         pad contact  BOTH pads: each pad is `FINGER_W` wide along the tool; its contact strip must be covered (no gap) and flat
                      (the outer edge of the tool varies by at most FLAT_MM over the pad)                      weight 0.35
         tip safety   distance to where the arms start to separate (the fragile, flexing part)                  weight 0.25
       A candidate is refused outright when the pads' window crosses the split (it would grip one arm) or the tool is narrower than
       MIN_WIDTH_MM / wider than the jaw opening.
This is geometry from a 2-D mask on the table plane: it says nothing about the real pad shape, contact force or how much the tips flex.
"""
import math

import numpy as np

from . import grasp as G

FINGER_W_MM = 22.0       # a 2F-85 pad, along the tool (same number as grasp_orientation.FINGER_W_MM)
FLAT_MM = 3.0            # the outer edge may wander this much under a pad
MIN_WIDTH_MM = 3.0
MIN_LENGTH_MM = 40.0
MIN_RUN_PX = 3           # a run of fewer mask cells across is noise
GAP_MM = 1.5             # a hole this wide in a slice = the arms are apart
SPLIT_SLICES = 6         # this many consecutive 2-run slices make the split
W_BALANCE, W_CONTACT, W_TIP = 0.40, 0.35, 0.25
FRACTIONS = (0.12, 0.70)


def _runs(col):
    """Runs of occupied cells in a 1-D boolean array, bridging gaps shorter than GAP_MM (cells are 1 mm). -> list of (start, end)."""
    idx = np.flatnonzero(col)
    if idx.size == 0:
        return []
    out, a, b = [], int(idx[0]), int(idx[0])
    for i in idx[1:]:
        if i - b - 1 >= GAP_MM:
            out.append((a, b))
            a = int(i)
        b = int(i)
    out.append((a, b))
    return [r for r in out if r[1] - r[0] + 1 >= 1]


def analyze(mask, T, intr, table_z_mm, opening_mm=85.0):
    """-> dict: ok, reason, ends_known, length_mm, joined_px, tip_px, grasp_px, grasp_xy, s_from_joined_mm, split_from_joined_mm,
    pads {contact, flat_mm} x 2, score, balance_mm, candidates (n). ok False: no advice (the usual grasp point stays)."""
    out = {"ok": False, "reason": "", "ends_known": False, "length_mm": None, "joined_px": None, "tip_px": None, "grasp_px": None, "grasp_xy": None,
           "s_from_joined_mm": None, "split_from_joined_mm": None, "pads": None, "score": None, "balance_mm": None, "candidates": 0}
    ys, xs = np.nonzero(mask)
    if xs.size < 150:
        out["reason"] = "mask too small (%d px)" % xs.size
        return out
    step = max(1, xs.size // 6000)
    P = G.table_points(xs[::step], ys[::step], T, intr, table_z_mm)[:, :2]
    c0 = P.mean(axis=0)
    d = P - c0
    ev, vec = np.linalg.eigh(d.T @ d / len(d))
    a_u, b_u = vec[:, 1], vec[:, 0]
    s, t = d @ a_u, d @ b_u
    L = float(s.max() - s.min())
    out["length_mm"] = round(L, 1)
    if L < MIN_LENGTH_MM:
        out["reason"] = "only %.0f mm long (at least %.0f mm)" % (L, MIN_LENGTH_MM)
        return out
    s0, t0 = float(s.min()), float(t.min())
    ns, nt = int(math.ceil(L)) + 1, int(math.ceil(float(t.max() - t0))) + 1
    # a 1 mm occupancy grid of the tool on the table: fill by rasterising many more points than pixels (the mask is denser than 1 mm)
    full = G.table_points(xs, ys, T, intr, table_z_mm)[:, :2] - c0
    si = np.clip(((full @ a_u) - s0).astype(int), 0, ns - 1)
    ti = np.clip(((full @ b_u) - t0).astype(int), 0, nt - 1)
    grid = np.zeros((ns, nt), bool)
    grid[si, ti] = True
    for _ in range(1):                                          # close one-cell holes between neighbouring pixels
        g2 = grid.copy()
        g2[1:-1, 1:-1] |= (grid[:-2, 1:-1] & grid[2:, 1:-1]) | (grid[1:-1, :-2] & grid[1:-1, 2:])
        grid = g2
    runs = [_runs(grid[i]) for i in range(ns)]
    n_runs = np.array([len(r) for r in runs])
    two = n_runs >= 2
    # the tips: the longest stretch of >= SPLIT_SLICES consecutive 2-run slices (a stray one-slice notch is not a split)
    blocks, i = [], 0
    while i < ns:
        if two[i]:
            j = i
            while j + 1 < ns and two[j + 1]:
                j += 1
            blocks.append((i, j))
            i = j + 1
        else:
            i += 1
    blocks = [bk for bk in blocks if bk[1] - bk[0] + 1 >= SPLIT_SLICES]
    if not blocks:
        out["reason"] = "no gap between the arms is visible: the joined end and the tips cannot be told apart"
        return out
    b0, b1 = max(blocks, key=lambda bk: bk[1] - bk[0])
    tip_first = (b0 + b1) / 2.0 < ns / 2.0                        # the arms are apart at the LOW-s end
    if tip_first:                                                  # flip so that s grows from the joined end to the tips
        grid, runs, n_runs, two = grid[::-1], runs[::-1], n_runs[::-1], two[::-1]
        sign, off = -1.0, s0 + ns - 1
        split = ns - 1 - b1
    else:
        sign, off = 1.0, s0
        split = b0
    out.update(ends_known=True, split_from_joined_mm=float(split))

    def edge(i):
        r = runs[i]
        return (r[0][0], r[-1][1]) if r else (None, None)

    occupied = np.flatnonzero(grid.any(axis=1))
    j_i = int(occupied[0])
    com = float((np.arange(ns)[:, None] * grid).sum() / max(grid.sum(), 1))
    cands = []
    for sc in np.arange(FRACTIONS[0] * L, FRACTIONS[1] * L + 1e-6, 2.0):
        i0, i1 = int(round(sc - FINGER_W_MM / 2)), int(round(sc + FINGER_W_MM / 2))
        if i0 < 0 or i1 >= ns:
            continue
        win = range(i0, i1 + 1)
        if any(n_runs[i] != 1 for i in win):                       # the pad window touches the split / a hole: it would grip one arm or air
            continue
        lo = np.array([edge(i)[0] for i in win], float)
        hi = np.array([edge(i)[1] for i in win], float)
        width = hi - lo + 1
        if float(width.mean()) < MIN_WIDTH_MM or float(width.max()) > opening_mm:
            continue
        flat = (float(lo.max() - lo.min()), float(hi.max() - hi.min()))
        contact = [max(0.0, 1.0 - f / (2.0 * FLAT_MM)) for f in flat]
        if max(flat) > 2.0 * FLAT_MM:
            continue
        balance = abs(sc - com)
        tipd = split - (sc + FINGER_W_MM / 2)
        score = (W_BALANCE * max(0.0, 1.0 - balance / (0.5 * L)) + W_CONTACT * min(contact) +
                 W_TIP * max(0.0, min(1.0, tipd / (0.25 * L))))
        cands.append((score, sc, flat, balance, (float(lo[len(lo) // 2]) + float(hi[len(hi) // 2])) / 2.0, contact, float(width.mean())))
    out["candidates"] = len(cands)
    if not cands:
        out["reason"] = "no 22 mm stretch with both pads on one solid, flat arm pair (the joined part is too short / uneven)"
        return out
    score, sc, flat, balance, tmid, contact, wmean = max(cands, key=lambda c: c[0])

    def base_xy(s_idx, t_idx):                                     # grid cell -> base mm
        s_real = off - s_idx if sign < 0 else s0 + s_idx
        return c0 + a_u * s_real + b_u * (t0 + t_idx)

    g_xy = base_xy(sc, tmid)
    px = lambda xy: [round(float(v), 1) for v in G.pixel_of([xy[0], xy[1], table_z_mm], T, intr)]          # noqa: E731
    out.update(ok=True, grasp_xy=[round(float(g_xy[0]), 1), round(float(g_xy[1]), 1)], grasp_px=px(g_xy), s_from_joined_mm=round(float(sc), 1),
               joined_px=px(base_xy(j_i, float(np.mean(edge(j_i))))),
               tip_px=px(base_xy(ns - 1, nt / 2.0)),
               pads={"contact": [round(c, 2) for c in contact], "flat_mm": [round(f, 1) for f in flat]},
               width_mm=round(wmean, 1), score=round(float(score), 2), balance_mm=round(float(balance), 1))
    out["axis_deg"] = round(math.degrees(math.atan2(a_u[1], a_u[0])) % 180.0, 1)
    return out
