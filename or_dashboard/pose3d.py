"""3D measurements of a detected tool from the colour mask + aligned depth (mm) + intrinsics. Pure numpy; nothing moves.

Frames (all in mm):
  CAMERA  x right, y down (image directions), z forward out of the lens (the RealSense colour frame; no lens distortion: coeffs 0).
  TABLE   origin = the crop's top-left pixel (39, 31) cast onto the fitted table plane. Z = up from the table (towards the camera).
          X = along the crop's LEFT edge, towards the image bottom. Y = along the crop's TOP edge, towards the image right.
          Right-handed (X x Y = Z), and every point of the crop has X >= 0, Y >= 0. Rz is measured from +X towards +Y.

The table plane is fitted (RANSAC) on depth pixels inside the crop and outside all masks. A pixel's height = its distance above that
plane. Shape (length, width, axis, Rz) comes from the mask pixels cast onto the plane at the tool's own middle height - it does not
need depth on the tool itself, which is often missing on shiny metal. Heights, tilt and on-top need depth on the tool.
"""
import math

import numpy as np

RING_TOOLS = ("scissors", "scissors_large", "scissors_small")
LINE_TOOLS = ("stick", "tweezers")
ROUND_TOOLS = ("round box",)
H_MIN, H_MAX = -5.0, 80.0          # plausible height above the table for a tool pixel (glare gives far-too-deep readings)
END_RATIO = 1.3                    # one end must be this much wider than the other to call the direction


def rays(u, v, intr):
    """Unit-z rays (x, y, 1) through pixels u, v (arrays)."""
    return np.stack([(np.asarray(u, float) - intr["ppx"]) / intr["fx"], (np.asarray(v, float) - intr["ppy"]) / intr["fy"],
                     np.ones(np.shape(u))], axis=-1)


def deproject(u, v, z_mm, intr):
    return rays(u, v, intr) * np.asarray(z_mm, float)[..., None]


def project(P, intr):
    P = np.asarray(P, float)
    return P[..., 0] / P[..., 2] * intr["fx"] + intr["ppx"], P[..., 1] / P[..., 2] * intr["fy"] + intr["ppy"]


# ---------------------------------------------------------------------------------------------------------------- the table plane
def fit_plane(P, iters=300, thr=2.0, seed=0):
    """RANSAC plane through points P (N x 3). -> (n, d, inlier mask, residual std): n . p + d = height above the plane, with n
    pointing to the camera (d > 0 = camera height)."""
    rng = np.random.default_rng(seed)
    best, best_n = None, -1
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n /= nn
        inl = np.abs((P - a) @ n) < thr
        k = int(inl.sum())
        if k > best_n:
            best, best_n = inl, k
    Q = P[best]
    c = Q.mean(axis=0)
    n = np.linalg.svd(Q - c, full_matrices=False)[2][-1]
    d = -float(n @ c)
    if d < 0:
        n, d = -n, -d
    res = Q @ n + d
    inl = np.abs(P @ n + d) < thr
    return n, d, inl, float(res.std())


def table_plane(depth_mm, intr, crop, masks, dilate_px=6, step=3):
    """The table plane from depth inside the crop and away from every mask."""
    import cv2
    x0, y0, x1, y1 = crop
    keep = np.zeros(depth_mm.shape, bool)
    keep[y0:y1, x0:x1] = True
    if masks:
        anym = np.any(np.stack(masks), axis=0).astype(np.uint8)
        anym = cv2.dilate(anym, np.ones((2 * dilate_px + 1, 2 * dilate_px + 1), np.uint8)) > 0
        keep &= ~anym
    keep &= depth_mm > 0
    sub = np.zeros_like(keep)
    sub[::step, ::step] = True
    v, u = np.nonzero(keep & sub)
    P = deproject(u, v, depth_mm[v, u], intr)
    n, d, inl, std = fit_plane(P)
    return {"n": n, "d": d, "res_std": std, "inliers": float(inl.mean()), "points": int(len(P))}


def camera_pose_vs_table(plane):
    """Camera height above the table (mm) and tilt (deg) of the optical axis from the table normal."""
    tilt = math.degrees(math.acos(min(1.0, abs(float(plane["n"] @ np.array([0.0, 0.0, -1.0]))))))
    return plane["d"], tilt


def on_plane(u, v, intr, plane, h=0.0):
    """Points where the pixel rays meet the plane lifted by h mm (camera frame)."""
    r = rays(u, v, intr)
    t = (h - plane["d"]) / (r @ plane["n"])
    return r * t[..., None]


class TableFrame:
    def __init__(self, intr, plane, crop):
        x0, y0, x1, y1 = crop
        self.intr, self.plane = intr, plane
        self.O = on_plane(x0, y0, intr, plane)
        z = plane["n"] / np.linalg.norm(plane["n"])
        down = on_plane(x0, y1, intr, plane) - self.O
        x = down - (down @ z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        self.R = np.stack([x, y, z])          # rows: table axes in camera coordinates

    def to_table(self, P):
        return (np.asarray(P, float) - self.O) @ self.R.T

    def to_cam(self, T):
        return np.asarray(T, float) @ self.R + self.O

    def pixel(self, T):
        return project(self.to_cam(T), self.intr)

    def axis_cam(self, v_table):
        return np.asarray(v_table, float) @ self.R


# ---------------------------------------------------------------------------------------------------------------- one tool
def _pixel_area(u, v, intr, plane, h):
    """mm^2 each pixel covers on the plane lifted by h (the exact footprint, one pixel step in u and v)."""
    P = on_plane(u, v, intr, plane, h)
    du = on_plane(u + 1, v, intr, plane, h) - P
    dv = on_plane(u, v + 1, intr, plane, h) - P
    return np.linalg.norm(np.cross(du, dv), axis=-1)


def _width_at(s, w, s0, half=3.0):
    sel = np.abs(s - s0) <= half
    if sel.sum() < 3:
        return 0.0, 0.0
    ww = w[sel]
    return float(ww.max() - ww.min()), float((ww.max() + ww.min()) / 2)


def measure(cls, mask, depth_mm, intr, plane, frame, crop, others=None):
    """All step-2 numbers for one detected tool. Missing values are None (with the reason in 'why')."""
    import cv2
    out = {"class": cls, "why": []}
    v, u = np.nonzero(mask)
    n_px = len(u)
    out["mask_px"] = int(n_px)
    x0, y0, x1, y1 = crop
    out["at_crop_edge"] = bool(u.min() <= x0 + 1 or v.min() <= y0 + 1 or u.max() >= x1 - 2 or v.max() >= y1 - 2)
    if out["at_crop_edge"]:
        out["why"].append("touches the crop edge: partly outside, length / direction / grasp not trusted")
    out["centre_px"] = [float(u.mean()), float(v.mean())]
    z = depth_mm[v, u].astype(float)
    valid = z > 0
    out["depth_valid_pct"] = 100.0 * valid.mean()
    P = deproject(u[valid], v[valid], z[valid], intr)
    h = P @ plane["n"] + plane["d"]
    ok = (h > H_MIN) & (h < H_MAX)
    out["depth_plausible_pct"] = 100.0 * ok.sum() / max(1, n_px)
    Pk, hk = P[ok], h[ok]
    enough = len(Pk) >= 25
    if not enough:
        out["why"].append("fewer than 25 good depth pixels")
    # heights + camera-frame centre
    out["cam_xyz"] = [float(x) for x in np.median(Pk, axis=0)] if enough else None
    out["h_median"] = float(np.median(hk)) if enough else None
    out["h_top90"] = float(np.percentile(hk, 90)) if enough else None
    h_mid = float(np.clip(np.median(hk), 0.0, 40.0)) if enough else 4.0
    out["h_mid_used"] = h_mid
    # shape on the plane (all mask pixels; no depth needed)
    Q = frame.to_table(on_plane(u, v, intr, plane, h_mid))[:, :2]
    c = Q.mean(axis=0)
    area = float(_pixel_area(u, v, intr, plane, h_mid).sum())
    out["area_mm2"] = area
    ev, evec = np.linalg.eigh(np.cov((Q - c).T))
    a = evec[:, 1]
    b = np.array([-a[1], a[0]])
    s, w = (Q - c) @ a, (Q - c) @ b
    s_lo, s_hi = np.percentile(s, [0.5, 99.5])
    out["length_mm"] = float(s_hi - s_lo)
    out["width_mm"] = float(np.percentile(w, 99.5) - np.percentile(w, 0.5))
    out["elongation"] = float(math.sqrt(ev[1] / max(ev[0], 1e-9)))
    # which end is which (ring end = wider)
    third = (s_hi - s_lo) / 3.0
    wa = _span(w[s < s_lo + third])
    wb = _span(w[s > s_hi - third])
    ratio = max(wa, wb) / max(min(wa, wb), 1e-6)
    out["end_ratio"] = float(ratio)
    wide_first = wa >= wb                           # the wide end is at the negative-s side
    direction = a if wide_first else -a             # arrow: from the wide end towards the narrow end
    if cls in ROUND_TOOLS:
        out["rz_deg"], out["rz_mode"] = None, "round: no axis"
    elif cls in RING_TOOLS or ratio >= END_RATIO:
        out["rz_deg"] = float(math.degrees(math.atan2(direction[1], direction[0])))
        out["rz_mode"] = "ring -> tip" if cls in RING_TOOLS else "wide end -> narrow end"
        if cls in RING_TOOLS and ratio < END_RATIO:
            out["rz_mode"] += " (weak: ends %.2fx)" % ratio
    else:
        ang = math.degrees(math.atan2(a[1], a[0])) % 180.0
        out["rz_deg"], out["rz_mode"] = float(ang), "ambiguous 180 (ends %.2fx)" % ratio
    # table-frame centre: plane-cast centre (X, Y) + median height (Z)
    out["table_xyz"] = [float(c[0]), float(c[1]), out["h_median"]]
    # tilt of the tool's own points, in the table frame (Rx = roll across the axis, Ry = pitch along it)
    out["pitch_deg"] = out["roll_deg"] = out["tilt_cam_deg"] = None
    if enough and len(Pk) >= 60:
        T = frame.to_table(Pk)
        ts, tw = (T[:, :2] - c) @ a, (T[:, :2] - c) @ b
        A = np.stack([ts, tw, np.ones_like(ts)], axis=1)
        coef = np.linalg.lstsq(A, T[:, 2], rcond=None)[0]
        r = T[:, 2] - A @ coef
        keep = np.abs(r) < 3 * max(r.std(), 0.3)
        coef = np.linalg.lstsq(A[keep], T[keep, 2], rcond=None)[0]
        out["pitch_deg"] = float(math.degrees(math.atan(coef[0])))
        out["roll_deg"] = float(math.degrees(math.atan(coef[1])))
        B = np.stack([Pk[:, 0], Pk[:, 1], np.ones(len(Pk))], axis=1)       # same points, plane in the CAMERA frame
        cc = np.linalg.lstsq(B, Pk[:, 2], rcond=None)[0]
        out["tilt_cam_deg"] = float(math.degrees(math.atan(math.hypot(cc[0], cc[1]))))
    # grasp suggestion
    if cls in ROUND_TOOLS:
        sg = float(np.median(s))
        out["grasp_rule"] = "centre"
    elif cls in RING_TOOLS:
        sg = _hinge(s, w, s_lo, s_hi, wide_first)
        out["grasp_rule"] = "box joint (width profile)"
    else:
        sg = float((s_lo + s_hi) / 2)
        out["grasp_rule"] = "middle"
    opening, wmid = _width_at(s, w, sg)
    g = c + a * sg + b * wmid
    out["grasp_table_xy"] = [float(g[0]), float(g[1])]
    gu, gv = frame.pixel([g[0], g[1], h_mid])
    out["grasp_px"] = [float(gu), float(gv)]
    jaw = b if cls not in ROUND_TOOLS else b
    out["jaw_deg"] = float(math.degrees(math.atan2(jaw[1], jaw[0])) % 180.0)
    out["opening_mm"] = opening
    # free space along the jaw line on both sides
    out["free_mm"] = _free(g, jaw, opening / 2.0, h_mid, frame, crop, others, mask.shape)
    out["axis_table"] = [float(direction[0]), float(direction[1])]
    out["axis_ends_s"] = [float(s_lo), float(s_hi)]
    out["centre_table_xy"] = [float(c[0]), float(c[1])]
    out["b_table"] = [float(b[0]), float(b[1])]
    out["a_table"] = [float(a[0]), float(a[1])]
    out["wide_first"] = bool(wide_first)
    return out


def _span(x):
    return float(np.percentile(x, 98) - np.percentile(x, 2)) if len(x) > 5 else 0.0


def _hinge(s, w, s_lo, s_hi, wide_first, bin_mm=4.0):
    """Box joint of a ring tool: walk from the ring end; the rings end where the width drops below 40 % of the ring width; the
    joint is the widest bin in the next 25 % of the length (it bulges), else just past the rings."""
    sign = 1.0 if wide_first else -1.0
    start = s_lo if wide_first else s_hi
    L = s_hi - s_lo
    t = (s - start) * sign                               # 0 at the ring end, L at the tip
    edges = np.arange(0, L + bin_mm, bin_mm)
    width = np.array([_span(w[(t >= e) & (t < e + bin_mm)]) if ((t >= e) & (t < e + bin_mm)).sum() > 5 else 0.0 for e in edges])
    if not len(width) or width.max() <= 0:
        return float((s_lo + s_hi) / 2)
    ring = width[: max(1, len(width) // 2)].max()
    blade = float(np.median(width[edges >= 0.6 * L])) if (edges >= 0.6 * L).any() else 0.0
    after = np.nonzero((width < 0.4 * ring) & (edges > 0.15 * L))[0]          # the rings are over
    if not len(after):
        t_g = 0.45 * L
    else:
        i0 = after[0]
        # the two shanks come together towards the box joint: the first bin, after the rings, whose width is back to about the
        # blade width (+ 60 %) - searched in the next 30 % of the length
        near = np.nonzero((edges >= edges[i0]) & (edges <= edges[i0] + 0.30 * L) & (width <= 1.6 * max(blade, 1.0)))[0]
        t_g = (edges[near[0]] if len(near) else edges[i0] + 0.10 * L) + bin_mm / 2
    return float(start + sign * t_g)


def _free(g, jaw, half_open, h, frame, crop, others, shape, reach=80.0):
    """mm of free table on each side of the jaw line, from the tool's edge to the next mask or the crop edge (capped at reach)."""
    x0, y0, x1, y1 = crop
    res = []
    for sgn in (1.0, -1.0):
        free = reach
        for t in np.arange(half_open + 1.0, half_open + reach + 1.0, 1.0):
            p = g + sgn * jaw * t
            pu, pv = frame.pixel([p[0], p[1], h])
            iu, iv = int(round(float(pu))), int(round(float(pv)))
            if not (x0 <= iu < x1 and y0 <= iv < y1):
                free = t - half_open
                break
            if others is not None and others[iv, iu]:
                free = t - half_open
                break
        res.append(float(free))
    return res


# ---------------------------------------------------------------------------------------------------------------- pairs
def on_top(masks, classes, depth_mm, intr, plane, band_px=6, min_px=15, min_dh=2.0):
    """For every pair of masks that touch or overlap: which one is higher where they meet. -> list of dicts."""
    import cv2
    k = np.ones((2 * band_px + 1, 2 * band_px + 1), np.uint8)
    dil = [cv2.dilate(m.astype(np.uint8), k) > 0 for m in masks]
    H = np.full(depth_mm.shape, np.nan)
    v, u = np.nonzero(depth_mm > 0)
    hh = deproject(u, v, depth_mm[v, u], intr) @ plane["n"] + plane["d"]
    H[v, u] = np.where((hh > H_MIN) & (hh < H_MAX), hh, np.nan)
    out = []
    for i in range(len(masks)):
        for j in range(i + 1, len(masks)):
            meet = dil[i] & dil[j]
            if meet.sum() < min_px:
                continue
            bi, bj = masks[i] & dil[j], masks[j] & dil[i]
            hi, hj = H[bi], H[bj]
            hi, hj = hi[~np.isnan(hi)], hj[~np.isnan(hj)]
            r = {"a": classes[i], "b": classes[j], "meet_px": int(meet.sum()), "overlap_px": int((masks[i] & masks[j]).sum()),
                 "n_a": int(len(hi)), "n_b": int(len(hj))}
            if len(hi) < min_px or len(hj) < min_px:
                r.update(top=None, dh=None, why="too little depth where they meet")
            else:
                dh = float(np.median(hi) - np.median(hj))
                r.update(dh=dh, top=classes[i] if dh > min_dh else classes[j] if dh < -min_dh else None,
                         why="" if abs(dh) > min_dh else "heights within %.0f mm" % min_dh)
            out.append(r)
    return out
