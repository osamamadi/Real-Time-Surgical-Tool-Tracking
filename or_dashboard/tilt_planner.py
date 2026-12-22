"""tilt_planner.py - EXPERIMENTAL, OFFLINE: would a non-vertical approach (roll / pitch) help to grasp this tool? (v11, Task 4)

Nothing here is imported by the arm, the robot link or the dashboard's move code. It reads a mask, an aligned depth picture and the
calibration, and returns numbers and pictures. It cannot move anything, and it does not change TILT limits: the robot's script still refuses
any orientation more than ORIENT_TOL (about 3 deg) away from REF except a turn about the table normal.

Frames: base, mm. The gripper frame of a candidate: z_g = approach (from the gripper towards the tool, vertical = (0, 0, -1)), y_g = the line
the pads close along, x_g = y_g x z_g. Yaw puts y_g across the tool (tool axis + 90 deg, mod 180: grasp_orientation.py, unchanged). On top of
that: PITCH = lean about y_g (the gripper leans along the tool), ROLL = lean about the tool axis (the pads lean sideways). Both turn about the
GRASP CENTRE C (the TCP point at the bottom of the descent), so C stays where it is and only the flange moves (flange = C - R b, b = the TCP offset).

Pipeline (each step is a function you can run alone):
    lift_points      mask + depth -> 3D points in the base frame, height above the calibrated table, and how much of the mask had no depth
    depth_report     is the depth good enough to believe a tilt?  (valid share, points BELOW the table = glare, noise, enough points)
    local_axis       3D long axis of the tool near the grasp point: its elevation above the table, with a bootstrap uncertainty
    candidates       vertical (the default) + pitch / roll leans around C, each with yaw = across the tool
    check_candidate  both pads, gripper body, camera mount, neighbours, table - along the approach AND the lift (sampled poses)
    score            stability + feasibility; a lean must beat vertical by LEAN_MARGIN to be proposed
    plan             all of it -> dict (the vertical grasp is always in it, and is the answer unless everything above says otherwise)
Every number that is a guess and not a measurement is in ASSUMED and is printed with every result.
"""
import math

import numpy as np

from . import grasp as G

# ------------------------------------------------------------------------------------------------ what is NOT measured (printed with every plan)
ASSUMED = {
    "pad_width_mm": (22.0, "2F-85 pad width along the tool (docs/ORIENTATION.md: 'about 22 mm')"),
    "pad_thickness_mm": (8.0, "finger thickness (drawn value, not measured)"),
    "pad_height_mm": (30.0, "how far the finger reaches up from its tip to the gripper body (not measured)"),
    "tip_below_tcp_mm": (0.0, "lowest point of a pad below the TCP point (not measured: the 'pen' TCP is a taught point)"),
    "body_width_mm": (130.0, "gripper body across the closing axis (not measured)"),
    "body_depth_mm": (70.0, "gripper body along x_g (not measured)"),
    "body_height_mm": (95.0, "gripper body above the pads (not measured)"),
    "camera_box_mm": ((99.0, 20.0, 23.0), "RealSense D415 housing; its POSITION comes from T_flange_cam, its mounting angle is not measured"),
    "neighbour_height_mm": (15.0, "height of other instruments on the table (pose study: p90 3.5 mm, round box 20 mm)"),
    "tcp_error_mm": (3.0, "uncertainty of the real jaw centre against the TCP in every axis (measure: docs/ORIENTATION.md B, and the pen length)"),
    "table_margin_mm": (3.0, "clearance the gripper body must keep above the table"),
}
LEAN_MARGIN = 0.12          # a lean must score this much better than vertical to be proposed
TILT_MIN_ELEV_DEG = 8.0     # the tool must stand at least this far above the table plane (and 2 sigma more) before a lean is even considered
MAX_ELEV_SIGMA_DEG = 4.0
MIN_VALID_FRAC, MAX_BELOW_FRAC, MAX_NOISE_MM, MIN_POINTS = 0.60, 0.15, 2.5, 80
LIFT_MM, APPROACH_MM, STEPS = 50.0, 80.0, 8
PHYSICAL_TILT_LIMIT_DEG = 2.9      # robot/versions/v9/setup.script ORIENT_TOL = 0.05 rad: ANY lean is beyond it, so every lean is OFFLINE ONLY


# ------------------------------------------------------------------------------------------------ 1. 3D points
def lift_points(mask, depth_mm, T, intr, table_z_mm, erode_px=2):
    """-> dict: P (N x 3 base mm of mask pixels WITH depth, edge pixels dropped), h (height above the calibrated table), uv (pixels),
    valid_frac (share of the inner mask pixels that have a depth), n_mask."""
    import cv2
    inner = cv2.erode(mask.astype(np.uint8), np.ones((2 * erode_px + 1,) * 2, np.uint8)).astype(bool) if erode_px else mask.astype(bool)
    n_mask = int(inner.sum())
    ys, xs = np.nonzero(inner)
    d = depth_mm[ys, xs].astype(float) if depth_mm is not None else np.zeros(len(xs))
    ok = d > 0
    xs, ys, d = xs[ok], ys[ok], d[ok]
    cam = np.stack([(xs - intr["ppx"]) / intr["fx"] * d, (ys - intr["ppy"]) / intr["fy"] * d, d], axis=1)
    P = cam @ T[:3, :3].T + T[:3, 3]
    return {"P": P, "h": P[:, 2] - table_z_mm, "uv": np.stack([xs, ys], axis=1), "valid_frac": (len(xs) / n_mask) if n_mask else 0.0, "n_mask": n_mask}


def table_residual(mask, depth_mm, T, intr, table_z_mm, ring_px=14, gap_px=5):
    """Height of the depth just AROUND the tool (a ring outside the mask, away from it) above the calibrated table plane: ~0 when the plane and the depth agree.
    -> (median mm, std mm, n) or (None, None, 0)."""
    import cv2
    m = mask.astype(np.uint8)
    out = cv2.dilate(m, np.ones((2 * ring_px + 1,) * 2, np.uint8)) - cv2.dilate(m, np.ones((2 * gap_px + 1,) * 2, np.uint8))
    pts = lift_points(out.astype(bool), depth_mm, T, intr, table_z_mm, erode_px=0)
    if len(pts["h"]) < 50:
        return None, None, 0
    h = pts["h"]
    h = h[np.abs(h - np.median(h)) < 8.0]
    return float(np.median(h)), float(h.std()), int(len(h))


def depth_report(pts, ring=(None, None, 0)):
    """Is this depth good enough to believe a tilt? Reflective metal gives holes (valid share low), spikes and readings BELOW the table."""
    h = pts["h"]
    below = float((h < -3.0).mean()) if len(h) else 1.0
    noise = 99.0
    if len(h) >= 3:                                              # scatter AROUND the best plane through the points: a tilted tool is not noise
        A = np.c_[pts["P"][:, 0], pts["P"][:, 1], np.ones(len(h))]
        noise = float(np.std(h - A @ np.linalg.lstsq(A, h, rcond=None)[0]))
    why = []
    if pts["valid_frac"] < MIN_VALID_FRAC:
        why.append("only %.0f%% of the mask has depth (reflective metal?)" % (100 * pts["valid_frac"]))
    if len(h) < MIN_POINTS:
        why.append("only %d depth points" % len(h))
    if below > MAX_BELOW_FRAC:
        why.append("%.0f%% of the points are below the table plane (glare / wrong depth)" % (100 * below))
    if noise > MAX_NOISE_MM:
        why.append("the heights scatter by %.1f mm (noise limit %.1f)" % (noise, MAX_NOISE_MM))
    return {"ok": not why, "why": "; ".join(why), "valid_frac": round(pts["valid_frac"], 2), "n": int(len(h)), "below_frac": round(below, 3),
            "ring_offset_mm": None if ring[0] is None else round(ring[0], 1), "ring_noise_mm": None if ring[1] is None else round(ring[1], 1), "noise_mm": round(noise, 2)}


# ------------------------------------------------------------------------------------------------ 2. 3D axis near the grasp point
def local_axis(pts, axis_deg, centre_xy, window_mm=70.0, boots=60, seed=0):
    """Elevation of the tool's long axis above the table, from height-vs-position along the (image-derived, base-frame) axis within window_mm of
    the grasp point. A tool that merely lies ROTATED on the table has a flat profile (elevation 0), whatever its angle in the picture.
    -> dict: elevation_deg (+ = the far end of axis_deg is higher), sigma_deg (bootstrap), rise_mm over the window, h_mid_mm (median height), n, r2."""
    a = np.array([math.cos(math.radians(axis_deg)), math.sin(math.radians(axis_deg))])
    P, h = pts["P"], pts["h"]
    s = (P[:, :2] - np.asarray(centre_xy, float)) @ a
    sel = np.abs(s) <= window_mm / 2.0
    out = {"elevation_deg": 0.0, "sigma_deg": 99.0, "rise_mm": 0.0, "h_mid_mm": None, "n": int(sel.sum()), "r2": 0.0}
    if sel.sum() < MIN_POINTS or np.ptp(s[sel]) < 30.0:
        return out
    s_, h_ = s[sel], h[sel]
    k, b = np.polyfit(s_, h_, 1)
    res = h_ - (k * s_ + b)
    out.update(elevation_deg=round(math.degrees(math.atan(k)), 2), rise_mm=round(float(k * np.ptp(s_)), 1), h_mid_mm=round(float(np.median(h_)), 1),
               r2=round(float(1.0 - res.var() / max(h_.var(), 1e-9)), 2))
    rng = np.random.default_rng(seed)
    angs = []
    for _ in range(boots):
        i = rng.integers(0, len(s_), len(s_))
        angs.append(math.degrees(math.atan(np.polyfit(s_[i], h_[i], 1)[0])))
    out["sigma_deg"] = round(float(np.std(angs)), 2)
    return out


# ------------------------------------------------------------------------------------------------ 3. candidate orientations (about the grasp centre)
def rot_about(axis, deg):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    r = math.radians(deg)
    return np.eye(3) + math.sin(r) * k + (1 - math.cos(r)) * (k @ k)


def gripper_frame(closing_deg, pitch_deg=0.0, roll_deg=0.0, tool_deg=None):
    """3x3 R (columns x_g, y_g, z_g in base). closing_deg = yaw of y_g. pitch: lean about y_g; roll: lean about the tool axis (tool_deg, default closing - 90)."""
    c = math.radians(closing_deg)
    y0 = np.array([math.cos(c), math.sin(c), 0.0])
    z0 = np.array([0.0, 0.0, -1.0])
    R0 = np.stack([np.cross(y0, z0), y0, z0], axis=1)
    t = math.radians(closing_deg - 90.0 if tool_deg is None else tool_deg)
    return rot_about([math.cos(t), math.sin(t), 0.0], roll_deg) @ rot_about(y0, pitch_deg) @ R0


def rpy_deg(R):
    """Base-frame roll / pitch / yaw (x-y-z fixed axes, R = Rz Ry Rx) of a 3x3 rotation."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(R[2, 0]) < 0.9999:
        return tuple(round(math.degrees(v), 1) for v in (math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])))
    return (round(math.degrees(math.atan2(-R[1, 2], R[1, 1])), 1), round(math.degrees(pitch), 1), 0.0)


def tilt_from_vertical(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(-R[2, 2])))))


def flange_position(C, R, tcp_offset_mm):
    """Where the flange must be so that the TCP point (offset b in the TOOL frame) is at C with orientation R. The 2-D yaw compensation of the
    existing code covers only the (x, y) part of b turning about z; with a lean the z part (the 200 mm pen) swings sideways as well."""
    return np.asarray(C, float) - R @ np.asarray(tcp_offset_mm, float)


def centre_shift_mm(R, R_ref, err_mm):
    """How far the REAL jaw centre moves (vs where it was at the REF orientation) if the TCP offset is wrong by err_mm (tool frame) and the
    gripper turns about the nominal TCP: |(R - R_ref) err|. Yaw-only turns shift only x / y errors; leans make a TCP LENGTH error matter."""
    return float(np.linalg.norm((R - R_ref) @ np.asarray(err_mm, float)))


# ------------------------------------------------------------------------------------------------ 4. collisions (sampled poses)
def _box(centre, axes, half):
    """8 corners of an oriented box (axes: 3x3 columns, half: 3)."""
    return np.array([centre + axes @ (np.array(s) * np.asarray(half)) for s in
                     [(a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]])


def gripper_parts(C, R, tool_w_mm, tcp_offset_mm, t_flange_cam=None, opening_mm=85.0):
    """Boxes of the gripper at grasp centre C: two pads (at the tool's width), the body, the camera. -> dict name -> 8 corners (base mm)."""
    pw, pt, ph = ASSUMED["pad_width_mm"][0], ASSUMED["pad_thickness_mm"][0], ASSUMED["pad_height_mm"][0]
    tip = ASSUMED["tip_below_tcp_mm"][0]
    x_g, y_g, z_g = R[:, 0], R[:, 1], R[:, 2]
    parts = {}
    for name, sgn in (("pad+", 1), ("pad-", -1)):
        inner = sgn * tool_w_mm / 2.0
        centre = C + y_g * (inner + sgn * pt / 2.0) - z_g * (ph / 2.0 - tip)           # tip at C + z_g * tip, the pad reaches back up (-z_g)
        parts[name] = _box(centre, R, (pw / 2.0, pt / 2.0, ph / 2.0))
    bw, bd, bh = ASSUMED["body_width_mm"][0], ASSUMED["body_depth_mm"][0], ASSUMED["body_height_mm"][0]
    parts["body"] = _box(C - z_g * (ph - tip + bh / 2.0), R, (bw / 2.0, bd / 2.0, bh / 2.0))
    if t_flange_cam is not None:
        flange = flange_position(C, R, tcp_offset_mm)
        cam_c = flange + R @ np.asarray(t_flange_cam, float)[:3, 3]
        Rc = R @ np.asarray(t_flange_cam, float)[:3, :3]
        parts["camera"] = _box(cam_c, Rc, tuple(v / 2.0 for v in ASSUMED["camera_box_mm"][0]))
    return parts


def _in_masks(points, masks, T, intr, grow_px=6):
    import cv2
    hits = 0
    for m in masks:
        mm = cv2.dilate(m.astype(np.uint8), np.ones((2 * grow_px + 1,) * 2, np.uint8)) > 0
        for p in points:
            u, v = G.pixel_of(p, T, intr)
            ui, vi = int(round(u)), int(round(v))
            if 0 <= vi < mm.shape[0] and 0 <= ui < mm.shape[1] and mm[vi, ui]:
                hits += 1
    return hits


def check_candidate(C, R, tool_w_mm, table_z_mm, tcp_offset_mm, T, intr, neighbours=(), t_flange_cam=None, dz_mm=None):
    """Both pads, body, camera and neighbours along the approach (APPROACH_MM back along z_g to C) and the lift (straight up LIFT_MM).
    -> {"ok", "problems": [...], "lowest_pad_tip_mm" (above table at the grasp), "min_body_above_table_mm"}"""
    problems = []
    low = None
    margin = ASSUMED["table_margin_mm"][0]
    body_min = 1e9
    z_g = R[:, 2]
    poses = [("approach", C - z_g * APPROACH_MM * (1 - k / STEPS)) for k in range(STEPS + 1)] + \
            [("lift", C + np.array([0, 0, LIFT_MM * k / STEPS])) for k in range(1, STEPS + 1)]
    for k_, (phase, Cp) in enumerate(poses):
        at_grasp = phase == "approach" and k_ == STEPS
        parts = gripper_parts(Cp, R, tool_w_mm, tcp_offset_mm, t_flange_cam)
        for name, corners in parts.items():
            zmin = float(corners[:, 2].min()) - table_z_mm
            if name.startswith("pad"):
                if at_grasp:
                    low = zmin if low is None else min(low, zmin)
                if zmin < -0.01:
                    problems.append("a pad tip would be %.1f mm below the table plane (%s)" % (-zmin, "at the grasp" if at_grasp else "during the " + phase))
            else:
                body_min = min(body_min, zmin)
                if zmin < margin:
                    problems.append("the %s comes within %.1f mm of the table during the %s" % (name, zmin, phase))
            if neighbours:
                samples = corners if not name.startswith("pad") else np.vstack([corners, corners.mean(axis=0)])
                low_pts = [p for p in samples if p[2] - table_z_mm < ASSUMED["neighbour_height_mm"][0]]
                if low_pts and _in_masks(low_pts, neighbours, T, intr):
                    problems.append("the %s would touch a neighbouring instrument during the %s" % (name, phase))
    return {"ok": not problems, "problems": sorted(set(problems))[:6], "lowest_pad_tip_mm": None if low is None else round(low, 1),
            "min_body_above_table_mm": round(body_min, 1)}


# ------------------------------------------------------------------------------------------------ 5. the plan
def _score(R, axis3, tool_w_mm, check, depth_ok, tilt_deg):
    """0 ... 1. Stability = how well the pads' strips run along the tool and the closing line is across it (so the contact is flat, not an edge);
    feasibility = the sampled check. A lean also pays a small cost per degree (the robot's own accuracy under a lean is unmeasured)."""
    x_g = R[:, 0]
    along = abs(float(x_g @ axis3))                                 # pads' strip direction vs the tool's 3D axis: 1 = parallel
    across = 1.0 - abs(float(R[:, 1] @ axis3))                      # closing line perpendicular to the tool axis: 1 = exactly across
    stability = 0.6 * along + 0.4 * across
    cost = 0.004 * tilt_deg                                         # 20 deg = 0.08
    return round(max(0.0, stability * (1.0 if check["ok"] else 0.35) - cost), 3)


def plan(mask, depth_mm, T, intr, table_z_mm, axis_deg, centre_xy, tool_w_mm, tcp_offset_mm=(25.0, 0.0, 200.0), t_flange_cam=None, neighbours=(),
         dz_mm=5.0, lean_grid=(10.0, 20.0, 30.0)):
    """-> dict: the vertical grasp (default) and the best lean, the decision and its reasons, the depth report, the 3D axis, every candidate.
    "chosen" is "vertical" unless depth is reliable, the tool really stands above the table (elevation beyond TILT_MIN_ELEV_DEG and its 2 sigma),
    and a lean beats vertical by LEAN_MARGIN with a clean sampled check. A lean is never executable: executable is always False here."""
    closing = (axis_deg + 90.0) % 180.0
    pts = lift_points(mask, depth_mm, T, intr, table_z_mm)
    ring = table_residual(mask, depth_mm, T, intr, table_z_mm)
    rep = depth_report(pts, ring)
    ax = local_axis(pts, axis_deg, centre_xy) if len(pts["h"]) else {"elevation_deg": 0.0, "sigma_deg": 99.0, "rise_mm": 0.0, "h_mid_mm": None, "n": 0, "r2": 0.0}
    e = ax["elevation_deg"]
    t = math.radians(axis_deg)
    axis3 = np.array([math.cos(math.radians(e)) * math.cos(t), math.cos(math.radians(e)) * math.sin(t), math.sin(math.radians(e))])
    h_mid = ax["h_mid_mm"] if ax["h_mid_mm"] is not None else 2.0
    C = np.array([centre_xy[0], centre_xy[1], table_z_mm + (dz_mm if dz_mm is not None else 5.0)])
    R_ref = gripper_frame(closing)
    out = {"assumed": {k: v[0] for k, v in ASSUMED.items()}, "depth": rep, "axis3d": ax, "axis_deg": round(float(axis_deg), 1), "closing_deg": round(closing, 1),
           "grasp_centre": [round(float(v), 1) for v in C], "tilt_considered": False, "chosen": "vertical", "reasons": [], "candidates": [],
           "executable": False, "physical_tilt_limit_deg": PHYSICAL_TILT_LIMIT_DEG}
    # the default, always evaluated
    cands = []

    def add(label, pitch, roll):
        R = gripper_frame(closing, pitch, roll, axis_deg)
        chk = check_candidate(C, R, tool_w_mm, table_z_mm, tcp_offset_mm, T, intr, neighbours, t_flange_cam, dz_mm)
        tilt = tilt_from_vertical(R)
        sh = centre_shift_mm(R, R_ref, [ASSUMED["tcp_error_mm"][0]] * 3)
        return {"label": label, "pitch_deg": pitch, "roll_deg": roll, "yaw_deg": round(closing, 1), "tilt_deg": round(tilt, 1), "rpy_deg": rpy_deg(R),
                "flange_mm": [round(float(v), 1) for v in flange_position(C, R, tcp_offset_mm)], "check": chk,
                "contacts_mm": [[round(float(v), 1) for v in (C + R[:, 1] * s * tool_w_mm / 2)] for s in (-1, 1)],
                "centre_shift_mm_for_tcp_err": round(sh, 1), "score": _score(R, axis3, tool_w_mm, chk, rep["ok"], tilt), "R": R}

    vert = add("vertical", 0.0, 0.0)
    cands.append(vert)
    sig = ax["sigma_deg"]
    if not rep["ok"]:
        out["reasons"].append("tilt not considered: depth is not reliable (%s)" % rep["why"])
    elif abs(e) < TILT_MIN_ELEV_DEG or abs(e) - 2 * sig < 0 or sig > MAX_ELEV_SIGMA_DEG:
        out["reasons"].append("the tool lies flat (axis elevation %+.1f deg +- %.1f, rise %.1f mm over 70 mm): vertical approach with yaw %.0f deg" % (e, sig, ax["rise_mm"], closing))
    else:
        out["tilt_considered"] = True
        pitches = sorted({round(abs(e), 1), round(abs(e) / 2.0, 1)} | set(float(g) for g in lean_grid if g > 0))
        for pitch in pitches:                                       # lean along the tool (both ways: the sign is not assumed) and, smaller, sideways
            for sign in (1.0, -1.0):
                for roll in (0.0, -10.0, 10.0):
                    if roll != 0.0 and sign < 0:
                        continue
                    cands.append(add("lean p%+.0f r%+.0f" % (sign * pitch, roll), sign * pitch, roll))
        best = max(cands[1:], key=lambda c: c["score"])
        if best["check"]["ok"] and best["score"] >= vert["score"] + LEAN_MARGIN:
            out["chosen"] = best["label"]
            out["reasons"].append("axis elevation %+.1f deg +- %.1f: %s scores %.2f against vertical %.2f" % (e, sig, best["label"], best["score"], vert["score"]))
        else:
            out["reasons"].append("axis elevation %+.1f deg +- %.1f, but no lean beats vertical (%.2f) by %.2f with a clean check (best %s %.2f%s)" % (
                e, sig, vert["score"], LEAN_MARGIN, best["label"], best["score"], "" if best["check"]["ok"] else ": " + "; ".join(best["check"]["problems"][:1])))
    if out["chosen"] != "vertical":
        out["reasons"].append("OFFLINE ONLY: any lean exceeds the robot's %.1f deg tilt limit; nothing is sent" % PHYSICAL_TILT_LIMIT_DEG)
    if not vert["check"]["ok"]:
        out["reasons"].append("even the vertical grasp has problems: " + "; ".join(vert["check"]["problems"]))
    out.update(table_z_mm=table_z_mm, tool_w_mm=tool_w_mm, t_flange_cam=t_flange_cam)
    out["assumed"]["tcp_offset_mm"] = list(tcp_offset_mm)
    out["candidates"] = [{k: v for k, v in c.items() if k != "R"} for c in cands]
    out["_R"] = {c["label"]: c["R"] for c in cands}
    return out
