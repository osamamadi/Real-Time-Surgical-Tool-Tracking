"""tilt_view.py - one picture per planned grasp (EXPERIMENTAL, offline): the real colour picture with the 3D approach arrow, the two finger contact
points and the closing line, next to a SIDE VIEW (vertical plane through the tool axis: tool profile from depth, table, pads, body, camera)
for the vertical grasp and for the best lean, and the roll / pitch / yaw numbers. Pure cv2 + numpy; writes nothing by itself."""
import math

import cv2
import numpy as np

from . import grasp as G
from . import tilt_planner as TP

GREEN, ORANGE, CYAN, YELLOW, RED, WHITE, GREY = (80, 220, 80), (40, 160, 255), (255, 224, 53), (0, 230, 255), (70, 70, 255), (245, 245, 245), (150, 150, 150)


def _px(p, T, intr):
    u, v = G.pixel_of(p, T, intr)
    return int(round(u)), int(round(v))


def _arrow(img, a, b, T, intr, col, th=2):
    cv2.arrowedLine(img, _px(a, T, intr), _px(b, T, intr), col, th, cv2.LINE_AA, tipLength=0.18)


def overlay(color_bgr, mask, out, T, intr, name=""):
    """The picture panel: mask outline, 3D tool axis, closing line + contacts, approach arrows (vertical = green, the best lean = orange)."""
    img = color_bgr.copy()
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(img, cnts, -1, YELLOW, 1, cv2.LINE_AA)
    C = np.array(out["grasp_centre"], float)
    ax = out["axis3d"]
    a = math.radians(out["axis_deg"])
    e = math.radians(ax["elevation_deg"])
    d3 = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    cv2.line(img, _px(C - d3 * 60, T, intr), _px(C + d3 * 60, T, intr), YELLOW, 1, cv2.LINE_AA)
    vert = next(c for c in out["candidates"] if c["label"] == "vertical")
    _arrow(img, C + np.array([0, 0, 90.0]), C, T, intr, GREEN, 2)
    lean = max((c for c in out["candidates"] if c["label"] != "vertical"), key=lambda c: c["score"], default=None)
    if lean is not None:
        R = out["_R"][lean["label"]]
        _arrow(img, C - R[:, 2] * 90.0, C, T, intr, ORANGE, 2)
    for p in vert["contacts_mm"]:
        cv2.circle(img, _px(p, T, intr), 4, CYAN, -1, cv2.LINE_AA)
    cv2.line(img, _px(vert["contacts_mm"][0], T, intr), _px(vert["contacts_mm"][1], T, intr), CYAN, 1, cv2.LINE_AA)
    cv2.circle(img, _px(C, T, intr), 3, WHITE, 1, cv2.LINE_AA)
    cv2.putText(img, name, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, WHITE, 1, cv2.LINE_AA)
    return img


def side_view(pts, out, size=(480, 480), scale=1.25):
    """Vertical plane through the tool axis at the grasp centre: s along the axis (right), height up. Tool profile from depth (dots)."""
    W, H = size
    img = np.full((H, W, 3), 28, np.uint8)
    base_y = H - 60
    ox = W // 2
    f = lambda s, z: (int(round(ox + s * scale)), int(round(base_y - z * scale)))          # noqa: E731
    cv2.line(img, (0, base_y), (W, base_y), GREY, 2)
    cv2.putText(img, "table (calibrated plane)", (8, base_y + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, GREY, 1, cv2.LINE_AA)
    C = np.array(out["grasp_centre"], float)
    a = math.radians(out["axis_deg"])
    ah = np.array([math.cos(a), math.sin(a), 0.0])
    tz = out["table_z_mm"] if "table_z_mm" in out else C[2] - out["assumed"].get("dz_mm", 5.0)
    if pts is not None and len(pts["h"]):
        s = (pts["P"][:, :2] - C[:2]) @ ah[:2]
        for si, hi in zip(s[::3], pts["h"][::3]):
            cv2.circle(img, f(si, hi), 1, YELLOW, -1)
    t_f = out.get("t_flange_cam")
    for label, col, R in (("vertical", GREEN, out["_R"]["vertical"]),) + (
            ((max((c for c in out["candidates"] if c["label"] != "vertical"), key=lambda c: c["score"])["label"], ORANGE, None),)
            if len(out["candidates"]) > 1 else ()):
        if R is None:
            R = out["_R"][label]
        w = out["tool_w_mm"]
        parts = TP.gripper_parts(C, R, w, out["assumed"]["tcp_offset_mm"] if "tcp_offset_mm" in out["assumed"] else (25.0, 0.0, 200.0), t_f)
        for name, corners in parts.items():
            q = np.array([f(float((c[:2] - C[:2]) @ ah[:2]), float(c[2] - out["table_z_mm"])) for c in corners], np.int32)
            hull = cv2.convexHull(q)
            cv2.polylines(img, [hull], True, col if not name == "camera" else (200, 120, 255), 1 if name != "body" else 1, cv2.LINE_AA)
            if name.startswith("pad"):
                cv2.fillConvexPoly(img, hull, col)
        cv2.putText(img, label, (8, 18 + (0 if label == "vertical" else 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
    cv2.circle(img, f(0, float(C[2] - out["table_z_mm"])), 3, WHITE, -1)
    cv2.putText(img, "side view: along the tool axis (yellow = depth points)", (8, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, GREY, 1, cv2.LINE_AA)
    return img


def info_panel(out, width, height=190):
    img = np.full((height, width, 3), 20, np.uint8)
    d, ax = out["depth"], out["axis3d"]
    best_lean = max((c for c in out["candidates"] if c["label"] != "vertical"), key=lambda c: c["score"], default=None)
    vert = next(c for c in out["candidates"] if c["label"] == "vertical")
    lines = [
        ("CHOSEN: %s   (offline only - nothing is sent, tilt limit of the robot %.1f deg)" % (out["chosen"].upper(), out["physical_tilt_limit_deg"]), GREEN if out["chosen"] == "vertical" else ORANGE),
        ("tool axis %.0f deg  ->  closing axis %.0f deg (yaw)   elevation %+.1f +- %.1f deg   rise %.1f mm / 70 mm" % (out["axis_deg"], out["closing_deg"], ax["elevation_deg"], min(ax["sigma_deg"], 99), ax["rise_mm"]), WHITE),
        ("depth: valid %.0f%%  below-table %.0f%%  noise %.1f mm  -> %s" % (100 * d["valid_frac"], 100 * d["below_frac"], d.get("noise_mm", 0), "reliable" if d["ok"] else "NOT reliable: " + d["why"]), WHITE if d["ok"] else RED),
        ("vertical: roll/pitch/yaw %s  score %.2f  check %s" % (tuple(vert["rpy_deg"]), vert["score"], "ok" if vert["check"]["ok"] else "; ".join(vert["check"]["problems"][:1])), GREEN),
    ]
    if best_lean:
        lines.append(("best lean (%s): tilt %.0f deg  rpy %s  score %.2f  centre shift for a %.0f mm TCP error: %.1f mm" % (
            best_lean["label"], best_lean["tilt_deg"], tuple(best_lean["rpy_deg"]), best_lean["score"], out["assumed"]["tcp_error_mm"], best_lean["centre_shift_mm_for_tcp_err"]), ORANGE))
    for r in out["reasons"][:2]:
        lines.append((r[:150], GREY))
    for i, (t, col) in enumerate(lines):
        cv2.putText(img, t[:int(width / 6.4)], (8, 20 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.46, col, 1, cv2.LINE_AA)
    return img


def compose(color_bgr, mask, out, pts, T, intr, name=""):
    left = overlay(color_bgr, mask, out, T, intr, name)
    right = side_view(pts, out, (480, left.shape[0]))
    top = np.hstack([left, right])
    return np.vstack([top, info_panel(out, top.shape[1])])
