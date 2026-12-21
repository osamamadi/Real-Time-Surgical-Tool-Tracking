"""viewpose.py - the wrist camera from any pose (eye-in-hand): T_base_cam = T_base_flange(now) @ T_flange_cam.

T_flange_cam (camera -> flange, mm) is FIXED. It is computed once from hand_eye.json (the calibration's T_base_cam at the capture pose) and
the capture pose's TCP pose:  T_flange_cam = inv(T_base_flange at capture) @ T_base_cam,   T_base_flange = T_tcp @ inv(T_tcp_offset),
and stored in hand_eye.json (the old file is backed up). All matrices here are in millimetres.
"""
import json
import math
import os

import numpy as np

NEAR_MM = 300.0                  # camera closer than this to the table along its axis: the D415 gives no depth
VIEW_HEIGHT_MM = 100.0           # further than this from the capture height ...
VIEW_TILT_DEG = 15.0             # ... or this from the capture tilt: the detector was trained from another view
CROP_POS_MM, CROP_ROT_DEG = 10.0, 2.0       # "the capture view": only there the training crop is used, elsewhere the full picture
SHADE_STEP = 4                   # pixels: resolution of the reach shading


class ViewError(ValueError):
    pass


def pose_matrix(pose_mm):
    """[x, y, z (mm), rx, ry, rz (rotation vector, rad)] -> 4x4 in mm."""
    from robot.tcp_offset import pose_to_matrix
    return pose_to_matrix(list(pose_mm))


def flange_matrix(tcp_m, offset_m):
    """The flange pose (4x4, mm) from the active TCP pose and the active TCP offset, both [x y z (m), rotvec] as the robot reports them."""
    t = pose_matrix([v * 1000.0 for v in tcp_m[:3]] + list(tcp_m[3:6]))
    o = pose_matrix([v * 1000.0 for v in offset_m[:3]] + list(offset_m[3:6]))
    return t @ np.linalg.inv(o)


def angle_between(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def pose_differs(A, B, mm, deg):
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3])) > mm or angle_between(A[:3, :3], B[:3, :3]) > deg


def tool_tilt_deg(flange, tcp_offset_m, ref_rotvec):
    """How far the tool's orientation NOW is from the calibration's reference orientation (the robot refuses moves over 3 deg)."""
    from robot.tcp_offset import rotvec_to_matrix
    R = flange[:3, :3] @ rotvec_to_matrix(list(tcp_offset_m[3:6]))
    return angle_between(rotvec_to_matrix(ref_rotvec), R)


def flange_cam_from(doc):
    """T_flange_cam (4x4, mm) computed from a hand_eye.json document."""
    try:
        T_base_cam = np.array(doc["T_base_cam"], float)
        tcp = [float(v) for v in doc["capture_pose"]["tcp_pose"]]
        off = [float(v) / 1000.0 for v in doc["tcp_offset_mm"]] + [float(v) for v in (doc.get("tcp_offset_rotvec") or [0, 0, 0])]
        if T_base_cam.shape != (4, 4) or len(tcp) != 6 or len(off) != 6:
            raise ValueError("wrong sizes")
    except (KeyError, TypeError, ValueError) as e:
        raise ViewError("hand_eye.json cannot give the camera-to-flange transform: %s" % e)
    return np.linalg.inv(flange_matrix(tcp, off)) @ T_base_cam


def flange_cam(doc):
    """The stored T_flange_cam of a hand_eye.json document, else computed from it."""
    stored = doc.get("T_flange_cam")
    if stored is not None:
        T = np.array(stored, float)
        if T.shape == (4, 4):
            return T
    return flange_cam_from(doc)


def store_flange_cam(path, log=print):
    """Compute T_flange_cam ONCE and write it into hand_eye.json (backup first). -> True if the file was changed."""
    with open(path, "r", encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("T_flange_cam") is not None:
        return False
    T = flange_cam_from(doc)
    doc["T_flange_cam"] = [[round(float(v), 6) for v in row] for row in T]
    doc["T_flange_cam_note"] = ("camera -> flange (mm), from T_base_cam and the capture pose: T_base_cam(now) = T_base_flange(now) @ this")
    from .calib import _backup, _write_json
    backup = _backup(path)
    _write_json(path, doc)
    log("calibration: camera-to-flange transform added to %s (old file kept as %s)" % (os.path.basename(path), os.path.basename(backup or "-")))
    return True


# ------------------------------------------------------------------------------------------------ what this view looks like
def axis_distance(T_base_cam, table_z):
    """mm from the camera to the table along its optical axis (inf if the axis does not point down)."""
    d = T_base_cam[2, 2]
    if d >= -1e-6:
        return float("inf")
    return float((table_z - T_base_cam[2, 3]) / d)


def view_metrics(T_base_cam, table_z):
    axis = T_base_cam[:3, 2]
    return {"distance": axis_distance(T_base_cam, table_z), "height": float(T_base_cam[2, 3] - table_z),
            "tilt": math.degrees(math.acos(max(-1.0, min(1.0, -float(axis[2])))))}


def view_warning(T_base_cam, table_z, capture_T):
    """One short line, or "": "too close - no depth" beats "view differs from training"."""
    now, cap = view_metrics(T_base_cam, table_z), view_metrics(capture_T, table_z)
    if now["distance"] < NEAR_MM:
        return "too close - no depth"
    if abs(now["height"] - cap["height"]) > VIEW_HEIGHT_MM or abs(now["tilt"] - cap["tilt"]) > VIEW_TILT_DEG:
        return "view differs from training - detection may be weaker"
    return ""


def is_capture_view(T_base_cam, capture_T):
    """Is the camera where it was for the calibration (and the training pictures)? Then the training crop applies."""
    return not pose_differs(T_base_cam, capture_T, CROP_POS_MM, CROP_ROT_DEG)


def rays_to_table(us, vs, T_base_cam, intr, z_mm):
    """Where the camera rays of pixels (us, vs) cross base z = z_mm: (points n x 3, ok n: the ray does hit the table ahead)."""
    us, vs = np.asarray(us, float), np.asarray(vs, float)
    rays = np.stack([(us - intr["ppx"]) / intr["fx"], (vs - intr["ppy"]) / intr["fy"], np.ones_like(us)], axis=1)
    d = rays @ T_base_cam[:3, :3].T
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (z_mm - T_base_cam[2, 3]) / d[:, 2]
    ok = np.isfinite(s) & (s > 0)
    pts = d * np.where(ok, s, 0.0)[:, None] + T_base_cam[:3, 3]
    return pts, ok


def shade(T_base_cam, intr, table_z, box_mm, reach=None, width=640, height=480, step=SHADE_STEP):
    """What the arm cannot reach, as picture rectangles [[x0, y0, x1, y1], ...] (red on the page): table points outside the XY box, or
    inside it where the reach map says no (code 0). The map is in the BASE frame, so this is right from any pose."""
    us = np.arange(step / 2.0, width, step)
    vs = np.arange(step / 2.0, height, step)
    U, V = np.meshgrid(us, vs)
    pts, ok = rays_to_table(U.ravel(), V.ravel(), T_base_cam, intr, table_z)
    x, y = pts[:, 0], pts[:, 1]
    bad = (x < box_mm["x_lo"]) | (x > box_mm["x_hi"]) | (y < box_mm["y_lo"]) | (y > box_mm["y_hi"])
    if reach is not None:
        i = np.round((x - reach["x0_mm"]) / reach["step_mm"]).astype(int)
        j = np.round((y - reach["y0_mm"]) / reach["step_mm"]).astype(int)
        inside = (i >= 0) & (i < reach["nx"]) & (j >= 0) & (j < reach["ny"])
        code = np.ones(len(x), int)
        code[inside] = reach["_code"][i[inside], j[inside]]
        bad |= (code == 0)
    bad &= ok
    grid = bad.reshape(len(vs), len(us))
    out = []
    for r, row in enumerate(grid):                        # merge each row's runs of cells into one rectangle
        c = 0
        while c < len(row):
            if row[c]:
                start = c
                while c < len(row) and row[c]:
                    c += 1
                out.append([int(start * step), int(r * step), int(min(width, c * step)), int(min(height, (r + 1) * step))])
            else:
                c += 1
    return out
