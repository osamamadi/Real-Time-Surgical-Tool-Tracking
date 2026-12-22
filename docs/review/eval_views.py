"""Simulated camera poses from REAL saved pictures (items 2-6 of the review): the picture is re-rendered for a virtual camera that looks at the same
table point from another distance / tilt / roll (plane homography through the calibration; the tool's own few mm of height are ignored), the
detector is run on the re-rendered picture (full frame, like the non-capture views of the any-pose camera), and the scissors rule is run
with that view's T_base_cam exactly as plan() would. Compared with the same tool in the original view.

    python eval_views.py --repo <worktree> --jaw-axis x --out <dir> [--per-class 10]
"""
import argparse
import csv
import json
import math
import os
import sys
import types

import cv2
import numpy as np

CLASSES = ("scissors_small", "scissors_large")


def rotx(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rotz(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_view(T0, P, D, tilt, roll):
    R = T0[:3, :3] @ rotz(roll) @ rotx(tilt)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = P - D * R[:, 2]
    return T


def warp(img, T0, T1, intr, tz, G):
    h, w = img.shape[:2]
    U, V = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    X = G.table_points(U.ravel(), V.ravel(), T1, intr, tz)
    cam = (X - T0[:3, 3]) @ T0[:3, :3]
    mx = (cam[:, 0] / cam[:, 2] * intr["fx"] + intr["ppx"]).reshape(h, w).astype(np.float32)
    my = (cam[:, 1] / cam[:, 2] * intr["fy"] + intr["ppy"]).reshape(h, w).astype(np.float32)
    return cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), (mx, my)


def to_base(uv, T, intr, z, G):
    return G.table_points([uv[0]], [uv[1]], T, intr, z)[0][:2]


def line_diff(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def run_one(cls, img, ref_pt_px, T, intr, tz, jaw_axis, ref, G, GP, O, rawdet):
    """-> (row dict, sel) for the scissors nearest ref_pt_px in this picture."""
    res = rawdet(img)
    cand = [d for d in res if d["class_name"] == cls or d.get("class_name") == cls]
    names = {i: n for i, n in enumerate(("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers"))}
    dets = []
    for d in res:
        n = names.get(int(d["class_id"]), str(d["class_name"]))
        dets.append(types.SimpleNamespace(class_name=n, score=float(d["conf"]), mask=np.asarray(d["mask"], bool)))
    mine = [d for d in dets if d.class_name == cls and d.score >= 0.5]
    out = {"detected": False}
    if not mine:
        return out, None
    best, bd = None, 1e9
    for d in mine:
        ys, xs = d.mask.nonzero()
        dist = math.hypot(xs.mean() - ref_pt_px[0], ys.mean() - ref_pt_px[1])
        if dist < bd:
            best, bd = d, dist
    if bd > 80:
        return out, None
    m = best.mask
    ys, xs = m.nonzero()
    h, w = m.shape
    out.update(detected=True, touches_border=bool(xs.min() <= 1 or ys.min() <= 1 or xs.max() >= w - 2 or ys.max() >= h - 2), mask_px=int(m.sum()), score=round(best.score, 2))
    oth = [d for d in dets if d is not best]
    obst = GP.obstacles_for(best, oth)
    cu, cv = float(xs.mean()), float(ys.mean())
    jaw = G.jaw_direction(ref, jaw_axis)
    ax = O.tool_axis(m, T, intr, tz)
    jt = O.target_jaw(ref, jaw_axis, ax) if ax["reliable"] else None
    jpx, ppm = G.jaw_in_picture(cu, cv, T, intr, tz, jaw if jt is None else jt)
    sel = GP.select(cls, m, img, jpx, ppm, obst, None)
    out.update(ppm=round(ppm, 3), axis_reliable=ax["reliable"], ok=sel["ok"], reject=sel["reject"][:90], quality=sel["quality"] if sel["ok"] else None,
               rings=sum(1 for hh in sel["debug"].get("holes", []) if hh["kind"] == "ring"), length_mm=sel["debug"].get("length_mm"))
    return out, sel


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True)
    ap.add_argument("--data", default=r"C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking\data")
    ap.add_argument("--weights", default=r"C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking\models\v2\surgical_v2_best.pt")
    ap.add_argument("--cache", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "cache"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--jaw-axis", choices=("x", "y"), default="x")
    ap.add_argument("--per-class", type=int, default=10)
    args = ap.parse_args(argv)
    sys.path.insert(0, os.path.abspath(args.repo))
    from or_dashboard import grasp as G
    from or_dashboard import grasp_orientation as O
    from or_dashboard import grasp_point as GP
    from or_dashboard.detector import Detector
    os.makedirs(args.out, exist_ok=True)
    rawdet = Detector(args.weights, conf=0.35)
    he = json.load(open(os.path.join(args.data, "calib", "hand_eye.json"), encoding="utf-8"))
    T0, tz, ref = np.array(he["T_base_cam"]), float(he["table_z_mm"]), he["reference_orientation"]["rotvec"]
    root = os.path.join(args.data, "raw_usb", "20261214")
    # reference tools: clean pictures (alone / apart), first N per class
    picks = []
    for cls in CLASSES:
        n = 0
        for cat in ("alone", "apart"):
            for scene in sorted(os.listdir(root)):
                if not scene.startswith("scene_") or not scene.endswith("_" + cat):
                    continue
                cp = os.path.join(args.cache, scene + ".npz")
                if not os.path.exists(cp) or n >= args.per_class:
                    continue
                z = np.load(cp)
                names = json.loads(str(z["names"]))
                if names.count(cls) == 1:
                    k = names.index(cls)
                    if z["scores"][k] >= 0.8:
                        picks.append((cls, scene, k))
                        n += 1
    views = [("ref", 443, 0, 0)] + [("dist%d" % d, d, 0, 0) for d in (300, 350, 400, 520, 600)] + [("tilt%d" % t, 443, t, 0) for t in (5, 10, 15)] + \
            [("roll%d" % r, 443, 0, r) for r in (45, 90, 135)] + [("close350_tilt10", 350, 10, 30)]
    rows = []
    for cls, scene, k in picks:
        d = os.path.join(root, scene, "shot_1")
        img0 = cv2.imread(os.path.join(d, "color.png"))
        intr = json.load(open(os.path.join(d, "intrinsics.json"), encoding="utf-8"))
        z = np.load(os.path.join(args.cache, scene + ".npz"))
        m0 = z["masks"][k]
        ys, xs = m0.nonzero()
        c0 = (float(xs.mean()), float(ys.mean()))
        P = G.table_points(c0[0], c0[1], T0, intr, tz)[0]
        ref_row, ref_sel = None, None
        # the reference: the original picture, C rule
        r0, s0 = run_one(cls, img0, c0, T0, intr, tz, args.jaw_axis, ref, G, GP, O, rawdet)
        ref_row, ref_sel = r0, s0
        ref_pt = None if (s0 is None or not s0["ok"]) else to_base((s0["u"], s0["v"]), T0, intr, tz, G)
        ref_piv = None if s0 is None or "pivot" not in s0["debug"] else to_base(s0["debug"]["pivot"], T0, intr, tz, G)
        ref_len = None if s0 is None else s0["debug"].get("length_mm")
        for name, D, tilt, roll in views:
            T1 = make_view(T0, P, D, tilt, roll)
            img1, _maps = warp(img0, T0, T1, intr, tz, G)
            row = {"class": cls, "scene": scene, "view": name, "D": D, "tilt": tilt, "roll": roll}
            if name == "ref":
                r, sel = ref_row, ref_sel
                T1, img1 = T0, img0
            else:
                u1, v1 = G.pixel_of(P, T1, intr)
                r, sel = run_one(cls, img1, (u1, v1), T1, intr, tz, args.jaw_axis, ref, G, GP, O, rawdet)
            row.update(r)
            if sel is not None and r.get("detected"):
                dbg = sel["debug"]
                if ref_len and dbg.get("length_mm"):
                    row["length_err_pct"] = round(100.0 * (dbg["length_mm"] - ref_len) / ref_len, 1)       # wrong pixel-to-mm scale shows up here
                if ref_piv is not None and dbg.get("pivot"):
                    row["pivot_d_mm"] = round(float(np.linalg.norm(to_base(dbg["pivot"], T1, intr, tz, G) - ref_piv)), 1)
                if sel["ok"] and ref_pt is not None:
                    pt = to_base((sel["u"], sel["v"]), T1, intr, tz, G)
                    row["point_d_mm"] = round(float(np.linalg.norm(pt - ref_pt)), 1)
                    # the chosen point, seen in the ORIGINAL picture: is it on solid metal there? (ground truth holes of the real picture)
                    pb = G.table_points(sel["u"], sel["v"], T1, intr, tz)[0]
                    p0 = G.pixel_of(pb, T0, intr)
                    iu, iv = int(round(p0[0])), int(round(p0[1]))
                    holes = GP.find_holes(m0, img0, 1.37) or []
                    hole_any = np.zeros(m0.shape, bool)
                    for hh in holes:
                        hole_any |= hh["mask"]
                    inside = 0 <= iv < m0.shape[0] and 0 <= iu < m0.shape[1]
                    row["on_tool_in_original"] = bool(inside and m0[iv, iu])
                    row["on_hole_in_original"] = bool(inside and hole_any[iv, iu])
                    # the fingertip pads in base mm: width, thickness, and the angle between the pad's width side and the closing line
                    pads = dbg.get("pads")
                    if pads:
                        B = [G.table_points([c[0]], [c[1]], T1, intr, tz)[0][:2] for c in pads[0]]
                        row["pad_w_mm"] = round(float(np.linalg.norm(B[1] - B[0])), 1)
                        row["pad_t_mm"] = round(float(np.linalg.norm(B[2] - B[1])), 1)
                        cl = dbg["closing_line"]
                        C0, C1 = [G.table_points([c[0]], [c[1]], T1, intr, tz)[0][:2] for c in cl]
                        a1 = math.degrees(math.atan2(*(B[1] - B[0])[::-1]))
                        a2 = math.degrees(math.atan2(*(C1 - C0)[::-1]))
                        row["pad_vs_close_deg"] = round(line_diff(a1, a2), 1)
            rows.append(row)
        print(cls, scene, "done", flush=True)
    keys = []
    for r in rows:
        for kk in r:
            if kk not in keys:
                keys.append(kk)
    with open(os.path.join(args.out, "views_%s.csv" % args.jaw_axis), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    # depth / table-plane fallback on the real pictures (item 6)
    drows = []
    for cls, scene, k in picks:
        d = os.path.join(root, scene, "shot_1")
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        intr = json.load(open(os.path.join(d, "intrinsics.json"), encoding="utf-8"))
        z = np.load(os.path.join(args.cache, scene + ".npz"))
        m0 = z["masks"][k]
        vals = depth[m0]
        nvalid = int((vals > 0).sum())
        zmask = G.mask_depth_mm([depth.astype(np.float64)], m0)
        ys, xs = m0.nonzero()
        u, v = float(xs.mean()), float(ys.mean())
        row = {"class": cls, "scene": scene, "mask_px": int(m0.sum()), "depth_valid_pct": round(100.0 * nvalid / m0.sum(), 1)}
        if zmask is not None:
            cam = np.array([(u - intr["ppx"]) / intr["fx"] * zmask, (v - intr["ppy"]) / intr["fy"] * zmask, zmask])
            b = T0[:3, :3] @ cam + T0[:3, 3]
            row.update(zmask=round(zmask, 1), height_mm=round(float(b[2] - tz), 1), believable=bool(tz - 15.0 <= b[2] <= tz + 60.0))
            for h in (0.0, 8.0):
                pf = G.table_points(u, v, T0, intr, tz + h)[0]
                row["xy_diff_mm_plane_at_+%d" % h] = round(float(np.linalg.norm(pf[:2] - b[:2])), 1)
        else:
            row.update(zmask=None, believable=False)
        drows.append(row)
    keys = list(drows[0].keys()) + [k for r in drows for k in r if k not in drows[0]]
    keys = list(dict.fromkeys(keys))
    with open(os.path.join(args.out, "depth_fallback.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(drows)
    print("wrote", len(rows), "view rows,", len(drows), "depth rows")


if __name__ == "__main__":
    sys.exit(main())
