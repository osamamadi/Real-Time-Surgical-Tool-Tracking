"""Scissors grasp study: OLD rule (grasp.grasp_point) vs NEW rule (grasp_point.select) on saved pictures. Nothing moves, no robot, no
dashboard; the shared data folder is READ ONLY (the output goes to --out, by default this checkout's own data/reports/scissors_grasp).

    .venv\\Scripts\\python -m or_dashboard.tools.scissors_grasp_report --data <shared data folder> --weights <surgical_v2_best.pt>
        [--shots scene_015_alone/shot_1 scene_057_alone/shot_1 ...]   (default: shot 1 of every scene with a small / large scissors)

For every scissors_small / scissors_large detection:
  - the old point exactly as arm_move.plan makes it (hand_eye.json, the jaw line of the REF orientation, the mask's median depth)
  - the old point judged by the new pad model (is it on a hole? would both pads land flat on solid metal? ...)
  - the new point, quality 0..1 and the reject reason ("" if a point was found), base x, y in mm
  - the new rule with the CURRENT fixed jaw line (what the dashboard would do today without a turned gripper)
The pictures are saved dataset pictures, taken from the Dec-14 camera view: base x, y are what the point would be IF that picture had been
taken at the capture pose (same calibration) - good for comparing old with new, not an absolute target.
Writes: tools.csv, report.md, overlays/<scene>_<n>_<class>.png (left BEFORE, right AFTER).
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time

import numpy as np

from .. import grasp as G
from .. import grasp_point as GP
from .. import paths

CLASSES = ("scissors_small", "scissors_large")


def base_xy(depth, mask, u, v, T, intr, table_z):
    """The base x, y (mm) of pixel (u, v) the way arm_move.plan does it: the median depth of the whole mask (else the table plane)."""
    z = G.mask_depth_mm([depth.astype(np.float64)] if depth is not None else [], mask)
    if z is not None:
        cam = np.array([(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z])
        b = T[:3, :3] @ cam + T[:3, 3]
        return float(b[0]), float(b[1]), "mask depth %.0f mm" % z
    p = G.table_points(u, v, T, intr, table_z)[0]
    return float(p[0]), float(p[1]), "table plane"


def default_shots(root):
    out = []
    for p in sorted(glob.glob(os.path.join(root, "raw_usb", "*", "scene_*", "shot_1", "shot.json"))):
        try:
            truth = json.load(open(p, encoding="utf-8"))["truth"]["on_tray"]
        except (OSError, ValueError, KeyError):
            continue
        if any(t.get("tool") in CLASSES for t in truth):
            out.append(os.path.dirname(p))
    return out


def run(args, say=print):
    import cv2
    from ..detector import YoloDetector
    root = args.data
    he = json.load(open(os.path.join(root, "calib", "hand_eye.json"), encoding="utf-8"))
    T, table_z = np.array(he["T_base_cam"]), float(he["table_z_mm"])
    ref = he["reference_orientation"]["rotvec"]
    cfg, _ = G.settings(os.path.join(root, "calib", "grasp.json"))
    jaw = G.jaw_direction(ref, args.jaw_axis or cfg["jaw_axis"])
    det = YoloDetector(args.weights, conf=0.35, bench_frames=0)
    shots = [os.path.join(root, "raw_usb", "20261214", s) for s in args.shots] if args.shots else default_shots(root)
    if args.limit:
        shots = shots[:args.limit]
    os.makedirs(os.path.join(args.out, "overlays"), exist_ok=True)
    rows, t0 = [], time.time()
    k5 = np.ones((7, 7), np.uint8)
    for n, d in enumerate(shots):
        img = cv2.imread(os.path.join(d, "color.png"))
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        intr = json.load(open(os.path.join(d, "intrinsics.json"), encoding="utf-8"))
        scene = os.path.basename(os.path.dirname(d))
        dets = det.detect(img)
        for j, x in enumerate(dets):
            if x.class_name not in CLASSES or x.score < 0.5:
                continue
            others = np.zeros(x.mask.shape, bool)
            for k, y in enumerate(dets):
                if k == j:
                    continue
                inter = int((x.mask & y.mask).sum())
                if inter > 0.5 * min(int(x.mask.sum()), int(y.mask.sum())):      # the same tool seen under a second class name: not an obstacle
                    continue
                others |= y.mask
            others = cv2.dilate(others.astype(np.uint8), k5) > 0
            ys, xs = x.mask.nonzero()
            cu, cv = float(xs.mean()), float(ys.mean())
            jpx, ppm = G.jaw_in_picture(cu, cv, T, intr, table_z, jaw)
            old = G.grasp_point(x.mask, jpx, ppm, cfg["min_width_mm"], cfg["max_width_mm"])
            row = {"scene": scene, "class": x.class_name, "score": round(x.score, 2), "n_other_tools": len(dets) - 1, "ppm": round(ppm, 3)}
            ang, ratio = G.long_axis(x.mask, T, intr, table_z, jaw)
            row["axis_vs_fixed_jaw_deg"] = round(ang)
            if old is None:
                row.update(old_u=None, old_reject="old rule found no point")
                oc = {"ok": False, "reject": "old rule found no point", "debug": {}}
            else:
                oc = GP.check_point(x.class_name, x.mask, img, None, ppm, (old["u"], old["v"]), others)
                ox, oy, _ = base_xy(depth, x.mask, old["u"], old["v"], T, intr, table_z)
                row.update(old_u=round(old["u"], 1), old_v=round(old["v"], 1), old_x_mm=round(ox), old_y_mm=round(oy),
                           old_on_hole=oc.get("on_hole"), old_ok_by_pad_model=oc["ok"], old_reject=oc["reject"],
                           old_along_mm=oc.get("along_mm"), old_pivot_offset_mm=oc.get("pivot_offset_mm"), old_hole_clear_mm=oc.get("hole_clear_mm"))
            if old is not None:                                      # the tool's own geometry only (no neighbours): old point judged by the same pad model
                oa = GP.check_point(x.class_name, x.mask, img, None, ppm, (old["u"], old["v"]), None)
                row.update(old_ok_geometry_only=oa["ok"], old_reject_geometry_only=oa["reject"])
            na = GP.select(x.class_name, x.mask, img, None, ppm, None)
            row.update(new_ok_geometry_only=na["ok"], new_reject_geometry_only=na["reject"][:80])
            new = GP.select(x.class_name, x.mask, img, None, ppm, others, None if old is None else (old["u"], old["v"]))
            fixed = GP.select(x.class_name, x.mask, img, jpx, ppm, others)
            row.update(new_ok=new["ok"], new_quality=new["quality"], new_reject=new["reject"], fixed_jaw_ok=fixed["ok"],
                       fixed_jaw_reject=fixed["reject"][:90], tilt_vs_fixed_jaw_deg=fixed.get("tilt_deg"))
            if new["ok"]:
                nx, ny, how = base_xy(depth, x.mask, new["u"], new["v"], T, intr, table_z)
                row.update(new_u=round(new["u"], 1), new_v=round(new["v"], 1), new_x_mm=round(nx), new_y_mm=round(ny), new_width_mm=new["width_mm"],
                           new_along_mm=new["along_mm"], new_pivot_offset_mm=new["pivot_offset_mm"], new_hole_clear_mm=new["hole_clear_mm"],
                           depth_source=how)
                if old is not None:
                    row["moved_mm"] = round(math.hypot(new["u"] - old["u"], new["v"] - old["v"]) / ppm, 1)
            rows.append(row)
            # ---- picture: BEFORE | AFTER
            x0, y0 = max(0, int(cu) - 135), max(0, int(cv) - 135)
            crop = (x0, y0, min(img.shape[1], x0 + 270), min(img.shape[0], y0 + 270))
            outl = img.copy()
            cnts, _ = cv2.findContours(x.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(outl, cnts, -1, (0, 255, 255), 1)
            old_xy = None if old is None else (old["u"], old["v"])
            of = GP.check_point(x.class_name, x.mask, img, jpx, ppm, old_xy, others) if old is not None else {"debug": {}}     # the old point with TODAY's fixed jaw line
            row["old_ok_fixed_jaw"] = of.get("ok") if old is not None else None
            row["old_reject_fixed_jaw"] = of.get("reject") if old is not None else None
            left = GP.draw_overlay(outl, {"debug": {k: v for k, v in of.get("debug", {}).items() if k in ("pads", "contacts", "closing_line")}}, old_xy,
                                   "BEFORE: old rule + fixed jaw line  %s" % scene, crop=crop)
            right = GP.draw_overlay(outl, new, old_xy, "AFTER %s q=%.2f" % (x.class_name, new["quality"]) if new["ok"] else "AFTER: REJECTED", crop=crop)
            if not new["ok"]:
                cv2.putText(right, new["reject"][:70], (6, right.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
            cv2.imwrite(os.path.join(args.out, "overlays", "%s_%d_%s.png" % (scene, j, x.class_name)), np.hstack([left, right]))
        if (n + 1) % 10 == 0 or n + 1 == len(shots):
            say("  %d / %d pictures (%.0f s)" % (n + 1, len(shots), time.time() - t0))
    return rows


def lab_repro(args, say=print):
    """Re-create the 21 Dec lab condition from one clean saved picture: the scissors turned so that their long axis is 9 deg from the fixed
    jaw line (the dashboard's own warning in the lab log: 7-9 deg) and moved to pixel (294, 272); then the old rule, the new rule with the
    fixed jaw line, and the new rule with a gripper turned across the tool. Writes lab_axis9.png and lab_across.png."""
    import cv2
    from ..detector import YoloDetector
    root = args.data
    he = json.load(open(os.path.join(root, "calib", "hand_eye.json"), encoding="utf-8"))
    T, table_z = np.array(he["T_base_cam"]), float(he["table_z_mm"])
    cfg, _ = G.settings(os.path.join(root, "calib", "grasp.json"))
    ref = he["reference_orientation"]["rotvec"]
    jaw = G.jaw_direction(ref, "y")                          # the jaw axis the code assumed in the lab (no grasp.json): the logged condition
    jaw_real = G.jaw_direction(ref, args.jaw_axis or cfg["jaw_axis"])
    d = os.path.join(root, "raw_usb", "20261214", args.lab_repro, "shot_1")
    img = cv2.imread(os.path.join(d, "color.png"))
    intr = json.load(open(os.path.join(d, "intrinsics.json"), encoding="utf-8"))
    det = YoloDetector(args.weights, conf=0.35, bench_frames=0)
    mine = [x for x in det.detect(img) if x.class_name == "scissors_small"]
    if not mine:
        say("no scissors_small in %s" % args.lab_repro)
        return
    m = max(mine, key=lambda x: x.score).mask
    ys, xs = m.nonzero()
    pts = np.stack([xs, ys], 1).astype(float)
    c = pts.mean(0)
    jpx, ppm = G.jaw_in_picture(c[0], c[1], T, intr, table_z, jaw)
    a = np.linalg.eigh(np.cov((pts - c).T))[1][:, 1]
    os.makedirs(args.out, exist_ok=True)
    for name, target in (("lab_axis9", 9.0), ("lab_across", 90.0)):
        rot = math.degrees(math.atan2(jpx[1], jpx[0])) + target - math.degrees(math.atan2(a[1], a[0]))
        M = cv2.getRotationMatrix2D((float(c[0]), float(c[1])), -rot, 1.0)
        M[0, 2] += 294 - c[0]
        M[1, 2] += 272 - c[1]
        im2 = cv2.warpAffine(img, M, (640, 480), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        m2 = cv2.warpAffine(m.astype(np.uint8), M, (640, 480), flags=cv2.INTER_NEAREST) > 0
        old = G.grasp_point(m2, jpx, ppm)
        oxy = None if old is None else (old["u"], old["v"])
        of = GP.check_point("scissors_small", m2, im2, jpx, ppm, oxy) if old else {"debug": {}}
        new = GP.select("scissors_small", m2, im2, None, ppm, None, oxy)
        fixed = GP.select("scissors_small", m2, im2, jpx, ppm, None, oxy)
        ang, _ = G.long_axis(m2, T, intr, table_z, jaw)
        say("%s: axis %.0f deg from the jaw line; old point %s width %.1f mm on_hole=%s; new (turned gripper) %s q=%.2f; new with the fixed jaw line: %s" % (
            name, ang, None if old is None else (round(old["u"], 1), round(old["v"], 1)), old["width_mm"] if old else 0, of.get("on_hole"),
            (round(new["u"], 1), round(new["v"], 1)) if new["ok"] else "REJECTED", new["quality"], "accepted" if fixed["ok"] else "refused: " + fixed["reject"][:60]))
        cnts, _ = cv2.findContours(m2.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        o = im2.copy()
        cv2.drawContours(o, cnts, -1, (0, 255, 255), 1)
        crop = (159, 137, 429, 407)
        left = GP.draw_overlay(o, {"debug": {k: v for k, v in of.get("debug", {}).items() if k in ("pads", "contacts", "closing_line")}}, oxy,
                               "BEFORE: old rule, fixed jaw line (axis %.0f deg off it)" % ang, crop=crop)
        right = GP.draw_overlay(o, new if new["ok"] else fixed, oxy, "AFTER: gripper turned across the tool" if new["ok"] else "AFTER: REJECTED", crop=crop)
        cv2.imwrite(os.path.join(args.out, name + ".png"), np.hstack([left, right]))
        if target == 9.0 and (args.jaw_axis or cfg["jaw_axis"]) != "y":                          # the same picture, the jaw axis that is real
            jr, _ = G.jaw_in_picture(c[0], c[1], T, intr, table_z, jaw_real)
            old_r = G.grasp_point(m2, jr, ppm)
            xy_r = None if old_r is None else (old_r["u"], old_r["v"])
            of_r = GP.check_point("scissors_small", m2, im2, jr, ppm, xy_r) if old_r else {"debug": {}}
            new_r = GP.select("scissors_small", m2, im2, jr, ppm, None, xy_r)
            say("  with the real jaw axis %s: old point %s width %.1f mm on_hole=%s verdict %s; new %s q=%.2f" % (
                args.jaw_axis or cfg["jaw_axis"], None if old_r is None else (round(old_r["u"], 1), round(old_r["v"], 1)), old_r["width_mm"] if old_r else 0,
                of_r.get("on_hole"), of_r.get("reject") or "ok", (round(new_r["u"], 1), round(new_r["v"], 1)) if new_r["ok"] else "REJECTED", new_r["quality"]))
            left = GP.draw_overlay(o, {"debug": {k: v for k, v in of_r.get("debug", {}).items() if k in ("pads", "contacts", "closing_line")}}, xy_r,
                                   "BEFORE: old rule, REAL jaw axis %s" % (args.jaw_axis or cfg["jaw_axis"]), crop=crop)
            right = GP.draw_overlay(o, new_r, xy_r, "AFTER" if new_r["ok"] else "AFTER: REJECTED", crop=crop)
            cv2.imwrite(os.path.join(args.out, "lab_real_jaw_axis.png"), np.hstack([left, right]))


def write(rows, out):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(os.path.join(out, "tools.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    L = ["# Scissors grasp: old rule vs new rule", "", "Saved pictures only, nothing moved. Pad model: ASSUMED Robotiq 2F-85 catalogue values (pad %.0f mm, opening %.0f mm).  "
         "Closing direction = perpendicular to the scissors' long axis (what a correctly turned gripper gives)." % (GP.PAD_WIDTH_MM, GP.OPENING_MM), ""]
    for cls in CLASSES:
        rs = [r for r in rows if r["class"] == cls]
        if not rs:
            continue
        have_old = [r for r in rs if r.get("old_u") is not None]
        n_oth = sum(1 for r in rs if r["n_other_tools"] > 0)
        L += ["## %s (%d detections, %d with other tools in the picture)" % (cls, len(rs), n_oth), "",
              "| | old rule | new rule |", "|---|---|---|",
              "| a point exists | %d / %d | %d / %d |" % (len(have_old), len(rs), sum(1 for r in rs if r["new_ok"]), len(rs)),
              "| point is in a hole = in AIR (the mask is filled) | %d | 0 (by construction) |" % sum(1 for r in have_old if r.get("old_on_hole")),
              "| **tool alone**: both pads flat on solid metal, no hole near | %d / %d | %d / %d |" % (
                  sum(1 for r in have_old if r.get("old_ok_geometry_only")), len(rs), sum(1 for r in rs if r["new_ok_geometry_only"]), len(rs)),
              "| **with the other tools of the picture** (pads may not touch them) | %d / %d | %d / %d |" % (
                  sum(1 for r in have_old if r.get("old_ok_by_pad_model")), len(rs), sum(1 for r in rs if r["new_ok"]), len(rs)),
              "| median distance from the pivot (mm) | %s | %s |" % (_med([abs(r["old_pivot_offset_mm"]) for r in have_old if r.get("old_pivot_offset_mm") is not None]),
                                                                    _med([abs(r["new_pivot_offset_mm"]) for r in rs if r.get("new_pivot_offset_mm") is not None])),
              "| with TODAY's fixed jaw line, no turned gripper (tool within %.0f deg of perpendicular) | %d / %d | %d / %d |" % (
                  GP.MAX_TILT_DEG, sum(1 for r in have_old if r.get("old_ok_fixed_jaw")), len(rs), sum(1 for r in rs if r["fixed_jaw_ok"]), len(rs)), ""]
        why = {}
        for r in have_old:
            if not r.get("old_ok_geometry_only"):
                why[r["old_reject_geometry_only"]] = why.get(r["old_reject_geometry_only"], 0) + 1
        if why:
            L += ["Old point (tool alone) rejected by the pad model because: " + ", ".join("%s x%d" % kv for kv in sorted(why.items(), key=lambda kv: -kv[1])), ""]
        nw = {}
        for r in rs:
            if not r["new_ok"]:
                nw[r["new_reject"][:100]] = nw.get(r["new_reject"][:100], 0) + 1
        if nw:
            L += ["New rule refused: " + "; ".join("%s x%d" % kv for kv in nw.items()), ""]
    L += ["## Per detection", "", "| picture | class | old px | old base x,y | old verdict | new px | new base x,y | quality | reject |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            r["scene"], r["class"], "(%s, %s)" % (r.get("old_u"), r.get("old_v")) if r.get("old_u") is not None else "-",
            "%s, %s" % (r.get("old_x_mm"), r.get("old_y_mm")) if r.get("old_u") is not None else "-",
            ("on hole; " if r.get("old_on_hole") else "") + (r.get("old_reject") or "ok"),
            "(%s, %s)" % (r.get("new_u"), r.get("new_v")) if r["new_ok"] else "-",
            "%s, %s" % (r.get("new_x_mm"), r.get("new_y_mm")) if r["new_ok"] else "-", r["new_quality"] if r["new_ok"] else "-", r["new_reject"][:80] or "-"))
    open(os.path.join(out, "report.md"), "w", encoding="utf-8").write("\n".join(L) + "\n")


def _med(x):
    return "%.1f" % float(np.median(x)) if x else "-"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--data", default=paths.DATA_DIR, help="the (shared) data folder: READ ONLY")
    ap.add_argument("--weights", default=paths.DEFAULT_WEIGHTS)
    ap.add_argument("--out", default=os.path.join(paths.REPORTS, "scissors_grasp"))
    ap.add_argument("--shots", nargs="*", help="scene_xxx/shot_1 ... under raw_usb/20261214")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--jaw-axis", choices=("x", "y"), help="override the jaw axis (else data/calib/grasp.json, else y)")
    ap.add_argument("--lab-repro", metavar="SCENE", help="only re-create the 21 Dec lab case from this scene (e.g. scene_006_step0)")
    args = ap.parse_args(argv)
    if args.lab_repro:
        lab_repro(args)
        return 0
    rows = run(args)
    os.makedirs(args.out, exist_ok=True)
    write(rows, args.out)
    print("wrote %d rows to %s" % (len(rows), args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
