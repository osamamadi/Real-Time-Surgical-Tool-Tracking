"""Independent offline evaluation of the scissors grasp: A original centroid rule / B new rule, fixed jaws / C new rule, orientation-aware jaws.
Saved real pictures only (data/raw_usb, READ ONLY). No robot, no dashboard, no calibration file is written. Physical sizes are PROVISIONAL.

    python eval_abc.py --repo <worktree to review> --jaw-axis x --out <dir>

The code under review is imported from --repo (so the same script judges any commit). Camera model for the saved pictures: the dataset
shots are taken from the Dec-14 view; the capture-pose calibration (hand_eye.json) is applied as if they were taken there.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time
import types

import cv2
import numpy as np

CLASSES = ("scissors_small", "scissors_large")
HERE = os.path.dirname(os.path.abspath(__file__))


def line_diff(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def load_dets(path_cache, repo, weights, img):
    if os.path.exists(path_cache):
        z = np.load(path_cache, allow_pickle=False)
        names, scores, masks = json.loads(str(z["names"])), z["scores"], z["masks"]
        return [types.SimpleNamespace(class_name=n, score=float(s), mask=m) for n, s, m in zip(names, scores, masks)]
    from or_dashboard.detector import YoloDetector
    global _DET
    if "_DET" not in globals():
        _DET = YoloDetector(weights, conf=0.35, bench_frames=0)
    dets = _DET.detect(img)
    np.savez_compressed(path_cache, names=json.dumps([d.class_name for d in dets]), scores=np.array([d.score for d in dets]),
                        masks=np.stack([d.mask for d in dets]) if dets else np.zeros((0,) + img.shape[:2], bool))
    return dets


def base_xy(depth, mask, u, v, T, intr, table_z, G):
    z = G.mask_depth_mm([depth.astype(np.float64)], mask)
    if z is not None:
        cam = np.array([(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z])
        b = T[:3, :3] @ cam + T[:3, 3]
        return float(b[0]), float(b[1])
    p = G.table_points(u, v, T, intr, table_z)[0]
    return float(p[0]), float(p[1])


def plan_axis_px(ax, cu, cv, T, intr, tz, G):
    """the long axis (orientation module, table frame) drawn into the picture at the centroid, as arm_move.plan() passes it to select()."""
    if ax["angle_deg"] is None:
        return None
    p0 = G.table_points(cu, cv, T, intr, tz)[0]
    a_ = math.radians(ax["angle_deg"])
    return G.pixel_of(p0 + np.array([10.0 * math.cos(a_), 10.0 * math.sin(a_), 0.0]), T, intr) - np.array([cu, cv])


def cut_off(mask, crop, edge_px):
    ys, xs = mask.nonzero()
    x0, y0, x1, y1 = crop
    return bool(xs.min() < x0 + edge_px or ys.min() < y0 + edge_px or xs.max() >= x1 - edge_px or ys.max() >= y1 - edge_px)


def vol_overlap(sel, others_mask):
    """pixels of the grasp volume (the rectangle between the two contact edges) that lie in ANOTHER tool's mask (an overlying / underlying tool)."""
    if not sel or not sel.get("ok") or others_mask is None:
        return None
    pads = sel["debug"].get("pads")
    if not pads:
        return None
    quad = np.round(np.array([pads[0][0], pads[0][1], pads[1][1], pads[1][0]])).astype(np.int32)
    r = np.zeros(others_mask.shape, np.uint8)
    cv2.fillPoly(r, [quad], 1)
    return int((r.astype(bool) & others_mask).sum())


def reason_class(text, debug):
    t = text or ""
    if t.startswith("closing direction"):
        return "jaws not across the tool (tilt)"
    if t.startswith("no colour picture"):
        return "no picture"
    if t.startswith("no safe grasp"):
        rb = (debug or {}).get("rejected_by") or {}
        top = next(iter(rb), "?")
        return {"blocked": "neighbour in the pad path", "not_flat": "contact not flat", "hole_near": "ring hole / gap too near",
                "hollow": "air between contacts", "no_contact": "pad leaves the tool", "thin": "too thin", "wide": "too wide"}.get(top, top)
    if t.startswith("ring end not reliable") or "measures" in t or "long axis is ambiguous" in t:
        return "axis / ring end not recognised"
    if "ring end" in t or "no long axis" in t or "mask too small" in t or "nothing solid" in t:
        return "axis / ring end not recognised"
    return t[:50] or "ok"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True)
    ap.add_argument("--data", default=r"C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking\data")
    ap.add_argument("--weights", default=r"C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking\models\v2\surgical_v2_best.pt")
    ap.add_argument("--cache", default=os.path.join(HERE, "cache"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--jaw-axis", choices=("x", "y"), default="x")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--pics", type=int, default=14, help="triptychs to save")
    args = ap.parse_args(argv)
    sys.path.insert(0, os.path.abspath(args.repo))
    from or_dashboard import grasp as G
    from or_dashboard import grasp_point as GP
    try:
        from or_dashboard import grasp_orientation as O
    except ImportError:
        O = None
    import inspect
    NEW_API = "axis_px" in inspect.signature(GP.select).parameters
    try:
        from or_dashboard import arm_move as AMV
        EDGE_PX = getattr(AMV, "EDGE_PX", 2)
    except Exception:
        EDGE_PX = 2
    TRAIN_CROP = (39, 31, 604, 387)
    os.makedirs(args.cache, exist_ok=True)
    os.makedirs(os.path.join(args.out, "pics"), exist_ok=True)
    he = json.load(open(os.path.join(args.data, "calib", "hand_eye.json"), encoding="utf-8"))
    T, tz, ref = np.array(he["T_base_cam"]), float(he["table_z_mm"]), he["reference_orientation"]["rotvec"]
    q_cap = json.load(open(os.path.join(args.data, "calib", "capture_pose.json"), encoding="utf-8"))["joints_rad"]
    jaw_fixed = G.jaw_direction(ref, args.jaw_axis)
    root = os.path.join(args.data, "raw_usb", "20261214")
    shots = []
    for p in sorted(glob.glob(os.path.join(root, "scene_*", "shot_1", "shot.json"))):
        tr = json.load(open(p, encoding="utf-8"))["truth"]["on_tray"]
        if any(t.get("tool") in CLASSES for t in tr):
            shots.append(os.path.dirname(p))
    if args.limit:
        shots = shots[:args.limit]
    rows, pics, t0 = [], {}, time.time()
    k7 = np.ones((7, 7), np.uint8)
    for n, d in enumerate(shots):
        scene = os.path.basename(os.path.dirname(d))
        img = cv2.imread(os.path.join(d, "color.png"))
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        intr = json.load(open(os.path.join(d, "intrinsics.json"), encoding="utf-8"))
        dets = load_dets(os.path.join(args.cache, scene + ".npz"), args.repo, args.weights, img)
        cat = scene.split("_", 2)[2]
        for j, x in enumerate(dets):
            if x.class_name not in CLASSES or x.score < 0.5:
                continue
            m = x.mask
            oth = [y for k, y in enumerate(dets) if k != j]
            raw_oth = np.zeros(x.mask.shape, bool)
            for y in oth:                                                          # other tools' masks as detected (no dilation), duplicates of this tool excluded
                if int((x.mask & y.mask).sum()) > 0.5 * min(int(x.mask.sum()), int(y.mask.sum())):
                    continue
                raw_oth |= y.mask
            try:
                obst = GP.obstacles_for(types.SimpleNamespace(mask=m), oth, 1.37)
            except TypeError:
                obst = GP.obstacles_for(types.SimpleNamespace(mask=m), oth)
            ys, xs = m.nonzero()
            cu, cv = float(xs.mean()), float(ys.mean())
            jpx0, ppm = G.jaw_in_picture(cu, cv, T, intr, tz, jaw_fixed)
            row = {"scene": scene, "cat": cat, "overlap": cat not in ("alone", "apart", "step0"), "class": x.class_name, "score": round(x.score, 2),
                   "jaw_axis": args.jaw_axis, "n_other": len(oth)}
            # ---------------- A: the original centroid rule, fixed jaws
            g = G.grasp_point(m, jpx0, ppm, G.DEFAULTS["min_width_mm"], G.DEFAULTS["max_width_mm"])
            chkA = chkA0 = None
            if g is None:
                row.update(A_point=False, A_valid=False, A_reject="no point")
            else:
                chkA = GP.check_point(x.class_name, m, img, jpx0, ppm, (g["u"], g["v"]), obst)
                chkA0 = GP.check_point(x.class_name, m, img, jpx0, ppm, (g["u"], g["v"]), None)
                row.update(A_point=True, A_u=round(g["u"], 1), A_v=round(g["v"], 1), A_on_hole=chkA.get("on_hole"), A_valid=chkA["ok"],
                           A_valid_alone=chkA0["ok"], A_reject=chkA["reject"] or "ok", A_pivot_off=chkA.get("pivot_offset_mm"),
                           A_blocked=chkA["reject"] == "blocked")
            old_xy = None if g is None else (g["u"], g["v"])
            # ---------------- B: new rule, fixed jaws
            cut = cut_off(m, TRAIN_CROP, EDGE_PX) if NEW_API else False
            shape = GP.largest_blob(m) if NEW_API else m
            axB = O.tool_axis(shape, T, intr, tz) if (O is not None and NEW_API) else None
            kwB = {"axis_px": plan_axis_px(axB, cu, cv, T, intr, tz, G)} if axB is not None else {}
            selB = GP.select(x.class_name, m, img, jpx0, ppm, obst, old_xy, **kwB)
            row["cut_off"] = cut
            if cut and selB["ok"]:
                selB = dict(selB, ok=False, reject="cut off at the picture edge", quality=0.0)
            row.update(B_ok=selB["ok"], B_reject="cut off at the edge" if selB["reject"] == "cut off at the picture edge" else reason_class(selB["reject"], selB["debug"]), B_quality=selB["quality"] if selB["ok"] else None,
                       B_pivot_off=selB.get("pivot_offset_mm"), B_hole_clear=selB.get("hole_clear_mm"), B_tilt=selB.get("tilt_deg"),
                       B_blocked=(not selB["ok"]) and reason_class(selB["reject"], selB["debug"]) == "neighbour in the pad path")
            row.update(B_length=selB["debug"].get("length_mm"), B_rings=sum(1 for hh in selB["debug"].get("holes", []) if hh["kind"] == "ring"),
                       B_vol_overlap_px=vol_overlap(selB, raw_oth))
            if selB["ok"]:
                row.update(B_u=round(selB["u"], 1), B_v=round(selB["v"], 1))
                bx, by = base_xy(depth, m, selB["u"], selB["v"], T, intr, tz, G)
                row.update(B_x=round(bx), B_y=round(by))
            # ---------------- C: new rule, orientation-aware jaws (what the integrated plan() does with rotation on)
            selC, o = None, None
            if O is None:
                row.update(C_ok=None, C_reject="orientation module missing in this tree")
            else:
                ax = O.tool_axis(shape if NEW_API else m, T, intr, tz)
                jt = O.target_jaw(ref, args.jaw_axis, ax) if ax["reliable"] else None
                jawC = jaw_fixed if jt is None else jt
                jpxC, ppmC = G.jaw_in_picture(cu, cv, T, intr, tz, jawC)
                kwC = {"axis_px": plan_axis_px(ax, cu, cv, T, intr, tz, G)} if NEW_API else {}
                selC = GP.select(x.class_name, m, img, jpxC, ppmC, obst, old_xy, **kwC)
                if cut and selC["ok"]:
                    selC = dict(selC, ok=False, reject="cut off at the picture edge", quality=0.0)
                row.update(C_axis_reliable=ax["reliable"], C_axis_reason=ax["reason"][:60], C_turn_deg=O.turn_for(ax, O.jaw_angle_deg(ref, args.jaw_axis)) if ax["reliable"] else 0,
                           C_selected_ok=selC["ok"], C_select_reject="cut off at the edge" if selC["reject"] == "cut off at the picture edge" else reason_class(selC["reject"], selC["debug"]))
                if selC["debug"].get("axis"):                                       # two long axes (mine, in the picture; the orientation's, in the base): do they agree?
                    pa = G.table_points([selC["debug"]["axis"][0][0], selC["debug"]["axis"][1][0]], [selC["debug"]["axis"][0][1], selC["debug"]["axis"][1][1]], T, intr, tz)
                    mine = math.degrees(math.atan2(pa[1][1] - pa[0][1], pa[1][0] - pa[0][0])) % 180.0
                    if ax["angle_deg"] is not None:
                        row["C_axis_disagree_deg"] = round(line_diff(mine, ax["angle_deg"]), 1)
                row.update(C_length=selC["debug"].get("length_mm"), C_rings=sum(1 for hh in selC["debug"].get("holes", []) if hh["kind"] == "ring"),
                           C_vol_overlap_px=vol_overlap(selC, raw_oth))
                final_ok, creason = False, ("cut off at the edge" if selC["reject"] == "cut off at the picture edge" else reason_class(selC["reject"], selC["debug"]))
                if selC["ok"]:
                    cx, cy = base_xy(depth, m, selC["u"], selC["v"], T, intr, tz, G)
                    o = O.plan(shape if NEW_API else m, T, intr, tz, ref, args.jaw_axis, G.DEFAULTS["opening_mm"], (int(round(cx)), int(round(cy))), 5, q_cap,
                               {"rotate": True, "j_limit_deg": 350.0}, ax)
                    row.update(C_u=round(selC["u"], 1), C_v=round(selC["v"], 1), C_x=int(round(cx)), C_y=int(round(cy)), C_rot_deg=o["rot_deg"],
                               C_orient_refused=o["refused"][:70])
                    if o["refused"]:
                        creason = "orientation: arm cannot turn here"
                    else:
                        final_deg = o["jaw_ref_deg"] + o["rot_deg"]                  # the closing line the robot will really use
                        used_deg = math.degrees(math.atan2(jawC[1], jawC[0]))
                        row["C_jaw_mismatch_deg"] = round(line_diff(final_deg, used_deg), 1)
                        fj = np.array([math.cos(math.radians(final_deg)), math.sin(math.radians(final_deg))])
                        jpxF, ppmF = G.jaw_in_picture(selC["u"], selC["v"], T, intr, tz, fj)
                        chkF = GP.check_point(x.class_name, m, img, jpxF, ppmF, (selC["u"], selC["v"]), obst)
                        row["C_recheck_ok"] = chkF["ok"]                              # re-judged AT the chosen point: flips when the choice was borderline
                        if row["C_jaw_mismatch_deg"] < 0.5:                           # same closing line as the selection used: valid by construction
                            final_ok, creason = True, "ok"
                        else:
                            final_ok = chkF["ok"]
                            creason = "ok" if final_ok else "final jaws differ from the selection's: " + (chkF["reject"] or "?")
                        row["C_valid_final"] = final_ok
                row.update(C_ok=final_ok, C_reject=creason, C_quality=selC["quality"] if final_ok else None,
                           C_pivot_off=selC.get("pivot_offset_mm") if final_ok else None,
                           C_blocked=(not selC["ok"]) and reason_class(selC["reject"], selC["debug"]) == "neighbour in the pad path")
            rows.append(row)
            # ---------------- picture A | B | C
            if x.class_name and (scene, x.class_name) not in pics:
                x0, y0 = max(0, int(cu) - 135), max(0, int(cv) - 135)
                crop = (x0, y0, min(img.shape[1], x0 + 270), min(img.shape[0], y0 + 270))
                outl = img.copy()
                cnts, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                cv2.drawContours(outl, cnts, -1, (0, 255, 255), 1)
                pa_ = GP.draw_overlay(outl, {"debug": {k: v for k, v in (chkA or {"debug": {}})["debug"].items() if k in ("pads", "contacts", "closing_line")}}, old_xy,
                                      "A original: %s%s" % ("no point" if chkA is None else (chkA["reject"] or "ok"), " IN HOLE" if row.get("A_on_hole") else ""), scale=2, crop=crop)
                pb_ = GP.draw_overlay(outl, selB, old_xy, ("B fixed jaws q=%.2f" % selB["quality"]) if selB["ok"] else "B REJECT: " + row["B_reject"][:30], scale=2, crop=crop)
                if selC is not None:
                    pc_ = GP.draw_overlay(outl, selC, old_xy, ("C oriented q=%.2f rot=%+d" % (selC["quality"], (o or {}).get("rot_deg", 0))) if row.get("C_ok") else "C REJECT: " + str(row.get("C_reject"))[:30], scale=2, crop=crop)
                else:
                    pc_ = np.zeros_like(pb_)
                pics[(scene, x.class_name)] = (row, np.hstack([pa_, pb_, pc_]))
        if (n + 1) % 15 == 0 or n + 1 == len(shots):
            print("  %d / %d pictures (%.0f s)" % (n + 1, len(shots), time.time() - t0), flush=True)
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(os.path.join(args.out, "rows_%s.csv" % args.jaw_axis), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    # pictures: a spread of cases per class, plus every case where B or C was rejected for a non-trivial reason
    chosen, per = [], {}
    for (scene, cls), (row, im) in pics.items():
        k = (cls, row["cat"])
        per[k] = per.get(k, 0) + 1
        if per[k] <= 2 or (not row.get("B_ok") and per[k] <= 3):
            chosen.append((cls, row["cat"], scene, im))
    for cls, cat, scene, im in chosen[:args.pics * 3]:
        cv2.imwrite(os.path.join(args.out, "pics", "%s_%s_%s.jpg" % (args.jaw_axis, cls, scene)), im, [cv2.IMWRITE_JPEG_QUALITY, 88])
    json.dump({"repo": os.path.abspath(args.repo), "jaw_axis": args.jaw_axis, "rows": len(rows)}, open(os.path.join(args.out, "run_%s.json" % args.jaw_axis), "w"))
    print("wrote %d rows" % len(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
