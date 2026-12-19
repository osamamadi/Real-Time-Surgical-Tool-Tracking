"""Step 2 study: which 3D numbers per tool are reliable? Runs v2 on every saved RealSense frame of raw_usb (colour + aligned depth),
measures every detected tool with pose3d.py and writes tables to or_dashboard/data/pose_study/. READ ONLY on the dataset.

    tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard.tools.pose_study

Outputs: tools.csv (one row per detected tool), frames.csv (plane fit per frame), pairs.csv (on-top per touching pair),
numbers.md (all the tables), examples/*.jpg (axis arrow, grasp point, jaw line). pose_study.md is written by hand from numbers.md.
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics as st
import sys
import time
from collections import defaultdict

import numpy as np

from .. import DATA, REPO                                      # noqa: F401
from .. import pose3d as P3
from ..detector import CLASSES, TRAIN_CROP, YoloDetector

RAW_USB = os.path.join(REPO, "tray_brain", "vision", "dataset", "raw_usb")
REF_SCENES = {"stick": 2, "scissors": 3, "round box": 4, "scissors_large": 5, "scissors_small": 6, "tweezers": 7}   # step 0, one tool
COLORS = {"stick": (255, 157, 79), "scissors": (139, 210, 63), "round box": (192, 198, 25), "scissors_large": (207, 111, 255),
          "scissors_small": (46, 154, 255), "tweezers": (77, 225, 255)}                                          # BGR, as the page


def shots(root):
    out = []
    for p in sorted(glob.glob(os.path.join(root, "*", "scene_*", "shot_*", "color.png"))):
        d = os.path.dirname(p)
        if os.path.exists(os.path.join(d, "depth_mm.png")) and os.path.exists(os.path.join(d, "intrinsics.json")):
            out.append(d)
    return out


def scene_info(d):
    parts = os.path.normpath(d).split(os.sep)
    scene, shot = parts[-2], parts[-1]
    no, cat = scene.split("_", 2)[1], scene.split("_", 2)[2]
    try:
        with open(os.path.join(d, "shot.json"), "r", encoding="utf-8") as f:
            truth = json.load(f).get("truth") or {}
    except (OSError, ValueError):
        truth = {}
    return int(no), cat, int(shot.split("_")[1]), truth


def run(root, out_dir, limit=None, say=print):
    import cv2
    det = YoloDetector("surgical_v2_best.pt", conf=0.35, bench_frames=0)
    os.makedirs(out_dir, exist_ok=True)
    rows, frames, pairs, keep = [], [], [], {}
    todo = shots(root)[:limit] if limit else shots(root)
    t0 = time.time()
    for i, d in enumerate(todo):
        color = cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR)
        depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
        with open(os.path.join(d, "intrinsics.json"), "r", encoding="utf-8") as f:
            intr = json.load(f)
        no, cat, shot, truth = scene_info(d)
        dets = det.detect(color)
        masks = [x.mask for x in dets]
        plane = P3.table_plane(depth, intr, TRAIN_CROP, masks)
        cam_h, cam_tilt = P3.camera_pose_vs_table(plane)
        frame = P3.TableFrame(intr, plane, TRAIN_CROP)
        frames.append({"scene": no, "type": cat, "shot": shot, "n_tools": len(dets), "cam_height_mm": cam_h, "cam_tilt_deg": cam_tilt,
                       "plane_res_std_mm": plane["res_std"], "plane_inliers": plane["inliers"], "plane_points": plane["points"],
                       "depth_valid_share": float((depth > 0).mean())})
        layers = truth.get("layers") or {}
        unders = set(truth.get("unders") or [])
        on_tray = [t["tool"] for t in truth.get("on_tray") or []]
        k3 = np.ones((5, 5), np.uint8)
        for j, x in enumerate(dets):
            others = np.zeros(depth.shape, bool)
            for k, y in enumerate(dets):
                if k != j:
                    others |= y.mask
            others = cv2.dilate(others.astype(np.uint8), k3) > 0
            m = P3.measure(x.class_name, x.mask, depth, intr, plane, frame, TRAIN_CROP, others)
            m.update(scene=no, type=cat, shot=shot, score=x.score, on_card=x.class_name in on_tray, under=x.class_name in unders,
                     layer=layers.get(x.class_name), n_same=sum(1 for y in dets if y.class_name == x.class_name))
            rows.append(m)
        for r in P3.on_top(masks, [x.class_name for x in dets], depth, intr, plane):
            rel = [q for q in truth.get("relations") or [] if {q["a"], q["b"]} == {r["a"], r["b"]}]
            r.update(scene=no, type=cat, shot=shot, truth_top=rel[0]["a"] if rel else None, truth_kind=rel[0]["kind"] if rel else None,
                     layer_a=layers.get(r["a"]), layer_b=layers.get(r["b"]))
            pairs.append(r)
        keep[d] = (no, cat, shot)
        if (i + 1) % 50 == 0 or i + 1 == len(todo):
            say("  %d / %d frames (%.0f s)" % (i + 1, len(todo), time.time() - t0))
    return rows, frames, pairs


# ---------------------------------------------------------------------------------------------------------------- statistics
def med(x):
    x = [v for v in x if v is not None and not (isinstance(v, float) and math.isnan(v))]
    return st.median(x) if x else None


def pct(x, q):
    x = [v for v in x if v is not None]
    return float(np.percentile(x, q)) if x else None


def circ_std(degs, period):
    """Circular std (deg) of angles with the given period (360 directed, 180 axis only)."""
    a = np.radians(np.asarray(degs) * (360.0 / period))
    R = math.hypot(np.cos(a).mean(), np.sin(a).mean())
    return math.degrees(math.sqrt(max(0.0, -2 * math.log(max(R, 1e-12))))) * (period / 360.0)


def repeatability(rows):
    """Per (scene, class) detected exactly once in >= 2 shots: std over the shots of each number. -> {class: {param: [stds]}}"""
    by = defaultdict(list)
    for r in rows:
        if r["n_same"] == 1 and not r["at_crop_edge"]:
            by[(r["scene"], r["class"])].append(r)
    out = defaultdict(lambda: defaultdict(list))
    flips = defaultdict(lambda: [0, 0])
    scal = {"X": lambda r: r["table_xyz"][0], "Y": lambda r: r["table_xyz"][1], "Z (median h)": lambda r: r["h_median"],
            "top h (p90)": lambda r: r["h_top90"], "cam X": lambda r: r["cam_xyz"][0] if r["cam_xyz"] else None,
            "cam Y": lambda r: r["cam_xyz"][1] if r["cam_xyz"] else None, "cam Z": lambda r: r["cam_xyz"][2] if r["cam_xyz"] else None,
            "centre u px": lambda r: r["centre_px"][0], "centre v px": lambda r: r["centre_px"][1],
            "length": lambda r: r["length_mm"], "width": lambda r: r["width_mm"], "area": lambda r: r["area_mm2"],
            "pitch": lambda r: r["pitch_deg"], "roll": lambda r: r["roll_deg"], "opening": lambda r: r["opening_mm"],
            "grasp X": lambda r: r["grasp_table_xy"][0], "grasp Y": lambda r: r["grasp_table_xy"][1],
            "depth valid %": lambda r: r["depth_valid_pct"], "free min": lambda r: min(r["free_mm"])}
    for (scene, cls), rs in by.items():
        if len(rs) < 2:
            continue
        for k, f in scal.items():
            vals = [f(r) for r in rs]
            if all(v is not None for v in vals):
                out[cls][k].append(float(np.std(vals)))
        rz = [r["rz_deg"] for r in rs if r["rz_deg"] is not None]
        modes = {r["rz_mode"].split(" (")[0] for r in rs if r["rz_deg"] is not None}
        if len(rz) == len(rs) and len(modes) == 1:
            if "ambiguous" in next(iter(modes)):
                out[cls]["Rz (axis, mod 180)"].append(circ_std(rz, 180))
            else:
                out[cls]["Rz (axis, mod 180)"].append(circ_std([v % 180 for v in rz], 180))
                diff = max(abs(((a - rz[0] + 180) % 360) - 180) for a in rz)
                flips[cls][1] += 1
                if diff > 90:
                    flips[cls][0] += 1
                else:
                    out[cls]["Rz (directed)"].append(circ_std(rz, 360))
    return out, flips


def table(head, body):
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    lines += ["| " + " | ".join(str(c) for c in r) + " |" for r in body]
    return "\n".join(lines)


def f1(v, nd=1):
    return "-" if v is None else ("%." + str(nd) + "f") % v


def numbers(rows, frames, pairs):
    md = ["# Pose study - the numbers (generated by or_dashboard/tools/pose_study.py)", ""]
    n_fr = len(frames)
    md += ["%d frames, %d detected tools, model surgical_v2_best.pt at conf 0.35, crop %s." % (n_fr, len(rows), list(TRAIN_CROP)), ""]
    # camera vs table
    ch = [f["cam_height_mm"] for f in frames]
    ct = [f["cam_tilt_deg"] for f in frames]
    rs = [f["plane_res_std_mm"] for f in frames]
    md += ["## Camera vs. table (plane fit per frame)", "",
           table(["", "median", "min", "max", "std"],
                 [["camera height above table (mm)", f1(med(ch)), f1(min(ch)), f1(max(ch)), f1(np.std(ch), 2)],
                  ["camera tilt from the table normal (deg)", f1(med(ct), 2), f1(min(ct), 2), f1(max(ct), 2), f1(np.std(ct), 2)],
                  ["plane residual std (mm) = depth noise on the mat", f1(med(rs), 2), f1(min(rs), 2), f1(max(rs), 2), "-"],
                  ["plane inlier share (2 mm)", f1(med([f["plane_inliers"] for f in frames]), 3), "-", "-", "-"]]), ""]
    # true size
    refs = defaultdict(list)
    for r in rows:
        if r["n_same"] == 1 and not r["at_crop_edge"] and (r["scene"] == REF_SCENES.get(r["class"]) or r["type"] == "alone"):
            refs[r["class"]].append(r)
    ref = {c: {"length": med([r["length_mm"] for r in refs[c]]), "width": med([r["width_mm"] for r in refs[c]]),
               "area": med([r["area_mm2"] for r in refs[c]]), "n": len(refs[c])} for c in CLASSES}
    md += ["## Size reference per class (step-0 single-tool scenes + 'alone' scenes, all shots; median)", "",
           table(["class", "frames", "length mm", "width mm", "area mm2", "length std mm", "width std mm"],
                 [[c, ref[c]["n"], f1(ref[c]["length"]), f1(ref[c]["width"]), f1(ref[c]["area"], 0),
                   f1(np.std([r["length_mm"] for r in refs[c]]) if refs[c] else None, 2),
                   f1(np.std([r["width_mm"] for r in refs[c]]) if refs[c] else None, 2)] for c in CLASSES]), ""]
    for r in rows:
        a = ref[r["class"]]["area"]
        r["visibility_pct"] = 100.0 * r["area_mm2"] / a if a else None
    # typical values
    md += ["## Typical values per class (all detections; median)", "",
           table(["class", "n", "depth valid %", "plausible %", "median h mm", "top h p90 mm", "pitch deg", "roll deg",
                  "tilt in CAMERA frame deg", "length mm", "width mm", "opening mm", "free min mm", "visibility %"],
                 [[c, len(rr), f1(med([r["depth_valid_pct"] for r in rr]), 0), f1(med([r["depth_plausible_pct"] for r in rr]), 0),
                   f1(med([r["h_median"] for r in rr])), f1(med([r["h_top90"] for r in rr])),
                   f1(med([abs(r["pitch_deg"]) if r["pitch_deg"] is not None else None for r in rr])),
                   f1(med([abs(r["roll_deg"]) if r["roll_deg"] is not None else None for r in rr])),
                   f1(med([r["tilt_cam_deg"] for r in rr])),
                   f1(med([r["length_mm"] for r in rr])), f1(med([r["width_mm"] for r in rr])), f1(med([r["opening_mm"] for r in rr])),
                   f1(med([min(r["free_mm"]) for r in rr]), 0), f1(med([r["visibility_pct"] for r in rr]), 0)]
                  for c in CLASSES for rr in [[r for r in rows if r["class"] == c]]]), ""]
    # repeatability
    rep, flips = repeatability(rows)
    params = ["X", "Y", "Z (median h)", "top h (p90)", "cam X", "cam Y", "cam Z", "centre u px", "centre v px", "Rz (axis, mod 180)",
              "Rz (directed)", "pitch", "roll", "length", "width", "area", "opening", "grasp X", "grasp Y", "depth valid %", "free min"]
    md += ["## Repeatability = std over the 3 shots of one scene (tools not moved); median over scenes, per class", "",
           "Units: mm, deg, px, mm2, %. A value is only used when the class is detected once in each shot.", "",
           table(["param"] + list(CLASSES), [[p] + [f1(med(rep[c][p]), 2) if rep[c][p] else "-" for c in CLASSES] for p in params]),
           "", "90th percentile over scenes (the bad cases):", "",
           table(["param"] + list(CLASSES), [[p] + [f1((pct(rep[c][p], 90)), 2) if rep[c][p] else "-" for c in CLASSES]
                                             for p in params]), ""]
    md += ["Direction flips (directed Rz turned by > 90 deg between shots of the same scene): " +
           ", ".join("%s %d of %d" % (c, flips[c][0], flips[c][1]) for c in CLASSES if flips[c][1]), ""]
    # rz modes
    modes = defaultdict(lambda: defaultdict(int))
    for r in rows:
        modes[r["class"]][r["rz_mode"].split(" (")[0] + (" (weak)" if "weak" in r["rz_mode"] else "")] += 1
    md += ["## How Rz was resolved", "", table(["class", "modes"], [[c, ", ".join("%s: %d" % kv for kv in sorted(modes[c].items()))]
                                                                   for c in CLASSES]), ""]
    er = {c: [r["end_ratio"] for r in rows if r["class"] == c] for c in CLASSES}
    md += ["End-width ratio (wide end / narrow end), median [p10, p90]: " +
           "; ".join("%s %.2f [%.2f, %.2f]" % (c, med(er[c]), pct(er[c], 10), pct(er[c], 90)) for c in CLASSES if er[c]), ""]
    # size check
    md += ["## Size check: measured length / width vs. the class reference, ALONE + APART + TOUCHING (tools fully visible)", "",
           table(["class", "n", "length err median mm", "length err p90 mm", "width err median mm", "width err p90 mm"],
                 [[c, len(rr), f1(med([r["length_mm"] - ref[c]["length"] for r in rr])),
                   f1((pct([abs(r["length_mm"] - ref[c]["length"]) for r in rr], 90)) if rr else None),
                   f1(med([r["width_mm"] - ref[c]["width"] for r in rr])),
                   f1((pct([abs(r["width_mm"] - ref[c]["width"]) for r in rr], 90)) if rr else None)]
                  for c in CLASSES for rr in [[r for r in rows if r["class"] == c and r["type"] in ("alone", "apart", "touching")
                                               and r["n_same"] == 1 and not r["at_crop_edge"]]]]), ""]
    edge = [r for r in rows if r["at_crop_edge"]]
    md += ["Tools touching the crop edge (partly outside; excluded from the size check and repeatability): %d of %d (%s)." % (
        len(edge), len(rows), ", ".join("%s %d" % (c, sum(1 for r in edge if r["class"] == c)) for c in CLASSES)), ""]
    # visibility vs truth
    vis_under = [r["visibility_pct"] for r in rows if r["under"] and r["visibility_pct"] is not None]
    vis_free = [r["visibility_pct"] for r in rows if not r["under"] and r["type"] in ("alone", "apart") and r["visibility_pct"]]
    md += ["## Visibility % vs. the card", "",
           table(["tools", "n", "median", "p10", "p90"],
                 [["card says UNDER another tool", len(vis_under), f1(med(vis_under), 0), f1(pct(vis_under, 10), 0),
                   f1(pct(vis_under, 90), 0)],
                  ["alone / apart (nothing on them)", len(vis_free), f1(med(vis_free), 0), f1(pct(vis_free, 10), 0),
                   f1(pct(vis_free, 90), 0)]]), ""]
    # on top
    judged = [p for p in pairs if p["truth_top"]]
    right = [p for p in judged if p["top"] == p["truth_top"]]
    wrong = [p for p in judged if p["top"] and p["top"] != p["truth_top"]]
    undec = [p for p in judged if not p["top"]]
    by_kind = defaultdict(lambda: [0, 0, 0, 0])
    for p in judged:
        k = by_kind[p["truth_kind"]]
        k[0] += 1
        k[1] += p["top"] == p["truth_top"]
        k[2] += bool(p["top"]) and p["top"] != p["truth_top"]
        k[3] += not p["top"]
    md += ["## On top / under: depth where two masks meet vs. the card's relation", "",
           "%d touching pairs found; %d of them have a card relation (a ON b / a THROUGH b)." % (len(pairs), len(judged)), "",
           table(["relation", "pairs", "right", "wrong", "undecided (< 2 mm or no depth)"],
                 [[k, v[0], v[1], v[2], v[3]] for k, v in sorted(by_kind.items())] +
                 [["all", len(judged), len(right), len(wrong), len(undec)]]), "",
           "Height difference where they meet (top minus under, by the card), median: %s mm" %
           f1(med([p["dh"] if p["a"] == p["truth_top"] else -p["dh"] for p in judged if p["dh"] is not None])), "",
           "Pairs that touch but have NO card relation (side by side): %d, of which the method called a top for %d "
           "(false 'on top' calls; median |dh| %s mm)." % (
               len([p for p in pairs if not p["truth_top"]]), len([p for p in pairs if not p["truth_top"] and p["top"]]),
               f1(med([abs(p["dh"]) for p in pairs if not p["truth_top"] and p["dh"] is not None])))]
    # depth valid by class + type
    md += ["", "## Depth valid % (mask pixels with a depth reading) per class, by scene type (median)", "",
           table(["type"] + list(CLASSES), [[t] + [f1(med([r["depth_valid_pct"] for r in rows if r["class"] == c and r["type"] == t]), 0)
                                               for c in CLASSES] for t in sorted({r["type"] for r in rows})]), ""]
    return "\n".join(md) + "\n", ref


# ---------------------------------------------------------------------------------------------------------------- pictures
def example(d, out_path, det, title):
    import cv2
    color = cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR)
    depth = cv2.imread(os.path.join(d, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
    with open(os.path.join(d, "intrinsics.json"), "r", encoding="utf-8") as f:
        intr = json.load(f)
    dets = det.detect(color)
    plane = P3.table_plane(depth, intr, TRAIN_CROP, [x.mask for x in dets])
    frame = P3.TableFrame(intr, plane, TRAIN_CROP)
    S = 2
    img = cv2.resize(color, None, fx=S, fy=S, interpolation=cv2.INTER_CUBIC)
    x0, y0, x1, y1 = TRAIN_CROP
    cv2.rectangle(img, (x0 * S, y0 * S), (x1 * S, y1 * S), (200, 200, 200), 1)
    # table axes at the origin
    o = frame.pixel([0, 0, 0])
    for v, lab in (([60, 0, 0], "X"), ([0, 60, 0], "Y")):
        p = frame.pixel(v)
        cv2.arrowedLine(img, (int(o[0] * S), int(o[1] * S)), (int(p[0] * S), int(p[1] * S)), (255, 255, 255), 2, tipLength=0.15)
        cv2.putText(img, lab, (int(p[0] * S) + 4, int(p[1] * S) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    for j, x in enumerate(dets):
        others = np.zeros(depth.shape, bool)
        for k, y in enumerate(dets):
            if k != j:
                others |= y.mask
        m = P3.measure(x.class_name, x.mask, depth, intr, plane, frame, TRAIN_CROP, others)
        col = COLORS.get(x.class_name, (200, 200, 200))
        cs, _ = cv2.findContours(x.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, [c * S for c in cs], -1, col, 2)
        h = m["h_mid_used"]
        c = np.array(m["centre_table_xy"])
        a = np.array(m["axis_table"])
        L = m["length_mm"]
        if m["rz_deg"] is not None:
            p0, p1 = frame.pixel([*(c - a * L * 0.45), h]), frame.pixel([*(c + a * L * 0.45), h])
            pt0, pt1 = (int(p0[0] * S), int(p0[1] * S)), (int(p1[0] * S), int(p1[1] * S))
            cv2.arrowedLine(img, pt0, pt1, (255, 255, 255), 4, tipLength=0.08)
            cv2.arrowedLine(img, pt0, pt1, col, 2, tipLength=0.08)
            if "ambiguous" in m["rz_mode"]:
                cv2.arrowedLine(img, pt1, pt0, col, 2, tipLength=0.08)
        g = np.array(m["grasp_table_xy"])
        b = np.array(m["b_table"])
        half = m["opening_mm"] / 2 + 5
        q0, q1 = frame.pixel([*(g - b * half), h]), frame.pixel([*(g + b * half), h])
        cv2.line(img, (int(q0[0] * S), int(q0[1] * S)), (int(q1[0] * S), int(q1[1] * S)), (0, 0, 255), 3)
        gp = (int(m["grasp_px"][0] * S), int(m["grasp_px"][1] * S))
        cv2.circle(img, gp, 7, (0, 0, 0), -1)
        cv2.circle(img, gp, 5, (0, 255, 255), -1)
        txt = ["%s" % x.class_name,
               "Rz %s  top %s mm" % ("-" if m["rz_deg"] is None else "%.0f%s" % (m["rz_deg"], "~" if "ambiguous" in m["rz_mode"] else ""),
                                     f1(m["h_top90"], 0)),
               "open %.0f mm  free %.0f/%.0f" % (m["opening_mm"], m["free_mm"][0], m["free_mm"][1]),
               "depth %.0f%%" % m["depth_valid_pct"]]
        tx, ty = int(m["centre_px"][0] * S) + 14, int(m["centre_px"][1] * S) - 30
        for k, t in enumerate(txt):
            cv2.putText(img, t, (tx, ty + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, t, (tx, ty + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (img.shape[1], 34), (20, 20, 20), -1)
    cv2.putText(img, title, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.imwrite(out_path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])


def flat(r):
    out = {}
    for k, v in r.items():
        if isinstance(v, list):
            if v and isinstance(v[0], str):
                out[k] = "; ".join(v)
            else:
                for i, x in enumerate(v):
                    out["%s_%d" % (k, i)] = x
        else:
            out[k] = v
    return out


def write_csv(path, rows):
    rows = [flat(r) for r in rows]
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.tools.pose_study")
    ap.add_argument("--root", default=RAW_USB)
    ap.add_argument("--out", default=os.path.join(DATA, "pose_study"))
    ap.add_argument("--limit", type=int, default=None)
    ap.add_argument("--examples", default="015_alone,100_apart,020_touching,011_on_top,012_stacked,034_clutter",
                    help="scene_<no>_<type> of the 6 example pictures (shot 2)")
    a = ap.parse_args(argv)
    if os.path.abspath(a.out).startswith(os.path.abspath(a.root)):
        sys.exit("The output folder must be outside the dataset.")
    rows, frames, pairs = run(a.root, a.out, a.limit)
    text, ref = numbers(rows, frames, pairs)
    write_csv(os.path.join(a.out, "tools.csv"), rows)
    write_csv(os.path.join(a.out, "frames.csv"), frames)
    write_csv(os.path.join(a.out, "pairs.csv"), pairs)
    with open(os.path.join(a.out, "numbers.md"), "w", encoding="utf-8") as f:
        f.write(text)
    ex = os.path.join(a.out, "examples")
    os.makedirs(ex, exist_ok=True)
    det = YoloDetector("surgical_v2_best.pt", conf=0.35, bench_frames=0)
    for i, key in enumerate(a.examples.split(",")):
        ds = glob.glob(os.path.join(a.root, "*", "scene_%s" % key, "shot_2"))
        if ds:
            example(ds[0], os.path.join(ex, "%d_scene_%s.jpg" % (i + 1, key)), det, "scene_%s shot 2" % key)
    print(text)
    print("saved in " + os.path.abspath(a.out))


if __name__ == "__main__":
    main()
