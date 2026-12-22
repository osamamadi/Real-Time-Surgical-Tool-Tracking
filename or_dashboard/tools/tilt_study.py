"""EXPERIMENTAL, OFFLINE (Task 4 of v11): run the tilt planner on SAVED real pictures (colour + aligned depth) and write one picture per tool + a table.
READ ONLY on the dataset and on data/calib; nothing is sent anywhere, no robot, no camera.

    .venv\\Scripts\\python -m or_dashboard.tools.tilt_study --raw <data\\raw_usb\\20261214> --calib <data\\calib> --weights <models\\v2\\surgical_v2_best.pt> --out docs\\v11\\tilt
    ... --synthetic     also writes the synthetic cases (tool rotated flat / one end raised / glare holes)

The saved pictures were taken with the wrist camera at the capture pose of that day; the CURRENT hand_eye.json is used for the base frame, so
positions are approximate (only the geometry of the study matters: flat or raised, depth reliable or not).
"""
import argparse
import csv
import glob
import json
import os
import sys

import cv2
import numpy as np

from .. import grasp_orientation as O
from .. import tilt_planner as TP
from .. import tilt_view as TV
from .. import tweezers as TW
from ..detector import YoloDetector

LINEAR = ("stick", "tweezers", "scissors", "scissors_large", "scissors_small")


def load_calib(calib_dir):
    with open(os.path.join(calib_dir, "hand_eye.json"), encoding="utf-8") as f:
        d = json.load(f)
    return np.array(d["T_base_cam"], float), float(d["table_z_mm"]), d.get("tcp_offset_mm") or [25.0, 0.0, 200.0], np.array(d["T_flange_cam"], float)


def pick_shots(raw, per=1):
    """One 'alone' scene per tool + one crowded scene: [(folder, why)]."""
    seen, out = {}, []
    for p in sorted(glob.glob(os.path.join(raw, "scene_*", "shot_1", "shot.json"))):
        d = os.path.dirname(p)
        with open(p, encoding="utf-8") as f:
            sj = json.load(f)
        tools = [t["tool"] for t in sj.get("truth", {}).get("on_tray", [])]
        cat = sj.get("category")
        if cat == "alone" and len(tools) == 1 and seen.get(tools[0], 0) < per:
            seen[tools[0]] = seen.get(tools[0], 0) + 1
            out.append((d, "alone " + tools[0]))
        elif cat in ("touching", "apart") and len(tools) >= 3 and seen.get(cat, 0) < 1:
            seen[cat] = 1
            out.append((d, cat + " " + "+".join(tools)))
    return out


def run_shot(folder, det, T, table_z, tcp, T_fc, out_dir, tag):
    color = cv2.imread(os.path.join(folder, "color.png"))
    depth = cv2.imread(os.path.join(folder, "depth_mm.png"), cv2.IMREAD_UNCHANGED)
    with open(os.path.join(folder, "intrinsics.json"), encoding="utf-8") as f:
        intr = json.load(f)
    rows = []
    dets = det.detect(color)
    for i, d in enumerate(dets):
        if d.class_name not in LINEAR:
            continue
        ax = O.tool_axis(d.mask, T, intr, table_z)
        if not ax["reliable"]:
            rows.append({"picture": tag, "tool": d.class_name, "chosen": "vertical", "why": "no reliable tool axis: " + ax["reason"]})
            continue
        from .. import grasp as G
        ys, xs = d.mask.nonzero()
        c = G.table_points(float(xs.mean()), float(ys.mean()), T, intr, table_z)[0][:2]
        width = min(ax["width_mm"], 40.0)
        if d.class_name == "tweezers":
            tw = TW.analyze(d.mask, T, intr, table_z)
            if tw["ok"]:
                c, width = np.array(tw["grasp_xy"]), tw["width_mm"]
        others = [o.mask for j, o in enumerate(dets) if j != i]
        out = TP.plan(d.mask, depth, T, intr, table_z, ax["angle_deg"], c, max(width, 3.0), tcp, T_fc, others, dz_mm=5.0)
        pts = TP.lift_points(d.mask, depth, T, intr, table_z)
        img = TV.compose(color, d.mask, out, pts, T, intr, "%s  %s  (saved picture, offline)" % (tag, d.class_name))
        name = "%s_%d_%s.png" % (tag, i, d.class_name)
        cv2.imwrite(os.path.join(out_dir, name), img)
        v = next(x for x in out["candidates"] if x["label"] == "vertical")
        lean = max((x for x in out["candidates"] if x["label"] != "vertical"), key=lambda x: x["score"], default=None)
        rows.append({"picture": tag, "tool": d.class_name, "axis_deg": out["axis_deg"], "closing_deg": out["closing_deg"],
                     "elevation_deg": out["axis3d"]["elevation_deg"], "sigma_deg": out["axis3d"]["sigma_deg"], "rise_mm_70": out["axis3d"]["rise_mm"],
                     "h_mid_mm": out["axis3d"]["h_mid_mm"], "depth_valid": out["depth"]["valid_frac"], "depth_ok": out["depth"]["ok"],
                     "tilt_considered": out["tilt_considered"], "chosen": out["chosen"], "vertical_score": v["score"], "vertical_ok": v["check"]["ok"],
                     "best_lean": None if lean is None else lean["label"], "best_lean_score": None if lean is None else lean["score"],
                     "why": out["reasons"][0] if out["reasons"] else "", "image": name})
    return rows


def synthetic(out_dir, T, intr, table_z, T_fc, tcp):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from ..tests.synth_tilt import scene                       # shared with the tests
    rows = []
    for tag, (axis, rise, hole) in {"synthetic_flat_rotated_40deg": (40, 0, 0.0), "synthetic_raised_end_17deg": (40, 40, 0.0),
                                    "synthetic_raised_end_47deg": (40, 140, 0.0), "synthetic_flat_with_glare_holes": (40, 0, 0.7),
                                    "synthetic_raised_with_glare_holes": (40, 40, 0.7)}.items():
        mask, depth = scene(axis, rise, 0.5, hole, cx=-300.0, cy=140.0, T=T, INTR=intr, TABLE_Z=table_z)
        out = TP.plan(mask, depth, T, intr, table_z, axis, (-300.0, 140.0), 10.0, tcp, T_fc)
        color = np.full((480, 640, 3), 120, np.uint8)
        cv2.imwrite(os.path.join(out_dir, tag + ".png"), TV.compose(color, mask, out, TP.lift_points(mask, depth, T, intr, table_z), T, intr, tag))
        rows.append({"picture": tag, "tool": "synthetic bar", "axis_deg": axis, "elevation_deg": out["axis3d"]["elevation_deg"], "depth_ok": out["depth"]["ok"],
                     "tilt_considered": out["tilt_considered"], "chosen": out["chosen"], "why": out["reasons"][0], "image": tag + ".png"})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--synthetic", action="store_true")
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    T, table_z, tcp, T_fc = load_calib(a.calib)
    det = YoloDetector(a.weights, say=lambda *x: None)
    rows = []
    for folder, why in pick_shots(a.raw):
        rows += run_shot(folder, det, T, table_z, tcp, T_fc, a.out, os.path.basename(os.path.dirname(folder)).replace("scene_", "s"))
    if a.synthetic:
        with open(os.path.join(a.raw, "scene_001_step0", "shot_1", "intrinsics.json"), encoding="utf-8") as f:
            intr = json.load(f)
        rows += synthetic(a.out, T, intr, table_z, T_fc, tcp)
    keys = sorted({k for r in rows for k in r})
    with open(os.path.join(a.out, "tilt_study.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print("%d tools -> %s" % (len(rows), a.out))
    for r in rows:
        print(" %-34s %-15s elev %-6s depth_ok %-5s chosen %s" % (r["picture"], r["tool"], r.get("elevation_deg"), r.get("depth_ok"), r["chosen"]))


if __name__ == "__main__":
    sys.exit(main())
