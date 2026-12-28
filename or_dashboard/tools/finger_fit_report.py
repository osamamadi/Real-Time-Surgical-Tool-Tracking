"""How many close pairs can be picked before (v11) and after (finger_fit)? On saved pictures; no robot, no camera, the data is only read.

    .venv\\Scripts\\python -m or_dashboard.tools.finger_fit_report --data <shared data folder> --weights <v3 .pt> [--out ...] [--workers 4]

Definitions. Close pair: a clicked tool whose nearest other mask is 1 ... 45 mm away on the table plane; nearer than 1 mm = touching / stacked, counted
apart. One shot per scene (shot_1). Masks: the detector at 0.35. The closing line: grasp_orientation.turn_for, as arm_move.plan. raw_usb was taken in
the same view (its table marks lie within 3 px = 2 mm of collect_overlap's), so hand_eye.json is used for both.
Before, table: v11's point, 85 mm open. Before, tray: v11's point, tool + 16 mm by v11's own scale, at the REAL opening of that position. Both count
only if fingers and the strip between them stay NEIGHBOUR_MM off other tools and the fingers do not land on the tool.
Writes summary.json, rows.json and pictures/*.png into --out. Also: --log <arm_commands.jsonl> = the gripper-scale fit; the area cost of the links.
"""
import argparse
import collections
import glob
import json
import math
import os
import time
from multiprocessing import Pool

import cv2
import numpy as np

from .. import finger_fit as F
from .. import grasp as G
from .. import grasp_orientation as O
from .. import grasp_point as GP
from .. import paths
from .. import tray as TR
from .. import tweezers as TW

NEAR_MM, TOUCH_MM = 45.0, 1.0
OFFSETS = (90, 80, 70, 60, 45, 30)          # degrees between the tool and the closing line
_D = {}


def shots(data):
    a = sorted(glob.glob(os.path.join(data, "collect_overlap", "*", "scene_*_shot_1")))
    b = sorted(glob.glob(os.path.join(data, "raw_usb", "*", "scene_*", "shot_1")))
    return [("collect_overlap", p) for p in a] + [("raw_usb", p) for p in b if "_step0" not in p and "_empty" not in p]


def _init(weights, data):
    import torch
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    from ..detector import YoloDetector
    with open(os.path.join(data, "calib", "hand_eye.json"), encoding="utf-8") as f:
        he = json.load(f)
    cfg, _ = G.settings(os.path.join(data, "calib", "grasp.json"))
    _D.update(det=YoloDetector(weights, conf=0.35, bench_frames=0, say=lambda *_: None), T=np.array(he["T_base_cam"]), z=float(he["table_z_mm"]),
              ref=he["reference_orientation"]["rotvec"], cap=he["capture_pose"]["joints_deg"], axis=cfg["jaw_axis"])


def rule_point(d, dets, color, T, intr, z, ref, axis, block, jaw_deg=None):
    """The start point as arm_move.plan chooses it. block: other tools within the fully open pads refuse a ring tool (v11). -> (start or None, class_info, jaw_deg, axis dict)"""
    shape = GP.largest_blob(d.mask)
    ax = O.tool_axis(shape, T, intr, z)
    if jaw_deg is None:
        jaw_ref = O.jaw_angle_deg(ref, axis)
        jaw_deg = jaw_ref + O.turn_for(ax, jaw_ref)
    jaw = np.array([math.cos(math.radians(jaw_deg)), math.sin(math.radians(jaw_deg))])
    ys, xs = d.mask.nonzero()
    cu, cv_ = float(xs.mean()), float(ys.mean())
    jpx, ppm = G.jaw_in_picture(cu, cv_, T, intr, z, jaw)
    x0, y0, x1, y1 = 39, 31, 604, 387                                          # the detector's crop: a mask at its edge is cut off
    cut = bool(xs.min() <= x0 + 2 or ys.min() <= y0 + 2 or xs.max() >= x1 - 3 or ys.max() >= y1 - 3)
    g = G.grasp_point(d.mask, jpx, ppm)
    info = {"tweezers": None, "axis_px": None, "cut": cut}
    if GP.handles(d.class_name):
        if ax["angle_deg"] is not None:
            p0 = G.table_points(cu, cv_, T, intr, z)[0]
            a = math.radians(ax["angle_deg"])
            info["axis_px"] = G.pixel_of(p0 + np.array([10 * math.cos(a), 10 * math.sin(a), 0]), T, intr) - np.array([cu, cv_])
        r = GP.select(d.class_name, d.mask, color, jpx, ppm, GP.obstacles_for(d, dets, ppm) if block else None, axis_px=info["axis_px"])
        info["ring_reject"] = r["reject"]
        g = {"u": r["u"], "v": r["v"], "width_mm": r["width_mm"]} if r["ok"] else (g if cut else None)
    elif d.class_name == "tweezers" and not cut and ax["reliable"]:
        tw = info["tweezers"] = TW.analyze(shape, T, intr, z)
        if tw["ok"] and g is not None:
            tu, tv = int(round(tw["grasp_px"][0])), int(round(tw["grasp_px"][1]))
            if shape[tv, tu]:
                g = {"u": float(tu), "v": float(tv), "width_mm": tw["width_mm"]}
    return g, info, jaw_deg, ax


def before(d, others, T, intr, z, jaw_deg, start, tray):
    """Would v11's fingers have been free? (the point as given, the fixed opening)"""
    if start is None:
        return False
    opening = F.STROKE
    if tray:
        a = dict(TR.FINGERS)
        g, _ = TR.opening(start["width_mm"], TR.PICK_ROOM_MM, a)
        opening = F.open_mm(g)
    neigh, _ = F._neighbours(d.mask, others)
    fr = F._Frame(G.table_points(start["u"], start["v"], T, intr, z)[0], jaw_deg, T, intr, z)
    fr.window(-140, 140, -40, 40)
    s = F._Tool(fr, d.mask).span(0.0)
    if s is None or 2 * max(s[1], -s[0]) > opening:
        return False
    return bool(F._Room(fr, neigh, None, None).clearance(0.0, 0.0, opening / 2 + F.FINGER_T)[0] >= F.NEIGHBOUR_MM)


def one(job):
    src, path = job
    color = cv2.imread(os.path.join(path, "color.png"))
    with open(os.path.join(path, "intrinsics.json"), encoding="utf-8") as f:
        intr = json.load(f)
    T, z = _D["T"], _D["z"]
    if src == "collect_overlap":
        with open(os.path.join(path, "shot.json"), encoding="utf-8") as f:
            q = json.load(f)["robot"]["joints_deg"]
        assert max(abs(a - b) for a, b in zip(q, _D["cap"])) < 0.1, path
    dets = _D["det"].detect(color)
    scene = os.path.basename(path) if src == "collect_overlap" else os.path.basename(os.path.dirname(path))
    rows = []
    for i, d in enumerate(dets):
        others = [o for o in dets if o is not d]
        neigh, _ = F._neighbours(d.mask, others)
        c = d.mask.nonzero()
        fr = F._Frame(G.table_points(c[1].mean(), c[0].mean(), T, intr, z)[0], 0.0, T, intr, z)
        fr.window(-230, 230, -230, 230)
        own = fr.warp(d.mask)
        gap, cls = 999.0, None
        for m, name in neigh:
            w = fr.warp(m)
            if w.any():
                v = float(cv2.distanceTransform(np.uint8(~w), cv2.DIST_L2, 5)[own].min() * F.RES)
                gap, cls = min((gap, cls or ""), (v, name))
        args = (T, intr, z, _D["ref"], _D["axis"])
        s11, _, jaw_deg, ax = rule_point(d, dets, color, *args, True)
        s12, info, _, _ = rule_point(d, dets, color, *args, False)
        t0 = time.perf_counter()
        r = F.fit_pick(d.class_name, d.mask, others, T, intr, z, jaw_deg, s12, color=color, class_info=info)
        ms = 1000 * (time.perf_counter() - t0)
        lone = F.fit_pick(d.class_name, d.mask, [], T, intr, z, jaw_deg, s12, color=color, class_info=info)
        spans, turns = {}, []
        if gap > 10.0 and ax["reliable"] and not info["cut"]:                 # what the pads would close on, also with the jaws not square to the tool
            for off in OFFSETS:
                for sign in ((1,) if off == 90 else (1, -1)):
                    st, inf, j, _ = rule_point(d, dets, color, *args, False, ax["angle_deg"] + sign * off)
                    if st is None:                                               # not square to a ring tool: the ordinary point, as in the first lab days
                        ys, xs = d.mask.nonzero()
                        a = math.radians(j)
                        jp, ppm = G.jaw_in_picture(xs.mean(), ys.mean(), T, intr, z, np.array([math.cos(a), math.sin(a)]))
                        st = G.grasp_point(d.mask, jp, ppm)
                    s = F.fit_pick(d.class_name, d.mask, [], T, intr, z, j, st, color=color, class_info=dict(inf, cut=True)) if st else {}
                    if s.get("span_mm") is not None:
                        spans.setdefault(str(off), []).append(s["span_mm"])
        elif d.class_name == "round box":
            spans["90"] = [lone["span_mm"]] if lone.get("span_mm") and gap > 1.0 else []
        if d.class_name == "round box" and not r["ok"]:                       # it has no direction: would another turn fit?
            turns = [t for t in range(0, 180, 15) if F.fit_pick(d.class_name, d.mask, others, T, intr, z, jaw_deg + t, s12, color=color, class_info=info)["ok"]]
        rows.append({"spans": spans, "box_turns": turns, "src": src, "path": path, "scene": scene, "i": i, "cls": d.class_name, "score": round(d.score, 2), "gap": round(gap, 1), "near": cls,
                     "cut": info["cut"], "reliable": ax["reliable"], "has_point": s12 is not None, "jaw_deg": jaw_deg, "ms": round(ms, 1),
                     "table_before": before(d, others, T, intr, z, jaw_deg, s11, False), "tray_before": before(d, others, T, intr, z, jaw_deg, s11, True),
                     "lone_ok": lone["ok"], "lone_reason": lone["reason"], "lone_how": lone.get("how"), "lone_open": lone["opening_mm"],
                     "start": s12, "ring_reject": info.get("ring_reject"), "fit": r})
    return rows


def summarise(rows):
    out = {"tools": len(rows), "stacked_or_touching": sum(r["gap"] < TOUCH_MM for r in rows), "far": sum(r["gap"] > NEAR_MM for r in rows),
           "stacked_ok_after": sum(r["gap"] < TOUCH_MM and r["fit"]["ok"] for r in rows)}
    close = [r for r in rows if TOUCH_MM <= r["gap"] <= NEAR_MM]
    table = {}
    for c in sorted({r["cls"] for r in close}) + ["TOTAL"]:
        s = [r for r in close if c in (r["cls"], "TOTAL")]
        ok = [r for r in s if r["fit"]["ok"]]
        new = [r for r in ok if not r["table_before"]]
        table[c] = {"pairs": len(s), "table_before": sum(r["table_before"] for r in s), "tray_before": sum(r["tray_before"] for r in s), "after": len(ok),
                    "lost_vs_table": sum(r["table_before"] and not r["fit"]["ok"] for r in s), "lost_vs_tray": sum(r["tray_before"] and not r["fit"]["ok"] for r in s),
                    "new_by_opening": sum(r["fit"]["how"] == "start" for r in new), "new_by_point": sum(r["fit"]["how"] == "along" for r in new),
                    "new_by_shift": sum(r["fit"]["how"] == "shift" for r in new),
                    "too_close": sum(r["fit"]["sentence"] == F.TOO_CLOSE for r in s), "no_point": sum(r["fit"]["sentence"] == F.NO_POINT for r in s)}
    out["close"] = table
    out["refused_alone_too"] = dict(collections.Counter("%s: %s" % (r["cls"], r["lone_reason"][:60]) for r in rows if not r["lone_ok"]))
    ms = [r["ms"] for r in rows]
    if ms:
        out["ms"] = {"median": float(np.median(ms)), "p95": float(np.percentile(ms, 95)), "max": max(ms)}
    return out


# ------------------------------------------------------------------------------------------------ pictures
def draw(row, title, out, weights, data):
    if not _D:
        _init(weights, data)
    color = cv2.imread(os.path.join(row["path"], "color.png"))
    dets = _D["det"].detect(color)
    d, r, s = dets[row["i"]], row["fit"], 2
    img = cv2.resize(color, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
    lay = img.copy()
    for o in dets:
        cs, _ = cv2.findContours(np.uint8(o.mask), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cs = [np.int32((c + 0.5) * s) for c in cs]
        col = (90, 200, 90) if o is d else (60, 130, 255)
        cv2.drawContours(lay, cs, -1, col, -1)
        cv2.drawContours(img, cs, -1, col, 2, cv2.LINE_AA)
    img = cv2.addWeighted(lay, 0.25, img, 0.75, 0)
    P = lambda p: (int(round((p[0] + 0.5) * s)), int(round((p[1] + 0.5) * s)))                                         # noqa: E731
    col = (255, 255, 0) if r["ok"] else (0, 0, 255)
    for poly in r["pads_px"]:
        cv2.fillPoly(img, [np.int32([P(p) for p in poly])], col)
        cv2.polylines(img, [np.int32([P(p) for p in poly])], True, (0, 0, 0), 1, cv2.LINE_AA)
    mid = [np.mean(poly, axis=0) for poly in r["pads_px"]]
    cv2.line(img, P(mid[0]), P(mid[1]), col, 1, cv2.LINE_AA)
    if row["start"]:
        cv2.circle(img, P((row["start"]["u"], row["start"]["v"])), 7, (0, 255, 255), 2, cv2.LINE_AA)
    lines = [title, ("open %.0f mm, %.0f mm to the %s" % (r["opening_mm"], r["clearance_mm"], r["neighbour"] or row["near"])) if r["ok"] else r["sentence"]]
    lines.append("tool %s (green), others orange, yellow = first point" % row["cls"] if r["ok"] else r["reason"])
    cv2.rectangle(img, (0, 0), (img.shape[1], 104), (30, 30, 30), -1)
    for k, t in enumerate(lines):
        cv2.putText(img, t, (14, 32 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8 if k < 2 else 0.6, (255, 255, 255), 2 if k < 2 else 1, cv2.LINE_AA)
    cv2.imwrite(out, img)


# ------------------------------------------------------------------------------------------------ the gripper's scale and the links' area
def scale(log):
    dec, picks = json.JSONDecoder(), []
    with open(log, encoding="utf-8") as f:
        text = f.read()
    i = 0
    while True:                                                            # some lines hold two records
        i = text.find("{", i)
        if i < 0:
            break
        try:
            doc, i = dec.raw_decode(text, i)
        except ValueError:
            i += 1
            continue
        if doc.get("event") == "pick" and doc.get("result") == "OK" and doc.get("pos") and not doc.get("dry_run"):
            picks.append(doc)
    return picks


def scale_report(log, rows):
    """The logged good picks against 3 = 85 mm / 230 = 0 mm: the reading, the mask width then, and what the pads close on for this class at that angle
    (median over the saved pictures; the picks' own masks were not kept)."""
    ref = collections.defaultdict(list)
    for r in rows:
        for off, v in r["spans"].items():
            ref[r["cls"], int(off)] += v
    out = []
    for p in scale(log):
        ang = 90 if p["cls"] == "round box" or p.get("rot_deg") or p.get("axis_deg") is None else p["axis_deg"]
        off = min(OFFSETS, key=lambda o: abs(o - ang))
        v = ref.get((p["cls"], off)) or [float("nan")]
        out.append({"time": p["time"], "cls": p["cls"], "pos": p["pos"], "width": p.get("width_mm"), "angle": ang, "mm": round(F.open_mm(p["pos"]), 1),
                    "span": round(float(np.median(v)), 1), "span_p90": round(float(np.percentile(v, 90)), 1), "n": len(v)})
    x = np.array([[k["span"], k["pos"]] for k in out if k["cls"] != "round box" and k["span"] == k["span"] and k["angle"] >= 80])
    res = {"picks": out, "n": len(out)}
    if len(x) > 3:
        ex = np.array([k["mm"] - k["span"] for k in out if k["span"] == k["span"]])
        res.update(excess_pct=dict(zip(("min", "p25", "median", "p75", "p90", "max"), np.percentile(ex, [0, 25, 50, 75, 90, 100]).round(1).tolist())))
    w = np.array([[k["width"], k["pos"]] for k in out if k["width"]], float)
    b, a = np.polyfit(w[:, 0], w[:, 1], 1)
    e = w[:, 1] - (a + b * w[:, 0])
    med = {c: [float(np.median([k[f] for k in out if k["cls"] == c])) for f in ("width", "pos", "mm")] for c in {k["cls"] for k in out}}
    res.update(line_on_mask_width={"shut": round(a, 1), "per_mm": round(b, 3), "rms_pos": round(float(np.sqrt((e ** 2).mean())), 1)}, medians=med)
    return res


def area_cost(data):
    a, corners = TR.area(F.SCRIPT) or TR.area(), TR.footprint(os.path.join(data, "calib", "tray_position.json"))
    if a is None or corners is None:
        return {}
    c = np.asarray(corners, float)
    out = {}
    for opening in (30.0, 85.0):
        for jaw in (2.0, 47.0, 92.0):                                      # the tray lies turned by 2 deg
            fr = F._Frame((0.0, 0.0), jaw, np.eye(4), {"fx": 1, "fy": 1, "ppx": 0, "ppy": 0}, 1.0)
            tips, both = F._Room(fr, [], a, None), F._Room(fr, [], a, c)
            t_ed, t_new = F._Room(fr, [], None, c), 0
            e = opening / 2 + F.FINGER_T
            n = [0, 0, 0, 0]
            for x in np.arange(c[:, 0].min() - 120, c[:, 0].max() + 120, 4.0):
                for y in np.arange(c[:, 1].min() - 120, c[:, 1].max() + 120, 4.0):
                    p, q = fr.pq((x, y))
                    if tips.reach(p, q)[0] >= e:
                        n[0] += 1
                        n[1] += both.reach(p, q)[0] >= e
                    if cv2.pointPolygonTest(np.float32(c), (float(x), float(y)), False) < 0:
                        pads = TR.pads((x, y), jaw, opening, TR.FINGERS)
                        if not TR.near_outline(pads, np.float32(c)):
                            n[2] += 1
                            n[3] += t_ed.reach(p, q)[0] >= e
            out["open %.0f jaw %.0f" % (opening, jaw)] = {"tray_cm2_tips": n[0] * 0.16, "tray_cm2_with_links": n[1] * 0.16, "table_ring_cm2_tips": n[2] * 0.16, "table_ring_cm2_with_links": n[3] * 0.16}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=paths.DATA_DIR)
    ap.add_argument("--weights", default=paths.DEFAULT_WEIGHTS)
    ap.add_argument("--out", default=os.path.join(paths.REPORTS, "finger_fit"))
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--log", default="", help="arm_commands.jsonl: only the gripper's scale, from an earlier run's rows.json")
    ap.add_argument("--pictures", nargs="*", default=[], help="source:scene:index:title")
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "pictures"), exist_ok=True)
    rows_file = os.path.join(a.out, "rows.json")
    if a.log:
        with open(rows_file, encoding="utf-8") as f:
            res = scale_report(a.log, json.load(f))
        with open(os.path.join(a.out, "scale.json"), "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
        for k in res.pop("picks"):
            print(k)
        print(json.dumps(res, indent=1))
        return
    if a.pictures:
        with open(rows_file, encoding="utf-8") as f:
            rows = json.load(f)
        for k, spec in enumerate(a.pictures):
            src, scene, i, title = spec.split(":", 3)
            row = next(r for r in rows if (r["src"], r["scene"], r["i"]) == (src, scene, int(i)))
            p = os.path.abspath(os.path.join(a.out, "pictures", "%d_%s_%s.png" % (k + 1, scene, row["cls"].replace(" ", "_"))))
            draw(row, title, p, a.weights, a.data)
            print(p)
        return
    jobs = shots(a.data)[:a.limit or None]
    t0 = time.time()
    with Pool(min(4, a.workers), _init, (a.weights, a.data)) as pool:
        rows = [r for rs in pool.imap_unordered(one, jobs, chunksize=4) for r in rs]
    rows.sort(key=lambda r: (r["src"], r["scene"], r["i"]))
    with open(rows_file, "w", encoding="utf-8") as f:
        json.dump(rows, f)
    out = {"shots": len(jobs), "seconds": round(time.time() - t0), "all": summarise(rows)}
    for s in ("collect_overlap", "raw_usb"):
        out[s] = summarise([r for r in rows if r["src"] == s])
    out["area"] = area_cost(a.data)
    with open(os.path.join(a.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
