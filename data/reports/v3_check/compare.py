"""Throwaway: v2 vs v3 (winner, last) on the zip's overlap test pictures, the page's predict_clean + live thresholds.
Writes only next to this file. The zip pictures are already cropped to the training crop, so nothing is cropped again."""
import collections
import json
import os
import re
import sys
import time

REPO = sys.argv[1]
sys.path.insert(0, REPO)

import cv2
import numpy as np

from or_dashboard import paths
from or_dashboard.detector import CLASSES, YoloDetector
from or_dashboard.thresholds import MODEL_CONF, Thresholds
from or_dashboard.tools.analyze_batch import SCENE, TEST
from or_dashboard.tools.batch_detect import frames, truth_counts

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "dataset")
MODELS = {"v2": "v2/surgical_v2_best.pt", "v3win": "v3/surgical_v3_overlap_winner.pt", "v3last": "v3/surgical_v3_overlap_last.pt"}
TH = Thresholds(os.path.join(paths.APP_DATA, "thresholds.json"))          # read only (never .set / .reset)
IOU = 0.5
COL = {"stick": (0, 200, 255), "scissors": (0, 0, 255), "round box": (255, 0, 255), "scissors_large": (0, 255, 0),
       "scissors_small": (255, 160, 0), "tweezers": (255, 255, 0)}
SHORT = {"stick": "stick", "scissors": "sc", "round box": "box", "scissors_large": "scL", "scissors_small": "scS",
         "tweezers": "tw"}


def iou(a, b):
    u = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum()) / u if u else 0.0


def read_list(name):
    with open(os.path.join(D, name), encoding="utf-8") as f:
        return [os.path.splitext(os.path.basename(x.strip()))[0] for x in f if x.strip()]


def truth_of(key, shape):
    out = []
    h, w = shape[:2]
    with open(os.path.join(D, "labels", "test", key + ".txt"), encoding="utf-8") as f:
        for line in f:
            v = line.split()
            if len(v) < 7:
                continue
            p = (np.array(v[1:], np.float64).reshape(-1, 2) * [w, h]).round().astype(np.int32)
            m = np.zeros((h, w), np.uint8)
            cv2.fillPoly(m, [p], 1)
            out.append((CLASSES[int(v[0])], m.astype(bool)))
    return out


def live(dets):
    return [d for d in dets if TH.passes(d["class_name"], d["conf"])]


def score(truth, dets):
    """One picture. Every truth tool ends as found / wrong class / missed; every left-over detection as duplicate / extra."""
    pairs = sorted(((iou(tm, d["mask"]), i, j) for i, (tc, tm) in enumerate(truth) for j, d in enumerate(dets)
                    if tc == d["class_name"]), reverse=True)
    found, used = {}, set()
    for v, i, j in pairs:
        if v >= IOU and i not in found and j not in used:
            found[i] = (j, v)
            used.add(j)
    wrong = {}
    for v, i, j in sorted(((iou(tm, d["mask"]), i, j) for i, (tc, tm) in enumerate(truth) for j, d in enumerate(dets)
                           if tc != d["class_name"]), reverse=True):
        if v >= IOU and i not in found and i not in wrong and j not in used:
            wrong[i] = j
            used.add(j)
    dup, extra = [], []
    for j, d in enumerate(dets):
        if j in used:
            continue
        area = max(int(d["mask"].sum()), 1)
        on_found = any(np.logical_and(truth[i][1], d["mask"]).sum() / area > 0.5 for i in found)
        (dup if on_found else extra).append(j)
    missed = [i for i in range(len(truth)) if i not in found and i not in wrong]
    tn = collections.Counter(c for c, _ in truth)
    fn = collections.Counter(d["class_name"] for d in dets)
    return {"found": found, "wrong": wrong, "missed": missed, "dup": dup, "extra": extra,
            "exact": all(tn[c] == fn[c] for c in CLASSES), "count_ok": {c: tn[c] == fn[c] for c in CLASSES},
            "errors": len(wrong) + len(missed) + len(dup) + len(extra)}


def aggregate(keys, truths, dets, res):
    per = {c: collections.Counter() for c in CLASSES}
    ious = {c: [] for c in CLASSES}
    for k in keys:
        t, d, r = truths[k], dets[k], res[k]
        for i, (c, _) in enumerate(t):
            per[c]["truth"] += 1
            if i in r["found"]:
                per[c]["found"] += 1
                ious[c].append(r["found"][i][1])
            elif i in r["wrong"]:
                per[c]["wrong"] += 1
            else:
                per[c]["missed"] += 1
        for j in r["dup"]:
            per[d[j]["class_name"]]["dup"] += 1
        for j in r["extra"]:
            per[d[j]["class_name"]]["extra"] += 1
        for c in CLASSES:
            per[c]["count_ok"] += r["count_ok"][c]
    rows = {c: dict(per[c], miou=float(np.mean(ious[c])) if ious[c] else None) for c in CLASSES}
    tot = collections.Counter()
    for c in CLASSES:
        tot.update(per[c])
    every = [v for c in CLASSES for v in ious[c]]
    rows["ALL"] = dict(tot, miou=float(np.mean(every)) if every else None,
                       count_ok=sum(res[k]["exact"] for k in keys))
    return rows


def md_table(title, keys, agg):
    out = ["", "### %s (%d pictures; 'exact' on ALL = pictures with all 6 counts right)" % (title, len(keys)), "",
           "| class | model | tools | found | missed | wrong class | duplicate | extra | mean IoU | exact |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for c in ("ALL",) + CLASSES:
        for m in MODELS:
            r = agg[m][c]
            out.append("| %s | %s | %d | %d | %d | %d | %d | %d | %s | %d/%d |" % (
                c, m, r.get("truth", 0), r.get("found", 0), r.get("missed", 0), r.get("wrong", 0), r.get("dup", 0),
                r.get("extra", 0), "-" if r["miou"] is None else "%.3f" % r["miou"], r.get("count_ok", 0), len(keys)))
    return out


def panel(img, title, items):
    """items = [(class, mask, text)]"""
    out = img.copy()
    over = out.copy()
    for c, m, _ in items:
        over[m] = COL[c]
    out = cv2.addWeighted(over, 0.35, out, 0.65, 0)
    for c, m, text in items:
        cs, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cs, -1, COL[c], 1)
        ys, xs = np.nonzero(m)
        if len(xs):
            p = (int(np.clip(xs.mean() - 20, 0, out.shape[1] - 70)), int(np.clip(ys.mean(), 34, out.shape[0] - 4)))
            cv2.putText(out, text, p, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, text, p, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    bar = np.zeros((24, out.shape[1], 3), np.uint8)
    cv2.putText(bar, title, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return np.vstack([bar, out])


def row(key, img, truth, dets, res):
    cells = [panel(img, "TRUTH  " + key, [(c, m, SHORT[c]) for c, m in truth])]
    for name in MODELS:
        r = res[name][key]
        t = "%s  miss %d wrong %d dup %d extra %d" % (name, len(r["missed"]), len(r["wrong"]), len(r["dup"]), len(r["extra"]))
        cells.append(panel(img, t, [(d["class_name"], d["mask"], "%s %.2f" % (SHORT[d["class_name"]], d["conf"]))
                                    for d in dets[name][key]]))
    gap = np.full((cells[0].shape[0], 4, 3), 255, np.uint8)
    return np.hstack([x for c in cells for x in (c, gap)][:-1])


def sheets(folder, rows, per_sheet=4):
    os.makedirs(os.path.join(HERE, folder), exist_ok=True)
    for n in range(0, len(rows), per_sheet):
        part = rows[n:n + per_sheet]
        gap = np.full((4, part[0].shape[1], 3), 255, np.uint8)
        cv2.imwrite(os.path.join(HERE, folder, "sheet_%02d.jpg" % (n // per_sheet + 1)),
                    np.vstack([x for r in part for x in (r, gap)]), [cv2.IMWRITE_JPEG_QUALITY, 92])


def main():
    clean, full = read_list("overlap_test_clean.txt"), read_list("overlap_test.txt")
    every = sorted(os.path.splitext(f)[0] for f in os.listdir(os.path.join(D, "images", "test")))
    images = {k: cv2.imread(os.path.join(D, "images", "test", k + ".jpg")) for k in every}
    assert all(i.shape[:2] == (356, 565) for i in images.values())
    truths = {k: truth_of(k, images[k].shape) for k in every}
    models = {m: YoloDetector(os.path.join(paths.MODELS_DIR, w), conf=MODEL_CONF, bench_frames=0) for m, w in MODELS.items()}
    run = {m: models[m]._d for m in MODELS}                               # Detector -> predict_clean, imgsz 640

    raw = {m: {k: run[m](images[k]) for k in every} for m in MODELS}       # conf 0.25, as the page
    shown = {m: {k: live(raw[m][k]) for k in every} for m in MODELS}
    res = {m: {k: score(truths[k], shown[m][k]) for k in every} for m in MODELS}
    flat = {m: {k: [d for d in raw[m][k] if d["conf"] >= 0.35] for k in every} for m in MODELS}
    res_flat = {m: {k: score(truths[k], flat[m][k]) for k in every} for m in MODELS}

    md = ["# v2 vs v3 on the overlap test pictures", "", "live thresholds: %s (model conf %.2f)" % (TH.values, MODEL_CONF)]
    for title, keys in (("overlap CLEAN, live thresholds", clean), ("overlap ALL 21, live thresholds", full)):
        md += md_table(title, keys, {m: aggregate(keys, truths, shown[m], res[m]) for m in MODELS})
    for title, keys in (("overlap CLEAN, flat 0.35", clean), ("overlap ALL 21, flat 0.35", full)):
        md += md_table(title, keys, {m: aggregate(keys, truths, flat[m], res_flat[m]) for m in MODELS})

    md += ["", "## Flat threshold sweep (same threshold for every class)", "",
           "| set | threshold | model | found / tools | wrong | dup | extra | exact |", "|---|---|---|---|---|---|---|---|"]
    low = {m: {k: run_low(models[m], images[k]) for k in full} for m in MODELS}
    for title, keys in (("clean", clean), ("all21", full)):
        for t in (0.05, 0.10, 0.15, 0.25, 0.35, 0.50):
            for m in MODELS:
                d = {k: [x for x in low[m][k] if x["conf"] >= t] for k in keys}
                r = {k: score(truths[k], d[k]) for k in keys}
                a = aggregate(keys, truths, d, r)["ALL"]
                md.append("| %s | %.2f | %s | %d/%d | %d | %d | %d | %d/%d |" % (
                    title, t, m, a.get("found", 0), a["truth"], a.get("wrong", 0), a.get("dup", 0), a.get("extra", 0),
                    a.get("count_ok", 0), len(keys)))

    md += ["", "## Every tool not found at the live thresholds (all 21): best same-class mask at any score", "",
           "| model | picture | tool | live threshold | best score with IoU>=0.5 | best IoU at any score | what was shown instead |",
           "|---|---|---|---|---|---|---|"]
    for m in MODELS:
        for k in full:
            r = res[m][k]
            for i, (c, tm) in enumerate(truths[k]):
                if i in r["found"]:
                    continue
                same = [(x["conf"], iou(tm, x["mask"])) for x in low[m][k] if x["class_name"] == c]
                good = [s for s, v in same if v >= IOU]
                other = shown[m][k][r["wrong"][i]] if i in r["wrong"] else None
                md.append("| %s | %s | %s | %.2f | %s | %.2f | %s |" % (
                    m, k, c, TH.get(c), "%.2f" % max(good) if good else "none", max([v for _, v in same], default=0.0),
                    "%s %.2f" % (other["class_name"], other["conf"]) if other else "nothing (or poor mask)"))

    md += ["", "## Tweezers masks (every test picture with tweezers; live thresholds)", "",
           "coverage = share of the real tweezers the mask covers (low = cut); size = mask area / real area (>1 = fat); "
           "pieces = separate blobs of the mask.", "",
           "| model | picture | score | IoU | coverage | size | pieces |", "|---|---|---|---|---|---|---|"]
    tw = [k for k in every if any(c == "tweezers" for c, _ in truths[k])]
    stats = {m: [] for m in MODELS}
    for k in tw:
        for i, (c, tm) in enumerate(truths[k]):
            if c != "tweezers":
                continue
            for m in MODELS:
                cand = [x for x in shown[m][k] if x["class_name"] == c]
                best = max(cand, key=lambda x: iou(tm, x["mask"]), default=None)
                if best is None or iou(tm, best["mask"]) < 0.1:
                    md.append("| %s | %s | - | MISSING | - | - | - |" % (m, k))
                    stats[m].append(None)
                    continue
                p = best["mask"]
                cov = float(np.logical_and(tm, p).sum()) / tm.sum()
                size = float(p.sum()) / tm.sum()
                n, _, st, _ = cv2.connectedComponentsWithStats(p.astype(np.uint8), connectivity=8)
                pieces = int((st[1:, cv2.CC_STAT_AREA] >= 15).sum())
                md.append("| %s | %s | %.2f | %.2f | %.0f%% | %.2f | %d |" % (
                    m, k, best["conf"], iou(tm, p), 100 * cov, size, pieces))
                stats[m].append((iou(tm, p), cov, size, pieces))
    md += ["", "| model | tweezers | missing | median IoU | median coverage | median size | masks in >1 piece |",
           "|---|---|---|---|---|---|---|"]
    for m in MODELS:
        s = [x for x in stats[m] if x]
        md.append("| %s | %d | %d | %.2f | %.0f%% | %.2f | %d |" % (
            m, len(stats[m]), len(stats[m]) - len(s), np.median([x[0] for x in s]), 100 * np.median([x[1] for x in s]),
            np.median([x[2] for x in s]), sum(x[3] > 1 for x in s)))

    # old held-out set with the LIVE thresholds (step 2 used a flat 0.35)
    md += ["", "## Old held-out set (45 frames) with the LIVE thresholds (truth = counts on the card)", "",
           "| model | exact | found (count) | extra | frames not exact |", "|---|---|---|---|---|"]
    old = []
    for d in frames(paths.RAW_USB, TEST):
        tr = truth_counts(d)
        rel = os.path.relpath(d, paths.RAW_USB).replace(os.sep, "/")
        if tr is not None and SCENE.search(rel):
            old.append((rel, tr, cv2.imread(os.path.join(d, "color.png"))))
    old_bad = {}
    for m in MODELS:
        exact = hit = extra = total = 0
        bad = {}
        for rel, tr, img in old:
            n = collections.Counter(x.class_name for x in models[m].detect(img) if TH.passes(x.class_name, x.score))
            ok = all(tr.get(c, 0) == n[c] for c in CLASSES)
            exact += ok
            hit += sum(min(n[c], tr.get(c, 0)) for c in CLASSES)
            extra += sum(max(n[c] - tr.get(c, 0), 0) for c in CLASSES)
            total += sum(tr.get(c, 0) for c in CLASSES)
            if not ok:
                bad[rel] = ", ".join("%s %d/%d" % (SHORT[c], n[c], tr.get(c, 0)) for c in CLASSES if n[c] != tr.get(c, 0))
        old_bad[m] = bad
        md.append("| %s | %d/%d | %d/%d | %d | %s |" % (m, exact, len(old), hit, total, extra,
                                                    "; ".join("%s (%s)" % (a.split("/", 1)[1], b) for a, b in bad.items())))

    # pictures
    worse = [k for k in every if any(res[m][k]["errors"] > res["v2"][k]["errors"] or
                                     (res["v2"][k]["exact"] and not res[m][k]["exact"]) for m in ("v3win", "v3last"))]
    md += ["", "## Test pictures where a v3 file is worse than v2 (live thresholds)", "", ", ".join(worse) or "none"]
    for folder, keys in (("side_clean", clean), ("side_worse", worse), ("side_tweezers", tw),
                         ("side_rest", [k for k in full if k not in clean])):
        if keys:
            sheets(folder, [row(k, images[k], truths[k], shown, res) for k in keys])

    zoom = []
    for k in tw:
        for c, tm in truths[k]:
            if c != "tweezers":
                continue
            ys, xs = np.nonzero(tm)
            side = max(xs.max() - xs.min(), ys.max() - ys.min()) + 30
            cx, cy = (xs.max() + xs.min()) // 2, (ys.max() + ys.min()) // 2
            x0, y0 = max(cx - side // 2, 0), max(cy - side // 2, 0)
            cells = []
            for name in ("truth",) + tuple(MODELS):
                big = images[k].copy()
                if name == "truth":
                    ms, label = [tm], "truth " + k
                else:
                    ms = [d["mask"] for d in shown[name][k] if d["class_name"] == c and iou(tm, d["mask"]) >= 0.1]
                    label = name + ("" if ms else "  MISSING")
                over = big.copy()
                for m in ms:
                    over[m] = (255, 255, 0)
                big = cv2.addWeighted(over, 0.45, big, 0.55, 0)[y0:y0 + side, x0:x0 + side]
                big = cv2.copyMakeBorder(big, 0, side - big.shape[0], 0, side - big.shape[1], cv2.BORDER_CONSTANT)
                big = cv2.resize(big, (360, 360), interpolation=cv2.INTER_CUBIC)
                cv2.putText(big, label, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(big, label, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
                cells.append(big)
            gap = np.full((360, 4, 3), 255, np.uint8)
            zoom.append(np.hstack([x for c2 in cells for x in (c2, gap)][:-1]))
    sheets("zoom_tweezers", zoom, per_sheet=4)

    # truth alone, big, to check our labels
    t_rows = []
    for n in range(0, len(full), 3):
        cells = [panel(images[k], k, [(c, m, SHORT[c]) for c, m in truths[k]]) for k in full[n:n + 3]]
        t_rows.append(np.hstack(cells))
    sheets("truth_overlap", t_rows, per_sheet=4)

    # speed: models take turns on the same picture, so other load on the PC hits all three alike
    for m in MODELS:
        run[m](images[full[0]])
    ms = {m: [] for m in MODELS}
    for _ in range(2):
        for k in full:
            for m in MODELS:
                t0 = time.perf_counter()
                run[m](images[k])
                ms[m].append((time.perf_counter() - t0) * 1000)
    md += ["", "## Speed (CPU, predict_clean on the 565x356 crop, %d runs each; other work was running)" % len(ms["v2"]), "",
           "| model | median ms | 10th-90th percentile |", "|---|---|---|"]
    for m in MODELS:
        md.append("| %s | %.0f | %.0f - %.0f |" % (m, np.median(ms[m]), np.percentile(ms[m], 10), np.percentile(ms[m], 90)))

    with open(os.path.join(HERE, "report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    print("\n".join(md))


def run_low(det, img):
    old = det._d.conf
    det._d.conf = 0.01
    try:
        return det._d(img)
    finally:
        det._d.conf = old


main()
