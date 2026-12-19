"""Read a batch_detect run (counts.csv) and say how good the counts are, split by the training set's scene groups.

    tray_brain\\vision\\.venv\\Scripts\\python -m or_dashboard.tools.analyze_batch or_dashboard\\data\\batch_surgical_v2_best_<time>

Writes next to counts.csv: analysis.md, wrong_test.jpg (every wrong TEST frame), wrong_clutter_stacked.jpg (20 wrong frames
from clutter / stacked, any group). Each tile = the batch picture (masks + labels) with card truth vs. detected written under it.

Groups (Roboflow split of 2026-12): only shot_2 of each scene was labelled; shots 1 and 3 of the same scene look almost the
same. TEST scenes were never trained on, VAL scenes picked the best epoch, all other scenes are TRAIN.
"Exact" = every one of the 6 counts equals the card. Counts only: a right count can still sit on the wrong tool position.
"""
import argparse
import csv
import os
import re
import sys

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")
SHORT = {"stick": "stick", "scissors": "sciss", "round box": "box", "scissors_large": "sc_L", "scissors_small": "sc_S",
         "tweezers": "twz"}
TEST = {int(s) for s in "020 034 038 048 052 062 065 066 072 112 123 131 136 143 147".split()}
VAL = {int(s) for s in ("002 011 037 039 041 045 050 053 063 064 068 071 083 085 092 096 104 107 109 111 115 117 121 125 126 "
                        "127 128 141 144 145").split()}
GROUPS = ("TEST", "VAL", "TRAIN")
SCENE = re.compile(r"scene_(\d+)_([a-z_0-9]+?)/shot_(\d+)$")


def group_of(scene_no):
    return "TEST" if scene_no in TEST else "VAL" if scene_no in VAL else "TRAIN"


def load(csv_path):
    """Rows with a card truth, as dicts: frame, scene, type, shot, group, found{}, truth{}, exact, picture."""
    out = []
    with open(csv_path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            m = SCENE.search(r["frame"])
            if not m or r["match"] not in ("yes", "no"):
                continue                                  # camera_reference etc.: no card
            no = int(m.group(1))
            out.append({"frame": r["frame"], "scene": no, "type": m.group(2), "shot": int(m.group(3)), "group": group_of(no),
                        "found": {c: int(r[c]) for c in CLASSES}, "truth": {c: int(r["truth_" + c]) for c in CLASSES},
                        "exact": r["match"] == "yes", "picture": r["picture"]})
    return out


def rate(rows):
    n = len(rows)
    k = sum(r["exact"] for r in rows)
    return k, n, (100.0 * k / n if n else 0.0)


def fmt_rate(rows):
    k, n, p = rate(rows)
    return "%d / %d (%.0f%%)" % (k, n, p) if n else "-"


def per_tool(rows):
    """{tool: (true, found, missed, extra)} summed over frames, by count (min / difference per frame)."""
    t = {}
    for c in CLASSES:
        true = sum(r["truth"][c] for r in rows)
        found = sum(min(r["found"][c], r["truth"][c]) for r in rows)
        missed = sum(max(r["truth"][c] - r["found"][c], 0) for r in rows)
        extra = sum(max(r["found"][c] - r["truth"][c], 0) for r in rows)
        t[c] = (true, found, missed, extra)
    return t


def counts_text(d):
    return " ".join("%s %d" % (SHORT[c], d[c]) for c in CLASSES if d[c]) or "nothing"


def diff_text(r):
    parts = []
    for c in CLASSES:
        dv = r["found"][c] - r["truth"][c]
        if dv < 0:
            parts.append("missed %d %s" % (-dv, SHORT[c]))
        elif dv > 0:
            parts.append("extra %d %s" % (dv, SHORT[c]))
    return ", ".join(parts)


def error_size(r):
    return sum(abs(r["found"][c] - r["truth"][c]) for c in CLASSES)


def sheet(rows, run_dir, out_path, title, cols=4, tile_w=480):
    """One JPG: a grid of the batch pictures, truth vs. found written under each. None when rows is empty."""
    import cv2
    import numpy as np
    if not rows:
        return None
    th = tile_w * 3 // 4
    band = 78
    head = 44
    W, H = cols * tile_w, head + ((len(rows) + cols - 1) // cols) * (th + band)
    img = np.full((H, W, 3), 24, np.uint8)
    cv2.putText(img, title, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    font = cv2.FONT_HERSHEY_SIMPLEX
    for i, r in enumerate(rows):
        x, y = (i % cols) * tile_w, head + (i // cols) * (th + band)
        pic = cv2.imread(os.path.join(run_dir, r["picture"]))
        if pic is not None:
            img[y:y + th, x:x + tile_w] = cv2.resize(pic, (tile_w, th), interpolation=cv2.INTER_AREA)
        else:
            cv2.putText(img, "picture missing", (x + 10, y + th // 2), font, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
        name = "%s  %s  scene %03d %s shot %d" % (r["group"], r["frame"].split("/")[0], r["scene"], r["type"], r["shot"])
        lines = [(name, (255, 255, 255)), ("card:  " + counts_text(r["truth"]), (150, 230, 150)),
                 ("found: " + counts_text(r["found"]), (120, 200, 255)), (diff_text(r), (90, 90, 255))]
        for k, (txt, col) in enumerate(lines):
            cv2.putText(img, txt, (x + 6, y + th + 17 + k * 18), font, 0.46, col, 1, cv2.LINE_AA)
        cv2.rectangle(img, (x, y), (x + tile_w - 1, y + th + band - 1), (70, 70, 70), 1)
    cv2.imwrite(out_path, img, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return out_path


def analyse(run_dir, n_hard=20):
    rows = load(os.path.join(run_dir, "counts.csv"))
    by = {g: [r for r in rows if r["group"] == g] for g in GROUPS}
    test = by["TEST"]
    md = ["# Batch analysis: %s" % os.path.basename(os.path.normpath(run_dir)), "",
          "%d frames with a card (%d scenes). Only shot_2 of each scene was labelled; shots 1 and 3 look almost the same. "
          "\"Exact\" = all 6 counts equal the card. Counts only: they do not check where a tool was found." %
          (len(rows), len({r["scene"] for r in rows})), "",
          "## a) Exact-count rate per group", "",
          "| group | scenes | all shots | shot_2 only | shots 1 + 3 |", "|---|---|---|---|---|"]
    for g in GROUPS:
        rs = by[g]
        md.append("| %s | %d | %s | %s | %s |" % (g, len({r["scene"] for r in rs}), fmt_rate(rs),
                                                fmt_rate([r for r in rs if r["shot"] == 2]),
                                                fmt_rate([r for r in rs if r["shot"] != 2])))
    missing = sorted((TEST | VAL) - {r["scene"] for r in rows})
    if missing:
        md += ["", "Split scenes with no frame in this run: %s" % ", ".join("%03d" % s for s in missing)]

    md += ["", "## b) TEST group, per tool", "",
           "found = min(detected, card) per frame; missed = card - detected when short; extra = detected - card when over.", "",
           "| tool | true (card) | found | missed | extra | found % |", "|---|---|---|---|---|---|"]
    tot = [0, 0, 0, 0]
    for c, (t, f, m, e) in per_tool(test).items():
        tot = [a + b for a, b in zip(tot, (t, f, m, e))]
        md.append("| %s | %d | %d | %d | %d | %s |" % (c, t, f, m, e, "%.0f%%" % (100.0 * f / t) if t else "-"))
    md.append("| **all** | %d | %d | %d | %d | %s |" % (tot[0], tot[1], tot[2], tot[3],
                                                        "%.0f%%" % (100.0 * tot[1] / tot[0]) if tot[0] else "-"))

    md += ["", "## c) Exact-count rate per scene type", "", "| scene type | TEST | all frames |", "|---|---|---|"]
    for t in sorted({r["type"] for r in rows}):
        md.append("| %s | %s | %s |" % (t, fmt_rate([r for r in test if r["type"] == t]), fmt_rate([r for r in rows if r["type"] == t])))

    wrong_test = sorted([r for r in test if not r["exact"]], key=lambda r: (r["scene"], r["shot"]))
    order = {g: i for i, g in enumerate(GROUPS)}
    hard = sorted([r for r in rows if not r["exact"] and r["type"] in ("clutter", "stacked")],
                  key=lambda r: (-error_size(r), order[r["group"]], r["scene"], r["shot"]))[:n_hard]
    p1 = sheet(wrong_test, run_dir, os.path.join(run_dir, "wrong_test.jpg"),
               "TEST group: every wrong frame (%d)  -  card vs. found" % len(wrong_test))
    p2 = sheet(hard, run_dir, os.path.join(run_dir, "wrong_clutter_stacked.jpg"),
               "clutter / stacked, any group: %d wrong frames, biggest count error first" % len(hard))
    md += ["", "## d) Contact sheets (check by eye: is a \"missed\" tool fully hidden under another?)", "",
           "- `%s`: every wrong TEST frame (%d)" % (os.path.basename(p1) if p1 else "none - no wrong TEST frame", len(wrong_test)),
           "- `%s`: %d wrong clutter / stacked frames, any group, biggest count error first" % (
               os.path.basename(p2) if p2 else "none", len(hard)), "", "Wrong TEST frames:", ""]
    md += ["- %s (%s): card %s / found %s - %s" % (r["frame"], r["group"], counts_text(r["truth"]), counts_text(r["found"]),
                                                  diff_text(r)) for r in wrong_test] or ["- none"]
    text = "\n".join(md) + "\n"
    out_md = os.path.join(run_dir, "analysis.md")
    with open(out_md, "w", encoding="utf-8") as f:
        f.write(text)
    return text, out_md, p1, p2


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m or_dashboard.tools.analyze_batch", description=__doc__.splitlines()[0])
    ap.add_argument("run_dir", help="a batch_detect output folder (has counts.csv and pictures/)")
    a = ap.parse_args(argv)
    if not os.path.isfile(os.path.join(a.run_dir, "counts.csv")):
        sys.exit("No counts.csv in %s" % a.run_dir)
    text, md, p1, p2 = analyse(a.run_dir)
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except (AttributeError, ValueError):
        pass
    print(text)
    for p in (md, p1, p2):
        if p:
            print("saved: " + os.path.abspath(p))


if __name__ == "__main__":
    main()
