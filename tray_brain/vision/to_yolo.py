"""STEP 3 - export the HUMAN-REVIEWED labels as a YOLO-seg dataset, split train / val / test BY SCENE.

    python to_yolo.py                       reads dataset/labelling/<newest raw day>/reviewed, writes dataset/yolo
    options: --raw DIR  --dest DIR  --val 0.15  --test 0.15  --seed 0  --primary-only  --force

Used: pictures a human reviewed (reviewed_by_human) and pictures the gallery AUTO-ACCEPTED (auto_accepted: SAM matches
the card and every score is high; --no-auto leaves them out). SAM pre-labels that were neither are ignored.
Split by SCENE: the 3 shots of a scene are near-identical, so a scene is never spread over train and val/test (that would
leak). Scenes are shuffled inside each category (on top / through / touching / alone / empty ...), so every split gets
every category it can. --primary-only drops the copied shots (keeps one picture per scene).
YOLO-seg line per object:  <class> x1 y1 x2 y2 ...  (one polygon, normalised 0..1; the pieces of a mask cut apart by
another tool are joined into one polygon). Class ids = common.TOOLS: stick 0, scissors 1, round box 2, scissors_large 3, scissors_small 4, tweezers 5, gauze_ball 6, dressing_pack 7, sterile_wrap_blue 8.
Writes <dest>/images/{train,val,test}, <dest>/labels/{train,val,test}, <dest>/data.yaml, <dest>/export_report.json.
"""
import argparse
import os
import random
import shutil
import sys
from collections import Counter, defaultdict

from common import DATASET_DIR, TOOLS, YOLO_NAMES, load_json, save_json
from label_common import DEFAULT_RAW, label_root, load_inventory, merge_polygons

SPLITS = ("train", "val", "test")


def yolo_lines(rec):
    W, H = rec["width"], rec["height"]
    lines = []
    for m in rec["masks"]:
        if m["tool"] not in TOOLS:
            continue
        poly = merge_polygons(m["polygons"])
        if len(poly) < 3:
            continue
        xy = " ".join("%.6f %.6f" % (min(max(x / W, 0), 1), min(max(y / H, 0), 1)) for x, y in poly)
        lines.append("%d %s" % (TOOLS[m["tool"]]["yolo"], xy))
    return lines


def split_scenes(scene_cat, val, test, seed):
    """{scene: split}. Inside each category: ~test and ~val share of the scenes, at least one each when there are 3+."""
    by_cat = defaultdict(list)
    for sc, cat in sorted(scene_cat.items()):
        by_cat[cat].append(sc)
    out = {}
    for cat, scenes in sorted(by_cat.items()):
        random.Random("%s/%s" % (seed, cat)).shuffle(scenes)
        n = len(scenes)
        n_test = int(round(n * test))
        n_val = int(round(n * val))
        if n >= 3:
            n_test, n_val = max(1, n_test), max(1, n_val)
        while n_test + n_val > n - 1 and n_test + n_val > 0:       # always keep one scene for train
            if n_val >= n_test and n_val > 0:
                n_val -= 1
            else:
                n_test -= 1
        for i, sc in enumerate(scenes):
            out[sc] = "test" if i < n_test else "val" if i < n_test + n_val else "train"
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--dest", default=os.path.join(DATASET_DIR, "yolo"))
    ap.add_argument("--val", type=float, default=0.15)
    ap.add_argument("--test", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--primary-only", action="store_true", help="one picture per scene (no copied shots)")
    ap.add_argument("--no-auto", action="store_true", help="leave out the auto-accepted pictures (human-reviewed only)")
    ap.add_argument("--force", action="store_true", help="replace an existing export in --dest")
    a = ap.parse_args(argv)

    inv = load_inventory(a.raw)
    scene_info = {s["scene"]: s for s in inv["scenes"]}
    rdir = os.path.join(label_root(a.raw), "reviewed")
    recs, skipped = [], 0
    for n in sorted(os.listdir(rdir)) if os.path.isdir(rdir) else []:
        if not n.endswith(".json"):
            continue
        r = load_json(os.path.join(rdir, n))
        if not r or not (r.get("reviewed_by_human") or (r.get("auto_accepted") and not a.no_auto)):
            skipped += 1
            continue
        if a.primary_only and r.get("via"):
            continue
        recs.append(r)
    if not recs:
        print("no human-reviewed labels in %s - review pictures with label_tool.py first" % rdir)
        return 1
    for sub in ("images", "labels"):
        d = os.path.join(a.dest, sub)
        if os.path.isdir(d) and os.listdir(d):
            if not a.force:
                print("%s already holds an export; use --force to replace it" % d)
                return 1
            shutil.rmtree(d)
    split = split_scenes({r["scene"]: scene_info[r["scene"]]["category"] for r in recs}, a.val, a.test, a.seed)
    for s in SPLITS:
        os.makedirs(os.path.join(a.dest, "images", s), exist_ok=True)
        os.makedirs(os.path.join(a.dest, "labels", s), exist_ok=True)

    rep = {s: {"pictures": 0, "scenes": [], "by_category": Counter(), "instances": Counter()} for s in SPLITS}
    for r in recs:
        s = split[r["scene"]]
        src = os.path.join(a.raw, r["image_rel"])
        key = "%s__shot_%d" % (r["scene"], r["shot"])
        shutil.copyfile(src, os.path.join(a.dest, "images", s, key + ".jpg"))
        lines = yolo_lines(r)
        with open(os.path.join(a.dest, "labels", s, key + ".txt"), "w") as f:         # empty file = no tools: valid
            f.write("\n".join(lines) + ("\n" if lines else ""))
        rep[s]["pictures"] += 1
        if r["scene"] not in rep[s]["scenes"]:
            rep[s]["scenes"].append(r["scene"])
        rep[s]["by_category"][scene_info[r["scene"]]["category"]] += 1
        for ln in lines:
            rep[s]["instances"][YOLO_NAMES[int(ln.split()[0])]] += 1

    with open(os.path.join(a.dest, "data.yaml"), "w") as f:        # no "path:" -> ultralytics uses the yaml's own folder
        f.write("# paths are relative to this file: it works wherever the folder is moved (Colab, another PC)\n"
                "train: images/train\nval: images/val\ntest: images/test\nnames:\n")
        for i, nm in enumerate(YOLO_NAMES):
            f.write("  %d: %s\n" % (i, nm))
    leak = set(rep["train"]["scenes"]) & (set(rep["val"]["scenes"]) | set(rep["test"]["scenes"])) \
        | set(rep["val"]["scenes"]) & set(rep["test"]["scenes"])
    out = {s: {"pictures": v["pictures"], "scenes": sorted(v["scenes"]), "n_scenes": len(v["scenes"]),
               "by_category": dict(v["by_category"]), "instances": dict(v["instances"])} for s, v in rep.items()}
    out["_scene_leak"] = sorted(leak)
    out["_skipped_not_reviewed"] = skipped
    out["_primary_only"] = a.primary_only
    out["_auto_accepted_pictures"] = sum(1 for r in recs if r.get("auto_accepted"))
    out["_human_reviewed_pictures"] = len(recs) - out["_auto_accepted_pictures"]
    save_json(os.path.join(a.dest, "export_report.json"), out)

    print("exported %d pictures (%d human-reviewed, %d auto-accepted) -> %s%s" % (
        len(recs), out["_human_reviewed_pictures"], out["_auto_accepted_pictures"], a.dest,
        " (primary shots only)" if a.primary_only else ""))
    print("  %-6s %9s %7s   %-44s %s" % ("split", "pictures", "scenes", "pictures per category", "instances"))
    for s in SPLITS:
        v = out[s]
        print("  %-6s %9d %7d   %-44s %s" % (s, v["pictures"], v["n_scenes"],
                                            ", ".join("%s %d" % kv for kv in sorted(v["by_category"].items())) or "-",
                                            ", ".join("%s %d" % (t, v["instances"].get(t, 0)) for t in YOLO_NAMES)))
    for s in SPLITS:
        print("  %s scenes: %s" % (s, ", ".join(out[s]["scenes"])))
    print("  scene leak between splits: %s" % (", ".join(sorted(leak)) if leak else "none"))
    for s in ("val", "test"):
        for t in YOLO_NAMES:
            if not out[s]["instances"].get(t):
                print("  [WARN] %s has no %s: its score for that class will be meaningless" % (s, t))
    return 0


if __name__ == "__main__":
    sys.exit(main())
