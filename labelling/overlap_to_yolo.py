"""Overlap pictures: CVAT export (COCO 1.0) -> YOLO-seg dataset, split by SCENE.

    .venv\\Scripts\\python labelling/overlap_to_yolo.py --coco osama_export.zip qasem_export.zip ^
        --shots data/collect_overlap/20261221 --out data/overlap_yolo --zip

  * Reads the COCO exports of both annotators (a CVAT export zip or its instances_default.json). Polygons only (a CVAT mask / RLE
    is skipped and counted: use the polygon tool).
  * ONE instance per tool: the pieces of a tool cut in two are joined into one multi-segment polygon (a zero-width bridge between the
    nearest points of the pieces - the same method as Ultralytics' merge_multi_segment). There is one physical tool of each class, so
    by default all pieces of a class in a picture are one tool (--merge classes). --merge groups keeps different CVAT Group ids apart
    (COCO exports do not always keep the Group id).
  * The pictures are the training crop of each shot (the same crop as in the labelling pack), cut from data/collect_overlap.
  * Split by SCENE (never by shot): about 85 % train / 15 % test, stratified by the number of tools; the 3 shots of a scene always go
    together. split.json lists the scenes. Test scenes must never be used for training (the notebook only reads images/train).
  * Output: <out>/images/{train,test}/scene_NNN_shot_K.png, <out>/labels/{train,test}/*.txt, data.yaml (6 classes, v2 order),
    split.json, report.json; --zip also writes <out>.zip (upload it to Drive for the Colab notebook in models/v3/).
"""
import argparse
import collections
import io
import json
import os
import random
import re
import sys
import zipfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from or_dashboard import paths                                # noqa: E402

CLASSES = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")      # = YOLO class ids 0..5 (v1 / v2 order)
MIN_AREA_PX = 4.0
KEY = re.compile(r"(scene_\d+_shot_\d+)")


# ------------------------------------------------------------------------------------------------ merging the pieces of one tool
def _min_index(a, b):
    d = ((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)
    return np.unravel_index(np.argmin(d, axis=None), d.shape)


def merge_multi_segment(segments):
    """Ultralytics' merge_multi_segment: several (N, 2) polygons of ONE object -> a list of arrays; np.concatenate(...) is one
    polygon that visits every piece, joined by zero-width bridges between the nearest points of neighbouring pieces."""
    segments = [np.asarray(s, dtype=np.float64).reshape(-1, 2) for s in segments]
    if len(segments) == 1:
        return [segments[0]]
    s = []
    idx_list = [[] for _ in segments]
    for i in range(1, len(segments)):
        i1, i2 = _min_index(segments[i - 1], segments[i])
        idx_list[i - 1].append(i1)
        idx_list[i].append(i2)
    for k in range(2):
        if k == 0:
            for i, idx in enumerate(idx_list):
                if len(idx) == 2 and idx[0] > idx[1]:
                    idx = idx[::-1]
                    segments[i] = segments[i][::-1, :]
                segments[i] = np.roll(segments[i], -idx[0], axis=0)
                segments[i] = np.concatenate([segments[i], segments[i][:1]])
                if i in {0, len(idx_list) - 1}:
                    s.append(segments[i])
                else:
                    idx = [0, idx[1] - idx[0]]
                    s.append(segments[i][idx[0]:idx[1] + 1])
        else:
            for i in range(len(idx_list) - 1, -1, -1):
                if i not in {0, len(idx_list) - 1}:
                    idx = idx_list[i]
                    nidx = abs(idx[1] - idx[0])
                    s.append(segments[i][nidx:])
    return s


def _area(p):
    return abs(cv2.contourArea(np.asarray(p, np.float32).reshape(-1, 1, 2)))


def order_pieces(pieces):
    """Chain the pieces: the biggest first, then always the nearest unused one (merge_multi_segment joins neighbours in the list)."""
    left = sorted(pieces, key=lambda p: -_area(p))
    out = [left.pop(0)]
    while left:
        i = min(range(len(left)), key=lambda j: ((out[-1][:, None, :] - left[j][None, :, :]) ** 2).sum(-1).min())
        out.append(left.pop(i))
    return out


def join_pieces(pieces):
    """Pieces (each (N, 2), any units) of ONE tool -> ONE polygon (M, 2)."""
    pieces = [np.asarray(p, np.float64).reshape(-1, 2) for p in pieces if len(p) >= 3 and _area(p) >= MIN_AREA_PX]
    if not pieces:
        return None
    if len(pieces) == 1:
        return pieces[0]
    return np.concatenate(merge_multi_segment(order_pieces(pieces)))


# ------------------------------------------------------------------------------------------------ COCO
def read_coco(path):
    """A CVAT COCO export (zip, folder or .json) -> dict."""
    if os.path.isdir(path):
        cands = [os.path.join(b, f) for b, _, fs in os.walk(path) for f in fs if f.endswith(".json")]
        path = next((c for c in cands if "instances" in os.path.basename(c)), cands[0] if cands else None)
        if path is None:
            raise ValueError("no .json in the folder")
    if path.lower().endswith(".zip"):
        with zipfile.ZipFile(path) as z:
            names = [n for n in z.namelist() if n.lower().endswith(".json")]
            if not names:
                raise ValueError("%s has no .json inside" % path)
            name = next((n for n in names if "instances" in n), names[0])
            return json.loads(z.read(name).decode("utf-8"))
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def coco_instances(coco, merge="classes"):
    """-> ({picture key: {"size": (w, h), "tools": {class: [pieces]}}}, report). Each tool = one entry of "tools" with its pieces
    (several = cut in two). merge "classes": all pieces of a class in a picture = one tool; "groups": by CVAT Group id."""
    cat = {c["id"]: c["name"] for c in coco.get("categories", [])}
    rep = collections.Counter()
    by_img = {}
    for im in coco.get("images", []):
        m = KEY.search(im["file_name"])
        if m:
            by_img[im["id"]] = {"key": m.group(1), "size": (int(im["width"]), int(im["height"])), "anns": []}
    for a in coco.get("annotations", []):
        im = by_img.get(a["image_id"])
        name = cat.get(a["category_id"])
        if im is None or name not in CLASSES:
            rep["skipped: unknown class or picture"] += 1
            continue
        seg = a.get("segmentation")
        if not isinstance(seg, list):
            rep["skipped: mask / RLE (use the polygon tool)"] += 1
            continue
        attrs = a.get("attributes") or {}
        grp = a.get("group", a.get("group_id", attrs.get("group", attrs.get("group_id"))))
        for flat in seg:
            p = np.asarray(flat, np.float64).reshape(-1, 2)
            if len(p) < 3 or _area(p) < MIN_AREA_PX:
                rep["skipped: polygon with < 3 points or tiny"] += 1
                continue
            im["anns"].append((name, grp if grp not in (None, 0, "") else None, a["id"], p))
    out = {}
    for im in by_img.values():
        tools = collections.defaultdict(lambda: collections.defaultdict(list))
        for name, grp, aid, p in im["anns"]:
            if merge == "groups":
                tools[name][("g", grp) if grp is not None else ("a", aid)].append(p)
            else:
                tools[name][None].append(p)
        for name in {a[0] for a in im["anns"]}:
            gs = {a[1] for a in im["anns"] if a[0] == name and a[1] is not None}
            if merge == "classes" and len(gs) > 1:
                rep["class with 2+ groups, joined into one tool (one tool per class)"] += 1
        out[im["key"]] = {"size": im["size"], "tools": {n: list(d.values()) for n, d in tools.items()}}
    return out, rep


def yolo_lines(entry):
    """One picture -> (label lines, joined-tool count). One line per tool: class id + normalised polygon."""
    w, h = entry["size"]
    lines, joined = [], 0
    for name in CLASSES:
        for pieces in entry["tools"].get(name, []):
            poly = join_pieces(pieces)
            if poly is None:
                continue
            joined += len(pieces) > 1
            p = (poly / np.array([w, h], np.float64)).clip(0, 1)
            lines.append("%d %s" % (CLASSES.index(name), " ".join("%.6f" % v for v in p.ravel())))
    return lines, joined


# ------------------------------------------------------------------------------------------------ split by scene
def scene_no(key):
    return int(re.search(r"scene_(\d+)_", key).group(1))


def split_by_scene(sizes, test_frac=0.15, seed=20261222):
    """sizes {scene: tools on the card} -> {scene: "train" | "test"}. Stratified by 2 / 3-4 / 5-6 tools, at least 1 test scene per
    group that has 3+ scenes. All shots of a scene go together by construction (the key is the scene)."""
    rng = random.Random(seed)
    groups = collections.defaultdict(list)
    for s, k in sorted(sizes.items()):
        groups["2" if k <= 2 else "3-4" if k <= 4 else "5-6"].append(s)
    out = {}
    for g in sorted(groups):
        ss = groups[g][:]
        rng.shuffle(ss)
        n_test = int(round(test_frac * len(ss))) if len(ss) >= 3 else 0
        n_test = max(n_test, 1) if len(ss) >= 3 else n_test
        for i, s in enumerate(ss):
            out[s] = "test" if i < n_test else "train"
    return out


# ------------------------------------------------------------------------------------------------ the dataset
def shot_crop(shots_dir, key):
    """The training crop of a saved shot (x0, y0, x1, y1) and its full colour picture."""
    d = os.path.join(shots_dir, key)
    with open(os.path.join(d, "shot.json"), "r", encoding="utf-8") as f:
        meta = json.load(f)
    rect = (meta.get("crop") or {}).get("rect_x0_y0_x1_y1")
    img = cv2.imread(os.path.join(d, "color.png"), cv2.IMREAD_COLOR)
    if img is None:
        raise OSError("cannot read %s/color.png" % key)
    x0, y0, x1, y1 = [int(v) for v in rect] if rect else (0, 0, img.shape[1], img.shape[0])
    return meta, img[y0:y1, x0:x1]


def build(coco_paths, shots_dir, out, test_frac=0.15, seed=20261222, merge="classes", make_zip=False, say=print):
    entries, rep = {}, collections.Counter()
    for p in coco_paths:
        e, r = coco_instances(read_coco(p), merge)
        for k, v in e.items():
            if k in entries:
                raise ValueError("%s is in two exports" % k)
            entries[k] = v
        rep.update(r)
    keys = sorted(entries)
    sizes, metas, crops = {}, {}, {}
    for k in keys:
        metas[k], crops[k] = shot_crop(shots_dir, k)
        h, w = crops[k].shape[:2]
        if entries[k]["size"] != (w, h):
            raise ValueError("%s: the export says %dx%d but the training crop is %dx%d" % (k, *entries[k]["size"], w, h))
        sizes[scene_no(k)] = len(metas[k]["tools_on_card"])
    empty = [k for k in keys if not entries[k]["tools"]]
    keys = [k for k in keys if entries[k]["tools"]]                                  # unlabelled pictures are NOT negatives
    plan = split_by_scene({s: n for s, n in sizes.items() if any(scene_no(k) == s for k in keys)}, test_frac, seed)
    for sub in ("images", "labels"):
        for sp in ("train", "test"):
            os.makedirs(os.path.join(out, sub, sp), exist_ok=True)
    count = {sp: collections.Counter() for sp in ("train", "test")}
    joined = 0
    for k in keys:
        sp = plan[scene_no(k)]
        lines, j = yolo_lines(entries[k])
        joined += j
        cv2.imwrite(os.path.join(out, "images", sp, k + ".png"), crops[k])
        with open(os.path.join(out, "labels", sp, k + ".txt"), "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + ("\n" if lines else ""))
        count[sp]["_pictures"] += 1
        for ln in lines:
            count[sp][CLASSES[int(ln.split()[0])]] += 1
    with open(os.path.join(out, "data.yaml"), "w", encoding="utf-8") as f:
        f.write("path: .\ntrain: images/train\nval: images/test\ntest: images/test\nnames:\n" +
                "".join("  %d: %s\n" % (i, c) for i, c in enumerate(CLASSES)))
    split = {"seed": seed, "test_frac": test_frac, "rule": "by scene, stratified by tools per scene (2 / 3-4 / 5-6)",
             "train_scenes": sorted(s for s, v in plan.items() if v == "train"), "test_scenes": sorted(s for s, v in plan.items() if v == "test")}
    with open(os.path.join(out, "split.json"), "w", encoding="utf-8") as f:
        json.dump(split, f, indent=1)
    report = {"pictures": len(keys), "train_scenes": len(split["train_scenes"]), "test_scenes": len(split["test_scenes"]),
              "instances": {sp: dict(c) for sp, c in count.items()}, "tools_joined_from_pieces": joined,
              "pictures_without_polygons_skipped": empty, "notes": dict(rep)}
    with open(os.path.join(out, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=1)
    if make_zip:
        zp = out.rstrip("\\/") + ".zip"
        with zipfile.ZipFile(zp, "w", zipfile.ZIP_STORED) as z:
            for b, _, fs in os.walk(out):
                for fn in fs:
                    fp = os.path.join(b, fn)
                    z.write(fp, os.path.relpath(fp, out))
        report["zip"] = zp
    say("overlap_yolo: %d pictures, train %d scenes / test %d scenes, %d tools joined from pieces%s" % (
        len(keys), len(split["train_scenes"]), len(split["test_scenes"]), joined,
        ", %d pictures without polygons skipped" % len(empty) if empty else ""))
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--coco", nargs="+", required=True, help="CVAT COCO 1.0 export(s): .zip, .json or the unzipped folder")
    ap.add_argument("--shots", default=os.path.join(paths.COLLECT_OVERLAP, "20261221"), help="data/collect_overlap/<day>")
    ap.add_argument("--out", default=os.path.join(paths.DATA_DIR, "overlap_yolo"))
    ap.add_argument("--test-frac", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=20261222)
    ap.add_argument("--merge", choices=("classes", "groups"), default="classes")
    ap.add_argument("--zip", action="store_true", help="also write <out>.zip (for Drive / Colab)")
    a = ap.parse_args(argv)
    build(a.coco, a.shots, a.out, a.test_frac, a.seed, a.merge, a.zip)
    return 0


if __name__ == "__main__":
    sys.exit(main())
