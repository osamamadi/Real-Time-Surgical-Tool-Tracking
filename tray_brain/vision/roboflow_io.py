"""STEP 2a (option) - review the RED pictures in Roboflow or CVAT instead of label_tool.py: export them with SAM's masks, import them back.
Import reads any COCO export (Roboflow, CVAT "COCO 1.0"), with or without SAM pre-labels (a picture annotated from scratch
works too); polygons of the same tool on one picture are joined into one mask when the card has that tool once.

    python roboflow_io.py export                  the red pictures + SAM masks -> dataset/roboflow_upload/ (+ .zip), COCO
    python roboflow_io.py export --format yolo    the same as a YOLO-seg folder (images/, labels/, data.yaml)
    python roboflow_io.py import <zip or folder>  the corrected labels back -> reviewed/ (human-reviewed)
    options: --raw DIR   (import also: --accept-empty  take pictures that came back with no mask although the card has tools)

RED = the pictures the gallery (label_gallery.py / auto_accept.py) says need a human and that are not reviewed yet.
Image files are named <scene>__shot_<n>.jpg; Roboflow adds a suffix (".rf.<hash>"), the import reads the key at the start of
the name, so the pictures can be renamed by Roboflow but must not be renamed by you.
Import: polygons are scaled to the original picture size (in case Roboflow resized), matched to SAM's masks (IoU >= 0.5, same
class -> counted as kept / refined, else added), and the mask of the CARD's top tool is marked "on top" (Roboflow has no such
field; the card knows it). Pictures that came back with no mask although the card has tools are skipped (probably not
annotated yet) unless --accept-empty.
"""
import argparse
import cv2
import glob
import json
import os
import re
import shutil
import sys
import tempfile
import zipfile

from auto_accept import units
from common import TOOLS, YOLO_NAMES, load_json, save_json
import label_common as L
from label_common import (DEFAULT_RAW, iou, label_root, load_inventory, merge_polygons, now, pic_file, poly_mask,
                          prelabel_path, save_review)

KEY_AT_START = re.compile(r"(scene_\d{3}_[a-z_]+?)__shot_([1-3])")
NAMES = {n.lower().replace("_", " "): n for n in TOOLS}


def upload_dir(raw):
    return os.path.join(os.path.dirname(os.path.dirname(label_root(raw))), "roboflow_upload")     # <dataset>/roboflow_upload


def red_units(raw):
    return [u for u in units(raw)["units"] if u["final"] == "review" and not u["human_reviewed"]]


# ------------------------------------------------------------------------------------------------ export
def do_export(raw, fmt="coco"):
    us = red_units(raw)
    if not us:
        print("nothing to export: no red pictures (everything is green or reviewed)")
        return 1
    dest = upload_dir(raw)
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    img_dir = dest if fmt == "coco" else os.path.join(dest, "images")
    os.makedirs(img_dir)
    if fmt == "yolo":
        os.makedirs(os.path.join(dest, "labels"))
    images, anns, manifest = [], [], []
    for i, u in enumerate(us, 1):
        pre = load_json(prelabel_path(raw, u["scene"], u["shot"]))
        name = u["key"] + ".jpg"
        shutil.copyfile(os.path.join(raw, u["scene"], pic_file(raw, u["scene"], u["shot"])), os.path.join(img_dir, name))
        W, H = pre["width"], pre["height"]
        images.append({"id": i, "file_name": name, "width": W, "height": H})
        lines = []
        for d in pre["detections"]:
            polys = [[c for xy in p for c in xy] for p in d["polygons"] if len(p) >= 3]
            if not polys:
                continue
            x0, y0, x1, y1 = d["box"]
            area = float(poly_mask(d["polygons"], W, H).sum())
            anns.append({"id": len(anns) + 1, "image_id": i, "category_id": TOOLS[d["tool"]]["yolo"], "segmentation": polys,
                         "bbox": [x0, y0, x1 - x0, y1 - y0], "area": area, "iscrowd": 0})
            if fmt == "yolo":
                poly = merge_polygons(d["polygons"])
                lines.append("%d %s" % (TOOLS[d["tool"]]["yolo"], " ".join(
                    "%.6f %.6f" % (min(max(x / W, 0), 1), min(max(y / H, 0), 1)) for x, y in poly)))
        if fmt == "yolo":
            with open(os.path.join(dest, "labels", u["key"] + ".txt"), "w") as f:
                f.write("\n".join(lines) + ("\n" if lines else ""))
        manifest.append({"key": u["key"], "reasons": u["reasons"], "sam_masks": len(pre["detections"])})
    if fmt == "coco":
        save_json(os.path.join(dest, "_annotations.coco.json"),
                  {"info": {"description": "SAM 3 pre-labels of the pictures that need review", "date_created": now()},
                   "images": images, "annotations": anns,
                   "categories": [{"id": TOOLS[n]["yolo"], "name": n, "supercategory": "tool"} for n in YOLO_NAMES]})
    else:
        with open(os.path.join(dest, "data.yaml"), "w") as f:
            f.write("train: images\nval: images\nnames:\n" + "".join("  %d: %s\n" % (i, n) for i, n in enumerate(YOLO_NAMES)))
    save_json(os.path.join(label_root(raw), "roboflow_export_manifest.json"), {"made": now(), "format": fmt, "pictures": manifest})
    zip_path = dest + ".zip"
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as z:
        for root, _, files in os.walk(dest):
            for f in files:
                p = os.path.join(root, f)
                z.write(p, os.path.relpath(p, dest).replace("\\", "/"))
    print("%d red pictures, %d masks (%s) -> %s and %s (%.1f MB)" % (len(us), len(anns), fmt, dest, zip_path,
                                                                    os.path.getsize(zip_path) / 1024 ** 2))
    return 0


# ------------------------------------------------------------------------------------------------ import
def _split(key):
    scene, shot = key.rsplit("__shot_", 1)
    return scene, int(shot)


def merge_pieces(items, one):
    """[(tool, polygons)] -> the pieces of a tool that the card has only once (cut apart by another tool, or drawn as several
    shapes) become ONE mask with several polygons."""
    out, seen = [], {}
    for tool, polys in items:
        if tool in one:
            if tool in seen:
                seen[tool][1].extend(polys)
                continue
            seen[tool] = (tool, list(polys))
            out.append(seen[tool])
        else:
            out.append((tool, polys))
    return out


def read_coco(path):
    """{key: [(tool, polygons[[x,y]...]), ...]} + {key: (w, h)} from one COCO json."""
    j = load_json(path)
    cat = {c["id"]: c["name"] for c in j.get("categories", [])}
    imgs = {i["id"]: i for i in j.get("images", [])}
    out, size = {}, {}
    for i in imgs.values():
        m = KEY_AT_START.search(os.path.basename(i["file_name"]))
        if m:
            k = "%s__shot_%s" % m.groups()
            out.setdefault(k, [])
            size[k] = (i["width"], i["height"])
    for a in j.get("annotations", []):
        m = KEY_AT_START.search(os.path.basename(imgs[a["image_id"]]["file_name"])) if a["image_id"] in imgs else None
        if not m:
            continue
        k = "%s__shot_%s" % m.groups()
        tool = NAMES.get(str(cat.get(a["category_id"], "")).lower().replace("_", " "))
        seg = a.get("segmentation")
        if tool is None or not isinstance(seg, list):
            continue                                                     # RLE or an unknown class: not usable
        polys = [[[seg_i[n], seg_i[n + 1]] for n in range(0, len(seg_i) - 1, 2)] for seg_i in seg if len(seg_i) >= 6]
        if polys:
            out[k].append((tool, polys))
    return out, size


def read_yolo(label_dir, names):
    out = {}
    for p in glob.glob(os.path.join(label_dir, "*.txt")):
        m = KEY_AT_START.search(os.path.basename(p))
        if not m:
            continue
        k = "%s__shot_%s" % m.groups()
        out.setdefault(k, [])
        for line in open(p).read().splitlines():
            v = line.split()
            if len(v) < 7:
                continue
            tool = NAMES.get(names.get(int(v[0]), "").lower().replace("_", " "))
            xy = [float(x) for x in v[1:]]
            if tool:
                out[k].append((tool, [[(xy[n], xy[n + 1]) for n in range(0, len(xy) - 1, 2)]]))     # normalised 0..1
    return out


def yaml_names(path):
    names, on = {}, False
    for line in open(path, encoding="utf-8"):
        if line.strip().startswith("names:"):
            on = True
            rest = line.split(":", 1)[1].strip()
            if rest.startswith("["):                                      # names: ['a', 'b']
                for i, n in enumerate(x.strip(" '\"") for x in rest.strip("[]").split(",")):
                    names[i] = n
                return names
            continue
        m = re.match(r"\s+(\d+)\s*:\s*(.+)", line)
        if on and m:
            names[int(m.group(1))] = m.group(2).strip().strip("'\"")
    return names


def do_import(raw, src, accept_empty=False):
    tmp = None
    if os.path.isfile(src) and src.lower().endswith(".zip"):
        tmp = tempfile.mkdtemp(prefix="roboflow_")
        with zipfile.ZipFile(src) as z:
            z.extractall(tmp)
        src = tmp
    if not os.path.isdir(src):
        print("not a folder or zip:", src)
        return 1
    found, size = {}, {}
    for p in glob.glob(os.path.join(src, "**", "*.json"), recursive=True):
        j = load_json(p)
        if isinstance(j, dict) and "annotations" in j and "images" in j:
            f, s = read_coco(p)
            found.update(f)
            size.update(s)
    yamls = glob.glob(os.path.join(src, "**", "data.yaml"), recursive=True)
    if not found and yamls:
        names = yaml_names(yamls[0])
        for d in {os.path.dirname(p) for p in glob.glob(os.path.join(src, "**", "*.txt"), recursive=True)}:
            found.update(read_yolo(d, names))
    if not found:
        print("no COCO json (_annotations.coco.json) and no YOLO labels found in", src)
        return 1
    inv = load_inventory(raw)
    by_scene = {s["scene"]: s for s in inv["scenes"]}
    wanted = {L.key_of(s["scene"], sh) for s in inv["scenes"] for sh in L.sam_targets(s)}     # SAM pre-labels are optional here
    done, skipped, notes = 0, [], []
    for key, items in sorted(found.items()):
        scene, shot = key.rsplit("__shot_", 1)
        shot = int(shot)
        if key not in wanted or scene not in by_scene:
            skipped.append("%s (not one of the SAM pictures)" % key)
            continue
        sc = by_scene[scene]
        pre = load_json(prelabel_path(raw, scene, shot))
        if pre is None:                                                  # labelled from scratch (CVAT): no SAM masks to match
            h, w = cv2.imread(os.path.join(raw, scene, pic_file(raw, scene, shot))).shape[:2]
            pre = {"width": w, "height": h, "detections": []}
        W, H = pre["width"], pre["height"]
        if not items and sc["card"]["tools"] and not accept_empty:
            skipped.append("%s (no mask although the card has tools: not annotated yet?)" % key)
            continue
        one = {t for t in TOOLS if sc["card"]["tools"].count(t) <= 1}
        items = merge_pieces(items, one)                                 # a tool seen in pieces = ONE mask (the card has one of it)
        # COCO: pixels of the picture Roboflow exported (scaled back to ours); YOLO: normalised 0..1
        fx, fy = (W / size[key][0], H / size[key][1]) if key in size else (W, H)
        masks = []
        for tool, polys in items:
            pp = [[[int(round(x * fx)), int(round(y * fy))] for x, y in p] for p in polys]
            masks.append({"tool": tool, "polygons": pp, "origin": "roboflow", "sam_id": None, "refined": False,
                          "on_top": False})
        used = set()                                                    # match SAM's masks: kept / refined / added
        for m in masks:
            mm = poly_mask(m["polygons"], W, H)
            best, bd = 0.0, None
            for d in pre["detections"]:
                if d["id"] in used or d["tool"] != m["tool"]:
                    continue
                v = iou(mm, poly_mask(d["polygons"], W, H))
                if v > best:
                    best, bd = v, d
            if bd is not None and best >= 0.5:
                used.add(bd["id"])
                m["sam_id"], m["refined"], m["origin"] = bd["id"], best < 0.95, "sam3"
        top = sc["card"].get("top")
        if top:                                                         # Roboflow has no on-top field: the card knows it
            c = [m for m in masks if m["tool"] == top]
            if len(c) == 1:
                c[0]["on_top"] = True
                c[0]["relation"] = "through" if sc["card"].get("relation") == "through" else "on"
                c[0]["relation_source"] = "card"
            else:
                notes.append("%s: card says %s is on top but %d such masks came back - on-top not set" % (key, top, len(c)))
        want = sorted(sc["card"]["tools"])
        if sorted(m["tool"] for m in masks) != want:
            notes.append("%s: masks %s differ from the card %s" % (key, sorted(m["tool"] for m in masks), want))
        save_review(raw, inv, scene, shot, masks, W, H)
        done += 1
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    print("imported %d pictures as human-reviewed (+ their copied shots)" % done)
    for s in skipped:
        print("  skipped:", s)
    for n in notes:
        print("  note:", n)
    left = [k for k in sorted(wanted) if not (load_json(L.reviewed_path(raw, *_split(k))) or {}).get("reviewed_by_human")]
    print("still without a human-reviewed label: %d of %d pictures" % (len(left), len(wanted)))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["export", "import"])
    ap.add_argument("src", nargs="?", help="import: the zip / folder downloaded from Roboflow")
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--format", choices=["coco", "yolo"], default="coco")
    ap.add_argument("--accept-empty", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "export":
        return do_export(a.raw, a.format)
    if not a.src:
        ap.error("import needs the zip or folder from Roboflow")
    return do_import(a.raw, a.src, a.accept_empty)


if __name__ == "__main__":
    sys.exit(main())
