"""USB-camera dataset: the full backup zip, and the labelling packs for two people (half and half).

    python labelling/make_usb_pack.py backup                       -> ~/Desktop/collect_usb_<day>.zip   (everything of the day + the step-0 profiles)
    python labelling/make_usb_pack.py pack --names Osama Qassem   -> ~/Desktop/annotation_pack_<name>_<day>.zip  (one zip per person)
    python labelling/make_usb_pack.py roboflow                     -> ~/Desktop/roboflow_upload_usb_<day>/<name>/*.png (+ a zip per name, + cards_<name>.csv)
                                                            the SAME halves, images only (what Roboflow wants), one batch per person

The pack: ONE picture per scene (the middle shot), cut to the tray area (the crop saved in raw_usb/crop.json) so the labels are
made on the training picture; cards.csv (which tools are on the tray, which lies on top), cvat_labels.json (the 6 classes),
README_FOR_ANNOTATOR.md. The scenes are split in two halves, balanced by category (every category is shared evenly), by scene
(never one scene in both halves). split_<day>.csv (in the backup zip too) says who got which scene and the crop offset needed to
put the labels back on the full 640 x 480 colour / depth pictures. The other 2 shots of a scene look the same: the labels of
the middle shot are copied to them later (checked by pixels, like for the old Eyes data).
"""
import argparse
import csv
import io
import json
import os
import random
import sys
import zipfile

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))                    # the repo folder: or_dashboard.paths says where the data is

from or_dashboard import paths                                # noqa: E402

# the 6 classes as the annotator sees them (copied from the old make_annotation_pack.py, 2026-12-19 cleanup)
COLORS = {"stick": "#ff9f28", "scissors": "#f04646", "round box": "#3cc83c", "scissors_large": "#ff7a1e",
          "scissors_small": "#c83cc8", "tweezers": "#28dcdc"}
CLASS_HELP = [("stick", "thin straight metal rod"), ("scissors", "the scissors / clamp with two rings and two blades"),
              ("round box", "the round turquoise dish"), ("scissors_large", "the BIG ring tool (sponge forceps) with a rounded tip"),
              ("scissors_small", "the SMALL scissors, rings close together at the end"), ("tweezers", "the tweezers")]

README = """# Annotation task - surgical tool tray ({n} pictures)

Hi! You draw an outline (polygon) around every tool in each picture and save. Nothing else. We train the model later.
**You do not need any code, and no Hugging Face / SAM account** - everything is done in the browser with CVAT.

## What is in this folder
| File | What it is |
|---|---|
| `images/` | the {n} pictures to annotate (666 x 313 px, camera looking straight down at the tray) |
| `cards.csv` | for each picture: which tools are on the tray and which lies on top (open it in Excel) |
| `cvat_labels.json` | the 6 classes, ready to paste into CVAT |
| `examples/` | 3 sample pictures (all apart / one tool on another / one through a ring) so you see the tools |

## The 6 classes (write them exactly like this)
{classes}

## Step by step (CVAT)
1. Go to **https://app.cvat.ai** and make a free account (or ask me if we use another CVAT server).
2. **Tasks -> + -> Create a new task.** Name: `tray_clean_{day}`.
3. **Constructor -> Raw** (the tab that shows a text box): paste the whole content of `cvat_labels.json`, press **Done**.
   (If CVAT complains, use Constructor and add the 6 labels by hand, shape type *Polygon*.)
4. **Select files -> My computer:** select ALL pictures in `images/` (do NOT rename them, the file name is how I match the labels).
   Press **Submit & Open**, then open the job.
5. Draw: choose the label, press **N** (polygon), click around the tool, **N** again to close. Make the outline tight.
   Zoom with the mouse wheel. Keep to the rules below.
6. **Save often** (Ctrl+S). You can stop and continue another day - it stays in CVAT.
7. When all pictures are done: **Tasks -> your task -> Actions -> Export task dataset**, format **COCO 1.0**,
   **untick "Save images"**, download the zip and send it to me. (Menu names can differ a little between CVAT versions.)

## Rules
* Every tool you can see gets **one label of its own class**. `cards.csv` tells you what must be there - check the count.
  Pictures with `empty` have **no tool: draw nothing** (that is correct, not a mistake).
* Outline the tool, not its shadow, not glare/reflection spots, not the tray, not the yellow frame or the numbers 1-4.
* **A tool lying on top of another:** the top one gets its whole outline. The one underneath gets only the part you can see.
  If the one underneath is cut in two by the top one, draw each visible piece as its own polygon **with the same label** - I join
  them afterwards. Do not draw one tool twice.
* Each tool is there only **once** per picture (a picture never has two sticks, etc.). The three ring tools are different
  classes: `scissors_large` (big), `scissors_small` (small), `scissors` (the normal ones): `cards.csv` says which are on the tray.
* You do **not** have to mark which tool is on top - I take that from the card.
* If a picture is unclear (tool hidden, blur), still do your best and write the file name + what was unclear in `notes.txt`.

## What I need back
1. The exported **COCO 1.0 zip**. 2. `notes.txt` (only if you have notes). That's all.

Tip: CVAT may offer AI tools (e.g. SAM / "Magic wand") on your plan - you can use them to start an outline, but always check and
fix it. Pictures are uploaded to the CVAT cloud; please do not share them further.
"""

DATASET = paths.DATA_DIR
RAW_USB = paths.RAW_USB
PROFILES = paths.PROFILES
DESKTOP = os.path.join(os.path.expanduser("~"), "Desktop")
PICTURE_SHOT = 2


def newest_day(root=RAW_USB):
    days = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)) and d.isdigit())
    if not days:
        raise SystemExit("no day folder in %s" % root)
    return days[-1]


def scenes_of(day_dir):
    out = []
    for d in sorted(x for x in os.listdir(day_dir) if x.startswith("scene_")):
        with open(os.path.join(day_dir, d, "scene.json"), "r", encoding="utf-8") as f:
            sj = json.load(f)
        out.append((d, sj))
    return out


def backup(day, out=None):
    day_dir = os.path.join(RAW_USB, day)
    out = out or os.path.join(DESKTOP, "collect_usb_%s.zip" % day)
    n = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=1) as z:
        for base, _, files in os.walk(RAW_USB):
            for f in files:
                p = os.path.join(base, f)
                z.write(p, os.path.join("raw_usb", os.path.relpath(p, RAW_USB)))      # crop.json, camera_reference, every day
                n += 1
        if os.path.exists(PROFILES):
            z.write(PROFILES, "tool_profiles_usb.json")
            n += 1
    print("backup: %d files -> %s (%.0f MB)" % (n, out, os.path.getsize(out) / 1024 ** 2))
    return out


def split(scenes, names, seed=20261214):
    """{scene dir: name}: every category is shared evenly between the names (scene by scene, shuffled with a fixed seed)."""
    rng = random.Random(seed)
    by_cat = {}
    for d, sj in scenes:
        by_cat.setdefault(sj["category"], []).append(d)
    out, turn = {}, 0
    for cat in sorted(by_cat):
        ds = by_cat[cat][:]
        rng.shuffle(ds)
        for d in ds:                                         # alternate, carrying the turn over so odd categories balance out
            out[d] = names[turn % len(names)]
            turn += 1
    return out


def pack(day, names, desktop=DESKTOP):
    day_dir = os.path.join(RAW_USB, day)
    with open(os.path.join(RAW_USB, "crop.json"), "r", encoding="utf-8") as f:
        rect = json.load(f)["rect"]
    x0, y0, x1, y1 = rect
    scenes = scenes_of(day_dir)
    who = split(scenes, names)
    rows_all = []
    outs = {}
    for name in names:
        mine = [(d, sj) for d, sj in scenes if who[d] == name]
        out = os.path.join(desktop, "annotation_pack_%s_%s.zip" % (name, day))
        rows = []
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=1) as z:
            for d, sj in mine:
                img = cv2.imread(os.path.join(day_dir, d, "shot_%d" % PICTURE_SHOT, "color.png"))
                crop = img[y0:y1, x0:x1]
                key = "%s__shot_%d" % (d, PICTURE_SHOT)
                z.writestr("annotation_pack/images/%s.png" % key, cv2.imencode(".png", crop)[1].tobytes())
                tr = sj["truth"]
                tools = sorted(t["tool"] for t in tr["on_tray"])
                rows.append([key + ".png", sj["category"], sj["card"]["title"], "+".join(tools) or "empty tray", len(tools),
                             ",".join(tr.get("tops") or []), ",".join(tr.get("unders") or [])])
            buf = io.StringIO()
            w = csv.writer(buf)
            w.writerow(["image", "category", "card title", "tools on the tray", "tool count", "on top", "underneath"])
            w.writerows(sorted(rows))
            z.writestr("annotation_pack/cards.csv", "﻿" + buf.getvalue())
            z.writestr("annotation_pack/cvat_labels.json", json.dumps(
                [{"name": t, "color": col, "type": "polygon", "attributes": []} for t, col in COLORS.items()], indent=2))
            text = README.replace("666 x 313 px", "%d x %d px" % (x1 - x0, y1 - y0)).replace("`tray_clean_{day}`",
                                                                                          "`tray_usb_{day}_%s`" % name)
            text = text.replace(", not the yellow frame or the numbers 1-4", "")
            z.writestr("annotation_pack/README_FOR_ANNOTATOR.md", text.format(
                n=len(rows), day=day, classes=" - ".join("`%s` (%s)" % kv for kv in CLASS_HELP)))
        outs[name] = (out, len(rows))
        for d, sj in mine:
            rows_all.append([d, sj["category"], name, "%s__shot_%d.png" % (d, PICTURE_SHOT)])
        print("%s: %d pictures -> %s (%.1f MB)" % (name, len(rows), out, os.path.getsize(out) / 1024 ** 2))
    csv_path = os.path.join(day_dir, "split_%s.csv" % day)
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["scene", "category", "labels_by", "picture_file"])
        w.writerows(rows_all)
        w.writerow([])
        w.writerow(["# pictures are the middle shot cut to the crop x0,y0,x1,y1 = %s; add (x0, y0) to a label's coordinates to get the "
                    "full 640 x 480 colour / depth picture" % rect])
    print("split list -> %s" % csv_path)
    return outs


def roboflow(day, names, desktop=DESKTOP):
    """Images only (Roboflow reads every file of an upload): one folder + one zip per person, the same split as pack(); the
    card list of each person next to it (not inside, so it is not uploaded). File names are the scene keys: keep them."""
    import shutil
    day_dir = os.path.join(RAW_USB, day)
    with open(os.path.join(RAW_USB, "crop.json"), "r", encoding="utf-8") as f:
        x0, y0, x1, y1 = json.load(f)["rect"]
    scenes = scenes_of(day_dir)
    who = split(scenes, names)
    top = os.path.join(desktop, "roboflow_upload_usb_%s" % day)
    if os.path.isdir(top):
        shutil.rmtree(top)
    os.makedirs(top)
    for name in names:
        folder = os.path.join(top, name)
        os.makedirs(folder)
        rows = []
        for d, sj in scenes:
            if who[d] != name:
                continue
            img = cv2.imread(os.path.join(day_dir, d, "shot_%d" % PICTURE_SHOT, "color.png"))
            cv2.imwrite(os.path.join(folder, "%s__shot_%d.png" % (d, PICTURE_SHOT)), img[y0:y1, x0:x1])
            tr = sj["truth"]
            tools = sorted(t["tool"] for t in tr["on_tray"])
            rows.append(["%s__shot_%d.png" % (d, PICTURE_SHOT), sj["category"], sj["card"]["title"], "+".join(tools) or "empty tray",
                         len(tools), ",".join(tr.get("tops") or []), ",".join(tr.get("unders") or [])])
        with open(os.path.join(top, "cards_%s.csv" % name), "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["image", "category", "card title", "tools on the tray", "tool count", "on top", "underneath"])
            w.writerows(sorted(rows))
        zpath = os.path.join(top, "roboflow_%s_%s.zip" % (name, day))
        with zipfile.ZipFile(zpath, "w", zipfile.ZIP_STORED) as z:                       # pngs do not compress
            for f in sorted(os.listdir(folder)):
                z.write(os.path.join(folder, f), f)
        print("%s: %d pictures -> %s  (+ %s)" % (name, len(rows), folder, os.path.basename(zpath)))
    with open(os.path.join(top, "classes.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(COLORS) + "\n")                                               # this order, these exact names
    print("classes -> %s" % os.path.join(top, "classes.txt"))
    return top


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("backup", "pack", "roboflow"))
    ap.add_argument("--day", default=None)
    ap.add_argument("--names", nargs="+", default=["Osama", "Qassem"])
    a = ap.parse_args(argv)
    day = a.day or newest_day()
    if a.what == "roboflow":
        roboflow(day, a.names)
    elif a.what == "pack":
        pack(day, a.names)                                   # the split list is written first: the backup contains it
    else:
        backup(day)
    return 0


if __name__ == "__main__":
    sys.exit(main())
