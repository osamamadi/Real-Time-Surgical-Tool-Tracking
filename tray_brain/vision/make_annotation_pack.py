"""A SMALL zip for a human annotator (CVAT, no code, no token): only the pictures that need a label + what is on each of them.

    python make_annotation_pack.py                    -> ~/Desktop/annotation_pack_<day>.zip
    options: --raw DIR   --out FILE

Contents: images/<scene>__shot_<n>.jpg (ONE picture per scene; the near-identical other shots get the same labels when the
result is imported), cards.csv (what lies on each picture), cvat_labels.json (the 3 classes for CVAT), examples/ (3 clean sample pictures) and README_FOR_ANNOTATOR.md. Nothing from config.py, no originals, no code.
The result comes back as a COCO export and is imported with:  python roboflow_io.py import <zip>
"""
import argparse
import csv
import io
import json
import os
import sys
import zipfile

from label_common import DEFAULT_RAW, load_inventory, pic_file, sam_targets

COLORS = {"stick": "#ff9f28", "scissors": "#f04646", "round box": "#3cc83c", "scissors_large": "#ff7a1e",
          "scissors_small": "#c83cc8", "tweezers": "#28dcdc", "gauze_ball": "#ebebeb", "dressing_pack": "#ebbe8c",
          "sterile_wrap_blue": "#2878dc"}
CLASS_HELP = [("stick", "thin straight metal rod"), ("scissors", "the scissors / clamp with two rings and two blades"),
              ("round box", "the round turquoise dish"), ("scissors_large", "the BIG ring tool (sponge forceps) with a rounded tip"),
              ("scissors_small", "the SMALL scissors, rings close together at the end"), ("tweezers", "the tweezers"),
              ("gauze_ball", "the small white gauze ball (3D)"),
              ("dressing_pack", "the wrapped dressing (white shiny plastic wrapper; looks different on its two sides)"),
              ("sterile_wrap_blue", "the big blue sterile wrap (soft, can cover other tools)")]

README = """# Annotation task - surgical tool tray ({n} pictures)

Hi! You draw an outline (polygon) around every tool in each picture and save. Nothing else. We train the model later.
**You do not need any code, and no Hugging Face / SAM account** - everything is done in the browser with CVAT.

## What is in this folder
| File | What it is |
|---|---|
| `images/` | the {n} pictures to annotate (666 x 313 px, camera looking straight down at the tray) |
| `cards.csv` | for each picture: which tools are on the tray and which lies on top (open it in Excel) |
| `cvat_labels.json` | the 9 classes, ready to paste into CVAT |
| `examples/` | 3 sample pictures (all apart / one tool on another / one through a ring) so you see the tools |

## The 9 classes (write them exactly like this)
{classes}

## Step by step (CVAT)
1. Go to **https://app.cvat.ai** and make a free account (or ask me if we use another CVAT server).
2. **Tasks -> + -> Create a new task.** Name: `tray_clean_{day}`.
3. **Constructor -> Raw** (the tab that shows a text box): paste the whole content of `cvat_labels.json`, press **Done**.
   (If CVAT complains, use Constructor and add the 9 labels by hand, shape type *Polygon*.)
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
* The wrapped dressing is ONE class `dressing_pack` on both of its sides (`cards.csv` column "dressing face" says which side is up).
* You do **not** have to mark which tool is on top - I take that from the card.
* If a picture is unclear (tool hidden, blur), still do your best and write the file name + what was unclear in `notes.txt`.

## What I need back
1. The exported **COCO 1.0 zip**. 2. `notes.txt` (only if you have notes). That's all.

Tip: CVAT may offer AI tools (e.g. SAM / "Magic wand") on your plan - you can use them to start an outline, but always check and
fix it. Pictures are uploaded to the CVAT cloud; please do not share them further.
"""


def build(raw, out):
    inv = load_inventory(raw)
    day = os.path.basename(os.path.normpath(raw))
    rows, n = [], 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for s in inv["scenes"]:
            for sh in sam_targets(s):
                key = "%s__shot_%d" % (s["scene"], sh)
                z.write(os.path.join(raw, s["scene"], pic_file(raw, s["scene"], sh)), "annotation_pack/images/%s.jpg" % key)
                c = s["card"]
                rows.append([key + ".jpg", c["category"], c["title"], "+".join(sorted(c["tools"])) or "empty tray",
                             len(c["tools"]), ",".join(c.get("tops") or ([c["top"]] if c["top"] else [])),
                             ",".join(c.get("unders") or ([c["under"]] if c["under"] else [])),
                             (c.get("faces") or {}).get("dressing_pack", ""), c.get("background", "")])
                n += 1
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["image", "category", "card title", "tools on the tray", "tool count", "on top", "underneath",
                    "dressing face", "background"])
        w.writerows(sorted(rows))
        z.writestr("annotation_pack/cards.csv", "﻿" + buf.getvalue())              # BOM: Excel reads it as UTF-8
        z.writestr("annotation_pack/cvat_labels.json", json.dumps(
            [{"name": t, "color": col, "type": "polygon", "attributes": []} for t, col in COLORS.items()], indent=2))
        shown = set()
        for s in inv["scenes"]:                                                         # one clean sample per kind of scene
            c = s["card"]
            if len(c["tools"]) >= 3 and c["category"] in ("apart", "on_top", "through", "stacked", "clutter") \
                    and c["category"] not in shown and s["primary"]:
                shown.add(c["category"])
                z.write(os.path.join(raw, s["scene"], pic_file(raw, s["scene"], s["primary"])),
                        "annotation_pack/examples/example_%s_%s.jpg" % (c["category"], c["title"].lower().replace(" ", "_")))
        z.writestr("annotation_pack/README_FOR_ANNOTATOR.md", README.format(n=n, day=day, classes=" - ".join("`%s` (%s)" % kv for kv in CLASS_HELP)))
    print("%d pictures -> %s (%.1f MB)" % (n, out, os.path.getsize(out) / 1024 ** 2))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    out = a.out or os.path.join(os.path.expanduser("~"), "Desktop", "annotation_pack_%s.zip" % os.path.basename(os.path.normpath(a.raw)))
    if os.path.exists(out):
        print("%s already exists - not overwritten; give --out" % out)
        return 1
    return build(a.raw, out)


if __name__ == "__main__":
    sys.exit(main())
