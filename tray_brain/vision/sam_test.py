"""Run SAM 3 on a folder of tray pictures: overlays, masks (polygons JSON), scores, time per image, a report.

    python sam_test.py dataset\\raw\\20261124                 real SAM 3 (CPU here, CUDA on Colab)
    python sam_test.py ..\\..\\data\\tray_photos--fake                  dry run, no model
    options: --out DIR (default vision/out/<folder name>)   --modes text,exemplar   --limit N   --dtype bf16

Ground truth comes from the capture.py .json next to each picture (tools on the tray, the top tool of an overlap).
Pairs: when a picture has a *_clean.jpg copy (a TRUE clean picture: robot SNAP or a clean camera URL - never the
inpaint preview, which is *_inpaint.jpg and skipped), SAM runs ONCE, on
the clean copy, and the same masks are written as the labels of BOTH pictures (same camera frame, same geometry), so
training gets the clean and the original picture with identical labels ("label_from" in the label json).
Pictures without one are segmented but left out of the percentages.

Out:  <out>/labels/<name>.json     one per picture: size, detections (tool, score, box, polygons, source)
      <out>/overlays/<name>_overlay.jpg   look at these; DELETE the overlay of every picture whose masks are wrong,
                                          to_yolo.py only takes pictures whose overlay is still there
      <out>/report.txt / report.json
"""
import argparse
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

from common import HERE, TOOLS, TYPE_TO_TOOL, free_ram_gb, list_images, load_json, process_ram_gb, save_json
from sam3_engine import detect, load_exemplars, load_segmenter

COLORS = {"stick": (255, 80, 40), "scissors": (40, 120, 255), "round box": (255, 210, 0),
          "scissors_large": (255, 120, 30), "scissors_small": (200, 60, 200), "tweezers": (40, 220, 220),
          "gauze_ball": (235, 235, 235), "dressing_pack": (235, 190, 140), "sterile_wrap_blue": (40, 120, 220)}


def name_for(path, root):
    rel = os.path.relpath(path, root)
    return os.path.splitext(rel)[0].replace("\\", "__").replace("/", "__")


def original_of(path):
    """look_0002_clean.jpg -> look_0002.jpg (the picture with Eyes' drawing), else None."""
    stem, ext = os.path.splitext(path)
    return stem[:-len("_clean")] + ext if stem.endswith("_clean") else None


def truth_for(path):
    """{'on_tray': set(tool), 'top': tool or None, 'scene': str} from capture.py's json, or None."""
    path = original_of(path) or path                                  # a *_clean.jpg has its original's truth
    meta = load_json(os.path.splitext(path)[0] + ".json")
    if not meta or "truth" not in meta:
        return None
    t = meta["truth"]
    top = t.get("top")
    return {"on_tray": {e["tool"] for e in t.get("on_tray", [])},
            "top": TYPE_TO_TOOL.get(top) if top is not None else None,
            "scene": meta.get("scene")}


def overlay(image, dets):
    base = image.convert("RGB")
    layer = np.array(base).astype(np.float32)
    for d in dets:
        c = np.array(COLORS.get(d["tool"], (255, 0, 255)), np.float32)
        layer[d["_mask"]] = layer[d["_mask"]] * 0.5 + c * 0.5
    img = Image.fromarray(layer.astype(np.uint8))
    dr = ImageDraw.Draw(img)
    for d in dets:
        c = COLORS.get(d["tool"], (255, 0, 255))
        for poly in d["polygons"]:
            dr.line([tuple(p) for p in poly + poly[:1]], fill=c, width=2)
        x0, y0 = d["box"][:2]
        label = "%s %.2f%s" % (d["tool"], d["score"], " (%s)" % d["source"][0])
        dr.rectangle([x0, max(0, y0 - 14), x0 + 7 * len(label), y0], fill=(0, 0, 0))
        dr.text((x0 + 2, max(0, y0 - 13)), label, fill=c)
    return img


def score_report(rows):
    """rows: [{'truth': .., 'tools': [tool per detection]}] -> per-tool percentages (only rows with truth)."""
    rep = {}
    rows = [r for r in rows if r["truth"]]
    for tool in TOOLS:
        present = [r for r in rows if tool in r["truth"]["on_tray"]]
        found = [r for r in present if tool in r["tools"]]
        n_det = sum(r["tools"].count(tool) for r in rows)
        wrong = sum(r["tools"].count(tool) for r in rows if tool not in r["truth"]["on_tray"])
        rep[tool] = {"pictures_with_it": len(present),
                     "found_pct": round(100.0 * len(found) / len(present), 1) if present else None,
                     "detections": n_det,
                     "wrong_class_pct": round(100.0 * wrong / n_det, 1) if n_det else None}
    ov = [r for r in rows if r["truth"]["scene"] == "overlap" and r["truth"]["top"]]
    hit = [r for r in ov if r["truth"]["top"] in r["tools"]]
    rep["_overlap_top_found_pct"] = round(100.0 * len(hit) / len(ov), 1) if ov else None
    rep["_overlap_pictures"] = len(ov)
    rep["_pictures_with_truth"] = len(rows)
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--out", default=None)
    ap.add_argument("--fake", action="store_true", help="no model: fixed fake masks (dry run)")
    ap.add_argument("--modes", default="text,exemplar")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--dtype", default="f32", choices=["f32", "bf16", "f16"])
    ap.add_argument("--device", default=None)
    ap.add_argument("--size", type=int, default=1008, help="SAM input size: 1008 (default), 672, 336")
    a = ap.parse_args(argv)

    files = list_images(a.folder)[: a.limit or None]
    if not files:
        print("no pictures in %s" % a.folder)
        return 1
    out = a.out or os.path.join(HERE, "out", os.path.basename(os.path.normpath(a.folder)))
    os.makedirs(os.path.join(out, "labels"), exist_ok=True)
    os.makedirs(os.path.join(out, "overlays"), exist_ok=True)

    seg = load_segmenter(fake=a.fake, dtype=a.dtype, device=a.device, size=a.size)
    ex = load_exemplars()
    modes = tuple(m for m in a.modes.split(",") if m)
    print("%s, loaded in %.1f s; %d pictures; modes %s; exemplars: %s"
          % (seg.name, seg.load_s, len(files), ",".join(modes), ", ".join(ex) or "none (make_exemplars.py)"))

    have = set(os.path.abspath(f) for f in files)
    # an original whose *_clean.jpg copy is in the folder is labelled together with that copy
    files = [f for f in files if os.path.abspath(os.path.splitext(f)[0] + "_clean.jpg") not in have]
    rows, times = [], []
    for i, path in enumerate(files, 1):
        img = Image.open(path)
        dets, tm = detect(seg, img, ex, modes)
        times.append(tm["total_s"])
        targets = [(path, "self")]
        orig = original_of(path)
        if orig and os.path.abspath(orig) in have:
            targets.append((orig, "clean copy " + os.path.basename(path)))
        for tp, src in targets:
            timg = img if tp == path else Image.open(tp)
            nm_t = name_for(tp, a.folder)
            save_json(os.path.join(out, "labels", nm_t + ".json"), {
                "image": os.path.abspath(tp), "image_rel": os.path.relpath(tp, a.folder).replace("\\", "/"),
                "width": timg.width, "height": timg.height, "model": seg.name, "time": tm, "label_from": src,
                "detections": [{k: v for k, v in d.items() if k != "_mask"} for d in dets]})
            overlay(timg, dets).save(os.path.join(out, "overlays", nm_t + "_overlay.jpg"), quality=88)
        nm = name_for(path, a.folder)
        rows.append({"name": nm, "truth": truth_for(path), "tools": [d["tool"] for d in dets]})
        print("  [%d/%d] %-40s %5.1f s  %s" % (i, len(files), nm[:40], tm["total_s"],
                                              ", ".join("%s %.2f" % (d["tool"], d["score"]) for d in dets) or "-"))

    rep = score_report(rows)
    rep["_seconds_per_picture"] = round(float(np.mean(times)), 2)
    rep["_seconds_first_picture"] = times[0]
    rep["_model"] = seg.name
    cur, peak = process_ram_gb()
    rep["_ram_now_gb"], rep["_ram_peak_gb"], rep["_ram_free_gb"] = cur, peak, free_ram_gb()
    save_json(os.path.join(out, "report.json"), rep)
    lines = ["SAM 3 test on %s (%d pictures, %d with truth) - %s" % (a.folder, len(files),
                                                                     rep["_pictures_with_truth"], seg.name),
             "time per picture: %.1f s (first %.1f s, model load %.1f s)" % (rep["_seconds_per_picture"],
                                                                               times[0], seg.load_s),
             "RAM of this process: peak %s GB, now %s GB; free on the PC now %s GB" % tuple(
                 "%.1f" % v if v is not None else "?" for v in (peak, cur, rep["_ram_free_gb"])),
             "%-10s %8s %8s %10s %8s" % ("tool", "pictures", "found", "wrong cls", "dets")]
    for tool in TOOLS:
        r = rep[tool]
        lines.append("%-10s %8d %8s %10s %8d" % (tool, r["pictures_with_it"],
                                                 "-" if r["found_pct"] is None else "%.0f%%" % r["found_pct"],
                                                 "-" if r["wrong_class_pct"] is None else "%.0f%%" % r["wrong_class_pct"],
                                                 r["detections"]))
    lines.append("top tool found in overlaps: %s (%d overlap pictures)" % (
        "-" if rep["_overlap_top_found_pct"] is None else "%.0f%%" % rep["_overlap_top_found_pct"],
        rep["_overlap_pictures"]))
    lines.append("review: %s  (delete overlays of wrong pictures, then to_yolo.py)" % os.path.join(out, "overlays"))
    with open(os.path.join(out, "report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))
    return 0


if __name__ == "__main__":
    t = time.perf_counter()
    rc = main()
    print("done in %.0f s" % (time.perf_counter() - t))
    sys.exit(rc)
