"""Saved dashboard frames: which pictures carry Eyes' drawing, and Eyes vs SAM per look (for the report).

    .venv\\Scripts\\python eyes_vs_sam.py                      tag every saved frame, write data/eyes_vs_sam.csv
    .venv\\Scripts\\python eyes_vs_sam.py --sam                 also run SAM (bf16, 672) on looks that have no SAM result
    .venv\\Scripts\\python eyes_vs_sam.py --run run43_20261123_103737 --sam

Tag (from the PIXELS, written into each look's .json as "picture"):
    "eyes_drawing"  Eyes drew on it (white outline / red axis / #n): its detections are burnt into the picture
    "clean"         only the yellow workspace frame (Eyes found nothing in that shot)
"picture_matches_eyes" = false when the drawing and Eyes' list disagree (drawing but an empty list, or the other way):
the picture was then not taken at the same moment as the list.
SAM per look: with --sam a new result for every look (current code), kept in the .json as "sam_offline";
without --sam the saved results are used.
The SAM column uses the dashboard's own code: area limit (Eyes workspace / data/sam_area.json), fusion, on top.

    --ref run43_20261123_103737/look_0007      "cleaned" columns too: only detections at the REAL tools' places
The real places = the best SAM detection of each tool in that reference picture whose centre lies inside the tray
(u < --ref-max-u, default 600 px: the bag at the right edge is out). A detection counts as "at the place" when it has
the same class and its centre is within --radius px (default 40 px, ~28 mm) of that place; an Eyes item the same
(its robot point drawn on the picture with the camera calibration). "On top" cleaned: both tools at their places.
The raw columns stay as they are.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(REPO, "or_dashboard", "data")
sys.path.insert(0, REPO)

RED_PX, WHITE_PX = 40, 300      # from run 43: drawn pictures have >= 400 white and >= 60 red pixels, clean ones ~0


def drawing(path):
    """True if Eyes drew on the picture (pixels inside the yellow frame): (drawn, red px, white px)."""
    a = np.asarray(Image.open(path).convert("RGB")).astype(int)
    h, w = a.shape[:2]
    a = a[int(h * 0.06):int(h * 0.94), int(w * 0.06):int(w * 0.94)]
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    red = int(((r > 180) & (g < 90) & (b < 90)).sum())
    white = int(((r > 235) & (g > 235) & (b > 235)).sum())
    return red > RED_PX or white > WHITE_PX, red, white


def save_json(path, meta):
    with open(path + ".tmp", "w", encoding="utf-8") as f:
        json.dump(meta, f)
    os.replace(path + ".tmp", path)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", default=os.path.join(DATA, "frames"))
    ap.add_argument("--run", default=None, help="one run folder only")
    ap.add_argument("--sam", action="store_true", help="run SAM on looks without a SAM result")
    ap.add_argument("--csv", default=os.path.join(DATA, "eyes_vs_sam.csv"))
    ap.add_argument("--ref", default=None, help="run/look_nnnn: the picture that gives the real tools' places")
    ap.add_argument("--ref-max-u", type=float, default=600.0)
    ap.add_argument("--radius", type=float, default=40.0)
    a = ap.parse_args(argv)

    import or_dashboard  # noqa: F401  (puts tray_brain on the path)
    from brain import Detection
    from brain.tools import ToolLibrary
    from or_dashboard import fusion as F
    from or_dashboard.__main__ import sam_area
    from or_dashboard.calib import Calibration, project
    from or_dashboard.count import DEFAULT_KIT
    from or_dashboard.monitor import WORKSPACE

    cal = Calibration(os.path.join(DATA, "camera_calib.json"))
    H = cal.H if cal.valid else None
    lib = ToolLibrary(os.path.join(REPO, "tray_brain", "tools.json"))
    kit = [dict(it, name=lib.specs[it["type"]].name) for it in DEFAULT_KIT]
    area_mm = sam_area(os.path.join(DATA, "sam_area.json")) or WORKSPACE
    area_px = [project(H, x, y) for x, y in area_mm] if H else None
    names = {t: s.name for t, s in lib.specs.items()}

    ref = {}                                              # tool -> (u, v) real place
    if a.ref:
        with open(os.path.join(a.frames, *a.ref.split("/")) + ".json", encoding="utf-8") as f:
            rm = json.load(f)
        rres = rm.get("sam_offline") or rm.get("sam")
        for t in sorted(rres["tools"], key=lambda t: -t["score"]):
            if t["centroid"][0] < a.ref_max_u and t["tool"] not in ref:
                ref[t["tool"]] = tuple(t["centroid"])
        print("real places from %s: %s" % (a.ref, ", ".join("%s (%.0f, %.0f)" % (k, u, v) for k, (u, v) in ref.items())))

    def at_place(tool, u, v):
        r = ref.get(tool)
        return r is not None and ((u - r[0]) ** 2 + (v - r[1]) ** 2) ** 0.5 <= a.radius

    runs = [a.run] if a.run else sorted(d for d in os.listdir(a.frames) if os.path.isdir(os.path.join(a.frames, d)))
    seg = ex = None
    rows = []
    for run in runs:
        d = os.path.join(a.frames, run)
        looks = sorted(f for f in os.listdir(d) if f.startswith("look_") and f.endswith(".jpg")
                       and not f.endswith("_clean.jpg"))
        for i, f in enumerate(looks, 1):
            jp, js = os.path.join(d, f), os.path.join(d, f[:-4] + ".json")
            meta = json.load(open(js, encoding="utf-8")) if os.path.exists(js) else {"eyes": []}
            drawn, red, white = drawing(jp)
            eyes = meta.get("eyes") or []
            meta["picture"] = "eyes_drawing" if drawn else "clean"
            meta["picture_tag_from"] = "pixels"
            meta["picture_matches_eyes"] = drawn == bool(eyes)
            res = meta.get("sam_offline") or (None if a.sam else meta.get("sam"))   # --sam: one algorithm for all
            if res is None and a.sam:
                if seg is None:
                    import sam3_engine as E
                    import service as S
                    seg, ex = E.load_segmenter(dtype="bf16", size=672), E.load_exemplars()
                t = time.perf_counter()
                dets, tm = E.detect(seg, Image.open(jp), ex)
                res = {"tools": S.result_tools(dets), "on_top": S.result_on_top(dets), "run_s": tm["total_s"],
                       "model": seg.name}
                meta["sam_offline"] = res
                print("  %s/%s SAM %.0f s" % (run, f, time.perf_counter() - t), flush=True)
            save_json(js, meta)

            sam_txt, n_sam, tops_txt = "", "", ""
            if res is not None:
                tools, tops, outside = F.limit_to_area(res.get("tools") or [], res.get("on_top") or [], area_px)
                under = {t["under_i"]: t["top"] for t in tops if "under_i" in t}
                sam_txt = "; ".join("%s %.2f%s%s" % (s["tool"], s["score"], " (under %s)" % under[k] if k in under else "",
                                                     " unsure-class" if s.get("unsure_class") else "")
                                    for k, s in enumerate(tools))
                n_sam = len(tools)
                tops_txt = "; ".join("%s on %s" % (t["top"], t["under"]) for t in tops)
            clean_cols = []
            if ref:
                eyes_ok = []
                for e in eyes:
                    nm = names.get(e["type"], "type%d" % e["type"])
                    if H is not None and at_place(nm, *project(H, e["x"], e["y"])):
                        eyes_ok.append(nm)
                sam_ok, ok_i = [], set()
                if res is not None:
                    for k, t in enumerate(res.get("tools") or []):
                        if at_place(t["tool"], *t["centroid"]):
                            sam_ok.append("%s %.2f" % (t["tool"], t["score"]))
                            ok_i.add(k)
                    tops_ok = ["%s on %s" % (t["top"], t["under"]) for t in res.get("on_top") or []
                               if t.get("top_i") in ok_i and t.get("under_i") in ok_i]
                else:
                    tops_ok = []
                clean_cols = ["; ".join(eyes_ok), len(sam_ok), "; ".join(sam_ok), "; ".join(tops_ok)]
            rows.append([run, i, (meta.get("time") or "")[11:19], meta["picture"], meta["picture_matches_eyes"],
                         len(eyes), "; ".join(names.get(e["type"], "type%d" % e["type"]) for e in eyes),
                         n_sam, sam_txt, tops_txt, (res or {}).get("run_s", "")] + clean_cols)
    with open(a.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["run", "look", "time", "picture", "picture_matches_eyes", "eyes_n", "eyes_saw",
                    "sam_n_in_area", "sam_saw", "sam_on_top", "sam_run_s"] +
                   (["eyes_at_real_place", "sam_n_at_real_place", "sam_at_real_place", "sam_on_top_at_real_place"]
                    if ref else []))
        w.writerows(rows)

    print("\n%d looks -> %s" % (len(rows), a.csv))
    for run in runs:
        r = [x for x in rows if x[0] == run]
        if not r:
            continue
        eyes_n = [x[5] for x in r]
        print("%s: %d looks | Eyes saw something in %d, nothing in %d | pictures clean %d, with Eyes drawing %d |"
              " picture vs Eyes list mismatch %d" % (run, len(r), sum(1 for n in eyes_n if n), sum(1 for n in eyes_n if not n),
                                                  sum(1 for x in r if x[3] == "clean"),
                                                  sum(1 for x in r if x[3] == "eyes_drawing"),
                                                  sum(1 for x in r if not x[4])))
        with_sam = [x for x in r if x[8] != ""]
        if with_sam:
            print("   SAM on %d looks: tools in the area per look %s" % (len(with_sam), sorted({x[7] for x in with_sam})))
        if ref:
            def has(txt, tool):
                return any(p.strip().startswith(tool + " ") for p in txt.split(";"))
            n = len(r)
            print("\n   %-10s %-22s %-22s %-22s %-22s" % ("tool", "Eyes raw", "Eyes at real place", "SAM raw",
                                                     "SAM at real place"))
            for tool in ref:
                print("   %-10s %-22s %-22s %-22s %-22s" % (
                    tool, "%d / %d" % (sum(1 for x in r if tool in x[6].split("; ")), n),
                    "%d / %d" % (sum(1 for x in r if tool in x[11].split("; ")), n),
                    "%d / %d" % (sum(1 for x in r if has(x[8], tool)), n),
                    "%d / %d" % (sum(1 for x in r if has(x[13], tool)), n)))
            print("   %-10s %-22s %-22s %-22s %-22s" % ("box on sc.", "-", "-",
                  "%d / %d" % (sum(1 for x in r if "round box on scissors" in x[9]), n),
                  "%d / %d" % (sum(1 for x in r if "round box on scissors" in x[14]), n)))
            extra = [x[12] for x in r]
            print("   SAM detections per look: in the area %s, at the real places %s" % (
                sorted({x[7] for x in r}), sorted(set(extra))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
