"""STEP 1 - SAM 3 pre-labels for the clean pictures: ONE run per scene, labels copied to the scene's matching shots.

    python label_sam.py --dtype bf16 --size 672                 real SAM 3 (text + exemplar prompts, area limits)
    python label_sam.py --fake                                  dry run without the model
    options: --raw DIR (default: the newest dataset/raw/<day>; it labels the shot_<n>_crop.jpg pictures)  --modes text,exemplar  --limit N  --redo  --scenes 4,5

Runs on the PRIMARY (cleanest) clean shot of each scene. The scene's other clean shots get a copy of those labels only when
label_common says the pictures match (blur + blob pixel difference); a shot that does not match is run on its own.
Resumable: pictures that already have a pre-label are skipped (--redo to redo). Progress + ETA are printed and written
to <labelling>/prelabels/progress.json.

Pre-label per picture: dataset/labelling/<raw>/prelabels/<scene>__shot_<n>.json
    width, height, model, label_from, sam_top (the tool SAM says is on top), compare (card vs SAM),
    detections [{id, tool, score, scores, source, prompt, unsure_class, on_top, box, polygons}]
"""
import argparse
import os
import sys
import time

from PIL import Image

from common import load_json, save_json
from family import load_lengths, reassign
from label_common import (DEFAULT_RAW, compare, copies_of, key_of, label_root, load_inventory, now, pic_file, pic_rel,
                          prelabel_path, sam_targets)


def fmt(sec):
    sec = int(sec)
    return "%d:%02d:%02d" % (sec // 3600, sec % 3600 // 60, sec % 60) if sec >= 3600 else "%d:%02d" % (sec // 60, sec % 60)


def prelabel_record(raw, scene, shot, img, dets, tm, model, top_pair, label_from, top_pairs=None):
    """One pre-label json. top_pair: (top index, under index) from sam3_engine.on_top, or None. top_pairs: all of them
    (stacks / clutter have several tops)."""
    top_i = top_pair[0] if top_pair else None
    tops_i = {p[0] for p in (top_pairs if top_pairs is not None else ([top_pair] if top_pair else []))}
    out = []
    for i, d in enumerate(dets):
        rec = {"id": i, "tool": d["tool"], "score": d["score"], "scores": d["scores"], "source": d["source"],
               "prompt": d["prompt"], "unsure_class": d["unsure_class"], "on_top": i in tops_i,
               "box": d["box"], "polygons": d["polygons"]}
        if d.get("class_from"):
            rec["class_from"] = d["class_from"]                  # a ring tool: the class came from the card + the size
        out.append(rec)
    card = next(s for s in load_inventory(raw)["scenes"] if s["scene"] == scene)["card"]
    sam_top = dets[top_i]["tool"] if top_i is not None else None
    sam_tops = sorted({dets[i]["tool"] for i in tops_i})
    return {"scene": scene, "shot": shot, "image_rel": pic_rel(raw, scene, shot), "width": img.width,
            "height": img.height, "model": model, "time": tm, "label_from": label_from, "made": now(),
            "sam_top": sam_top, "sam_tops": sam_tops,
            "compare": compare(card, [d["tool"] for d in dets], sam_top, sam_tops), "detections": out}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--modes", default="text,exemplar")
    ap.add_argument("--dtype", default="bf16", choices=["f32", "bf16", "f16"])
    ap.add_argument("--size", type=int, default=672)
    ap.add_argument("--device", default=None)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--redo", action="store_true")
    ap.add_argument("--scenes", default="", help="only these scene numbers, e.g. 4,5,9")
    a = ap.parse_args(argv)

    from sam3_engine import detect, load_exemplars, load_segmenter, on_top

    inv = load_inventory(a.raw)
    want = {int(x) for x in a.scenes.split(",") if x.strip()}
    jobs = [(s, sh) for s in inv["scenes"] if not want or s["n"] in want for sh in sam_targets(s)]
    todo = [(s, sh) for s, sh in jobs if a.redo or not os.path.exists(prelabel_path(a.raw, s["scene"], sh))]
    todo = todo[: a.limit or None]
    print("%d clean scenes -> %d SAM runs (one per scene); %d already done, %d to do"
          % (len(inv["scenes"]) - sum(1 for s in inv["scenes"] if not s["primary"]), len(jobs), len(jobs) - len(todo), len(todo)))
    if not todo:
        return 0

    seg = load_segmenter(fake=a.fake, dtype=a.dtype, device=a.device, size=a.size)
    ex = load_exemplars()
    lengths = load_lengths()
    if not lengths:
        print("NOTE: no step-0 sizes (dataset/tool_profiles.json): scenes with two ring tools will need a person to tell them apart")
    modes = tuple(m for m in a.modes.split(",") if m)
    print("%s loaded in %.1f s; modes %s; exemplars: %s" % (seg.name, seg.load_s, ",".join(modes), ", ".join(ex) or "none"))
    prog = os.path.join(label_root(a.raw), "prelabels", "progress.json")
    t_start, times = time.perf_counter(), []
    for i, (sc, sh) in enumerate(todo, 1):
        path = os.path.join(a.raw, sc["scene"], pic_file(a.raw, sc["scene"], sh))
        img = Image.open(path).convert("RGB")
        dets, tm = detect(seg, img, ex, modes)
        dets = reassign(dets, sc["card"]["tools"], lengths)      # ring tools: scissors / large / small, from the card + size
        pairs = on_top(dets, index=True)
        rec = prelabel_record(a.raw, sc["scene"], sh, img, dets, tm, seg.name, pairs[0] if pairs else None, "self", pairs)
        save_json(prelabel_path(a.raw, sc["scene"], sh), rec)
        for c in copies_of(sc, sh):                              # the matching shots: same labels (pixel-checked)
            save_json(prelabel_path(a.raw, sc["scene"], c),
                      dict(rec, shot=c, image_rel=pic_rel(a.raw, sc["scene"], c),
                           label_from="copy of %s" % key_of(sc["scene"], sh)))
        times.append(tm["total_s"])
        el = time.perf_counter() - t_start
        eta = el / i * (len(todo) - i)
        c = rec["compare"]
        print("  [%d/%d] %-26s %5.1f s  elapsed %s  ETA %s  %s%s" % (
            i, len(todo), key_of(sc["scene"], sh)[:26], tm["total_s"], fmt(el), fmt(eta),
            ", ".join("%s %.2f%s" % (d["tool"], d["score"], "*" if d["on_top"] else "") for d in rec["detections"]) or "-",
            "   <-- differs from card" if c["disagree"] else ""), flush=True)
        save_json(prog, {"done": i, "of": len(todo), "elapsed_s": round(el), "eta_s": round(eta),
                         "sec_per_run": round(sum(times) / len(times), 1), "updated": now()})
    print("done: %d runs in %s (%.1f s per run)" % (len(todo), fmt(time.perf_counter() - t_start), sum(times) / len(times)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
