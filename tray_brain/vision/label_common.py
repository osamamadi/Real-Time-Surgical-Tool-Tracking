"""Shared pieces of the labelling chain: label_sam.py (SAM 3 pre-labels) -> label_tool.py (human review) -> to_yolo.py.

Folder layout (all under vision/dataset/labelling/<raw folder name>/):
    inventory.json                       clean pictures per scene / category, primary shot, same-picture check
    prelabels/<scene>__shot_<n>.json     SAM 3 pre-labels, one per clean picture (masks as polygons, score, on top)
    reviewed/<scene>__shot_<n>.json      what the human accepted: only these go to YOLO
    state.json                           where the review stopped

DATA RULE: only CLEAN pictures. Eyes draws a yellow search frame with corner numbers 1-4 on EVERY picture (it is the same
in all of them, so it says nothing about a tool); a picture is "clean" when it has no per-tool drawing (white outline,
#n label, red / green axis). That is checked twice: the capture tag ("picture": "clean") and the pixels (this module).
"""
import datetime
import itertools
import os
from collections import Counter

import cv2
import numpy as np

from common import DATASET_DIR, RAW_DIR, TOOLS, load_json, save_json
from eyes_clean import overlay_mask



def latest_raw():
    """The newest dataset/raw/<day> folder that holds scenes (2 Dec 2026: the clean pictures; 23 Nov is archived)."""
    days = sorted(d for d in os.listdir(RAW_DIR) if os.path.isdir(os.path.join(RAW_DIR, d))
                  and any(x.startswith("scene_") for x in os.listdir(os.path.join(RAW_DIR, d)))) \
        if os.path.isdir(RAW_DIR) else []
    return os.path.join(RAW_DIR, days[-1] if days else "20261123")


DEFAULT_RAW = latest_raw()


def pic_file(raw, scene, shot):
    """File name of the picture to label: shot_<n>_crop.jpg (the part inside Eyes' search frame, made by /collect) when it
    exists, else shot_<n>.jpg (old pictures). YOLO is trained on, and a live YOLO must be fed, exactly this crop."""
    crop = "shot_%d_crop.jpg" % shot
    return crop if os.path.exists(os.path.join(raw, scene, crop)) else "shot_%d.jpg" % shot


def pic_rel(raw, scene, shot):
    return "%s/%s" % (scene, pic_file(raw, scene, shot))
SHOTS = (1, 2, 3)
CATEGORIES = ("on_top", "through", "touching", "apart", "alone", "empty", "stacked", "clutter", "step0")

# Pixel check. overlay_mask() finds Eyes' drawing; the static search frame / corner numbers (in >= 90% of all pictures)
# are removed, what is left is per-tool drawing. Measured on 240 pictures: clean 345-780 px, drawn 2926-6930 px.
STATIC_SHARE = 0.9
CLEAN_MAX_PX = 1500

# Same-picture check between two shots of a scene. The camera sees the checkered tool texture shimmer (moire), so a raw
# pixel difference is 3-5 % even for an unmoved scene. After a 9 px blur the shimmer is gone; a tool that moved
# leaves a big blob (a 4 px shift of everything: 2369 px blob; unmoved scenes: calibrated in the inventory print-out).
BLUR, DIFF_THR, MATCH_BLOB = 9, 30, 900


def label_root(raw=DEFAULT_RAW):
    return os.path.join(DATASET_DIR, "labelling", os.path.basename(os.path.normpath(raw)))


def key_of(scene, shot):
    return "%s__shot_%d" % (scene, shot)


def now():
    return datetime.datetime.now().isoformat(timespec="seconds")


# ------------------------------------------------------------------------------------------------ inventory
def scene_dirs(raw):
    return sorted(d for d in os.listdir(raw) if os.path.isdir(os.path.join(raw, d)) and d.startswith("scene_"))


def card_of(scene_json):
    """The card truth of a scene: which tools lie on the tray and which one is on top."""
    t = scene_json.get("truth") or {}
    card = scene_json.get("card") or {}
    out = {"title": card.get("title", ""), "category": scene_json.get("category"),
           "tools": [e["tool"] for e in t.get("on_tray", [])],
           "top": t.get("top_tool"), "under": t.get("under_tool"), "relation": t.get("relation")}
    if "relations" in t:                       # multi-relation scenes: several tops are possible (stacks, clutter)
        out.update(tops=list(t.get("tops", [])), unders=list(t.get("unders", [])), relations=list(t["relations"]),
                   faces=dict(t.get("faces", {})), background=t.get("background", "light"))
    return out


def drawing_masks(raw):
    """{(scene, shot): bool mask of Eyes' drawing} and the static part (the search frame) shared by all pictures."""
    masks = {}
    for sc in scene_dirs(raw):
        for s in SHOTS:
            name = pic_file(raw, sc, s)
            p = os.path.join(raw, sc, name)
            if os.path.exists(p) and not name.endswith("_crop.jpg"):     # crops were judged by the capture guard
                masks[(sc, s)] = overlay_mask(cv2.imread(p), []) > 0
    if not masks:
        return masks, np.zeros((1, 1), bool)
    stack = np.stack(list(masks.values())).mean(0)
    static = cv2.dilate((stack >= STATIC_SHARE).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
    return masks, static


def residual_px(mask, static):
    r = cv2.morphologyEx((mask & ~static).astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    return int(r.sum())


def blob_diff(a, b):
    """Largest connected area (px) that differs between two grey pictures after blurring away the shimmer."""
    d = np.abs(cv2.GaussianBlur(a, (BLUR, BLUR), 0).astype(np.int16) - cv2.GaussianBlur(b, (BLUR, BLUR), 0).astype(np.int16))
    n, _, st, _ = cv2.connectedComponentsWithStats((d > DIFF_THR).astype(np.uint8))
    return int(st[1:, cv2.CC_STAT_AREA].max()) if n > 1 else 0


def build_inventory(raw=DEFAULT_RAW, save=True):
    """Clean pictures per scene (tag AND pixels), the primary shot of each scene (the cleanest), and which of its other
    clean shots really match it (blob_diff <= MATCH_BLOB: the labels can be copied) or not (labelled separately)."""
    masks, static = drawing_masks(raw)
    scenes, mismatch, blobs = [], [], []
    for sc in scene_dirs(raw):
        d = os.path.join(raw, sc)
        sj = load_json(os.path.join(d, "scene.json"), {}) or {}
        shots = []
        for s in SHOTS:
            if not os.path.exists(os.path.join(raw, sc, pic_file(raw, sc, s))):
                continue
            meta = load_json(os.path.join(d, "shot_%d.json" % s), {}) or {}
            tag = meta.get("picture")
            if meta.get("crop"):
                # a /collect crop: the capture guard already judged it (inside the crop, by the robot's answer: shiny metal
                # glare is not a drawing). Re-measuring thin white strokes here would only reject glare.
                px = 0
                clean = tag == "clean" and bool(meta.get("clean_check"))
            else:
                px = residual_px(masks[(sc, s)], static)
                clean = tag == "clean" and px <= CLEAN_MAX_PX
                if (tag == "clean") != (px <= CLEAN_MAX_PX):
                    mismatch.append("%s shot_%d: tag %s, %d drawing px" % (sc, s, tag, px))
            shots.append({"shot": s, "tag": tag, "drawing_px": px, "clean": clean})
        clean_shots = [x for x in shots if x["clean"]]
        primary, others = None, []
        if clean_shots:
            primary = min(clean_shots, key=lambda x: (x["drawing_px"], x["shot"]))["shot"]
            g = {s["shot"]: cv2.imread(os.path.join(d, pic_file(raw, sc, s["shot"])), 0) for s in clean_shots}
            for x in clean_shots:
                if x["shot"] == primary:
                    continue
                b = blob_diff(g[primary], g[x["shot"]])
                blobs.append(b)
                others.append({"shot": x["shot"], "blob_px": b, "match": b <= MATCH_BLOB})
        scenes.append({"scene": sc, "n": sj.get("n"), "category": sj.get("category"), "card": card_of(sj),
                       "shots": shots, "clean_shots": [x["shot"] for x in clean_shots],
                       "primary": primary, "others": others})
    inv = {"raw": os.path.abspath(raw), "made": now(), "clean_max_px": CLEAN_MAX_PX, "match_blob_px": MATCH_BLOB,
           "static_px": int(static.sum()), "tag_vs_pixels_mismatch": mismatch,
           "blob_px_max_between_matching_shots": max([b for b in blobs if b <= MATCH_BLOB], default=0),
           "scenes": scenes}
    inv["counts"] = counts(inv)
    if save:
        save_json(os.path.join(label_root(raw), "inventory.json"), inv)
    return inv


def counts(inv):
    """Clean pictures and scenes per category, plus totals."""
    out = {}
    for c in CATEGORIES:
        sc = [s for s in inv["scenes"] if s["category"] == c]
        out[c] = {"scenes_total": len(sc), "scenes_with_clean": sum(1 for s in sc if s["clean_shots"]),
                  "clean_pictures": sum(len(s["clean_shots"]) for s in sc),
                  "pictures_total": sum(len(s["shots"]) for s in sc)}
    out["_all"] = {k: sum(out[c][k] for c in CATEGORIES) for k in out["on_top"]}
    out["_all"]["sam_runs"] = sum(len(sam_targets(s)) for s in inv["scenes"])
    return out


def sam_targets(scene):
    """Shots SAM 3 runs on for a scene: the primary shot, and every other clean shot that does NOT match it."""
    if scene["primary"] is None:
        return []
    return [scene["primary"]] + [o["shot"] for o in scene["others"] if not o["match"]]


def copies_of(scene, shot):
    """Shots whose labels are copies of `shot` (the primary): the other clean shots that match it."""
    if shot != scene["primary"]:
        return []
    return [o["shot"] for o in scene["others"] if o["match"]]


def load_inventory(raw=DEFAULT_RAW):
    inv = load_json(os.path.join(label_root(raw), "inventory.json"))
    return inv if inv is not None else build_inventory(raw)


# ------------------------------------------------------------------------------------------------ card vs SAM
def compare(card, tools_found, sam_top, sam_tops=None):
    """Card truth vs SAM's pre-label of one picture. tools_found: list of classes SAM found; sam_top: its (first) top tool;
    sam_tops: all the tops it found. multi-relation cards (key "tops"): SAM's tops are a heuristic (it only sees a top tool that cuts
    another in pieces), so it must not name a top the card does not have, but it may miss some. Old cards: exact match."""
    want, got = Counter(card["tools"]), Counter(tools_found)
    missing, extra = sorted((want - got).elements()), sorted((got - want).elements())
    if "tops" in card:
        tops = sam_tops if sam_tops is not None else ([sam_top] if sam_top else [])
        top_ok = set(tops) <= set(card["tops"])
    else:
        top_ok = card["top"] == sam_top
    return {"missing": missing, "extra": extra, "top_card": card["top"] if "tops" not in card else (card["tops"] or [None])[0],
            "top_sam": sam_top, "top_ok": top_ok, "disagree": bool(missing or extra or not top_ok)}


# ------------------------------------------------------------------------------------------------ masks
def poly_mask(polys, w, h):
    m = np.zeros((h, w), np.uint8)
    for p in polys:
        if len(p) >= 3:
            cv2.fillPoly(m, [np.array(p, np.int32)], 1)
    return m.astype(bool)


def mask_polys(mask, min_area=30):
    """bool mask -> polygons (outer contours)."""
    cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        if cv2.contourArea(c) < min_area:
            continue
        c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True)
        if len(c) >= 3:
            out.append([[int(p[0][0]), int(p[0][1])] for p in c])
    return out


def iou(a, b):
    u = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum()) / u if u else 0.0


def merge_polygons(polys):
    """Several pieces of ONE mask -> one polygon (YOLO-seg is one polygon per object). The pieces are joined through
    their nearest points, like ultralytics' merge_multi_segment. One piece: returned as it is."""
    segs = [np.array(p, np.float32).reshape(-1, 2) for p in polys if len(p) >= 3]
    if not segs:
        return []
    if len(segs) == 1:
        return segs[0]
    idx = [[] for _ in segs]
    for i in range(1, len(segs)):                                  # nearest point pair between consecutive pieces
        d = ((segs[i - 1][:, None, :] - segs[i][None, :, :]) ** 2).sum(-1)
        a, b = np.unravel_index(np.argmin(d), d.shape)
        idx[i - 1].append(int(a))
        idx[i].append(int(b))
    out = []
    for k in range(2):                                             # forward: first points, backward: the return trip
        if k == 0:
            for i, ix in enumerate(idx):
                if len(ix) == 2 and ix[0] > ix[1]:
                    ix.reverse()
                    segs[i] = segs[i][::-1]
                segs[i] = np.roll(segs[i], -ix[0], axis=0)
                segs[i] = np.concatenate([segs[i], segs[i][:1]])
                if i in (0, len(idx) - 1):
                    out.append(segs[i])
                else:
                    cut = idx[i][1] - idx[i][0]
                    out.append(segs[i][: cut + 1])
        else:
            for i in range(len(idx) - 1, -1, -1):
                if i not in (0, len(idx) - 1):
                    ix = idx[i]
                    cut = abs(ix[1] - ix[0])
                    out.append(segs[i][cut:])
    return np.concatenate(out)


# ------------------------------------------------------------------------------------------------ review store
def prelabel_path(raw, scene, shot):
    return os.path.join(label_root(raw), "prelabels", key_of(scene, shot) + ".json")


def reviewed_path(raw, scene, shot):
    return os.path.join(label_root(raw), "reviewed", key_of(scene, shot) + ".json")


def changes_of(pre, masks):
    """What the human did to SAM's pre-label of one picture (counts of masks)."""
    sam = {d["id"]: d for d in pre["detections"]}
    seen = {m["sam_id"] for m in masks if m.get("sam_id") is not None}
    kept = cls = ref = 0
    for m in masks:
        sid = m.get("sam_id")
        if sid is None or sid not in sam:
            continue
        if m["tool"] != sam[sid]["tool"]:
            cls += 1
        elif m.get("refined"):
            ref += 1
        else:
            kept += 1
    top_sam = next((d["tool"] for d in pre["detections"] if d.get("on_top")), None)
    top_hum = next((m["tool"] for m in masks if m.get("on_top")), None)
    return {"kept": kept, "class_changed": cls, "refined": ref,
            "deleted": sum(1 for i in sam if i not in seen),
            "added": sum(1 for m in masks if m.get("sam_id") is None),
            "top_sam": top_sam, "top_human": top_hum, "top_changed": top_sam != top_hum}


def save_review(raw, inv, scene, shot, masks, width, height, auto=False):
    """Write the human-reviewed label of a picture, and of the shots whose labels are copies of it (pixel-checked).
    auto=True: the gallery AUTO-ACCEPTED SAM's pre-label (it matches the card, every score is high); the record says so
    (auto_accepted, reviewed_by_human False) and a human can still overwrite it in label_tool."""
    sc = next(s for s in inv["scenes"] if s["scene"] == scene)
    pre = load_json(prelabel_path(raw, scene, shot), {"detections": []})
    clean = [{"id": i, "tool": m["tool"], "polygons": m["polygons"], "on_top": bool(m.get("on_top")),
              "sam_id": m.get("sam_id"), "origin": m.get("origin", "sam3"), "refined": bool(m.get("refined")),
              "relation": m.get("relation") if m.get("on_top") else None,
              "relation_source": m.get("relation_source") if m.get("on_top") else None}
             for i, m in enumerate(masks) if m["tool"] in TOOLS and m.get("polygons")]
    rec = {"scene": scene, "shot": shot, "image_rel": pic_rel(raw, scene, shot), "width": width,
           "height": height, "reviewed_by_human": not auto, "auto_accepted": bool(auto), "reviewed_at": now(),
           "via": None, "card": sc["card"],
           "masks": clean, "changes": changes_of(pre, clean)}
    save_json(reviewed_path(raw, scene, shot), rec)
    for c in copies_of(sc, shot):
        cp = dict(rec, shot=c, image_rel=pic_rel(raw, scene, c), via="%s (pixel check passed)" % key_of(scene, shot),
                  changes=None)
        save_json(reviewed_path(raw, scene, c), cp)
    return rec


# ------------------------------------------------------------------------------------------------ summary
def summary(raw=DEFAULT_RAW):
    """Numbers for the report. Counted on the pictures the human actually looked at (the primary / separately labelled
    shots); the copied shots are not counted again."""
    inv = load_inventory(raw)
    units = [(s["scene"], sh) for s in inv["scenes"] for sh in sam_targets(s)]
    rev = {}
    for sc, sh in units:
        r = load_json(reviewed_path(raw, sc, sh))
        if r and not r.get("auto_accepted"):          # the SAM-vs-human numbers count only what a human really looked at
            rev[(sc, sh)] = r
    ch = Counter()
    per = {t: {"sam_masks": 0, "human_masks": 0, "agreed": 0, "iou_sum": 0.0} for t in TOOLS}
    top = {"pictures_with_card_top": 0, "sam_top_ok": 0, "human_top_ok": 0}
    for (sc, sh), r in rev.items():
        pre = load_json(prelabel_path(raw, sc, sh), {"detections": [], "width": r["width"], "height": r["height"]})
        w, h = r["width"], r["height"]
        for k in ("kept", "class_changed", "refined", "deleted", "added"):
            ch[k] += r["changes"][k]
        ch["top_changed"] += int(r["changes"]["top_changed"])
        sam_m = [(d["tool"], poly_mask(d["polygons"], w, h)) for d in pre["detections"]]
        hum_m = [(m["tool"], poly_mask(m["polygons"], w, h)) for m in r["masks"]]
        for t in TOOLS:
            per[t]["sam_masks"] += sum(1 for x in sam_m if x[0] == t)
            per[t]["human_masks"] += sum(1 for x in hum_m if x[0] == t)
        used = set()
        for ti, tm in sam_m:                                # a SAM mask agrees: a human mask of the SAME class, IoU >= 0.5
            best, bj = 0.0, None
            for j, (tj, mj) in enumerate(hum_m):
                if tj == ti and j not in used:
                    v = iou(tm, mj)
                    if v > best:
                        best, bj = v, j
            if bj is not None and best >= 0.5:
                used.add(bj)
                per[ti]["agreed"] += 1
                per[ti]["iou_sum"] += best
        if r["card"]["top"]:
            top["pictures_with_card_top"] += 1
            top["sam_top_ok"] += int(r["changes"]["top_sam"] == r["card"]["top"])
            top["human_top_ok"] += int(r["changes"]["top_human"] == r["card"]["top"])
    for t, v in per.items():
        v["sam_precision_pct"] = round(100 * v["agreed"] / v["sam_masks"], 1) if v["sam_masks"] else None
        v["sam_recall_pct"] = round(100 * v["agreed"] / v["human_masks"], 1) if v["human_masks"] else None
        v["mean_iou"] = round(v["iou_sum"] / v["agreed"], 3) if v["agreed"] else None
        del v["iou_sum"]
    all_rev = len([f for f in os.listdir(os.path.join(label_root(raw), "reviewed"))]) \
        if os.path.isdir(os.path.join(label_root(raw), "reviewed")) else 0
    return {"units_total": len(units), "units_reviewed": len(rev), "pictures_with_reviewed_label": all_rev,
            "masks": dict(ch), "per_tool": per, "on_top": top}


def summary_text(s):
    L = ["Pictures reviewed by a human: %d of %d (+%d copied shots; %d reviewed labels in all)"
         % (s["units_reviewed"], s["units_total"], s["pictures_with_reviewed_label"] - s["units_reviewed"],
            s["pictures_with_reviewed_label"]),
         "SAM 3 masks: %d kept as they were, %d class changed, %d outline refined, %d deleted; %d masks added by hand; "
         "on-top changed on %d pictures" % tuple(s["masks"].get(k, 0) for k in
                                                  ("kept", "class_changed", "refined", "deleted", "added", "top_changed")),
         "SAM 3 vs your labels (same class, IoU >= 0.5):",
         "  %-10s %9s %9s %8s %10s %9s %9s" % ("tool", "SAM masks", "yours", "agreed", "precision", "recall", "mean IoU")]
    for t, v in s["per_tool"].items():
        L.append("  %-10s %9d %9d %8d %10s %9s %9s" % (
            t, v["sam_masks"], v["human_masks"], v["agreed"],
            "-" if v["sam_precision_pct"] is None else "%.0f%%" % v["sam_precision_pct"],
            "-" if v["sam_recall_pct"] is None else "%.0f%%" % v["sam_recall_pct"],
            "-" if v["mean_iou"] is None else "%.2f" % v["mean_iou"]))
    o = s["on_top"]
    L.append("On top: %d pictures with a card top tool; SAM named it right on %d, your final label on %d"
             % (o["pictures_with_card_top"], o["sam_top_ok"], o["human_top_ok"]))
    return "\n".join(L)


if __name__ == "__main__":
    import sys
    raw = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_RAW
    inv = build_inventory(raw)
    print("clean pictures per category (tag AND pixels):")
    print("  %-9s %6s %17s %15s %13s" % ("category", "scenes", "scenes with clean", "clean pictures", "of pictures"))
    for c in CATEGORIES + ("_all",):
        v = inv["counts"][c]
        print("  %-9s %6d %17d %15d %13d" % (c.strip("_"), v["scenes_total"], v["scenes_with_clean"],
                                            v["clean_pictures"], v["pictures_total"]))
    print("tag vs pixels disagree on %d pictures" % len(inv["tag_vs_pixels_mismatch"]))
    for m in inv["tag_vs_pixels_mismatch"]:
        print("   ", m)
    n_o = sum(len(s["others"]) for s in inv["scenes"])
    n_m = sum(1 for s in inv["scenes"] for o in s["others"] if o["match"])
    print("other clean shots: %d, match their scene's primary shot: %d (largest blob among matches %d px, limit %d), "
          "labelled separately: %d" % (n_o, n_m, inv["blob_px_max_between_matching_shots"], MATCH_BLOB, n_o - n_m))
    print("SAM 3 runs needed: %d" % inv["counts"]["_all"]["sam_runs"])
    print("saved", os.path.join(label_root(raw), "inventory.json"))
