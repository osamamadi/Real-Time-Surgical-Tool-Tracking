"""STEP 1b - AUTO-ACCEPT: which SAM 3 pre-labels are good enough to skip the human review.

    python auto_accept.py                       counts at the default threshold + score table (writes nothing)
    python auto_accept.py --threshold 0.7       the same at another threshold
    python auto_accept.py --apply               write the green pictures to reviewed/ (auto_accepted)
    options: --raw DIR (default: the newest dataset/raw/<day>)

A picture is GREEN (auto-accepted) only if ALL of these hold:
  * SAM found exactly the tools of the CARD: same tools, same counts (nothing missing, nothing extra);
  * SAM's "on top" tool is the card's top tool (no top on the card: SAM names none);
  * every mask has a score >= the threshold, and a drawable outline;
  * no mask is "unsure class" (scissors and stick scores close together).
Everything else is RED = needs a human. The gallery (label_gallery.py) shows green / red as thumbnails and lets you flip any
picture; your flips are stored in dataset/labelling/<day>/auto_accept.json (threshold + overrides).

Green pictures are written like a review (reviewed/<scene>__shot_<n>.json) but marked auto_accepted=True,
reviewed_by_human=False, so to_yolo.py can count them separately. A human review in label_tool.py always wins over an
auto-accept; --apply never deletes a human-reviewed label.
"""
import argparse
import os
import sys
from collections import Counter

from common import TOOLS, load_json, save_json
from label_common import (DEFAULT_RAW, copies_of, key_of, label_root, load_inventory, now, prelabel_path, reviewed_path,
                          sam_targets, save_review)

DEFAULT_THRESHOLD = 0.6


def state_path(raw):
    return os.path.join(label_root(raw), "auto_accept.json")


def load_state(raw):
    st = load_json(state_path(raw), {}) or {}
    st.setdefault("threshold", DEFAULT_THRESHOLD)
    st.setdefault("overrides", {})                  # {key: "accept" | "review"}: what YOU decided in the gallery
    return st


def save_state(raw, st):
    st["updated"] = now()
    save_json(state_path(raw), st)


def _relation(card, tool):
    """"through" / "on": how this top tool lies on another, from the card (multi-relation cards list every relation)."""
    for r in card.get("relations", []):
        if r.get("a") == tool and r.get("kind") in ("on", "through"):
            return r["kind"]
    return "through" if card.get("relation") == "through" else "on"


def judge(pre, threshold):
    """(ok, reasons) of one SAM pre-label against its card. reasons is [] when ok."""
    reasons = []
    cmp_ = pre["compare"]
    for t in cmp_["missing"]:
        reasons.append("missing %s" % t)
    for t in cmp_["extra"]:
        reasons.append("extra %s" % t)
    if not cmp_["top_ok"]:
        reasons.append("on top: card %s, SAM %s" % (cmp_["top_card"] or "none", cmp_["top_sam"] or "none"))
    for d in pre["detections"]:
        if d["score"] < threshold:
            reasons.append("low score: %s %.2f" % (d["tool"], d["score"]))
        if d.get("unsure_class"):
            reasons.append("unsure class: %s %.2f" % (d["tool"], d["score"]))
        if not d.get("polygons"):
            reasons.append("no outline: %s" % d["tool"])
    return not reasons, reasons


def units(raw, threshold=None):
    """One entry per picture a human would look at (SAM targets that have a pre-label), with the automatic verdict, the
    human override from the gallery, and the final decision ('accept' | 'review')."""
    st = load_state(raw)
    thr = st["threshold"] if threshold is None else threshold
    inv = load_inventory(raw)
    out = []
    for s in inv["scenes"]:
        for sh in sam_targets(s):
            pre = load_json(prelabel_path(raw, s["scene"], sh))
            if not pre:
                continue
            key = key_of(s["scene"], sh)
            ok, reasons = judge(pre, thr)
            ov = st["overrides"].get(key)
            final = ov or ("accept" if ok else "review")
            rev = load_json(reviewed_path(raw, s["scene"], sh))
            out.append({"key": key, "scene": s["scene"], "shot": sh, "n": s["n"], "category": s["category"],
                        "title": s["card"].get("title", ""), "card_tools": s["card"]["tools"], "card_top": s["card"]["top"],
                        "detections": [{"tool": d["tool"], "score": d["score"], "unsure": bool(d.get("unsure_class")),
                                        "on_top": bool(d.get("on_top"))} for d in pre["detections"]],
                        "sam_top": pre.get("sam_top"), "auto_ok": ok, "reasons": reasons, "override": ov, "final": final,
                        "human_reviewed": bool(rev and rev.get("reviewed_by_human")),
                        "auto_saved": bool(rev and rev.get("auto_accepted")), "covers": [sh] + copies_of(s, sh)})
    return {"threshold": thr, "units": out, "counts": counts(out)}


def counts(us):
    return {"total": len(us), "green": sum(1 for u in us if u["final"] == "accept"),
            "red": sum(1 for u in us if u["final"] == "review"),
            "auto_green": sum(1 for u in us if u["auto_ok"]),
            "flipped": sum(1 for u in us if u["override"] and (u["override"] == "accept") != u["auto_ok"]),
            "human_reviewed": sum(1 for u in us if u["human_reviewed"])}


def apply(raw, threshold=None):
    """Write the GREEN pictures to reviewed/ (auto_accepted) and take back an earlier auto-accept of a picture that is red
    now. A human-reviewed label is never touched. Returns the numbers."""
    inv = load_inventory(raw)
    by_scene = {s["scene"]: s for s in inv["scenes"]}
    res = units(raw, threshold)
    wrote = removed = kept_human = 0
    for u in res["units"]:
        sc = by_scene[u["scene"]]
        pre = load_json(prelabel_path(raw, u["scene"], u["shot"]))
        rp = reviewed_path(raw, u["scene"], u["shot"])
        cur = load_json(rp)
        if cur and cur.get("reviewed_by_human"):
            kept_human += 1
            continue
        if u["final"] == "accept":
            masks = [{"tool": d["tool"], "polygons": d["polygons"], "on_top": bool(d["on_top"]), "sam_id": d["id"],
                      "origin": "sam3", "refined": False,
                      "relation": _relation(sc["card"], d["tool"]) if d["on_top"] else None,
                      "relation_source": "card" if d["on_top"] else None}
                     for d in pre["detections"] if d["tool"] in TOOLS]
            save_review(raw, inv, u["scene"], u["shot"], masks, pre["width"], pre["height"], auto=True)
            wrote += 1
        else:
            for sh in [u["shot"]] + copies_of(sc, u["shot"]):       # back to "needs review": drop only auto-accepted files
                p = reviewed_path(raw, u["scene"], sh)
                c = load_json(p)
                if c and c.get("auto_accepted") and not c.get("reviewed_by_human"):
                    os.remove(p)
                    removed += 1
    return {"auto_accepted_written": wrote, "auto_accepts_taken_back": removed, "human_reviewed_left_alone": kept_human,
            "counts": units(raw, threshold)["counts"]}


def score_table(us):
    """Text: scores per class (min / median / max) and how many pictures turn green at some thresholds."""
    rows = ["scores of SAM's masks per tool (all %d pictures):" % len(us)]
    for t in TOOLS:
        v = sorted(d["score"] for u in us for d in u["detections"] if d["tool"] == t)
        if v:
            rows.append("  %-10s %3d masks  min %.2f  median %.2f  max %.2f" % (t, len(v), v[0], v[len(v) // 2], v[-1]))
    return "\n".join(rows)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--threshold", type=float, default=None)
    ap.add_argument("--apply", action="store_true", help="write the green pictures to reviewed/")
    a = ap.parse_args(argv)
    if a.apply and a.threshold is not None:
        st = load_state(a.raw)
        st["threshold"] = a.threshold
        save_state(a.raw, st)
    res = units(a.raw, a.threshold)
    us = res["units"]
    if not us:
        print("no SAM pre-labels in %s - run label_sam.py (or unpack the Colab result: make_sam_zip.py --unpack) first"
              % os.path.join(label_root(a.raw), "prelabels"))
        return 1
    c = res["counts"]
    print("threshold %.2f: %d pictures -> %d green (auto-accepted), %d red (need review)  [%d flipped by you in the gallery]"
          % (res["threshold"], c["total"], c["green"], c["red"], c["flipped"]))
    why = Counter(next(k for k in ("missing", "extra", "on top", "low score", "unsure class", "no outline") if r.startswith(k))
                  for u in us if u["final"] == "review" and not u["override"] for r in u["reasons"])
    print("reasons of the red ones: " + (", ".join("%s x%d" % kv for kv in why.most_common()) or "-"))
    print(score_table(us))
    for thr in (0.5, 0.6, 0.7, 0.8, 0.9):
        print("  at threshold %.1f: %d green" % (thr, units(a.raw, thr)["counts"]["auto_green"]))
    if a.apply:
        r = apply(a.raw, a.threshold)
        print("applied: %d written, %d taken back, %d human-reviewed left alone" % (
            r["auto_accepted_written"], r["auto_accepts_taken_back"], r["human_reviewed_left_alone"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
