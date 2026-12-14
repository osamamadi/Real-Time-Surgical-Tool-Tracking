"""Fill MISSING "on top" / "through" relations of the reviewed labels from the scene CARD truth, and list disagreements.

    python label_card_relations.py            dry run: shows what would change, writes nothing
    python label_card_relations.py --apply    backs up reviewed/ first, then writes
    options: --raw DIR

Rule: a reviewed picture whose card names a top tool, whose labels contain BOTH the top and the under tool, and where the
human set NO relation on any mask -> the top tool's mask gets on_top = true, relation = the card's ("on" / "through") and
relation_source = "from card". Human-set relations are never changed. Copied shots are updated with their primary shot.
Disagreements (card vs the human's labels: tool set, top tool, relation kind) are only listed, never changed; they are
also written to <labelling>/card_relation_report.txt. YOLO-seg ignores relations, so training does not depend on this.
The review summary keeps counting only what the human set (changes.top_human is not touched).
"""
import argparse
import os
import shutil
import sys

from common import load_json, save_json
from label_common import DEFAULT_RAW, label_root, now


def scan(raw):
    rdir = os.path.join(label_root(raw), "reviewed")
    recs = {}
    for n in sorted(os.listdir(rdir)):
        if n.endswith(".json"):
            recs[n[:-5]] = load_json(os.path.join(rdir, n))
    fill, disagree = [], []
    for key, r in recs.items():
        c = r["card"]
        tools = sorted(m["tool"] for m in r["masks"])
        top = [m for m in r["masks"] if m["on_top"]]
        rel = {"through": "through"}.get(c.get("relation"), "on")
        notes = []
        if tools != sorted(c["tools"]):
            notes.append("tools: card %s, labels %s" % (sorted(c["tools"]) or "none", tools or "none"))
        if c["top"] and not top:
            have = {m["tool"] for m in r["masks"]}
            if c["top"] in have and c["under"] in have and sum(1 for m in r["masks"] if m["tool"] == c["top"]) == 1:
                fill.append((key, c["top"], c["under"], rel))
            else:
                notes.append("card: %s on top, but its labels do not contain both tools" % c["top"])
        elif top:
            if not c["top"]:
                notes.append("card: nothing on top (%s), labels: %s %s" % (c.get("relation"), top[0]["tool"], top[0]["relation"]))
            elif top[0]["tool"] != c["top"]:
                notes.append("top tool: card %s, labels %s" % (c["top"], top[0]["tool"]))
            elif top[0]["relation"] != rel:
                notes.append("relation: card %s, labels %s" % (rel, top[0]["relation"]))
        if notes and not r.get("via"):                      # report once per scene (copies repeat the primary shot)
            disagree.append((key, notes))
    return recs, fill, disagree


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--apply", action="store_true")
    a = ap.parse_args(argv)
    root = label_root(a.raw)
    recs, fill, disagree = scan(a.raw)
    units = [f[0] for f in fill if not recs[f[0]].get("via")]
    lines = ["%d reviewed labels (%d pictures a human looked at)" % (len(recs), sum(1 for r in recs.values() if not r.get("via"))),
             "relations to fill from the card (human set none, both tools labelled): %d pictures" % len(units)]
    for k, top, under, rel in fill:
        if not recs[k].get("via"):
            lines.append("  %-30s %s %s %s" % (k, top, "through" if rel == "through" else "on", under))
    lines.append("card and labels DISAGREE on %d pictures%s" % (len(disagree), ":" if disagree else " (none)"))
    for k, notes in disagree:
        lines.append("  %-30s %s" % (k, " | ".join(notes)))
    if a.apply and fill:
        bak = os.path.join(root, "reviewed_backup_before_card_relations")
        if os.path.exists(bak):
            print("backup folder already exists: %s - move it away first" % bak)
            return 1
        shutil.copytree(os.path.join(root, "reviewed"), bak)
        for k, top, under, rel in fill:
            r = recs[k]
            m = next(m for m in r["masks"] if m["tool"] == top)
            m.update(on_top=True, relation=rel, relation_source="from card")
            r["relation_filled_from_card"] = now()
            save_json(os.path.join(root, "reviewed", k + ".json"), r)
        lines.append("APPLIED to %d label files (%d pictures + their copies); backup: %s" % (len(fill), len(units), bak))
    elif fill:
        lines.append("dry run - nothing written (use --apply)")
    txt = "\n".join(lines)
    print(txt)
    if a.apply:
        with open(os.path.join(root, "card_relation_report.txt"), "w", encoding="utf-8") as f:
            f.write(txt + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
