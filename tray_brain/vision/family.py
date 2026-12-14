"""The three ring tools (scissors, scissors_large = sponge forceps, scissors_small) look alike to SAM 3: every one of them is
found as "scissors". Which one a mask is comes from the scene CARD (a card has at most ONE of each tool) and from the size
measured in step 0 (dataset/tool_profiles.json, px in the crop = the picture SAM sees).

    reassign(dets, card_tools, lengths)  -> dets with the right class on every ring-tool mask

* one ring tool on the card: the best-scoring ring mask is it (any extra ring mask stays "scissors" and shows up as "extra");
* several on the card: the masks and the card's tools are matched by length (longest <-> longest ...); when two lengths are
  closer than AMBIGUOUS the masks are marked unsure_class (a person decides);
* no ring tool on the card: nothing is changed (the disagreement with the card shows as usual).
"""
import os

import numpy as np

from common import DATASET_DIR, FAMILY, load_json

AMBIGUOUS = 0.12          # two lengths closer than this (as a share of the bigger) cannot be told apart
PROFILES = os.path.join(DATASET_DIR, "tool_profiles.json")


def mask_length(mask):
    """Length (px) of a mask along its main axis, or 0."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 5:
        return 0.0
    X = np.vstack([xs - xs.mean(), ys - ys.mean()]).astype(float)
    w, v = np.linalg.eigh(np.cov(X))
    t = v[:, int(np.argmax(w))] @ X
    return float(t.max() - t.min())


def load_lengths(path=PROFILES):
    """{tool: length px} from the step-0 profiles (the longer face for the dressing); {} if step 0 was not done."""
    d = load_json(path) or {}
    out = {}
    for key, v in (d.get("tools") or {}).items():
        e = v.get("light") or {}
        if e.get("length") and not e.get("failed"):
            out[key.split(":")[0]] = max(out.get(key.split(":")[0], 0.0), float(e["length"]))
    return out


def reassign(dets, card_tools, lengths):
    ring = [d for d in dets if d["tool"] in FAMILY["scissors"]]
    want = [t for t in card_tools if t in FAMILY["scissors"]]
    if not ring or not want:
        return dets
    if len(want) == 1:
        best = max(ring, key=lambda d: d["score"])
        best.update(tool=want[0], class_from="card (one ring tool on the card)")
        return dets
    # several ring tools on the card: match by length
    have = [(d, d.get("length") or (mask_length(d["_mask"]) if d.get("_mask") is not None else 0.0)) for d in ring]
    known = [t for t in want if lengths.get(t)]
    if len(known) < len(want):                                  # step 0 missing for one: cannot tell them apart
        for d in ring:
            d["unsure_class"] = True
            d["class_from"] = "card (sizes unknown: person decides)"
        return dets
    free = list(want)
    for d, ln in sorted(have, key=lambda x: -x[1]):
        if not free:
            break
        order = sorted(free, key=lambda t: abs(lengths[t] - ln))
        pick = order[0]
        runner = order[1] if len(order) > 1 else None
        d["tool"] = pick
        d["class_from"] = "card + size (%.0f px vs %.0f px)" % (ln, lengths[pick])
        if runner and abs(abs(lengths[pick] - ln) - abs(lengths[runner] - ln)) < AMBIGUOUS * max(lengths[pick], lengths[runner]):
            d["unsure_class"] = True
        free.remove(pick)
    return dets
