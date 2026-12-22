"""Summarise rows_<axis>.csv of eval_abc.py: per class, A / B / C. Usage: python summarize.py <out dir> [x y]"""
import csv
import os
import sys
from collections import Counter

import numpy as np


def T(v):
    return v in ("True", True)


def f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def pct(vals, qs=(10, 25, 50, 75, 90)):
    vals = [v for v in vals if v is not None]
    return "n/a" if not vals else " / ".join("%.2f" % np.percentile(vals, q) for q in qs)


def hist(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return "n/a"
    edges = [0, 0.2, 0.4, 0.6, 0.8, 1.01]
    h = np.histogram(vals, bins=edges)[0]
    return "  ".join("%.1f-%.1f: %d" % (edges[i], min(edges[i + 1], 1.0), h[i]) for i in range(5))


def block(rows, label):
    n = len(rows)
    out = ["**%s** (%d detections)" % (label, n), "", "| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |", "|---|---|---|---|"]
    A_pt = sum(T(r.get("A_point")) for r in rows)
    B_ok = sum(T(r["B_ok"]) for r in rows)
    C_ok = sum(T(r.get("C_ok")) for r in rows)
    A_val = sum(T(r.get("A_valid")) for r in rows)
    A_val0 = sum(T(r.get("A_valid_alone")) for r in rows)
    out.append("| a point is produced / accepted | %d (no check) | %d | %d |" % (A_pt, B_ok, C_ok))
    out.append("| **valid finger contacts** (pad model, neighbours respected) | %d | %d | %d |" % (A_val, B_ok, C_ok))
    out.append("| valid finger contacts, tool alone | %d | n/a | n/a |" % A_val0)
    out.append("| point inside a hole / gap (= in air) | %d | 0 by construction | 0 by construction |" % sum(T(r.get("A_on_hole")) for r in rows))
    out.append("| rejected | %d (no point) | %d | %d |" % (n - A_pt, n - B_ok, n - C_ok))
    out.append("| of these: rejected because a neighbour is in the pad path | - | %d | %d |" % (sum(T(r["B_blocked"]) for r in rows), sum(T(r.get("C_blocked")) for r in rows)))
    out.append("| original point judged invalid because a neighbour is in the way | %d | - | - |" % sum(T(r.get("A_blocked")) for r in rows))
    out.append("| distance from pivot, mm (median / p90) | %s | %s | %s |" % tuple(
        "%.1f / %.1f" % (np.median(v), np.percentile(v, 90)) if v else "n/a" for v in (
            [abs(f(r["A_pivot_off"])) for r in rows if f(r.get("A_pivot_off")) is not None],
            [abs(f(r["B_pivot_off"])) for r in rows if T(r["B_ok"]) and f(r.get("B_pivot_off")) is not None],
            [abs(f(r["C_pivot_off"])) for r in rows if T(r.get("C_ok")) and f(r.get("C_pivot_off")) is not None])))
    out.append("| quality p10 / p25 / p50 / p75 / p90 | n/a | %s | %s |" % (pct([f(r["B_quality"]) for r in rows if T(r["B_ok"])]), pct([f(r.get("C_quality")) for r in rows if T(r.get("C_ok"))])))
    out.append("| quality histogram | n/a | %s | %s |" % (hist([f(r["B_quality"]) for r in rows if T(r["B_ok"])]), hist([f(r.get("C_quality")) for r in rows if T(r.get("C_ok"))])))
    out.append("")
    for tag, key, okey in (("A: why the original point is not a valid contact", "A_reject", "A_valid"), ("B rejection reasons", "B_reject", "B_ok"), ("C rejection reasons", "C_reject", "C_ok")):
        c = Counter(r.get(key) for r in rows if not T(r.get(okey)))
        out.append("%s: %s" % (tag, "; ".join("%s x%d" % kv for kv in c.most_common()) or "none"))
    out.append("")
    cr = [r for r in rows if r.get("C_jaw_mismatch_deg") not in (None, "")]
    if cr:
        mm = [f(r["C_jaw_mismatch_deg"]) for r in cr]
        ad = [f(r["C_axis_disagree_deg"]) for r in rows if f(r.get("C_axis_disagree_deg")) is not None]
        out.append("C: final jaw line vs the line the selection used: max %.1f deg (%d of %d differ by more than 0.5 deg); long axis of the orientation module vs the "
                   "scissors rule: median %.1f deg, max %.1f deg, %d > 3 deg; rechecked at the chosen point %d of %d fail (borderline choices); orientation refused %d."
                   % (max(mm), sum(1 for v in mm if v > 0.5), len(mm), np.median(ad) if ad else 0, max(ad) if ad else 0, sum(1 for v in ad if v > 3.0),
                      sum(1 for r in cr if r.get("C_recheck_ok") == "False"), len(cr), sum(1 for r in rows if r.get("C_orient_refused"))))
        out.append("")
    return out


def main(out_dir, axes):
    L = []
    for ax in axes:
        rows = list(csv.DictReader(open(os.path.join(out_dir, "rows_%s.csv" % ax), encoding="utf-8")))
        L += ["# jaw_axis = %s (provisional offline assumption)" % ax if ax == "x" else "# jaw_axis = %s (comparison)" % ax, ""]
        for cls in ("scissors_small", "scissors_large"):
            rs = [r for r in rows if r["class"] == cls]
            L += ["## %s" % cls, ""]
            L += block(rs, "all pictures")
            L += block([r for r in rs if not T(r["overlap"])], "alone / apart / step0 (no overlapping tools)")
            L += block([r for r in rs if T(r["overlap"])], "overlapping: touching / on top / stacked / through / clutter")
    open(os.path.join(out_dir, "summary.md"), "w", encoding="utf-8").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:] or ["x", "y"])
