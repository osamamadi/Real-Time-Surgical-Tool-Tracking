"""Which camera URL (if any) gives the picture WITHOUT Eyes' drawing? Reads or_dashboard/data/url_probe/.

    .venv\\Scripts\\python url_probe_report.py

The dashboard started with --probe-clean-url saves, after every real camera picture, the normal frame
(<time>__normal.jpg) and what the same image server answered to other query strings (<time>__<query>.jpg / .txt).
Per variant: how often it was a picture, the same as the normal one, the Eyes placeholder, and its drawing pixels
(white outline / red axis) compared with the normal frame of the same moment.
A variant is a CLEAN URL when it is a real picture of the same scene (not the placeholder) with (almost) no drawing
while the normal frame has drawing.
"""
import collections
import hashlib
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE = os.path.join(os.path.dirname(os.path.dirname(HERE)), "or_dashboard", "data", "url_probe")
PLACEHOLDER = "132c4e7266c7979c4f0c9e7f6283f4cdd67755af"


def drawn_px(path):
    from eyes_vs_sam import drawing
    _, red, white = drawing(path)
    return red + white


def main(folder=PROBE):
    if not os.path.isdir(folder):
        print("No probe pictures yet: run the dashboard with --probe-clean-url and take a few looks.")
        return 1
    groups = collections.defaultdict(dict)
    for f in os.listdir(folder):
        stamp, _, rest = f.partition("__")
        groups[stamp][os.path.splitext(rest)[0]] = os.path.join(folder, f)
    stats = collections.defaultdict(lambda: collections.Counter())
    for stamp, g in sorted(groups.items()):
        normal = g.get("normal")
        if not normal:
            continue
        n_draw = drawn_px(normal)
        small = np.asarray(Image.open(normal).convert("L").resize((96, 54)), np.float32)
        for k, p in g.items():
            if k == "normal":
                continue
            s = stats[k]
            s["looks"] += 1
            if not p.endswith(".jpg"):
                s["not a picture"] += 1
                continue
            data = open(p, "rb").read()
            if hashlib.sha1(data).hexdigest() == PLACEHOLDER:
                s["placeholder"] += 1
                continue
            other = np.asarray(Image.open(p).convert("L").resize((96, 54)), np.float32)
            if float(np.abs(other - small).mean()) > 12:
                s["another scene"] += 1
                continue
            d = drawn_px(p)
            if data == open(normal, "rb").read():
                s["identical to normal"] += 1
            elif n_draw > 300 and d < 0.1 * n_draw:
                s["CLEAN (no drawing)"] += 1
            else:
                s["same picture, drawing kept"] += 1
    if not stats:
        print("No probe pictures yet.")
        return 1
    print("%-34s %s" % ("query string", "result over the looks"))
    clean = []
    for k, s in sorted(stats.items()):
        print("%-34s %s" % (k, ", ".join("%s %d" % (a, b) for a, b in s.most_common())))
        if s["CLEAN (no drawing)"]:
            clean.append(k)
    print("\nCLEAN URL: %s" % (", ".join(clean) if clean else "none -> do robot/versions/v5/SNAP_SETUP.md step by step"))
    return 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
