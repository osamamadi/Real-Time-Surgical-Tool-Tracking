"""Draw QA images for the external dataset (read-only on both datasets).

Usage: python -I visual_qa.py <qa_dir (has records.json, stats.json)> <my_yolo_root>
Writes only into <qa_dir>.
"""
import sys, os, json, random, re
from collections import defaultdict, Counter
import numpy as np
import cv2

QA, MY = sys.argv[1], sys.argv[2]
recs = json.load(open(os.path.join(QA, "records.json")))
S = json.load(open(os.path.join(QA, "stats.json")))
names = S["names"]
by_key = {f'{r["split"]}/{r["stem"]}': r for r in recs}
random.seed(42)
COLORS = [(0, 0, 255), (0, 165, 255), (0, 255, 255), (0, 255, 0), (255, 255, 0), (255, 0, 0), (255, 0, 255), (128, 0, 255), (0, 128, 128)]


def draw(r, size=640, label=True):
    im = cv2.imread(r["img"])
    h, w = im.shape[:2]
    for b in r["boxes"]:
        c, x1, y1, x2, y2 = b
        p1, p2 = (int(x1 * w), int(y1 * h)), (int(x2 * w), int(y2 * h))
        col = COLORS[int(c) % len(COLORS)]
        cv2.rectangle(im, p1, p2, col, 2)
        if label:
            t = names[int(c)]
            (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(im, (p1[0], max(0, p1[1] - th - 6)), (p1[0] + tw + 4, max(th + 6, p1[1])), col, -1)
            cv2.putText(im, t, (p1[0] + 2, max(th + 2, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(im, f'{r["split"]}/{r["base"]}', (5, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return cv2.resize(im, (size, int(size * h / w)))


def grid(tiles, cols, tile_w=400):
    tiles = [cv2.resize(t, (tile_w, int(tile_w * t.shape[0] / t.shape[1]))) for t in tiles]
    th = max(t.shape[0] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, th - t.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40)) for t in tiles]
    while len(tiles) % cols:
        tiles.append(np.full_like(tiles[0], 40))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    return np.vstack(rows)


# ---- 12. stratified random sample: 2 single-tool per class + 6 multi-tool ----
single = defaultdict(list)
multi = []
for r in recs:
    cs = set(b[0] for b in r["boxes"])
    if len(cs) == 1:
        single[int(next(iter(cs)))].append(r)
    elif len(cs) > 1:
        multi.append(r)
sample = []
for c in range(len(names)):
    pool = single[c] if len(single[c]) >= 2 else [r for r in multi if any(int(b[0]) == c for b in r["boxes"]) and r not in sample]
    print("class", names[c], "single-tool images:", len(single[c]))
    sample += random.sample(pool, 2)
sample += random.sample(multi, 6)
os.makedirs(os.path.join(QA, "samples"), exist_ok=True)
tiles = []
for i, r in enumerate(sample):
    t = draw(r)
    cv2.imwrite(os.path.join(QA, "samples", f"{i:02d}_{r['split']}_{r['base']}.jpg"), t)
    tiles.append(t)
cv2.imwrite(os.path.join(QA, "sample_grid_a.jpg"), grid(tiles[:12], 4))
cv2.imwrite(os.path.join(QA, "sample_grid_b.jpg"), grid(tiles[12:], 4))

# ---- id-range structure (how the 6000 were built) ----
ranges = []
cur = None
for r in sorted(recs, key=lambda r: int(r["base"]) if r["base"].isdigit() else 0):
    ext = re.search(r"_(png|jpg)\.rf", r["stem"]).group(1)
    ncls = len(set(b[0] for b in r["boxes"]))
    kind = (ext, "multi" if ncls > 1 else "single" if ncls == 1 else "none",
            names[int(r["boxes"][0][0])] if ncls == 1 else "-")
    i = int(r["base"])
    if cur and cur["kind"] == kind and i == cur["end"] + 1:
        cur["end"] = i; cur["n"] += 1; cur["splits"][r["split"]] += 1
    else:
        cur = dict(kind=kind, start=i, end=i, n=1, splits=Counter({r["split"]: 1})); ranges.append(cur)
big = [dict(start=x["start"], end=x["end"], n=x["n"], ext=x["kind"][0], content=x["kind"][1], cls=x["kind"][2], splits=dict(x["splits"]))
       for x in ranges if x["n"] >= 20]
json.dump(big, open(os.path.join(QA, "id_ranges.json"), "w"), indent=1)

# ---- 11. augmentation evidence: closest pairs + a few dup clusters ----
pairs = S["closest_pairs"][:6]
tiles = []
for a, b, d, dv in pairs:
    for k in (a, b):
        t = draw(by_key[k], label=False)
        cv2.putText(t, f"raw={d} flip/rot={dv}", (5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        tiles.append(t)
cv2.imwrite(os.path.join(QA, "augmentation_pairs.jpg"), grid(tiles, 4, 320))

# exact-dup examples across splits
tiles = []
for grp in S["exact_dup_examples"][:4]:
    for k in grp[:2]:
        tiles.append(draw(by_key[k]))
cv2.imwrite(os.path.join(QA, "exact_dup_examples.jpg"), grid(tiles, 4, 320))

# ---- 10. my images vs their nearest external image ----
tiles = []
for c in S["cross_nearest"][:6]:
    sp, nm = c["mine"].split("/")
    mine = cv2.imread(os.path.join(MY, "images", sp, nm))
    cv2.putText(mine, "MINE " + c["mine"], (5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    ext = draw(by_key[c["nearest_ext"]], label=False)
    cv2.putText(ext, f'EXT hamming={c["hamming"]}', (5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    tiles += [mine, ext]
cv2.imwrite(os.path.join(QA, "cross_nearest.jpg"), grid(tiles, 4, 400))

# ---- 13. domain compare: 6 theirs (top row) vs 6 mine (bottom row) ----
theirs = random.sample(single[2] + single[1], 2) + random.sample(single[4], 1) + random.sample(multi, 3)
my_imgs = []
for sp in ("train", "val", "test"):
    d = os.path.join(MY, "images", sp)
    my_imgs += [os.path.join(d, f) for f in sorted(os.listdir(d))]
mine = random.sample(my_imgs, 6)
top = [draw(r, label=False) for r in theirs]
bot = []
for p in mine:
    im = cv2.imread(p)
    cv2.putText(im, "MINE " + os.path.basename(p), (5, im.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    bot.append(im)
T = 360
top = [cv2.resize(t, (T, T)) for t in top]
bot = [cv2.resize(b, (T, int(T * b.shape[0] / b.shape[1]))) for b in bot]
bh = max(b.shape[0] for b in bot)
bot = [cv2.copyMakeBorder(b, 0, bh - b.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40)) for b in bot]
hdr = lambda txt: cv2.putText(np.full((40, T * 6, 3), 30, np.uint8), txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
out = np.vstack([hdr("EXTERNAL (Mendeley SURGICAL TOOLS) - 640x640"), np.hstack(top), hdr("MINE (tray_brain) - 853x480"), np.hstack(bot)])
cv2.imwrite(os.path.join(QA, "domain_compare.jpg"), out)
print("ok", len(sample), "samples;", len(big), "big id ranges")
