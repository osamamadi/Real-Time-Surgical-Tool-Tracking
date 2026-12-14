"""Read-only inspection of the external 'SURGICAL TOOLS' (Mendeley) YOLO dataset.

Usage:
  python -I analyze_external.py <external_root> <my_yolo_root> <out_dir>

external_root: folder holding data.yaml + images/{train,valid,test} + labels/...
my_yolo_root:  tray_brain/vision/dataset/yolo   (never written to)
out_dir:       where stats.json is written
Nothing in either dataset is modified.
"""
import sys, os, json, hashlib, re, itertools
from collections import Counter, defaultdict
import numpy as np
import cv2

EXT_ROOT, MY_ROOT, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(OUT, exist_ok=True)
IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


def read_names(yaml_path):
    txt = open(yaml_path, encoding="utf-8").read()
    m = re.search(r"names:\s*\[(.*?)\]", txt, re.S)
    if m:
        return [s.strip().strip("'\"") for s in m.group(1).split(",")]
    names = {}
    for k, v in re.findall(r"^\s*(\d+):\s*(.+)$", txt, re.M):
        names[int(k)] = v.strip()
    return [names[i] for i in sorted(names)]


# ---------- perceptual hash (DCT pHash, same algorithm as imagehash.phash) ----------
def phash_gray(g):
    small = cv2.resize(g, (32, 32), interpolation=cv2.INTER_AREA).astype(np.float32)
    d = cv2.dct(small)[:8, :8]
    med = np.median(d)
    return np.packbits((d > med).flatten())  # 8 bytes


POP = np.array([bin(i).count("1") for i in range(256)], dtype=np.uint8)


def hamming_matrix(A, B):
    # A: (n,8) uint8, B: (m,8) uint8 -> (n,m) distances
    out = np.zeros((A.shape[0], B.shape[0]), dtype=np.uint8)
    for k in range(8):
        out += POP[np.bitwise_xor(A[:, k][:, None], B[:, k][None, :])]
    return out


def iou(a, b):
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    iw = max(0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    u = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / u if u > 0 else 0.0


def parse_label(path):
    """returns list of (cls, x1,y1,x2,y2 normalized), kind, raw problems"""
    boxes, kinds, bad = [], set(), []
    for ln, line in enumerate(open(path, encoding="utf-8", errors="replace")):
        t = line.split()
        if not t:
            continue
        try:
            vals = [float(x) for x in t]
        except ValueError:
            bad.append((ln, line.strip()))
            continue
        c = int(vals[0])
        if len(vals) == 5:
            kinds.add("bbox")
            _, xc, yc, w, h = vals
            boxes.append((c, xc - w / 2, yc - h / 2, xc + w / 2, yc + h / 2, w, h))
        elif len(vals) > 5 and (len(vals) - 1) % 2 == 0:
            kinds.add("polygon")
            xs, ys = vals[1::2], vals[2::2]
            x1, x2, y1, y2 = min(xs), max(xs), min(ys), max(ys)
            boxes.append((c, x1, y1, x2, y2, x2 - x1, y2 - y1))
        else:
            bad.append((ln, line.strip()))
    return boxes, kinds, bad


# ======================= EXTERNAL DATASET =======================
S = {}
names = read_names(os.path.join(EXT_ROOT, "data.yaml"))
S["names"] = names

# 1. structure
ext_counter = Counter()
all_files = []
for dp, dn, fn in os.walk(EXT_ROOT):
    for f in fn:
        ext_counter[os.path.splitext(f)[1].lower()] += 1
        all_files.append(os.path.join(dp, f))
S["file_ext_counts"] = dict(ext_counter)
S["doc_files"] = [os.path.relpath(f, EXT_ROOT) for f in all_files
                  if re.search(r"readme|license|licence|citation|paper|\.pdf$|\.md$|\.txt$", os.path.basename(f), re.I)
                  and "labels" not in f.replace("\\", "/").split("/")]

splits = [d for d in ("train", "valid", "val", "test") if os.path.isdir(os.path.join(EXT_ROOT, "images", d))]
records = []  # one per image
match = {}
label_kinds = Counter()
bad_lines = []
for sp in splits:
    idir, ldir = os.path.join(EXT_ROOT, "images", sp), os.path.join(EXT_ROOT, "labels", sp)
    imgs = {os.path.splitext(f)[0]: f for f in os.listdir(idir) if os.path.splitext(f)[1].lower() in IMG_EXT}
    labs = {os.path.splitext(f)[0]: f for f in os.listdir(ldir) if f.endswith(".txt")} if os.path.isdir(ldir) else {}
    empty = [k for k, f in labs.items() if os.path.getsize(os.path.join(ldir, f)) == 0]
    match[sp] = dict(images=len(imgs), labels=len(labs),
                     img_no_label=sorted(set(imgs) - set(labs)),
                     label_no_img=sorted(set(labs) - set(imgs)),
                     empty_labels=empty)
    for stem, f in sorted(imgs.items()):
        r = dict(split=sp, stem=stem, img=os.path.join(idir, f), boxes=[])
        if stem in labs:
            b, k, bad = parse_label(os.path.join(ldir, labs[stem]))
            r["boxes"] = b
            label_kinds.update(k)
            bad_lines += [(sp, stem, x) for x in bad]
        records.append(r)
for sp in match:
    m = match[sp]
    m["n_img_no_label"] = len(m["img_no_label"]); m["n_label_no_img"] = len(m["label_no_img"]); m["n_empty"] = len(m["empty_labels"])
    for k in ("img_no_label", "label_no_img", "empty_labels"):
        m[k] = m[k][:10]
S["matching"] = match
S["label_kinds"] = dict(label_kinds)
S["bad_lines"] = bad_lines[:20]
S["n_bad_lines"] = len(bad_lines)

# 4. classes
box_per_cls, img_per_cls = Counter(), Counter()
cls_split = defaultdict(Counter)
for r in records:
    cs = [b[0] for b in r["boxes"]]
    box_per_cls.update(cs)
    img_per_cls.update(set(cs))
    for c in cs:
        cls_split[r["split"]][c] += 1
S["classes"] = [dict(id=i, name=n, boxes=box_per_cls.get(i, 0), images=img_per_cls.get(i, 0),
                     **{f"boxes_{sp}": cls_split[sp].get(i, 0) for sp in splits}) for i, n in enumerate(names)]
S["unknown_class_ids"] = sorted(set(box_per_cls) - set(range(len(names))))
S["classes_per_image"] = dict(Counter(len(set(b[0] for b in r["boxes"])) for r in records))

# 7. images + hashes
md5s, ph, ph_variants = [], [], []
widths, heights, fsizes, gray, corrupt = [], [], [], 0, []
res_counter = Counter()
for r in records:
    fsizes.append(os.path.getsize(r["img"]))
    data = open(r["img"], "rb").read()
    md5s.append(hashlib.md5(data).hexdigest())
    im = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
    if im is None:
        corrupt.append(r["img"]); ph.append(np.zeros(8, np.uint8)); ph_variants.append([np.zeros(8, np.uint8)] * 4)
        r["w"] = r["h"] = 0
        continue
    h, w = im.shape[:2]
    r["w"], r["h"] = w, h
    widths.append(w); heights.append(h); res_counter[f"{w}x{h}"] += 1
    if im.ndim == 2:
        gray += 1; g = im
    else:
        b, gch, rch = im[..., 0].astype(int), im[..., 1].astype(int), im[..., 2].astype(int)
        if max(np.abs(b - gch).mean(), np.abs(gch - rch).mean()) < 2:
            gray += 1
        g = cv2.cvtColor(im[..., :3], cv2.COLOR_BGR2GRAY)
    ph.append(phash_gray(g))
    ph_variants.append([phash_gray(cv2.flip(g, 1)), phash_gray(cv2.flip(g, 0)),
                        phash_gray(cv2.rotate(g, cv2.ROTATE_90_CLOCKWISE)), phash_gray(cv2.rotate(g, cv2.ROTATE_180))])
fs = np.array(fsizes)
S["images"] = dict(n=len(records), width=dict(min=int(min(widths)), median=float(np.median(widths)), max=int(max(widths))),
                   height=dict(min=int(min(heights)), median=float(np.median(heights)), max=int(max(heights))),
                   top_resolutions=res_counter.most_common(5),
                   filesize_kb=dict(min=round(fs.min() / 1024, 1), median=round(float(np.median(fs)) / 1024, 1), max=round(fs.max() / 1024, 1),
                                    total_mb=round(fs.sum() / 2**20, 1)),
                   grayscale_like=gray, corrupt=corrupt)

# 8. boxes
bpi = np.array([len(r["boxes"]) for r in records])
area_bins = Counter()
area_bins_cls = defaultdict(Counter)
oob, zero, dups, near_dups = [], [], [], []
areas = []
def abin(a):
    return "tiny <0.5%" if a < 0.005 else "small 0.5-2%" if a < 0.02 else "medium 2-10%" if a < 0.10 else "large >10%"
for r in records:
    for i, b in enumerate(r["boxes"]):
        c, x1, y1, x2, y2, w, h = b
        a = w * h
        areas.append(a)
        area_bins[abin(a)] += 1; area_bins_cls[names[c] if c < len(names) else c][abin(a)] += 1
        if w <= 1e-6 or h <= 1e-6:
            zero.append((r["split"], r["stem"], i))
        if x1 < -1e-3 or y1 < -1e-3 or x2 > 1 + 1e-3 or y2 > 1 + 1e-3:
            oob.append((r["split"], r["stem"], i, [round(v, 4) for v in (x1, y1, x2, y2)]))
    for (i, a), (j, b) in itertools.combinations(enumerate(r["boxes"]), 2):
        if a[:5] == b[:5]:
            dups.append((r["split"], r["stem"], i, j))
        elif a[0] == b[0] and iou(a[1:5], b[1:5]) > 0.9:
            near_dups.append((r["split"], r["stem"], i, j))
ar = np.array(areas)
aspect = np.array([max(b[5], 1e-9) / max(b[6], 1e-9) for r in records for b in r["boxes"]])
S["boxes"] = dict(total=int(bpi.sum()), per_image=dict(min=int(bpi.min()), mean=round(float(bpi.mean()), 2), max=int(bpi.max()),
                                                      hist=dict(sorted(Counter(bpi.tolist()).items()))),
                  rel_area=dict(min=float(ar.min()), median=float(np.median(ar)), max=float(ar.max())),
                  area_bins=dict(area_bins), area_bins_by_class={k: dict(v) for k, v in area_bins_cls.items()},
                  aspect_wh=dict(p5=float(np.percentile(aspect, 5)), median=float(np.median(aspect)), p95=float(np.percentile(aspect, 95))),
                  out_of_bounds=len(oob), oob_examples=oob[:10], zero_size=len(zero), exact_dup_boxes=len(dups),
                  dup_examples=dups[:10], same_class_iou_gt_0_9=len(near_dups), near_dup_examples=near_dups[:10])

# 9. overlap
maxiou_hist = Counter()
overlap_imgs = 0
overlap_pairs_cls = Counter()
overlap_examples = []
for r in records:
    m = 0.0
    for a, b in itertools.combinations(r["boxes"], 2):
        v = iou(a[1:5], b[1:5])
        if v > 0.1:
            overlap_pairs_cls[tuple(sorted((names[a[0]], names[b[0]])))] += 1
        m = max(m, v)
    r["maxiou"] = m
    if len(r["boxes"]) < 2:
        maxiou_hist["n/a (<2 boxes)"] += 1
    else:
        maxiou_hist["0" if m == 0 else "(0,0.1]" if m <= 0.1 else "(0.1,0.3]" if m <= 0.3 else "(0.3,0.5]" if m <= 0.5 else ">0.5"] += 1
    if m > 0.1:
        overlap_imgs += 1
        if len(overlap_examples) < 30:
            overlap_examples.append(f'{r["split"]}/{r["stem"]}')
S["overlap"] = dict(images_iou_gt_0_1=overlap_imgs, maxiou_hist=dict(maxiou_hist),
                    pairs_by_class=[(" + ".join(k), v) for k, v in overlap_pairs_cls.most_common(15)],
                    examples=overlap_examples)

# 10/11. duplicates & augmentation
md5_groups = defaultdict(list)
for r, h in zip(records, md5s):
    md5_groups[h].append(f'{r["split"]}/{r["stem"]}')
exact = [v for v in md5_groups.values() if len(v) > 1]
S["exact_dup_groups"] = len(exact); S["exact_dup_images"] = sum(len(v) for v in exact); S["exact_dup_examples"] = exact[:10]
S["exact_dup_cross_split"] = sum(1 for v in exact if len(set(x.split("/")[0] for x in v)) > 1)

P = np.stack(ph)
D = hamming_matrix(P, P)
np.fill_diagonal(D, 255)
# flip/rotate-aware distance
Dv = D.copy()
for k in range(4):
    V = np.stack([pv[k] for pv in ph_variants])
    Dv = np.minimum(Dv, hamming_matrix(P, V))
np.fill_diagonal(Dv, 255)

def union_find_groups(Dm, thr):
    n = Dm.shape[0]
    parent = list(range(n))
    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]; x = parent[x]
        return x
    ii, jj = np.where(np.triu(Dm <= thr, 1))
    for i, j in zip(ii, jj):
        a, b = find(i), find(j)
        if a != b: parent[a] = b
    groups = defaultdict(list)
    for i in range(n):
        groups[find(i)].append(i)
    return list(groups.values())

near = {}
for thr in (0, 4, 6, 10):
    g = union_find_groups(D, thr)
    gv = union_find_groups(Dv, thr)
    cross = sum(1 for grp in g if len(set(records[i]["split"] for i in grp)) > 1)
    crossv = sum(1 for grp in gv if len(set(records[i]["split"] for i in grp)) > 1)
    test_leak = sum(1 for grp in gv for i in grp if records[i]["split"] == "test"
                    and any(records[j]["split"] != "test" for j in grp))
    near[thr] = dict(clusters=len(g), images_in_multi=sum(len(x) for x in g if len(x) > 1), cross_split_clusters=cross,
                     clusters_flip_rot_aware=len(gv), cross_split_clusters_flip_rot=crossv,
                     test_images_with_nontest_neighbor_flip_rot=test_leak)
S["near_dup_phash"] = near
nn = D.min(1)
S["nearest_neighbor_hamming_hist"] = dict(sorted(Counter(np.minimum(nn, 20).tolist()).items()))
nnv = Dv.min(1)
S["nearest_neighbor_hamming_hist_flip_rot"] = dict(sorted(Counter(np.minimum(nnv, 20).tolist()).items()))

# Roboflow naming: "<orig>_png.rf.<hash>"  -> orig id
def base_id(stem):
    m = re.match(r"(.+?)_(png|jpg|jpeg)\.rf\.[0-9a-f]+$", stem, re.I)
    return m.group(1) if m else stem
base_split = defaultdict(set)
base_count = Counter()
for r in records:
    b = base_id(r["stem"]); r["base"] = b
    base_split[b].add(r["split"]); base_count[b] += 1
S["roboflow"] = dict(images_with_rf_name=sum(1 for r in records if ".rf." in r["stem"]),
                     unique_base_ids=len(base_split), copies_per_base=dict(Counter(base_count.values())),
                     bases_in_multiple_splits=sum(1 for v in base_split.values() if len(v) > 1),
                     base_id_numeric_range=None)
nums = [int(b) for b in base_split if b.isdigit()]
if nums:
    S["roboflow"]["base_id_numeric_range"] = [min(nums), max(nums), len(nums)]
# example: pairs of nearest neighbours to show augmentation patterns
pair_examples = []
order = np.argsort(nnv)
seen = set()
for i in order:
    j = int(Dv[i].argmin())
    if (j, i) in seen: continue
    seen.add((i, j))
    pair_examples.append((f'{records[i]["split"]}/{records[i]["stem"]}', f'{records[j]["split"]}/{records[j]["stem"]}',
                          int(D[i, j]), int(Dv[i, j])))
    if len(pair_examples) >= 8: break
S["closest_pairs"] = pair_examples
# scenes estimate: number of clusters with flip/rot-aware threshold 10 and 14
S["scene_estimate"] = {thr: len(union_find_groups(Dv, thr)) for thr in (6, 10, 14)}

# ======================= MY DATASET vs EXTERNAL =======================
my_names = read_names(os.path.join(MY_ROOT, "data.yaml"))
S["my_names"] = my_names
my = []
for sp in sorted(os.listdir(os.path.join(MY_ROOT, "images"))):
    for f in sorted(os.listdir(os.path.join(MY_ROOT, "images", sp))):
        p = os.path.join(MY_ROOT, "images", sp, f)
        data = open(p, "rb").read()
        im = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
        lp = os.path.join(MY_ROOT, "labels", sp, os.path.splitext(f)[0] + ".txt")
        b, k, _ = parse_label(lp) if os.path.exists(lp) else ([], set(), [])
        my.append(dict(split=sp, name=f, md5=hashlib.md5(data).hexdigest(), ph=phash_gray(im),
                       phv=[phash_gray(cv2.flip(im, 1)), phash_gray(cv2.flip(im, 0)), phash_gray(cv2.rotate(im, cv2.ROTATE_180))],
                       shape=im.shape, boxes=b, kinds=k))
S["my_count"] = Counter(m["split"] for m in my)
S["my_label_kinds"] = dict(Counter(k for m in my for k in m["kinds"]))
mycls = Counter(b[0] for m in my for b in m["boxes"])
S["my_classes"] = [dict(id=i, name=n, boxes=mycls.get(i, 0)) for i, n in enumerate(my_names)]
myar = np.array([b[5] * b[6] for m in my for b in m["boxes"]])
S["my_box_area"] = dict(median=float(np.median(myar)), bins=dict(Counter(abin(a) for a in myar)))
S["my_resolutions"] = dict(Counter(f"{m['shape'][1]}x{m['shape'][0]}" for m in my))
ext_md5 = set(md5s)
S["cross_exact"] = [m["name"] for m in my if m["md5"] in ext_md5]
MP = np.stack([m["ph"] for m in my])
DX = hamming_matrix(MP, P)
for k in range(3):
    DX = np.minimum(DX, hamming_matrix(np.stack([m["phv"][k] for m in my]), P))
cross = []
for i, m in enumerate(my):
    j = int(DX[i].argmin())
    cross.append(dict(mine=f'{m["split"]}/{m["name"]}', nearest_ext=f'{records[j]["split"]}/{records[j]["stem"]}', hamming=int(DX[i, j])))
S["cross_nearest"] = sorted(cross, key=lambda x: x["hamming"])[:15]
S["cross_min_hamming_by_split"] = {sp: int(min(c["hamming"] for c in cross if c["mine"].startswith(sp + "/"))) for sp in S["my_count"]}
S["cross_hamming_le_10"] = [c for c in cross if c["hamming"] <= 10]
# baseline: typical within-my-dataset NN distance (same scene, 3 shots)
DM = hamming_matrix(MP, MP); np.fill_diagonal(DM, 255)
S["my_internal_nn_hamming_median"] = float(np.median(DM.min(1)))

# save per-image table for the QA script
json.dump([dict(split=r["split"], stem=r["stem"], img=r["img"], base=r["base"], w=r["w"], h=r["h"], maxiou=r["maxiou"],
                boxes=[list(b[:5]) for b in r["boxes"]]) for r in records],
          open(os.path.join(OUT, "records.json"), "w"))
json.dump(S, open(os.path.join(OUT, "stats.json"), "w"), indent=1, default=lambda o: o if not isinstance(o, (np.integer, np.floating)) else o.item())
print("done", len(records), "images")
