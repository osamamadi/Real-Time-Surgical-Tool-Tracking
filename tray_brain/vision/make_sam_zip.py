"""Colab round trip for the SAM 3 pre-labels (colab_sam3_label.ipynb): a SMALL zip up, the pre-labels zip back.

    python make_sam_zip.py                         pack -> dataset/sam_colab.zip
    python make_sam_zip.py --unpack <zip>          the prelabels zip from Colab -> dataset/labelling/<day>/prelabels/
    options: --raw DIR (default: the newest dataset/raw/<day>)   --out FILE   --force (unpack: replace existing pre-labels)

The upload zip holds: the code the notebook runs (label_sam.py and what it imports), config.py (your Hugging Face token!
do not share the zip), the exemplar crops, and for the labelled day only the training pictures (shot_<n>_crop.jpg),
the scene / shot jsons and inventory.json. No original pictures, no other days. dataset/ is git-ignored.
"""
import argparse
import os
import sys
import zipfile

from common import EXEMPLAR_DIR, HERE
from label_common import DEFAULT_RAW, label_root, load_inventory, pic_file, prelabel_path, sam_targets

CODE = ("common.py", "config.py", "hf_access.py", "sam3_engine.py", "eyes_clean.py", "label_common.py", "label_sam.py",
        "requirements.txt")


def pack(raw, out):
    inv = load_inventory(raw)
    day = os.path.basename(os.path.normpath(raw))
    n = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for f in CODE:
            z.write(os.path.join(HERE, f), "vision/" + f)
            n += 1
        for f in sorted(os.listdir(EXEMPLAR_DIR)):
            z.write(os.path.join(EXEMPLAR_DIR, f), "vision/exemplars/" + f)
            n += 1
        z.write(os.path.join(label_root(raw), "inventory.json"), "vision/dataset/labelling/%s/inventory.json" % day)
        n += 1
        for s in inv["scenes"]:
            d = os.path.join(raw, s["scene"])
            names = ["scene.json"] + ["shot_%d.json" % k for k in (1, 2, 3)] + [pic_file(raw, s["scene"], k) for k in s["clean_shots"]]
            for f in names:
                if os.path.exists(os.path.join(d, f)):
                    z.write(os.path.join(d, f), "vision/dataset/raw/%s/%s/%s" % (day, s["scene"], f))
                    n += 1
    runs = sum(len(sam_targets(s)) for s in inv["scenes"])
    print("%d files -> %s (%.1f MB): %d SAM runs for %s. Upload it in colab_sam3_label.ipynb. It contains your token - do not share it."
          % (n, out, os.path.getsize(out) / 1024 ** 2, runs, day))
    return 0


def unpack(raw, src, force=False):
    inv = load_inventory(raw)
    want = {(s["scene"], k) for s in inv["scenes"] for k in [sh for sh in sam_targets(s)]}
    dest = os.path.join(label_root(raw), "prelabels")
    os.makedirs(dest, exist_ok=True)
    got, skipped, bad = 0, 0, []
    with zipfile.ZipFile(src) as z:
        for name in z.namelist():
            base = os.path.basename(name)
            if not base.endswith(".json") or base == "progress.json" or "__shot_" not in base:
                continue
            try:
                import json
                rec = json.loads(z.read(name).decode("utf-8"))
                assert rec["scene"] in {s["scene"] for s in inv["scenes"]} and isinstance(rec["detections"], list)
                assert "compare" in rec and "width" in rec
            except Exception as e:
                bad.append("%s (%s)" % (base, e))
                continue
            p = prelabel_path(raw, rec["scene"], rec["shot"])
            if os.path.exists(p) and not force:
                skipped += 1
                continue
            with open(p, "wb") as f:
                f.write(z.read(name))
            got += 1
    have = sum(1 for sc, k in want if os.path.exists(prelabel_path(raw, sc, k)))
    print("unpacked %d pre-labels into %s (%d already there and kept; use --force to replace)" % (got, dest, skipped))
    print("SAM pictures with a pre-label: %d of %d" % (have, len(want)))
    for b in bad:
        print("  [WARN] not a valid pre-label:", b)
    return 0 if have == len(want) and not bad else 2


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=DEFAULT_RAW)
    ap.add_argument("--out", default=None)
    ap.add_argument("--unpack", default=None, metavar="ZIP")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args(argv)
    out = a.out or os.path.join(os.path.dirname(os.path.dirname(label_root(a.raw))), "sam_colab.zip")      # <dataset>/sam_colab.zip
    return unpack(a.raw, a.unpack, a.force) if a.unpack else pack(a.raw, out)


if __name__ == "__main__":
    sys.exit(main())
