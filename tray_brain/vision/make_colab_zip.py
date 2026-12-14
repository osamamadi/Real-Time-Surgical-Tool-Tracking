"""Pack what Colab needs into one zip.

    python make_colab_zip.py --train      the reviewed YOLO dataset (dataset/yolo, from to_yolo.py) -> dataset/yolo_colab.zip
                                          for colab_train_yolo.ipynb (YOLO26n-seg training only; no token, no SAM 3)
    python make_colab_zip.py              OLD chain: vision code + config.py (token) + exemplars + dataset/raw -> vision_colab.zip
    python make_colab_zip.py --no-data    old chain, code + config + exemplars only
The zips are git-ignored (dataset/ and vision_colab.zip); the old one holds the token and the pictures.
"""
import argparse
import os
import sys
import zipfile

from common import DATASET_DIR, HERE

CODE = ("common.py", "config.py", "hf_access.py", "wait_and_download.py", "sam3_engine.py", "sam_test.py",
        "yolo_train.py", "make_exemplars.py", "requirements.txt")


def train_zip(out):
    src = os.path.join(DATASET_DIR, "yolo")
    if not os.path.exists(os.path.join(src, "data.yaml")):
        print("no export in %s - run to_yolo.py first" % src)
        return 1
    n = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for sub in ("images", "labels"):
            for root, _, files in os.walk(os.path.join(src, sub)):
                for f in files:
                    p = os.path.join(root, f)
                    z.write(p, "yolo/" + os.path.relpath(p, src).replace("\\", "/"))
                    n += 1
        for f in ("data.yaml", "export_report.json"):
            z.write(os.path.join(src, f), "yolo/" + f)
            n += 1
    print("%d files -> %s (%.1f MB). Upload it in colab_train_yolo.ipynb" % (n, out, os.path.getsize(out) / 1024 ** 2))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", action="store_true", help="the reviewed YOLO dataset only")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-data", action="store_true")
    a = ap.parse_args(argv)
    if a.train:
        return train_zip(a.out or os.path.join(DATASET_DIR, "yolo_colab.zip"))
    out = a.out or os.path.join(HERE, "vision_colab.zip")
    n = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for f in CODE:
            z.write(os.path.join(HERE, f), "vision/" + f)
            n += 1
        dirs = ["exemplars"] + ([] if a.no_data else [os.path.join("dataset", "raw")])
        for d in dirs:
            for root, _, files in os.walk(os.path.join(HERE, d)):
                for f in files:
                    p = os.path.join(root, f)
                    z.write(p, "vision/" + os.path.relpath(p, HERE).replace("\\", "/"))
                    n += 1
    print("%d files -> %s (%.1f MB)" % (n, out, os.path.getsize(out) / 1024 ** 2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
