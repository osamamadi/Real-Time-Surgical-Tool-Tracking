"""Pack what Colab needs into one zip: the vision code, config.py (token), exemplars/ and dataset/raw/.

    python make_colab_zip.py              -> vision_colab.zip (git-ignored: it holds the token and the pictures)
    python make_colab_zip.py --no-data    code + config + exemplars only
Then upload it in colab_sam3_label_and_train.ipynb.
"""
import argparse
import os
import sys
import zipfile

from common import HERE

CODE = ("common.py", "config.py", "hf_access.py", "wait_and_download.py", "sam3_engine.py", "sam_test.py",
        "to_yolo.py", "yolo_train.py", "make_exemplars.py", "requirements.txt")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "vision_colab.zip"))
    ap.add_argument("--no-data", action="store_true")
    a = ap.parse_args(argv)
    n = 0
    with zipfile.ZipFile(a.out, "w", zipfile.ZIP_DEFLATED) as z:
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
    print("%d files -> %s (%.1f MB)" % (n, a.out, os.path.getsize(a.out) / 1024 ** 2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
