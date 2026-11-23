"""Wait for SAM 3 access, then download it to vision/models/sam3 and check it.

    python wait_and_download.py               checks every 5 min until approved, downloads, prints SAM 3 READY
    python wait_and_download.py --every 10    every 10 min
    python wait_and_download.py --once        one check (and the download if approved), then exit
    python wait_and_download.py --verify      only re-check the files already downloaded
"""
import argparse
import datetime
import json
import os
import struct
import sys
import time

from common import HF_TOKEN, MODEL_DIR, SAM3_REPO
from hf_access import access_status

NEEDED = ("config.json",)                         # plus at least one *.safetensors and a processor config
PROCESSOR_FILES = ("processor_config.json", "preprocessor_config.json")
MIN_WEIGHTS_GB = 1.5                              # ~0.9 B params: F32 ~3.4 GB, BF16 ~1.7 GB


def safetensors_ok(path):
    """The header parses and every tensor fits in the file (catches a cut download)."""
    size = os.path.getsize(path)
    with open(path, "rb") as f:
        n = struct.unpack("<Q", f.read(8))[0]
        if n <= 0 or n > size:
            return False, "bad header length"
        header = json.loads(f.read(n))
    end = max((v["data_offsets"][1] for k, v in header.items() if k != "__metadata__"), default=0)
    if 8 + n + end != size:
        return False, "size %d, header says %d" % (size, 8 + n + end)
    return True, "%d tensors" % (len(header) - ("__metadata__" in header))


def verify(folder=MODEL_DIR):
    """(ok, lines). Checks that the files a from_pretrained() load needs are there and complete."""
    lines, ok = [], True
    for n in NEEDED:
        if not os.path.exists(os.path.join(folder, n)):
            ok = False
            lines.append("missing %s" % n)
    if not any(os.path.exists(os.path.join(folder, n)) for n in PROCESSOR_FILES):
        ok = False
        lines.append("missing processor config (%s)" % " / ".join(PROCESSOR_FILES))
    weights = [n for n in (os.listdir(folder) if os.path.isdir(folder) else []) if n.endswith(".safetensors")]
    if not weights:
        return False, lines + ["no *.safetensors"]
    total = 0
    for n in sorted(weights):
        p = os.path.join(folder, n)
        good, why = safetensors_ok(p)
        total += os.path.getsize(p)
        lines.append("%s %s (%.2f GB, %s)" % ("ok  " if good else "BAD ", n, os.path.getsize(p) / 1024 ** 3, why))
        ok = ok and good
    if total / 1024 ** 3 < MIN_WEIGHTS_GB:
        ok = False
        lines.append("weights only %.2f GB - expected >= %.1f GB" % (total / 1024 ** 3, MIN_WEIGHTS_GB))
    return ok, lines


def download(folder=MODEL_DIR):
    from huggingface_hub import snapshot_download
    os.makedirs(folder, exist_ok=True)
    snapshot_download(SAM3_REPO, local_dir=folder, token=HF_TOKEN,
                      allow_patterns=["*.json", "*.safetensors", "*.txt", "*.model", "*.md"])


def stamp():
    return datetime.datetime.now().strftime("%H:%M:%S")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--every", type=float, default=5.0, help="minutes between checks")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--verify", action="store_true")
    a = ap.parse_args(argv)

    if not a.verify:
        while True:
            status, detail = access_status()
            print("[%s] %s: %s - %s" % (stamp(), SAM3_REPO, status.upper(), detail), flush=True)
            if status == "approved":
                break
            if a.once or status == "rejected":
                return 1
            time.sleep(a.every * 60)
        print("[%s] downloading to %s ..." % (stamp(), MODEL_DIR), flush=True)
        download()
    ok, lines = verify()
    for line in lines:
        print("  " + line)
    print("SAM 3 READY" if ok else "SAM 3 NOT READY - run again (the download resumes)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
