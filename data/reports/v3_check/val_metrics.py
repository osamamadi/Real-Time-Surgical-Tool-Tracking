"""Throwaway: Ultralytics' own validation numbers on the zip's overlap lists (to check the 'recall 0.96 -> 0.86' figure).
Everything it writes stays next to this file."""
import os
import sys

REPO = sys.argv[1]
HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "dataset")

from ultralytics import YOLO

CL = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")
MODELS = {"v2": "v2/surgical_v2_best.pt", "v3win": "v3/surgical_v3_overlap_winner.pt", "v3last": "v3/surgical_v3_overlap_last.pt"}

out = []
for listing in ("overlap_test_clean", "overlap_test"):
    yml = os.path.join(HERE, listing + "_local.yaml")
    with open(yml, "w", encoding="utf-8") as f:
        f.write("path: '%s'\ntrain: images/train\nval: %s.txt\ntest: %s.txt\nnames: [%s]\n"
                % (D.replace("\\", "/"), listing, listing, ", ".join("'%s'" % c for c in CL)))
    for name, w in MODELS.items():
        r = YOLO(os.path.join(REPO, "models", w)).val(data=yml, split="test", imgsz=640, plots=False, workers=0, verbose=False,
                                                      project=os.path.join(HERE, "val_runs"), name=listing + "_" + name,
                                                      exist_ok=True)
        out.append("%s | %-6s | box P %.3f R %.3f mAP50 %.3f | mask P %.3f R %.3f mAP50 %.3f" % (
            listing, name, r.box.mp, r.box.mr, r.box.map50, r.seg.mp, r.seg.mr, r.seg.map50))
        for i, c in enumerate(r.box.ap_class_index):
            out.append("      %-15s box recall %.2f  mask recall %.2f" % (CL[c], r.box.r[i], r.seg.r[i]))
with open(os.path.join(HERE, "val_metrics.txt"), "w", encoding="utf-8") as f:
    f.write("\n".join(out) + "\n")
print("\n".join(out))
