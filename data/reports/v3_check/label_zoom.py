"""Throwaway: raw crop next to our label outline, for the labels that look doubtful. Read only on the dataset."""
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "dataset")
CL = ("stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers")
# picture, class to outline, crop x0, y0, side (cropped-picture pixels)
CASES = [("scene_020_shot_2", "scissors_large", 110, 150, 200),
         ("scene_036_shot_2", "scissors_large", 150, 60, 200),
         ("scene_036_shot_1", "tweezers", 215, 70, 200)]

rows = []
for key, cls, x0, y0, side in CASES:
    img = cv2.imread(os.path.join(D, "images", "test", key + ".jpg"))
    lab = img.copy()
    h, w = img.shape[:2]
    for line in open(os.path.join(D, "labels", "test", key + ".txt"), encoding="utf-8"):
        v = line.split()
        if len(v) >= 7 and CL[int(v[0])] == cls:
            p = (np.array(v[1:], np.float64).reshape(-1, 2) * [w, h]).round().astype(np.int32)
            cv2.polylines(lab, [p], True, (0, 255, 255), 1)
    cells = []
    for pic, name in ((img, key), (lab, "our label: " + cls)):
        c = cv2.resize(pic[y0:y0 + side, x0:x0 + side], (600, 600), interpolation=cv2.INTER_CUBIC)
        cv2.putText(c, name, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(c, name, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        cells.append(c)
    rows.append(np.hstack([cells[0], np.full((600, 6, 3), 255, np.uint8), cells[1]]))
    rows.append(np.full((6, rows[-1].shape[1], 3), 255, np.uint8))
cv2.imwrite(os.path.join(HERE, "label_check.jpg"), np.vstack(rows[:-1]), [cv2.IMWRITE_JPEG_QUALITY, 93])
print("ok")
