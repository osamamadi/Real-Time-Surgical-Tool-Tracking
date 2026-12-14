"""Draw the detections on the picture (mask + outline + box + label) and encode it as JPEG."""
import cv2
import numpy as np

# BGR. One fixed colour per class id so a tool keeps its colour from frame to frame.
PALETTE = [(255, 170, 60), (90, 220, 120), (60, 140, 255), (220, 90, 240), (60, 220, 240), (110, 110, 255)]


def color_for(class_id):
    return PALETTE[class_id % len(PALETTE)]


def label_text(d):
    s = "%s %.2f" % (d["class_name"], d["conf"])
    if d.get("distance_m") is not None:
        s += "  %d mm" % round(d["distance_m"] * 1000)
    return s


def draw(image, dets, hud=None):
    """Returns a new picture; `image` is not changed. dets: the detector's list (with "mask") plus an optional
    "distance_m". hud: a short text for the bottom-left corner."""
    out = image.copy()
    overlay = out.copy()
    for d in dets:
        m = d.get("mask")
        if m is not None and m.shape[:2] == out.shape[:2]:
            overlay[m] = color_for(d["class_id"])
    out = cv2.addWeighted(overlay, 0.4, out, 0.6, 0)
    for d in dets:
        col = color_for(d["class_id"])
        m = d.get("mask")
        if m is not None and m.shape[:2] == out.shape[:2]:
            cnts, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(out, cnts, -1, col, 2, cv2.LINE_AA)
        x1, y1, x2, y2 = [int(round(v)) for v in d["box"]]
        cv2.rectangle(out, (x1, y1), (x2, y2), col, 2, cv2.LINE_AA)
        text = label_text(d)
        (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        ty = y1 - 6 if y1 - th - base - 6 > 0 else y2 + th + 6         # above the box, or below if no room
        cv2.rectangle(out, (x1, ty - th - base // 2 - 2), (x1 + tw + 6, ty + base), col, -1)
        cv2.putText(out, text, (x1 + 3, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    if hud:                                           # bottom-left, so it never hides a label
        (tw, th), base = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
        h = out.shape[0]
        cv2.rectangle(out, (0, h - th - base - 12), (tw + 14, h), (0, 0, 0), -1)
        cv2.putText(out, hud, (7, h - base - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def to_jpeg(image, quality=80, max_width=None):
    """JPEG bytes; max_width shrinks big pictures (the page does not need 1280 px)."""
    if max_width and image.shape[1] > max_width:
        scale = max_width / image.shape[1]
        image = cv2.resize(image, (max_width, int(round(image.shape[0] * scale))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise RuntimeError("could not encode the picture as JPEG")
    return buf.tobytes()
