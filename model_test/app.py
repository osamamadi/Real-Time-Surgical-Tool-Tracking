"""Streamlit app for manually testing the surgical tool segmentation model.

Run:  streamlit run app.py
Inference is NOT reimplemented here: load_model / predict_clean come from
FirstWeightsTest/infer_robot.py.
"""
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
import streamlit as st
from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parent
WEIGHTS_DIR = ROOT / "FirstWeightsTest"
TEST_IMAGES_DIR = WEIGHTS_DIR / "test_images"
DEFAULT_WEIGHTS = "surgical_v2_best.pt"

sys.dont_write_bytecode = True  # keep FirstWeightsTest untouched (no __pycache__)
sys.path.insert(0, str(WEIGHTS_DIR))
from infer_robot import load_model, predict_clean  # noqa: E402

# One fixed color per class id (RGB). Index = class id, cycles if more classes appear.
CLASS_COLORS = [(230, 57, 70), (46, 134, 222), (42, 157, 143), (244, 162, 97), (155, 89, 182)]


def class_color(class_id):
    return CLASS_COLORS[class_id % len(CLASS_COLORS)]


@st.cache_resource(show_spinner="Loading model...")
def get_model(weights_path: str):
    return load_model(weights_path)


def annotate(rgb: np.ndarray, detections, alpha: float = 0.45) -> np.ndarray:
    """Draw semi-transparent masks, boxes and 'class conf' labels on an RGB image."""
    out = rgb.copy()
    overlay = rgb.copy()
    for d in detections:
        overlay[d["mask"]] = class_color(d["class_id"])
    out = cv2.addWeighted(overlay, alpha, out, 1 - alpha, 0)

    thickness = max(2, round(max(out.shape[:2]) / 400))
    font_scale = max(0.5, max(out.shape[:2]) / 1200)
    for d in detections:
        color = class_color(d["class_id"])
        x1, y1, x2, y2 = (int(round(v)) for v in d["box"])
        cv2.rectangle(out, (x1, y1), (x2, y2), color, thickness)
        label = f"{d['class_name']} {d['conf']:.2f}"
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thickness)
        top = max(y1 - th - base - 4, 0)
        cv2.rectangle(out, (x1, top), (x1 + tw + 6, top + th + base + 4), color, -1)
        cv2.putText(out, label, (x1 + 3, top + th + 1), cv2.FONT_HERSHEY_SIMPLEX,
                    font_scale, (255, 255, 255), thickness, cv2.LINE_AA)
    return out


def load_rgb(source) -> np.ndarray:
    """Open an uploaded file or path as an RGB array, honoring EXIF rotation."""
    img = ImageOps.exif_transpose(Image.open(source)).convert("RGB")
    return np.array(img)


def run_image(model, name: str, rgb: np.ndarray, conf: float, show_overlay: bool):
    # Ultralytics treats numpy arrays as BGR, so convert before predicting.
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    t0 = time.perf_counter()
    detections = predict_clean(model, bgr, conf=conf)
    ms = (time.perf_counter() - t0) * 1000
    predictor = getattr(model, "predictor", None)
    device = str(getattr(predictor, "device", "cpu"))
    device_label = "CUDA" if "cuda" in device else "CPU"

    st.subheader(name)
    left, right = st.columns(2)
    left.image(rgb, caption="Original", width="stretch")
    result = annotate(rgb, detections) if show_overlay else rgb
    right.image(result, caption="Prediction" if show_overlay else "Prediction (overlay hidden)",
                width="stretch")
    st.caption(f"Inference: {ms:.0f} ms on {device_label}")

    if not detections:
        st.warning("No tools detected")
        return
    rows = [
        {
            "class": d["class_name"],
            "confidence": round(d["conf"], 3),
            "x1": round(d["box"][0], 1), "y1": round(d["box"][1], 1),
            "x2": round(d["box"][2], 1), "y2": round(d["box"][3], 1),
        }
        for d in detections
    ]
    st.dataframe(pd.DataFrame(rows), hide_index=True, width="stretch")


def main():
    st.set_page_config(page_title="Surgical tool detector", layout="wide")
    st.title("Surgical tool detector - manual test")

    weights = sorted(p.name for p in WEIGHTS_DIR.glob("*.pt"))
    if not weights:
        st.error(f"No .pt files found in {WEIGHTS_DIR}")
        st.stop()

    with st.sidebar:
        st.header("Settings")
        weight_name = st.selectbox(
            "Model weights", weights,
            index=weights.index(DEFAULT_WEIGHTS) if DEFAULT_WEIGHTS in weights else 0,
        )
        conf = st.slider("Confidence threshold", 0.05, 0.95, 0.35, 0.05)
        show_overlay = st.toggle("Show masks and boxes", value=True)

    model = get_model(str(WEIGHTS_DIR / weight_name))

    uploads = st.file_uploader("Upload images", type=["jpg", "jpeg", "png"],
                               accept_multiple_files=True)
    test_names = sorted(p.name for p in TEST_IMAGES_DIR.glob("*") if p.suffix.lower() in {".jpg", ".jpeg", ".png"})
    picked = st.multiselect("Try a test image", test_names)

    items = [(f.name, f) for f in uploads] + [(n, TEST_IMAGES_DIR / n) for n in picked]
    if not items:
        st.info("Upload an image or pick a test image to start.")
        return

    for name, source in items:
        run_image(model, name, load_rgb(source), conf, show_overlay)
        st.divider()


main()
