import numpy as np
from ultralytics import YOLO


def load_model(weights_path="surgical_v1_best.pt"):
    return YOLO(weights_path)


def predict_clean(model, image, conf=0.35, same_class_iou=0.5):
    res = model.predict(image, imgsz=640, conf=conf, retina_masks=True, verbose=False)[0]
    if res.masks is None or len(res.boxes) == 0:
        return []
    masks = res.masks.data.cpu().numpy() > 0.5
    classes = res.boxes.cls.cpu().numpy().astype(int)
    scores = res.boxes.conf.cpu().numpy()
    order = np.argsort(-scores)
    kept = []
    for i in order:
        dup = False
        for j in kept:
            if classes[i] == classes[j]:
                inter = np.logical_and(masks[i], masks[j]).sum()
                union = np.logical_or(masks[i], masks[j]).sum()
                if union > 0 and (inter / union) > same_class_iou:
                    dup = True
                    break
        if not dup:
            kept.append(i)
    return [
        {
            "class_id": int(classes[i]),
            "class_name": res.names[int(classes[i])],
            "conf": float(scores[i]),
            "box": res.boxes.xyxy[i].cpu().numpy().tolist(),
            "mask": masks[i],
        }
        for i in kept
    ]


if __name__ == "__main__":
    model = load_model("surgical_v1_best.pt")
    detections = predict_clean(model, "frame.jpg")
    for d in detections:
        print(d["class_name"], round(d["conf"], 3), d["mask"].shape)
