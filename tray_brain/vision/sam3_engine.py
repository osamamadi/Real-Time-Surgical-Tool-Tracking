"""SAM 3 behind one small interface, plus a fake with the same interface (for dry runs and tests).

    seg = load_segmenter()             # real SAM 3 (local models/sam3 if downloaded, else the Hub)
    seg = FakeSegmenter()              # no model: fixed boxes per tool
    dets = detect(seg, pil_image, exemplars)   # -> list of dict(tool, score, box, polygons, source, prompt)

Image-exemplar prompts: SAM 3 takes exemplar BOXES on the image it segments. To use a crop cut from ANOTHER picture,
the crops are pasted in a strip to the right of the picture, their boxes are the exemplar prompts, and every
detection inside the strip is dropped.
"""
import math
import os
import time

import numpy as np
from PIL import Image

from common import EXEMPLAR_DIR, HF_TOKEN, MODEL_DIR, SAM3_MIN_FREE_GB, SAM3_REPO, TOOLS, free_ram_gb, load_json

SCORE_MIN = 0.2           # the model's cut; each tool has its own min_score in common.TOOLS
MIN_AREA = 300            # px: smaller is a speck (a dot on the table), never a tool
MASK_THRESHOLD = 0.5
SAME_OBJECT_IOU = 0.6       # two masks this alike are one object (keep the best score / class)
INSIDE_SHARE = 0.7        # a weaker mask this much inside a stronger one is part of it
MAX_AREA = 0.25           # a mask bigger than this share of the picture is background, never a tool


# ------------------------------------------------------------------------------------------------ segmenters
class Sam3Segmenter:
    def __init__(self, source=None, dtype="f32", device=None, threads=None, size=1008):
        import torch
        from transformers import Sam3Config, Sam3Model, Sam3Processor
        if size % 336:
            raise ValueError("--size must be a multiple of 336 (patch 14 x window 24): 336, 672, 1008")
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        if self.device == "cpu":
            torch.set_num_threads(threads or os.cpu_count() or 4)
        self.dtype = {"f32": torch.float32, "bf16": torch.bfloat16, "f16": torch.float16}[dtype]
        src = source or (MODEL_DIR if os.path.exists(os.path.join(MODEL_DIR, "config.json")) else SAM3_REPO)
        t = time.perf_counter()
        self.processor = Sam3Processor.from_pretrained(src, token=HF_TOKEN)
        cfg = Sam3Config.from_pretrained(src, token=HF_TOKEN)
        if size != 1008:                                  # smaller input: fewer patches, much less compute
            self.processor.image_processor.size = {"height": size, "width": size}
            cfg.vision_config.backbone_config.image_size = size
        self.model = Sam3Model.from_pretrained(src, config=cfg, token=HF_TOKEN,
                                               torch_dtype=self.dtype).to(self.device).eval()
        self.load_s = time.perf_counter() - t
        self.name = "sam3 %s %s %d" % (self.device, dtype, size)

    def _cast(self, inputs):
        inputs = inputs.to(self.device)
        for k, v in list(inputs.items()):              # picture AND exemplar boxes: the model's dtype (bf16)
            if hasattr(v, "is_floating_point") and v.is_floating_point() and k != "original_sizes":
                inputs[k] = v.to(self.dtype)
        return inputs

    def _post(self, outputs, size):
        res = self.processor.post_process_instance_segmentation(
            outputs, threshold=SCORE_MIN, mask_threshold=MASK_THRESHOLD, target_sizes=[size])[0]
        masks = res["masks"].cpu().numpy().astype(bool)
        scores = res["scores"].float().cpu().numpy()
        return [(m, float(s)) for m, s in zip(masks, scores)]

    def encode(self, image):
        """Run the image encoder once; text / box prompts on the same picture reuse it."""
        inputs = self._cast(self.processor(images=image, return_tensors="pt"))
        size = tuple(inputs["original_sizes"][0].tolist())
        with self.torch.inference_mode():
            try:
                emb = self.model.get_vision_features(pixel_values=inputs["pixel_values"])
            except (AttributeError, TypeError):
                emb = None                                   # older API: every prompt runs the full model
        return {"image": image, "inputs": inputs, "emb": emb, "size": size}

    def _run(self, h, **prompt):
        with self.torch.inference_mode():
            if h["emb"] is not None:
                p = self.processor(images=h["image"], return_tensors="pt", **prompt)
                p = {k: v for k, v in self._cast(p).items() if k != "pixel_values"}
                out = self.model(vision_embeds=h["emb"], **p)
            else:
                out = self.model(**self._cast(self.processor(images=h["image"], return_tensors="pt", **prompt)))
        return self._post(out, h["size"])

    def text(self, h, prompt):
        return self._run(h, text=prompt)

    def boxes(self, h, boxes, labels):
        return self._run(h, input_boxes=[boxes], input_boxes_labels=[labels])


class FakeSegmenter:
    """Same interface, no model. plan: {tool: [(x0, y0, x1, y1) as fractions of the picture, score]}."""

    DEFAULT = {"stick": [((0.45, 0.30, 0.62, 0.55), 0.81)],
               "scissors": [((0.38, 0.30, 0.50, 0.70), 0.88)],
               "round box": [((0.60, 0.60, 0.72, 0.80), 0.55)]}      # the 3 original tools; tests add the others via plan=

    def __init__(self, plan=None, delay=0.0):
        self.plan = plan or self.DEFAULT
        self.delay = delay
        self.name = "fake"
        self.load_s = 0.0
        self.calls = []

    def encode(self, image):
        time.sleep(self.delay)
        return {"size": (image.height, image.width), "image": image}

    def _masks(self, h, tool, frac_w=None):
        H, W = h["size"]
        fw = frac_w or W
        out = []
        for (x0, y0, x1, y1), s in self.plan.get(tool, []):
            m = np.zeros((H, W), bool)
            m[int(y0 * H):int(y1 * H), int(x0 * fw):int(x1 * fw)] = True
            out.append((m, s))
        return out

    def text(self, h, prompt):
        self.calls.append(("text", prompt))
        tool = next((t for t, v in TOOLS.items() if prompt in v["prompts"]), None)
        return self._masks(h, tool, frac_w=h.get("orig_w")) if tool and prompt == TOOLS[tool]["prompts"][0] else []

    def boxes(self, h, boxes, labels):
        self.calls.append(("boxes", tuple(boxes[0])))
        tool = h.get("exemplar_tool")
        return [(m, s * 0.95) for m, s in self._masks(h, tool, frac_w=h.get("orig_w"))] if tool else []


def load_segmenter(fake=False, dtype="f32", device=None, size=1008):
    if fake:
        return FakeSegmenter()
    free = free_ram_gb()
    if free is not None and (device or "cpu") == "cpu" and free < SAM3_MIN_FREE_GB * (0.5 if dtype != "f32" else 1):
        print("[WARN] only %.1f GB RAM free; SAM 3 %s on CPU wants ~%.0f GB. Close programs (browser, IDE)%s, "
              "or run on Colab." % (free, dtype, SAM3_MIN_FREE_GB * (0.5 if dtype != "f32" else 1),
                                    ", or use --dtype bf16 (half the memory, slower on this CPU)" if dtype == "f32" else ""))
    return Sam3Segmenter(dtype=dtype, device=device, size=size)


# ------------------------------------------------------------------------------------------------ exemplars
def load_exemplars(folder=EXEMPLAR_DIR):
    """{tool: PIL crop} from exemplars/exemplars.json (written by make_exemplars.py)."""
    index = load_json(os.path.join(folder, "exemplars.json"), {}) or {}
    out = {}
    for tool, e in index.items():
        p = os.path.join(folder, e["file"])
        if tool in TOOLS and os.path.exists(p):
            out[tool] = Image.open(p).convert("RGB")
    return out


def exemplar_canvas(image, crops, gap=8):
    """Picture + a strip on the right with the crops stacked. Returns (canvas, {tool: box in canvas})."""
    W, H = image.size
    scale = min(1.0, (H - gap * (len(crops) + 1)) / max(1, sum(c.height for c in crops.values())))
    sized = {t: c.resize((max(1, int(c.width * scale)), max(1, int(c.height * scale)))) for t, c in crops.items()}
    strip_w = max((c.width for c in sized.values()), default=0) + 2 * gap
    canvas = Image.new("RGB", (W + strip_w, H), (0, 0, 0))
    canvas.paste(image, (0, 0))
    y, boxes = gap, {}
    for t, c in sized.items():
        canvas.paste(c, (W + gap, y))
        boxes[t] = [W + gap, y, W + gap + c.width, y + c.height]
        y += c.height + gap
    return canvas, boxes


# ------------------------------------------------------------------------------------------------ masks
def mask_iou(a, b):
    inter = np.logical_and(a, b).sum()
    union = np.logical_or(a, b).sum()
    return float(inter) / union if union else 0.0


def inside_share(small, big):
    """Share of `small` that lies inside `big` (a weaker mask mostly inside a stronger one = the same object)."""
    n = small.sum()
    return float(np.logical_and(small, big).sum()) / n if n else 0.0


def mask_to_polygons(mask, min_area=30):
    import cv2
    cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    for c in cs:
        if cv2.contourArea(c) < min_area:
            continue
        c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True)
        if len(c) >= 3:
            polys.append([[int(p[0][0]), int(p[0][1])] for p in c])
    return polys


def box_of(mask):
    ys, xs = np.nonzero(mask)
    return [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1] if len(xs) else None


def merge(cands):
    """Candidates [(tool, mask, score, source, prompt)] -> one per object: best score wins, the others are noted."""
    cands = sorted(cands, key=lambda c: -c[2])
    kept = []
    for c in cands:
        dup = next((k for k in kept if mask_iou(k["mask"], c[1]) > SAME_OBJECT_IOU
                    or inside_share(c[1], k["mask"]) > INSIDE_SHARE), None)
        if dup is None:
            kept.append({"tool": c[0], "mask": c[1], "score": c[2], "source": c[3], "prompt": c[4], "also": []})
        elif c[0] != dup["tool"] and c[0] not in [a["tool"] for a in dup["also"]]:
            dup["also"].append({"tool": c[0], "score": round(c[2], 3)})
    return kept


UNSURE_MARGIN = 0.1       # scissors and stick scores this close on one object: "unsure class"


def classify(kept):
    """Each object: every class score it got; the class = the best one that passes its own min_score
    (none passes: dropped). unsure_class = the scissors and stick scores are less than UNSURE_MARGIN apart."""
    out = []
    for k in kept:
        scores = {k["tool"]: round(k["score"], 3)}
        for a in k["also"]:
            scores[a["tool"]] = max(scores.get(a["tool"], 0.0), a["score"])
        ok = {t: v for t, v in scores.items() if v >= TOOLS[t].get("min_score", SCORE_MIN)}
        if not ok:
            continue
        best = max(ok, key=ok.get)
        pair = [scores[t] for t in ("scissors", "stick") if t in scores]
        unsure = len(pair) == 2 and abs(pair[0] - pair[1]) < UNSURE_MARGIN and best in ("scissors", "stick")
        # the ring tools share "scissors" (family.py tells them apart from the card): tweezers vs stick is a close call too
        pair2 = [scores[t] for t in ("tweezers", "stick") if t in scores]
        unsure = unsure or (len(pair2) == 2 and abs(pair2[0] - pair2[1]) < UNSURE_MARGIN and best in ("tweezers", "stick"))
        out.append(dict(k, tool=best, score=ok[best], scores=scores, unsure_class=unsure))
    return out


# ------------------------------------------------------------------------------------------------ detect
def detect(seg, image, exemplars=None, modes=("text", "exemplar"), one_encode=True):
    """All tools on one picture. Returns (detections, timing dict)."""
    t0 = time.perf_counter()
    image = image.convert("RGB")
    W, H = image.size
    cands = []

    def keep(m):
        """A mask on the canvas -> its part on the picture, or None if it is mostly the exemplar strip."""
        total = m.sum()
        mm = m[:, :W]
        return mm if total and mm.sum() >= 30 and mm.sum() >= 0.5 * total and box_of(mm) is not None else None

    if one_encode and "text" in modes and "exemplar" in modes and exemplars:
        # ONE image encoding for both prompt types: the crops sit in a strip beside the picture
        canvas, boxes = exemplar_canvas(image, exemplars)
        h = seg.encode(canvas)
        h["orig_w"] = W
        for tool, spec in TOOLS.items():
            for prompt in spec["prompts"]:
                cands += [(tool, mm, s, "text", prompt) for m, s in seg.text(h, prompt)
                          for mm in [keep(m)] if mm is not None]
        t1 = time.perf_counter()
        for tool, box in boxes.items():
            h["exemplar_tool"] = tool
            cands += [(tool, mm, s, "exemplar", "crop") for m, s in seg.boxes(h, [box], [1])
                      for mm in [keep(m)] if mm is not None]
        modes = ()                                             # done: skip the two-encoding path below
    else:
        t1 = None
    if "text" in modes:
        h = seg.encode(image)
        for tool, spec in TOOLS.items():
            for prompt in spec["prompts"]:
                cands += [(tool, m, s, "text", prompt) for m, s in seg.text(h, prompt)]
    if t1 is None:
        t1 = time.perf_counter()
    if "exemplar" in modes and exemplars:
        canvas, boxes = exemplar_canvas(image, exemplars)
        h = seg.encode(canvas)
        h["orig_w"] = W
        for tool, box in boxes.items():
            h["exemplar_tool"] = tool
            for m, s in seg.boxes(h, [box], [1]):
                m = m[:, :W]                                   # drop the strip
                if m.sum() >= 30 and box_of(m) is not None:
                    cands.append((tool, m, s, "exemplar", "crop"))
    t2 = time.perf_counter()
    cands = [c for c in cands if MIN_AREA <= c[1].sum() <= MAX_AREA * W * H]     # specks / background out
    dets = []
    for k in join_fragments(classify(merge(cands))):
        dets.append({"tool": k["tool"], "score": round(k["score"], 3), "box": box_of(k["mask"]),
                     "polygons": mask_to_polygons(k["mask"]), "source": k["source"], "prompt": k["prompt"],
                     "also": k["also"], "scores": k["scores"], "unsure_class": k["unsure_class"],
                     "joined": k.get("joined", 1), "bridges": k.get("bridges", []), "_mask": k["mask"]})
    return dets, {"text_s": round(t1 - t0, 2), "exemplar_s": round(t2 - t1, 2), "total_s": round(t2 - t0, 2)}


# ------------------------------------------------------------------------------------------------ overlaps
TOUCH_PX = 6               # masks this close (pixels) touch: a tool's outline and the edge of the one on it


def _grow(mask, px=TOUCH_PX):
    import cv2
    k = np.ones((2 * px + 1, 2 * px + 1), np.uint8)
    return cv2.dilate(mask.astype(np.uint8), k).astype(bool)


def join_fragments(kept):
    """Pieces of the same tool cut apart by another tool's mask are ONE tool (scissors cut by the box -> 1).
    Two same-class masks are joined when one other mask touches both of them."""
    kept = list(kept)
    changed = True
    while changed:
        changed = False
        for i in range(len(kept)):
            for j in range(i + 1, len(kept)):
                a, b = kept[i], kept[j]
                blade = _blade_of(a, b)                     # a scissors blade alone looks like a stick
                if a["tool"] != b["tool"] and blade is None:
                    continue
                ga, gb = _grow(a["mask"]), _grow(b["mask"])
                bridge = next((o for o in kept if o is not a and o is not b and o["tool"] not in (a["tool"], b["tool"])
                               and (ga & o["mask"]).any() and (gb & o["mask"]).any()), None)
                if bridge is None:
                    continue
                if blade is not None and not _points_at(blade, a if blade is b else b):
                    continue
                if blade is not None:
                    best = a if blade is b else b               # the scissors piece names the tool
                else:
                    best = a if a["score"] >= b["score"] else b
                best = dict(best, mask=a["mask"] | b["mask"], joined=a.get("joined", 1) + b.get("joined", 1),
                            bridges=sorted(set(a.get("bridges", []) + b.get("bridges", []) + [bridge["tool"]])))
                kept = [k for n, k in enumerate(kept) if n not in (i, j)] + [best]
                changed = True
                break
            if changed:
                break
    return kept


def _blade_of(a, b):
    """If one of a, b is a scissors piece and the other a 'stick' piece, the stick piece (maybe its blade)."""
    kinds = {k["tool"]: TOOLS[k["tool"]].get("kind") for k in (a, b)}
    if sorted(kinds.values()) != ["ring_handle", "straight"]:
        return None
    return a if kinds[a["tool"]] == "straight" else b


def _points_at(blade, other, reach=300):
    """The blade's own line, drawn on past its ends, runs into the other piece (blade -> under the box -> rings)."""
    ys, xs = np.nonzero(blade["mask"])
    if len(xs) < 5:
        return False
    cx, cy = xs.mean(), ys.mean()
    w, v = np.linalg.eigh(np.cov(np.vstack([xs - cx, ys - cy])))
    ax = v[:, int(np.argmax(w))]
    g = _grow(other["mask"], 4)
    Hh, Ww = g.shape
    for t in range(-reach, reach + 1, 2):
        x, y = int(round(cx + t * ax[0])), int(round(cy + t * ax[1]))
        if 0 <= x < Ww and 0 <= y < Hh and g[y, x]:
            return True
    return False


def pieces(mask, min_area=MIN_AREA // 3):
    """Connected parts of a mask (big enough to count)."""
    import cv2
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    return [lab == i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]


def on_top(dets, index=False):
    """[(top tool, under tool)]: a tool whose mask touches two or more pieces of another tool cut it apart -> on top.
    The complete one is on top; the one in pieces is under it."""
    out = []
    for ui, u in enumerate(dets):
        for b in u.get("bridges", []):                    # it was cut apart by that tool: the touching one of it
            g = _grow(u["_mask"])
            ti = next((i for i, t in enumerate(dets) if t["tool"] == b and i != ui and (g & t["_mask"]).any()), None)
            if ti is not None and (ti, ui) not in out:
                out.append((ti, ui))
        parts = pieces(u["_mask"])
        if len(parts) < 2:
            continue
        for ti, t in enumerate(dets):
            if ti == ui or t["tool"] == u["tool"]:
                continue
            g = _grow(t["_mask"])
            if sum(1 for p in parts if (g & p).any()) >= 2 and (ti, ui) not in out:
                out.append((ti, ui))
    return out if index else [(dets[t]["tool"], dets[u]["tool"]) for t, u in out]


def directed_axis(mask, kind):
    """Main axis of a mask in picture degrees (0 = right, counter-clockwise; picture y is down).
    ring_handle (scissors): pointing rings -> tip (the rings are the WIDER end). straight: (-90, 90] (no tip).
    round: None."""
    if kind == "round":
        return None
    ys, xs = np.nonzero(mask)
    if len(xs) < 5:
        return None
    cx, cy = xs.mean(), ys.mean()
    X = np.vstack([xs - cx, ys - cy])
    w, v = np.linalg.eigh(np.cov(X))
    ax = v[:, int(np.argmax(w))]
    if kind == "ring_handle":
        t = ax @ X                                        # along the axis
        perp = np.abs(np.array([-ax[1], ax[0]]) @ X)      # across it
        wide_pos = perp[t > 0].mean() if (t > 0).any() else 0.0
        wide_neg = perp[t < 0].mean() if (t < 0).any() else 0.0
        if wide_pos > wide_neg:                           # the rings are on the + side: the tip is on the - side
            ax = -ax
        ang = math.degrees(math.atan2(-ax[1], ax[0]))
        return round(ang, 1)
    ang = math.degrees(math.atan2(-ax[1], ax[0]))
    if ang <= -90:
        ang += 180
    elif ang > 90:
        ang -= 180
    return round(ang, 1)
