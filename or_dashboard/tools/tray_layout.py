"""One place per tool in the tray for Auto (data/calib/tray_slots.json): computed from a real TRAY picture, then checked with the page's own plan().
Nothing is sent and no camera is opened.

    .venv\\Scripts\\python -m or_dashboard.tools.tray_layout            compute, check, write the file and the picture
    .venv\\Scripts\\python -m or_dashboard.tools.tray_layout --check    only check the file that is there

1. The six tools as they lie in visits/TRAY_saved (the layout of C_v2_v3.png, the tray where it is taped now): outline, grasp point, width; the
   same order from left to right. ("scissors" lies half under the round box there: its shape comes from a picture of it alone.)
2. Each one is turned straight (handles at the bottom; the tweezers fit either way up, tray.ENDS), and all are moved apart: every tool's outline and its OPEN fingers (as wide as to let go AND
   as a pick needs, anywhere HOLD_MM along the tool) stay away from every other tool's outline and from the walls, both ways, so no order can block a slot.
3. Proof: the tools are painted at their places; arm_move.plan() must accept every put-down with the five others already there, held either way
   round, and every pick with the five others there, with the tweezers one way up and the other.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time
from unittest import mock

import cv2
import numpy as np

from .. import arm_move as AM
from .. import finger_fit as FF
from .. import grasp as G
from .. import grasp_orientation as O
from .. import grasp_point as GP
from .. import paths
from .. import tray as TR
from .. import viewpose as V
from ..camera.usb_camera import UsbFrame
from ..detector import CLASSES, Detected

VISIT = os.path.join(paths.REPORTS, "tray_pose", "visits", "TRAY_saved")
SLOTS = os.path.join(paths.CALIB_DIR, "tray_slots.json")
PICTURE = os.path.join(paths.REPORTS, "tray_pose", "tray_slots.png")
ALONE = os.path.join(paths.RAW_USB, "20261214", "scene_077_alone", "shot_1", "color.png")      # "scissors": half hidden under the round box in VISIT, so its shape comes from here (HOME view)
HOLD_MM = 8.0            # the grasp point may be this much further along the tool than the usual one
WANT_MM = 8.0            # room asked for between fingers / held tool and the next tool (2 is the limit of finger_fit) ...
WALL_WANT_MM = 5.0       # ... and to the edge of the area the fingers may use
COLOURS = {"stick": (0, 220, 255), "scissors": (255, 80, 0), "round box": (0, 200, 0), "scissors_large": (0, 0, 230), "scissors_small": (220, 0, 220), "tweezers": (0, 140, 255)}


class Cam:
    """An arm standing still at TRAY in front of one picture."""

    def __init__(self, frame, q_deg):
        self.f, self.q = frame, [math.radians(v) for v in q_deg]

    def status(self):
        return {"still": True, "have_pose": True, "at_pose": True, "reason": ""}

    def current_sample(self):
        return {"q": self.q, "t": time.time()}

    def newest(self):
        self.f.t = time.time()
        return self.f

    def wait_new(self, seq, timeout=1.0):
        self.f.seq = seq + 1
        return self.newest()

    def moved_since(self, f):
        return False


class Bench:
    """The page's ArmMove (dry run) at TRAY on a picture we make."""

    def __init__(self, visit=VISIT):
        with open(os.path.join(visit, "meta.json"), encoding="utf-8") as f:
            meta = json.load(f)
        fr = meta["frames"][0]
        self.intr, self.color = meta["intrinsics"], cv2.imread(os.path.join(visit, "color_00.png"))
        with open(paths.CAPTURE_POSE, encoding="utf-8") as f:
            cap = json.load(f)
        self.frame = UsbFrame(self.color, None, time.time(), 1, dict(self.intr))
        self.frame.flange, self.frame.tcp_offset = V.flange_matrix(fr["tcp"], fr["offset"]), fr["offset"]
        self.frame.q = [math.radians(v) for v in TR.joints_deg(back=True)]
        self.dets = []
        self.arm = AM.ArmMove(Cam(self.frame, TR.joints_deg(back=True)), cap, os.path.join(paths.CALIB_DIR, "hand_eye.json"), log=lambda s: None, dry_run=True, sequences=True,
                              countdown_s=0.0, tools=lambda: self.dets, destinations_path=os.path.join(tempfile.gettempdir(), "no-destinations.json"))
        lim, self.area = self.arm.limits()[0], TR.area()
        self.z, self.T = lim["table_z_mm"] + self.area["floor"], self.arm._true_view(lim, self.frame, self.frame.flange @ lim["T_fc"])
        self.up = TR.up_deg(self.T, self.intr, self.z, TR.angle_of_tray())
        a = math.radians(self.up)
        self.e_up = np.array([math.cos(a), math.sin(a)])
        self.e_right = -np.array([-self.e_up[1], self.e_up[0]])
        if G.pixel_of([*(np.array([-290.0, -90.0]) + 10 * self.e_right), self.z], self.T, self.intr)[0] < G.pixel_of([-290.0, -90.0, self.z], self.T, self.intr)[0]:
            self.e_right = -self.e_right
        jaw_ref = O.jaw_angle_deg(lim["ref_rotvec"], G.settings(self.arm.grasp_path)[0]["jaw_axis"], 0)
        self.turns = [int(round(TR.wrap180(self.up - jaw_ref + k))) for k in (-90.0, 90.0)]            # the two ways round that lie straight
        self.depth(4.0)

    def depth(self, above_mm):
        w, h = self.intr["width"], self.intr["height"]
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        ray = np.stack([(u - self.intr["ppx"]) / self.intr["fx"], (v - self.intr["ppy"]) / self.intr["fy"], np.ones_like(u)], 2) @ self.T[2, :3]
        self.frame.depth_mm = np.uint16(np.round((self.z + above_mm - self.T[2, 3]) / ray))

    def ru(self, xy):
        """Base xy -> (right, up) in the TRAY picture, mm."""
        return np.stack([np.asarray(xy, float) @ self.e_right, np.asarray(xy, float) @ self.e_up], -1)

    def xy(self, ru):
        ru = np.asarray(ru, float)
        return ru[..., :1] * self.e_right + ru[..., 1:] * self.e_up

    def px(self, xy):
        return G.pixel_of([float(xy[0]), float(xy[1]), self.z], self.T, self.intr)

    def plan(self, xy=None, px=None, turn=0):
        u, v = self.px(xy) if px is None else px
        self.frame.t = time.time()
        return self.arm.plan(float(u), float(v), turn=turn)


def borrowed(bench, model, cls="scissors", path=ALONE):
    """A tool from a picture taken at HOME, painted into the TRAY picture at the middle of the tray. -> (picture, detection)"""
    with open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8") as f:
        he = json.load(f)
    src, T, z, k = cv2.imread(path), np.array(he["T_base_cam"], float), float(he["table_z_mm"]), he["intrinsics"]
    d = max((d for d in model.detect(src) if d.class_name == cls), key=lambda d: d.score)
    ys, xs = d.mask.nonzero()
    at = G.table_points(xs.astype(float), ys.astype(float), T, k, z)[:, :2]
    a = bench.area
    move = (at.min(0) + at.max(0)) / 2.0 - np.array([(a["x_lo"] + a["x_hi"]) / 2.0, (a["y_lo"] + a["y_hi"]) / 2.0])
    h, w = bench.color.shape[:2]
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    base = G.table_points(u.ravel(), v.ravel(), bench.T, bench.intr, bench.z)[:, :2] + move
    cam = (np.c_[base, np.full(len(base), z)] - T[:3, 3]) @ T[:3, :3]
    mx = np.float32((cam[:, 0] / cam[:, 2] * k["fx"] + k["ppx"]).reshape(h, w))
    my = np.float32((cam[:, 1] / cam[:, 2] * k["fy"] + k["ppy"]).reshape(h, w))
    mask = cv2.remap(np.uint8(d.mask), mx, my, cv2.INTER_NEAREST) > 0
    ys, xs = mask.nonzero()
    return cv2.remap(src, mx, my, cv2.INTER_LINEAR), Detected(0, cls, float(d.score), [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], [], mask)


def middle(points_ru):
    p = np.asarray(points_ru, float)
    return (p.min(0) + p.max(0)) / 2.0


def look(bench, weights=None):
    """The six tools of the picture. -> {class: piece}; lengths in the (right, up) frame of the tool put straight, origin = its middle."""
    from ..detector import YoloDetector, resolve_weights
    model = YoloDetector(resolve_weights(weights or paths.DEFAULT_WEIGHTS), bench_frames=0, say=lambda *_: None)
    best = {}
    for d in model.detect(bench.color, full=True):
        ys, xs = d.mask.nonzero()
        at = G.table_points(float(xs.mean()), float(ys.mean()), bench.T, bench.intr, bench.z)[0]
        if TR.in_tray(at[0], at[1], TR.footprint(), 0.0) and (d.class_name not in best or d.score > best[d.class_name].score):
            best[d.class_name] = d
    missing = set(CLASSES) - set(best)
    if missing:
        raise SystemExit("not seen in the picture: %s" % ", ".join(sorted(missing)))
    out, lies_there = {}, dict(best)
    pictures = {c: bench.color for c in best}
    pictures["scissors"], best["scissors"] = borrowed(bench, model)
    for cls, d in best.items():
        bench.dets, bench.frame.color = [d], pictures[cls]
        ys, xs = d.mask.nonzero()
        i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))
        far = dict(bench.area, x_lo=-900.0, x_hi=400.0, y_lo=-700.0, y_hi=500.0)      # (where it lies NOW does not matter: no walls while its shape is read)
        with mock.patch.object(TR, "area", lambda *a: far), mock.patch.object(TR, "footprint", lambda *a: None):
            p = bench.plan(px=(xs[i], ys[i]))
        if not p["allowed"]:
            raise SystemExit("%s alone cannot be picked: %s" % (cls, p["refused"]))
        shape = GP.largest_blob(d.mask)
        lies, by = p["heading_deg"], 0.0
        if lies is not None:
            ax = O.tool_axis(shape, bench.T, bench.intr, bench.z)["angle_deg"]
            lies = min((ax, ax + 180.0), key=lambda a: abs(TR.wrap180(a - lies)))
            by = TR.wrap180(bench.up - lies)
        cnt = max(cv2.findContours(np.uint8(shape), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea).reshape(-1, 2)
        grasp = np.array([p["x_mm"], p["y_mm"]], float)
        rel = G.table_points(cnt[:, 0].astype(float), cnt[:, 1].astype(float), bench.T, bench.intr, bench.z)[:, :2] - grasp
        ru = bench.ru(np.array(TR.turned(rel, (0.0, 0.0), by)))
        mid = middle(ru)
        opening = max(p["width_mm"] + FF.RELEASE_ROOM_MM, FF.RELEASE_OPEN_MM, FF.open_mm(p["m"]) - FF.MORE_TOL_MM + 2 * FF.SIDE_ROOM_MM)
        out[cls] = {"outline": ru - mid, "hold": -mid, "opening": min(FF.STROKE, opening), "by": by, "det": d, "grasp": grasp, "plan": p, "color": pictures[cls], "there": lies_there[cls].mask}
        ys, xs = lies_there[cls].mask.nonzero()
        out[cls]["was"] = middle(bench.ru(G.table_points(xs.astype(float), ys.astype(float), bench.T, bench.intr, bench.z)[:, :2]))
    return out


def outlines(piece, cls):
    """The outline as it may lie in its place: one, or both ways up."""
    return [piece["outline"], -piece["outline"]] if TR.either_end(cls) and cls != "round box" else [piece["outline"]]


def both(piece, cls):
    """One polygon around outlines()."""
    polys = outlines(piece, cls)
    if len(polys) == 1:
        return polys[0]
    return _dense(cv2.convexHull(np.float32(np.concatenate(polys))).reshape(-1, 2), 3.0)


def _dense(poly, step=2.0):
    p, out = np.asarray(poly, float), []
    for a, b in zip(p, np.roll(p, -1, 0)):
        out.append(a + (b - a) * np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / step) + 1))[:-1, None])
    return np.concatenate(out)


def reach_of(piece, cls):
    """The parts a tool needs free around its middle: held outline(s) and fingers, polygons."""
    hold = piece["hold"]
    along = 2.0 if cls == "round box" else HOLD_MM
    half, tall = piece["opening"] / 2.0 + FF.FINGER_T, FF.FINGER_W / 2.0 + along
    rect = np.array([[-half, -tall], [half, -tall], [half, tall], [-half, tall]])
    polys = outlines(piece, cls)
    return [cv2.convexHull(np.float32(np.concatenate(polys))).reshape(-1, 2)] + [rect + s * hold for s in (1, -1)[:len(polys)]]


def _rooms(pieces):
    """gap[a][b][dr, du]: the distance between what a needs and b's outline when b's middle is (dr, du) from a's. -> (maps, half sizes)"""
    R, U, pad = 280, 210, 60
    out = {}
    for b, pb in pieces.items():
        size = (2 * (U + 2 * pad) + 1, 2 * (R + 2 * pad) + 1)
        img = np.ones(size, np.uint8)
        c = np.array([R + 2 * pad, U + 2 * pad])
        for q in outlines(pb, b):
            cv2.fillPoly(img, [np.int32(np.round(q + c))], 0)
        dist = cv2.distanceTransform(img, cv2.DIST_L2, 5) - cv2.distanceTransform(1 - img, cv2.DIST_L2, 5)      # (negative inside b: the way out is downhill)
        for a, pa in pieces.items():
            if a == b:
                continue
            pts = np.concatenate([_dense(q, 3.0) for q in reach_of(pa, a)])
            inner = [q.mean(0) + (q - q.mean(0)) * k for q in reach_of(pa, a) for k in (0.25, 0.5, 0.75)]
            pts = np.int32(np.round(np.concatenate([pts] + [_dense(q, 6.0) for q in inner])))
            m = np.full((2 * U + 1, 2 * R + 1), 1e3, np.float32)
            for r, u in np.unique(pts, axis=0):                   # b at +d from a: a's point p lies at p - d from b's middle
                r0, u0 = c[0] + r, c[1] + u
                if abs(r) > 2 * pad or abs(u) > 2 * pad:
                    raise SystemExit("a tool larger than expected")
                m = np.minimum(m, dist[u0 - U:u0 + U + 1, r0 - R:r0 + R + 1][::-1, ::-1])
            out[a, b] = m
    return out, (R, U)


def arrange(bench, pieces, seconds=35.0, seed=3):
    """The places: as in the picture, moved as little as gives the most room. -> {class: middle (right, up)}, the smallest gap mm, the smallest wall room mm"""
    maps, (R, U) = _rooms(pieces)
    names, a = list(pieces), bench.area
    box = np.array([[a["x_lo"], a["y_lo"]], [a["x_hi"], a["y_lo"]], [a["x_hi"], a["y_hi"]], [a["x_lo"], a["y_hi"]]])
    need = {c: bench.xy(np.concatenate(reach_of(pieces[c], c))) for c in names}

    def wall(c, at):
        p = need[c] + bench.xy(at)
        return float(min((p - box.min(0)).min(), (box.max(0) - p).min()))

    def gap(c, d, at):
        r, u = np.int32(np.round(at[d] - at[c]))
        if abs(r) > R or abs(u) > U:
            return 1e3
        return float(min(maps[c, d][u + U, r + R], maps[d, c][U - u, R - r]))

    def cost_of(c, at):
        s = 0.03 * float(np.linalg.norm(at[c] - pieces[c]["was"]))
        s += max(0.0, WALL_WANT_MM - wall(c, at[c])) ** 2
        s += sum(max(0.0, 10.0 - (at[d][0] - at[e][0])) ** 2 for e, d in sides if c in (e, d))
        return s + sum(max(0.0, WANT_MM - gap(c, d, at)) ** 2 * 2.0 for d in names if d != c)
    row = sorted((c for c in names if c != "round box"), key=lambda c: pieces[c]["was"][0])         # from left to right as in the picture
    sides = [(c, d) for c, d in zip(row, row[1:])]
    rng, best = np.random.default_rng(seed), None
    end = time.time() + seconds
    lo, hi = bench.ru(box).min(0), bench.ru(box).max(0)
    while time.time() < end:                                       # simulated annealing, started from the picture's own layout
        at = {c: pieces[c]["was"].copy() for c in names}
        n = 9000
        for k in range(n):
            heat = 100.0 * (1.0 - k / n) ** 3 + 0.02
            c = names[rng.integers(len(names))]
            old, was = at[c], cost_of(c, at)
            at[c] = np.clip(old + rng.normal(0, 1.0 + 25.0 * (1 - k / n) ** 2, 2), lo, hi) if rng.random() < 0.97 else rng.uniform(lo, hi)
            if rng.random() >= math.exp(min(0.0, (was - cost_of(c, at)) / heat)):
                at[c] = old
        total = sum(cost_of(c, at) for c in names)
        if best is None or total < best[0]:
            best = (total, dict(at))
    at = {c: np.round(v, 1) for c, v in best[1].items()}
    return at, min(gap(c, d, at) for c in names for d in names if c != d), min(wall(c, at[c]) for c in names)


def painted(bench, pieces, at):
    """The picture and the detections with every tool at its place, straight."""
    h, w = bench.color.shape[:2]
    clean = bench.color.copy()
    for p in pieces.values():
        zone = cv2.dilate(np.uint8(p["there"]), np.ones((17, 17), np.uint8))
        ring = (cv2.dilate(zone, np.ones((13, 13), np.uint8)) > 0) & (zone == 0)
        clean[zone > 0] = np.median(bench.color[ring], 0)
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    base = G.table_points(u.ravel(), v.ravel(), bench.T, bench.intr, bench.z)[:, :2]
    color, dets = clean.copy(), {}
    K = np.array([[bench.intr["fx"], 0, bench.intr["ppx"]], [0, bench.intr["fy"], bench.intr["ppy"]], [0, 0, 1.0]])
    for cls, p in pieces.items():
        grasp = bench.xy(at[cls] + p["hold"])
        a = math.radians(-p["by"])
        back = (base - grasp) @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]) + p["grasp"]            # where that point of the floor came from
        cam = (np.c_[back, np.full(len(back), bench.z)] - bench.T[:3, 3]) @ bench.T[:3, :3] @ K.T
        mx, my = [np.float32((cam[:, k] / cam[:, 2]).reshape(h, w)) for k in (0, 1)]
        mask = cv2.remap(np.uint8(p["det"].mask), mx, my, cv2.INTER_NEAREST) > 0
        wide = cv2.remap(cv2.dilate(np.uint8(p["det"].mask), np.ones((5, 5), np.uint8)), mx, my, cv2.INTER_NEAREST) > 0
        color[wide] = cv2.remap(p["color"], mx, my, cv2.INTER_LINEAR)[wide]
        ys, xs = mask.nonzero()
        dets[cls] = Detected(0, cls, 0.9, [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], [], mask)
    return color, dets


def flipped(pieces):
    """The same tools, those that may lie either way up the other way round."""
    return {c: dict(p, outline=-p["outline"], hold=-p["hold"], by=p["by"] + 180.0) if len(outlines(p, c)) == 2 else p for c, p in pieces.items()}


def prove(bench, pieces, at):
    """arm_move.plan() on the painted picture. -> [(what, class, allowed, why, clearance mm, wrist 3 deg)]"""
    color, dets = painted(bench, pieces, at)
    bench.frame.color = color
    arm, rows, held = bench.arm, [], {}
    for cls, d in dets.items():                                    # out again, the five others there
        bench.dets = list(dets.values())
        ys, xs = d.mask.nonzero()
        i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))
        p = bench.plan(px=(xs[i], ys[i]))
        held[cls] = p
        rows.append(("pick", cls, p["allowed"], p["refused"], p["clearance_mm"], (p["travel"] or {}).get("total")))
    for cls, p in pieces.items():
        q, xy = held[cls], bench.xy(at[cls] + p["hold"])
        for rot in bench.turns:
            bench.dets = [d for c, d in dets.items() if c != cls]
            heading = None if cls == "round box" else bench.up
            shape = [list(s) for s in bench.xy(cv2.convexHull(np.float32(p["outline"] - p["hold"])).reshape(-1, 2))]
            arm.dry_held, arm.held_name = True, cls
            arm.dry_info = {"rot": rot, "dz": q["dz_mm"], "shape": shape, "heading_deg": heading, "width_mm": q.get("width_mm"), "from_tray": False}
            if TR.either_end(cls) and cls != "round box":           # plan() takes the nearer end: click where slot_pixel() says
                xy = None
            r = bench.plan(xy, px=bench.arm.slot_pixel(bench.xy(at[cls])) if xy is None else None)
            arm.dry_held, arm.dry_info = False, {}
            rows.append(("put %+d" % rot, cls, r["allowed"], r["refused"], r["clearance_mm"], (r["travel"] or {}).get("total")))
    return color, rows


def document(bench, pieces, at):
    slots = {}
    for c in CLASSES:
        xy = bench.xy(at[c])
        line = both(pieces[c], c)
        hold = bench.xy(pieces[c]["hold"])
        slots[c] = {"x_mm": round(float(xy[0]), 1), "y_mm": round(float(xy[1]), 1),
                    "outline_mm": [[round(float(v), 1) for v in q] for q in bench.xy(line[::max(1, len(line) // 90)]) + xy],
                    "hold_mm": [round(float(hold[0]), 1), round(float(hold[1]), 1)], "opening_mm": round(float(pieces[c]["opening"]), 1),
                    "either_end": len(outlines(pieces[c], c)) == 2}
    order = sorted(CLASSES, key=lambda c: -float(at[c][0]))         # from the right of the picture to the left (nothing blocks, this is only the nicest to watch)
    return {"saved": time.strftime("%Y-%m-%dT%H:%M:%S"), "source": "C_v2_v3 adjusted", "order": order, "slots": slots}


def draw(bench, pieces, at, color, path=PICTURE):
    img = color.copy()
    a = bench.area
    line = lambda pts, col, t: cv2.polylines(img, [np.int32([np.round(bench.px(p)) for p in pts])], True, col, t, cv2.LINE_AA)       # noqa: E731
    line([[a["x_lo"], a["y_lo"]], [a["x_hi"], a["y_lo"]], [a["x_hi"], a["y_hi"]], [a["x_lo"], a["y_hi"]]], (255, 255, 255), 1)
    for c, p in pieces.items():
        line(bench.xy(both(p, c) + at[c]), COLOURS[c], 2)
        half = p["opening"] / 2.0
        for s in (-1, 1):                                          # the open fingers at the usual grasp point
            line(bench.xy(np.array([[s * half, -11.0], [s * (half + 10.0), -11.0], [s * (half + 10.0), 11.0], [s * half, 11.0]]) + at[c] + p["hold"]), COLOURS[c], 1)
        u, v = bench.px(bench.xy(at[c] + [0, p["outline"][:, 1].min() - 8.0]))
        cv2.putText(img, c, (int(u) - 4 * len(c), int(v) + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, c, (int(u) - 4 * len(c), int(v) + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, COLOURS[c], 1, cv2.LINE_AA)
    cv2.imwrite(path, img)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="only check the places in the file")
    ap.add_argument("--out", default=SLOTS)
    ap.add_argument("--picture", default=PICTURE)
    a = ap.parse_args(argv)
    bench = Bench()
    pieces = look(bench)
    if a.check:
        with open(a.out, encoding="utf-8") as f:
            doc = json.load(f)
        at = {c: bench.ru([s["x_mm"], s["y_mm"]]) for c, s in doc["slots"].items()}
    else:
        at, gap, wall = arrange(bench, pieces)
        print("least room: %.1f mm to another tool, %.1f mm to the edge of the finger area" % (gap, wall))
    color, rows = prove(bench, pieces, at)
    rows += prove(bench, flipped(pieces), at)[1]
    for r in rows:
        print("%-9s %-15s %-4s clearance %s mm, wrist %s deg %s" % (r[0], r[1], "ok" if r[2] else "NO", r[4], r[5], r[3]))
    draw(bench, pieces, at, color, a.picture)
    bad = [r for r in rows if not r[2]]
    if bad:
        print("NOT written: %d checks failed (picture: %s)" % (len(bad), a.picture))
        return 1
    if not a.check:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(document(bench, pieces, at), f, indent=1)
        print("written: %s" % a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
