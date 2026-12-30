"""Which end of the scissors has the rings? How often was a clear tool refused, and was the end ever wrong - before and after. Saved pictures only.

    python -m or_dashboard.tools.ring_end_report masks --part 0/3      (once per part: the v3 model on every saved picture, CPU, low priority)
    python -m or_dashboard.tools.ring_end_report sheets                (contact sheets to check the true ends by eye -> truth.json)
    python -m or_dashboard.tools.ring_end_report templates             (data/calib/tool_templates.json)
    python -m or_dashboard.tools.ring_end_report study --rule new --part 0/3   (every light variant)
    python -m or_dashboard.tools.ring_end_report summary

Everything lands in data/reports/ring_end/.
"""
import argparse
import base64
import glob
import json
import math
import os
import sys
import zlib

import cv2
import numpy as np

from .. import paths

OUT = os.path.join(paths.REPORTS, "ring_end")


def low_priority():
    """The live app needs the CPU too."""
    try:
        import ctypes
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = ctypes.c_void_p
        k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x4000)         # BELOW_NORMAL
    except (AttributeError, OSError):
        pass
    cv2.setNumThreads(1)


def pictures():
    """Every saved full picture (640 x 480), as paths below data/."""
    d = paths.DATA_DIR
    out = sorted(glob.glob(os.path.join(d, "raw_usb", "*", "scene_*", "shot_*", "color.png")))
    out += sorted(glob.glob(os.path.join(d, "collect_overlap", "*", "scene_*", "color.png")))
    out += sorted(glob.glob(os.path.join(d, "reports", "tray_pose", "**", "color_*.png"), recursive=True))
    return [os.path.relpath(p, d).replace("\\", "/") for p in out if "_step0" not in p and "_empty" not in p]


def pack(mask):
    ys, xs = np.nonzero(mask)
    x0, y0, x1, y1 = int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1
    return {"box": [x0, y0, x1, y1], "bits": base64.b64encode(zlib.compress(np.packbits(mask[y0:y1, x0:x1]).tobytes(), 9)).decode()}


def unpack(d, shape=(480, 640)):
    x0, y0, x1, y1 = d["box"]
    m = np.zeros(shape, bool)
    n = (y1 - y0) * (x1 - x0)
    m[y0:y1, x0:x1] = np.unpackbits(np.frombuffer(zlib.decompress(base64.b64decode(d["bits"])), np.uint8))[:n].reshape(y1 - y0, x1 - x0) > 0
    return m


def part_of(items, part):
    i, n = (int(x) for x in part.split("/"))
    return items[i::n]


def cmd_masks(a):
    import torch
    torch.set_num_threads(2)
    from ..detector import YoloDetector
    det = YoloDetector(os.path.join(paths.MODELS_DIR, paths.DEFAULT_WEIGHTS), conf=0.35, bench_frames=0, say=lambda *_: None)
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, "masks_%s.jsonl" % a.part.replace("/", "of"))
    done = set()
    if os.path.isfile(out):
        done = {json.loads(x)["picture"] for x in open(out, encoding="utf-8")}
    with open(out, "a", encoding="utf-8") as f:
        for p in part_of(pictures(), a.part):
            if p in done:
                continue
            dets = det.detect(cv2.imread(os.path.join(paths.DATA_DIR, p)), full="tray_pose" in p)
            f.write(json.dumps({"picture": p, "dets": [dict(pack(d.mask), name=d.class_name, score=round(float(d.score), 3)) for d in dets if d.mask is not None and d.mask.any()]}) + "\n")
            f.flush()

RING = ("scissors_small", "scissors_large", "scissors")


def rows():
    """[{picture, i, name, score, mask (packed), dets}] of every scissors-like detection in the cache."""
    out = []
    for f in sorted(glob.glob(os.path.join(OUT, "masks_*.jsonl"))):
        for line in open(f, encoding="utf-8"):
            r = json.loads(line)
            for i, d in enumerate(r["dets"]):
                if d["name"] in RING:
                    out.append({"picture": r["picture"], "i": i, "name": d["name"], "score": d["score"], "det": d, "dets": r["dets"]})
    return sorted(out, key=lambda r: (r["picture"], r["i"]))


def scene_of(picture):
    parts = picture.split("/")
    return "/".join(parts[:-1]).rsplit("_shot_", 1)[0] if "collect_overlap" in picture else "/".join(parts[:-2] if "raw_usb" in picture else parts[:-1])


def axis_of(mask):
    """(middle, unit long axis) of a mask in the picture."""
    ys, xs = np.nonzero(mask)
    p = np.stack([xs, ys], 1).astype(float)
    c = p.mean(0)
    return c, np.linalg.eigh(np.cov((p - c).T))[1][:, 1]


def groups(rs):
    """The same tool lying still in several pictures is one case for the eye. Adds r["group"]; -> list of groups (lists of rows)."""
    out = []
    for r in rs:
        m = unpack(r["det"])
        r["c"], r["a"] = axis_of(m)
        r["group"] = None
        for g in out:
            o = g[0]
            if scene_of(o["picture"]) == scene_of(r["picture"]) and o["name"] == r["name"] and np.hypot(*(o["c"] - r["c"])) < 8 and abs(o["a"] @ r["a"]) > 0.997:
                r["group"] = o["group"]
                g.append(r)
        if r["group"] is None:
            r["group"] = "%s#%d" % (r["picture"], r["i"])
            out.append([r])
    return out


def cmd_sheets(a):
    """Every case turned so that the end with MORE mask in it lies at the LEFT (a guess that uses none of the code under test). A person looks: the rings
    must be left; the numbers where they are not go into truth_flip.txt, the ones nobody can tell into truth_unknown.txt. -> truth.json"""
    gs = groups(rows())
    tiles, truth = [], {}
    read = lambda n: set(open(os.path.join(OUT, n), encoding="utf-8").read().split()) if os.path.isfile(os.path.join(OUT, n)) else set()    # noqa: E731
    flip, unknown = read("truth_flip.txt"), read("truth_unknown.txt")
    for n, g in enumerate(gs):
        r = g[0]
        m = unpack(r["det"])
        ys, xs = np.nonzero(m)
        s = (np.stack([xs, ys], 1) - r["c"]) @ r["a"]
        mid = (s.min() + s.max()) / 2
        left = -r["a"] if (s > mid).sum() > (s < mid).sum() else r["a"]           # a: from the left end to the right one
        if r["group"] in flip:
            left = -left
        img = cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
        o = r["c"] + r["a"] * mid
        k = 230.0 / max(60.0, s.max() - s.min())
        M = np.array([[left[0] * k, left[1] * k, 0], [-left[1] * k, left[0] * k, 0]])
        M[:, 2] = np.array([130, 60]) - M[:, :2] @ o
        t = cv2.warpAffine(img, M, (260, 120), flags=cv2.INTER_CUBIC)
        cs, _ = cv2.findContours(cv2.warpAffine(m.astype(np.uint8), M, (260, 120)), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(t, cs, -1, (0, 220, 255), 1)
        cv2.putText(t, "%d %s%s" % (n, r["name"][8:] or "sc", "?" if r["group"] in unknown else ""), (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
        tiles.append(cv2.copyMakeBorder(t, 0, 2, 0, 2, cv2.BORDER_CONSTANT))
        for x in g:
            truth["%s#%d" % (x["picture"], x["i"])] = {"n": n, "ring_dir": None if r["group"] in unknown else [round(float(-v), 4) for v in left]}
    os.makedirs(os.path.join(OUT, "sheets"), exist_ok=True)
    for i in range(0, len(tiles), 60):
        t = tiles[i:i + 60] + [np.zeros_like(tiles[0])] * (60 - len(tiles[i:i + 60]))
        cv2.imwrite(os.path.join(OUT, "sheets", "sheet_%02d.jpg" % (i // 60)), np.vstack([np.hstack(t[j:j + 5]) for j in range(0, 60, 5)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
    json.dump(truth, open(os.path.join(OUT, "truth.json"), "w"), indent=0)
    json.dump([g[0]["group"] for g in gs], open(os.path.join(OUT, "groups.json"), "w"), indent=0)
    print(len(rows()), "detections,", len(gs), "cases")


BEFORE = "95b63d8"                # the last commit with the old rule


def rule(which):
    """grasp_point as it was (from git) or as it is."""
    from .. import grasp_point
    if which == "new":
        return grasp_point
    import subprocess
    import types
    src = subprocess.run(["git", "show", BEFORE + ":or_dashboard/grasp_point.py"], cwd=paths.REPO, capture_output=True, check=True).stdout.decode("utf-8")
    m = types.ModuleType("or_dashboard.grasp_point_old")
    m.__package__ = "or_dashboard"
    exec(compile(src, "grasp_point_old", "exec"), m.__dict__)
    return m


def geometry(picture, mask):
    """What arm_move.plan gives to select(): the closing line in the picture (the jaws turned across the tool), pixels per mm, the long axis."""
    from .. import grasp as G
    from .. import grasp_orientation as O
    from .. import grasp_point as GP
    if "tray_pose" in picture:                                    # (its camera poses differ: the scale from the depth picture)
        z = cv2.imread(os.path.join(paths.DATA_DIR, picture.replace("color_", "depth_")), cv2.IMREAD_UNCHANGED)
        z = z[mask] if z is not None else np.zeros(1)
        return None, 609.0 / (float(np.median(z[z > 0])) if (z > 0).sum() > 30 else 440.0), None
    he = json.load(open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8"))
    intr = json.load(open(os.path.join(paths.DATA_DIR, os.path.dirname(picture), "intrinsics.json"), encoding="utf-8"))
    T, z, ref = np.array(he["T_base_cam"]), float(he["table_z_mm"]), he["reference_orientation"]["rotvec"]
    axis = G.settings(os.path.join(paths.CALIB_DIR, "grasp.json"))[0]["jaw_axis"]
    ax = O.tool_axis(GP.largest_blob(mask), T, intr, z)
    jaw = O.target_jaw(ref, axis, ax) if ax["reliable"] else None
    jaw = G.jaw_direction(ref, axis) if jaw is None else jaw
    ys, xs = np.nonzero(mask)
    cu, cv_ = float(xs.mean()), float(ys.mean())
    jpx, ppm = G.jaw_in_picture(cu, cv_, T, intr, z, jaw)
    apx = None
    if ax["angle_deg"] is not None:
        p0, r = G.table_points(cu, cv_, T, intr, z)[0], math.radians(ax["angle_deg"])
        apx = G.pixel_of(p0 + np.array([10 * math.cos(r), 10 * math.sin(r), 0]), T, intr) - np.array([cu, cv_])
    return jpx, ppm, apx


def free_and_whole(r, mask, ppm, name=None):
    """A clear tool, decided without the code under test: in one piece, all of it in the picture, nothing else detected within 3 mm, of about the
    length this class has (its median over the saved pictures)."""
    n, _, st, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if n > 2 and np.sort(st[1:, 4])[-2] > 30:
        return False
    x0, y0, x1, y1 = (0, 0, 640, 480) if "tray_pose" in r["picture"] else (39, 31, 604, 387)
    bx = r["det"]["box"]
    if bx[0] <= x0 + 2 or bx[1] <= y0 + 2 or bx[2] >= x1 - 2 or bx[3] >= y1 - 2:
        return False
    k = np.ones((2 * int(round(3 * ppm)) + 1,) * 2, np.uint8)
    big = cv2.dilate(mask.astype(np.uint8), k) > 0
    if any(o is not r["det"] and (unpack(o) & big).any() for o in r["dets"]):
        return False
    c, a = axis_of(mask)
    ys, xs = np.nonzero(mask)
    L = np.ptp((np.stack([xs, ys], 1) - c) @ a) / ppm
    want = {"scissors_small": 129.0, "scissors_large": 164.0, "scissors": 146.0}[r["name"]]
    return name == "any" or abs(L - want) <= 0.10 * want


LIGHTS = ("as it is", "-40 %", "-20 %", "+20 %", "+40 %", "warm", "cool", "shadow", "shadow -40 %")


def light(img, how):
    f = img.astype(np.float32)
    if "%" in how:
        f *= 1.0 + float(how.replace("shadow", "").replace("%", "").replace(" ", "")) / 100.0
    if how == "warm":
        f *= (0.82, 1.0, 1.15)
    if how == "cool":
        f *= (1.15, 1.0, 0.82)
    if "shadow" in how:                                           # from full light at the left edge to 45 % at the right one
        f *= np.linspace(1.0, 0.45, img.shape[1])[None, :, None]
    return np.clip(np.rint(f), 0, 255).astype(np.uint8)


def cmd_study(a):
    GP, truth, out = rule(a.rule), json.load(open(os.path.join(OUT, "truth.json"))), []
    ref_gp = rule("old")
    for r in part_of([r for r in rows() if r["name"] != "scissors"], a.part):
        m = unpack(r["det"])
        img0 = cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
        jpx, ppm, apx = geometry(r["picture"], m)
        want = truth["%s#%d" % (r["picture"], r["i"])]["ring_dir"]
        clear = free_and_whole(r, m, ppm)
        # the ring holes as seen in the untouched picture by the OLD finder (only when it sees exactly the two): the yardstick for the finger distance
        ref = [h for h in ref_gp.find_holes(m, img0, ppm) or [] if h["kind"] == "ring" and h["area_mm2"] > 80]
        for how in a.lights.split(",") if a.lights else LIGHTS:
            s = GP.select(r["name"], m, light(img0, how), jpx, ppm, None, None, axis_px=apx)
            d = s["debug"]
            end = None
            if d.get("ring_end") and d.get("blade_end"):
                v = np.array(d["ring_end"]) - np.array(d["blade_end"])
                end = None if want is None else bool(v @ np.array(want) > 0)
            room = None
            if s["ok"] and len(ref) == 2 and jpx is not None:
                e = np.array([-jpx[1], jpx[0]])
                pts = np.concatenate([np.argwhere(h["mask"])[:, ::-1] for h in ref])
                room = round(float(np.abs((pts - [s["u"], s["v"]]) @ e).min()) / ppm - 11.0, 1)
            out.append({"picture": r["picture"], "i": r["i"], "name": r["name"], "clear": clear, "light": how, "ok": s["ok"], "reject": s["reject"],
                        "end": end, "known": s.get("end_known", end is not None), "from": d.get("ends_from"), "along": s.get("along_mm"), "room": room, "truth": want is not None})
    json.dump(out, open(os.path.join(OUT, "study_%s_%s.json" % (a.rule, a.part.replace("/", "of"))), "w"), default=lambda o: o.item())

def cmd_ends(a):
    """which_end() on all three kinds of scissors: the mask as it is, and with a part of it missing (hidden, or outside the picture)."""
    import collections
    from .. import finger_fit  # noqa: F401  (the holes of "scissors" are used there)
    GP, old, truth = rule("new"), rule("old"), json.load(open(os.path.join(OUT, "truth.json")))
    got, nearer = collections.Counter(), []
    for r in part_of(rows(), a.part):
        want = truth["%s#%d" % (r["picture"], r["i"])]["ring_dir"]
        if want is None:
            continue
        m, img = unpack(r["det"]), cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
        want = np.array(want)
        ys, xs = np.nonzero(m)
        s = np.stack([xs, ys], 1) @ want                          # grows towards the rings
        lo, hi = s.min(), s.max()
        clear = free_and_whole(r, m, 1.38)
        for case, f0, f1 in (("whole", 0, 1), ("rings hidden 20 %", 0, 0.8), ("rings hidden 30 %", 0, 0.7), ("rings hidden 50 %", 0, 0.5), ("tip hidden 30 %", 0.3, 1), ("tip hidden 60 %", 0.6, 1)):
            if case != "whole" and not clear:
                continue
            q = np.zeros_like(m)
            k = (s >= lo + f0 * (hi - lo)) & (s <= lo + f1 * (hi - lo))
            q[ys[k], xs[k]] = True
            for lit in ("as it is", "shadow -40 %"):
                e = GP.which_end(r["name"], q, light(img, lit))
                v = "unknown" if not e["known"] else "right" if (np.array(e["ring_px"]) - e["tip_px"]) @ want > 0 else "WRONG"
                got[(case if case != "whole" else "whole, clear" if clear else "whole, not clear", v)] += 1
        if r["name"] == "scissors" and clear:                     # finger_fit keeps its distance from these holes: they must not shrink
            far = [min([float((np.argwhere(h["mask"])[:, ::-1] @ want).min()) for h in g.find_holes(m, img, 1.38) or [] if h["kind"] == "ring"], default=None) for g in (old, GP)]
            if far[0] is not None:
                nearer.append(None if far[1] is None else round((far[1] - far[0]) / 1.38, 1))
    for k, v in sorted(got.items()):
        print("%-22s %-8s %d" % (k + (v,)))
    seen = [v for v in nearer if v is not None]
    print("scissors: ring holes seen by the old finder %d, not by the new %d; the new edge is farther from the blades by at most %s mm" % (len(nearer), len(nearer) - len(seen), max(seen, default=None)))

# ------------------------------------------------------------------------------------------------ the user's case of 30 Dec 2026, rebuilt
PLACES = {"refused place (-282, 145)": (344.0, 305.5), "accepted place (-330, 101)": (287.0, 236.0), "evenly lit table": None}
TROUBLES = ("none", "light ring shadow", "ring shadow", "glare", "dim", "all three")


def cutouts(n=6):
    """n clear small scissors: (the picture divided by the table's colour around it, mask, ring holes, middle, axis towards the rings)."""
    GP, truth, out, scenes = rule("old"), json.load(open(os.path.join(OUT, "truth.json"))), [], set()
    for r in rows():
        if r["name"] != "scissors_small" or "tray_pose" in r["picture"] or scene_of(r["picture"]) in scenes:
            continue
        m = unpack(r["det"])
        if not free_and_whole(r, m, 1.38) or ("_alone" not in r["picture"] and "_apart" not in r["picture"]):
            continue
        img = cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
        holes = [h["mask"] for h in GP.find_holes(m, img, 1.38) if h["kind"] == "ring" and h["area_mm2"] > 80]
        if len(holes) != 2:
            continue
        near = cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        w = (~near).astype(np.float32)
        blur = lambda a: cv2.GaussianBlur(a, (0, 0), 18)                                            # noqa: E731
        table = blur(img.astype(np.float32) * w[..., None]) / np.maximum(blur(w), 1e-3)[..., None]
        c, _ = axis_of(m)
        scenes.add(scene_of(r["picture"]))
        out.append((img / np.maximum(table, 1.0), m, holes[0] | holes[1], c, np.array(truth["%s#%d" % (r["picture"], r["i"])]["ring_dir"])))
        if len(out) == n:
            break
    return out


def rebuilt(cut, table, at, heading, trouble):
    """The cut-out laid on an empty table picture: rings pointing `heading` deg (0 = to the right, 90 = down in the picture). -> (picture, mask)"""
    ratio, m, holes, c, to_rings = cut
    a = math.radians(heading) - math.atan2(to_rings[1], to_rings[0])
    R_ = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    M = np.hstack([R_, (np.array(at) - R_ @ c)[:, None]])
    size = (table.shape[1], table.shape[0])
    ratio = ratio.astype(np.float32).copy()
    metal = m & ~(cv2.dilate(holes.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    if "ring shadow" in trouble or trouble == "all three":        # (measured in the saved pictures: the table inside a ring is 1 to 5 % darker)
        ratio[holes] *= 0.96 if "light" in trouble else 0.90
    if trouble in ("glare", "all three"):                         # shiny metal: as bright as the table and more
        ratio[metal] = np.clip(ratio[metal] * 1.6, 0, 1.5)
    near = (cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0).astype(np.float32)
    warp = lambda x, f: cv2.warpAffine(x, M, size, flags=f)                                         # noqa: E731
    k = cv2.GaussianBlur(warp(near, cv2.INTER_LINEAR), (5, 5), 0)[..., None]
    f = table.astype(np.float32)
    f = f * (1 - k) + f * warp(ratio, cv2.INTER_LINEAR) * k
    if trouble in ("dim", "all three"):
        f *= 0.6
    return np.clip(np.rint(f), 0, 255).astype(np.uint8), warp(m.astype(np.uint8), cv2.INTER_NEAREST) > 0


def cmd_case(a):
    """Refused small scissors at one place: which headings, before and after, and why."""
    empty = [cv2.imread(p) for p in sorted(glob.glob(os.path.join(paths.RAW_USB, "*", "*_empty", "shot_1", "color.png")))]
    empty = np.median(empty, axis=0).astype(np.uint8)
    # the marks on the table are not the point here; what is kept is its light: brighter above, the arm's shadow below
    smooth = cv2.GaussianBlur(empty, (0, 0), 6)
    rng = np.random.default_rng(1)
    smooth = np.clip(smooth + rng.normal(0, 1.2, smooth.shape), 0, 255).astype(np.uint8)
    flat = np.clip(133 + rng.normal(0, 1.2, smooth.shape), 0, 255).astype(np.uint8)
    cuts, GPs, table = cutouts(), {"before": rule("old"), "after": rule("new")}, []
    os.makedirs(os.path.join(OUT, "case"), exist_ok=True)
    pics = []
    print("table inside the rings / table around the tool, saved cut-outs:", [round(float(np.median(c[0][c[2]])), 3) for c in cuts])
    for place, at in PLACES.items():
        for trouble in part_of(TROUBLES, a.part):
            row = {"place": place, "trouble": trouble}
            for which, GP in GPs.items():
                bad, wrong, zero, n = {}, 0, 0, 0
                for h in range(0, 360, 15):
                    for ci, cut in enumerate(cuts):
                        img, m = rebuilt(cut, flat if at is None else smooth, at or (320.0, 240.0), h, trouble)
                        s = GP.select("scissors_small", m, img, None, 1.38)
                        d, n = s["debug"], n + 1
                        if not s["ok"]:
                            bad[h] = bad.get(h, 0) + 1
                        zero += s.get("holes_found") == 0 or "0 finger-ring" in s["reject"]
                        if d.get("ring_end") and d.get("blade_end"):
                            v = np.array(d["ring_end"]) - np.array(d["blade_end"])
                            wrong += bool(v @ np.array([math.cos(math.radians(h)), math.sin(math.radians(h))]) < 0)
                        if ci == 0 and h == 90 and at == (344.0, 305.5) and trouble in ("light ring shadow", "all three"):
                            pics.append(GP.draw_overlay(img, s, title="%s, %s: %s" % (which, trouble, "ok" if s["ok"] else "REFUSED"), scale=2, crop=(224, 190, 464, 420)))
                row[which] = {"n": n, "refused": sum(bad.values()), "no_rings_seen": zero, "wrong_end": wrong, "refused_by_heading": bad}
            table.append(row)
            print("%-28s %-12s before: refused %3d/%d wrong %d | after: refused %d/%d wrong %d | before, by heading: %s" % (
                place, trouble, row["before"]["refused"], row["before"]["n"], row["before"]["wrong_end"], row["after"]["refused"], row["after"]["n"], row["after"]["wrong_end"],
                " ".join("%d:%d" % kv for kv in row["before"]["refused_by_heading"].items())), flush=True)
    json.dump(table, open(os.path.join(OUT, "case", "case_%s.json" % a.part.replace("/", "of")), "w"), indent=1)
    if pics:
        cv2.imwrite(os.path.join(OUT, "case", "straight_rings_down_%s.png" % a.part.replace("/", "of")), np.hstack(pics))

def cmd_chain(a):
    """The rest of the picking chain on the table: grasp point + finger_fit for every free, whole tool of all six classes. What is still refused, and why?"""
    import collections
    import re
    from types import SimpleNamespace
    from .. import finger_fit as FF
    from .. import plain as P
    from . import finger_fit_report as FR
    he = json.load(open(os.path.join(paths.CALIB_DIR, "hand_eye.json"), encoding="utf-8"))
    T, z, ref = np.array(he["T_base_cam"]), float(he["table_z_mm"]), he["reference_orientation"]["rotvec"]
    n, bad, where = collections.Counter(), collections.Counter(), []
    lines = [json.loads(x) for f in sorted(glob.glob(os.path.join(OUT, "masks_*.jsonl"))) for x in open(f, encoding="utf-8")]
    for r in part_of([r for r in lines if "tray_pose" not in r["picture"]], a.part):
        img = cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
        intr = json.load(open(os.path.join(paths.DATA_DIR, os.path.dirname(r["picture"]), "intrinsics.json"), encoding="utf-8"))
        dets = [SimpleNamespace(class_name=d["name"], score=d["score"], mask=unpack(d)) for d in r["dets"]]
        for d, raw in zip(dets, r["dets"]):
            if not free_and_whole(dict(r, name="scissors", det=raw), d.mask, 1.38, "any"):
                continue
            start, info, jaw_deg, ax = FR.rule_point(d, dets, img, T, intr, z, ref, "x", False)
            fit = FF.fit_pick(d.class_name, FF.GP.largest_blob(d.mask), [o for o in dets if o is not d], T, intr, z, jaw_deg, start, color=img, class_info=info)
            n[d.class_name] += 1
            if not fit["ok"]:
                why = info.get("ring_reject") if start is None and info.get("ring_reject") else fit["reason"]
                sentence = P.ring_refused(d.class_name, why) if start is None and info.get("ring_reject") else fit["sentence"]
                bad[(d.class_name, sentence, re.sub(r"[\d.]+", "N", why)[:120])] += 1
                where.append([r["picture"], d.class_name, round(d.score, 2), ax["length_mm"], fit.get("clearance_mm"), why[:160]])
    print("free and whole:", dict(n))
    for k, v in bad.most_common():
        print("%4d  %s" % (v, k))
    for w in where:
        print("   ", w)


def cmd_summary(a):
    import collections
    import re
    for which in ("old", "new"):
        rs = [x for f in sorted(glob.glob(os.path.join(OUT, "study_%s_*.json" % which))) for x in json.load(open(f))]
        if not rs:
            continue
        print("== %s: %d detections" % (which, len({(x["picture"], x["i"]) for x in rs})))
        for how in LIGHTS:
            q = [x for x in rs if x["light"] == how]
            if not q:
                continue
            c = [x for x in q if x["clear"]]
            rooms = [x["room"] for x in q if x["room"] is not None]
            print("%-13s clear %d refused %d | all refused %d/%d | end known %d, WRONG END %d | end unknown but picked %d | least room to a ring hole %s mm"
                  % (how, len(c), sum(not x["ok"] for x in c), sum(not x["ok"] for x in q), len(q), sum(x["end"] is not None for x in q),
                     sum(x["end"] is False for x in q), sum(x["ok"] and not x["known"] for x in q), min(rooms, default=None)))
        why = collections.Counter(re.sub(r"[\d.]+", "N", x["reject"])[:110] for x in rs if x["clear"] and not x["ok"])
        for k, v in why.most_common(8):
            print("   %5d  %s" % (v, k))


def cmd_templates(a):
    """data/calib/tool_templates.json from the clear tools of raw_usb (the other pictures stay unseen: they are the test)."""
    import time
    from .. import grasp as G
    from .. import ring_templates as RT
    GP = rule("old")
    truth = json.load(open(os.path.join(OUT, "truth.json")))
    got = {}
    for f in sorted(glob.glob(os.path.join(OUT, "masks_*.jsonl"))):
        for line in open(f, encoding="utf-8"):
            r = json.loads(line)
            if "raw_usb" not in r["picture"] or not ("_alone" in r["picture"] or "_apart" in r["picture"]):
                continue
            for i, d in enumerate(r["dets"]):
                name, m = d["name"], unpack(d)
                jpx, ppm, apx = geometry(r["picture"], m)
                if d["score"] < 0.6 or not free_and_whole(dict(r, name="scissors_small", det=d), m, ppm, "any"):
                    continue
                c, ax = axis_of(m)
                ys, xs = np.nonzero(m)
                P = np.stack([xs, ys], 1).astype(float) - c
                if name in RING:
                    t = truth["%s#%d" % (r["picture"], i)]["ring_dir"]
                    if t is None:
                        continue
                    ax = ax if ax @ np.array(t) < 0 else -ax
                elif ((P @ ax) > (np.ptp(P @ ax) / 2 + (P @ ax).min())).mean() > 0.5:
                    ax = -ax                                      # stick, tweezers, box: from the end with more tool in it
                b = np.array([-ax[1], ax[0]])
                s, t = P @ ax, P @ b
                x = {"L": np.ptp(s) / ppm, "w": RT.widths(s, t, ppm), "rings": None, "gap": None, "grasp": None}
                on = lambda uv: float(((np.asarray(uv, float) - c) @ ax - s.min()) / ppm)          # noqa: E731
                if name in RING:
                    img = cv2.imread(os.path.join(paths.DATA_DIR, r["picture"]))
                    hs = GP.find_holes(m, img, ppm) or []
                    ends = lambda h: ((np.argwhere(h["mask"])[:, ::-1] - c) @ ax - s.min()) / ppm           # noqa: E731
                    rings = [ends(h) for h in hs if h["kind"] == "ring" and h["area_mm2"] >= 80]
                    gaps = [ends(h) for h in hs if h["kind"] == "gap" and h["area_mm2"] >= 40]
                    if len(rings) == 2 and max(v.max() for v in rings) < 0.45 * x["L"]:
                        x["rings"] = max(v.max() for v in rings)
                        gaps = [v for v in gaps if v.min() > 0.7 * x["rings"] and v.min() < 0.45 * x["L"]]
                        x["gap"] = (min(v.min() for v in gaps), max(v.max() for v in gaps)) if gaps else None
                    if name != "scissors":
                        g = GP.select(name, m, img, jpx, ppm, axis_px=apx)
                        x["grasp"] = g["along_mm"] if g["ok"] else None
                if x["grasp"] is None and name in ("stick", "tweezers", "round box", "scissors"):
                    g = G.grasp_point(m, jpx, ppm)
                    x["grasp"] = None if g is None else on((g["u"], g["v"]))
                got.setdefault(name, []).append(x)
    tools = {}
    for name, xs in sorted(got.items()):
        L = float(np.median([x["L"] for x in xs]))
        xs = [x for x in xs if abs(x["L"] - L) <= 0.06 * L]
        pct = lambda v, p: round(float(np.percentile(v, p)), 1)                                   # noqa: E731
        rings, gaps, grasp = [x["rings"] for x in xs if x["rings"]], [x["gap"] for x in xs if x["gap"]], [x["grasp"] for x in xs if x["grasp"] is not None]
        t = {"length_mm": round(L, 1), "widths_mm": [round(float(v), 1) for v in np.median([x["w"] for x in xs], axis=0)],
             "ring_zone": [0.0, pct(rings, 100)] if rings else None, "gap_zone": None, "pivot_mm": round(L * 0.4, 1) if name in RING else round(L / 2, 1),
             "grasp_zone": [pct(grasp, 2), pct(grasp, 98)], "made_from": {"pictures": len(xs), "with_2_rings": len(rings), "with_gap": len(gaps)}}
        if len(gaps) >= 0.3 * max(1, len(rings)):
            t["gap_zone"] = [pct([g[0] for g in gaps], 5), pct([g[1] for g in gaps], 95)]
        if name in RING:                                          # clear of the rings and the V as grasp_point wants it, and not on the thin tip
            end = (t["gap_zone"] or t["ring_zone"])[1]
            t["grasp_zone"] = [round(end + GP.HOLE_CLEAR_MM + GP.PAD_WIDTH_MM / 2, 1), round(0.72 * L, 1)]
        tools[name] = t
    json.dump({"made": time.strftime("%Y-%m-%d"), "made_by": "python -m or_dashboard.tools.ring_end_report templates",
               "units": "mm from the handle / ring end (stick, tweezers, round box: from the end with more tool in it)", "tools": tools},
              open(RT.FILE, "w", encoding="utf-8"), indent=1)
    for k, v in tools.items():
        print(k, {a_: b_ for a_, b_ in v.items() if a_ != "widths_mm"}, "\n   ", v["widths_mm"])



def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("masks", "sheets", "templates", "study", "case", "ends", "chain", "summary"))
    ap.add_argument("--part", default="0/1")
    ap.add_argument("--rule", default="new")
    ap.add_argument("--lights", default="", help="only these of the light variants, with commas")
    a = ap.parse_args(argv)
    low_priority()
    globals()["cmd_" + a.what](a)


if __name__ == "__main__":
    main()
