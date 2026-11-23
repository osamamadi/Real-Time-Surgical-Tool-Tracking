"""Eyes + SAM 3 on the same picture -> one table (standard library only).

Each Eyes detection (robot mm, drawn on the picture with the camera calibration H) is paired with the SAM 3 mask at
the same place:
    agree       same tool at the same place      -> counted, pose from Eyes (the only pose the arm may use)
    eyes_only   Eyes sees it, SAM does not       -> "Eyes only"
    sam_only    SAM sees it, Eyes does not       -> "SAM only" (pose from the mask, through H^-1: not validated)
    conflict    same place, different tool       -> "not sure" (never counted, never MISSING)
Same place = the Eyes point lies inside the SAM outline, or within MATCH_PX of its centroid.
Without a calibration there is no "place": tools are paired by type only (no conflicts can be seen).
"""
import math

from brain import Detection

from .calib import project

MATCH_PX = 70.0
VERDICT_WORD = {"agree": "Eyes + SAM", "eyes_only": "Eyes only", "sam_only": "SAM only", "conflict": "not sure"}


def invert(H):
    a, b, c = H[0]
    d, e, f = H[1]
    g, h, i = H[2]
    A, B, C = e * i - f * h, -(d * i - f * g), d * h - e * g
    det = a * A + b * B + c * C
    if abs(det) < 1e-12:
        raise ValueError("calibration cannot be inverted")
    inv = [[A, -(b * i - c * h), b * f - c * e],
           [B, a * i - c * g, -(a * f - c * d)],
           [C, -(a * h - b * g), a * e - b * d]]
    return [[v / det for v in row] for row in inv]


def inside(poly, u, v):
    n, c = len(poly), False
    for k in range(n):
        (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % n]
        if (y1 > v) != (y2 > v) and u < (x2 - x1) * (v - y1) / (y2 - y1) + x1:
            c = not c
    return c


def sam_type(s, kit):
    """The kit type of a SAM result, by tool NAME (the kit's own numbering), else the service's type."""
    return next((it["type"] for it in kit if it["name"] == s.get("tool")), s.get("type"))


def sam_detection(s, typ, Hinv, z, index=None):
    """A SAM mask -> a Detection in robot mm (centroid and main axis through H^-1). None without a calibration.
    index: its place in the SAM list (+100, never confused with an Eyes item number: HOVER only uses Eyes')."""
    if Hinv is None:
        return None
    u, v = s["centroid"]
    x, y = project(Hinv, u, v)
    a = math.radians(s.get("angle", 0.0))
    x2, y2 = project(Hinv, u + 20 * math.cos(a), v - 20 * math.sin(a))
    return Detection(typ, x, y, z, math.degrees(math.atan2(y2 - y, x2 - x)), reach="ok", index=index)


def fuse(eyes, sam, H, kit):
    """eyes: [Detection]; sam: [result tool dict]; H: mm -> px or None. -> rows (see module doc)."""
    E = [{"det": d, "px": project(H, d.x, d.y) if H else None} for d in eyes]
    S = [dict(s, ktype=sam_type(s, kit)) for s in sam]
    used_e, used_s, rows = set(), set(), []

    def near(e, s):
        if e["px"] is None:
            return None
        u, v = e["px"]
        d = math.hypot(u - s["centroid"][0], v - s["centroid"][1])
        if any(len(pg) >= 3 and inside(pg, u, v) for pg in (s.get("polygons") or [s.get("polygon") or []])):
            return min(d, MATCH_PX - 1e-6) * 0.5          # inside the outline: always a match, preferred
        return d if d < MATCH_PX else None

    for same in (True, False):                            # same-type pairs first, then the conflicts
        pairs = []
        for i, e in enumerate(E):
            for j, s in enumerate(S):
                if i in used_e or j in used_s or (e["det"].type == s["ktype"]) != same:
                    continue
                if H is None:
                    d = 0.0 if same else None             # no calibration: pair by type only
                else:
                    d = near(e, s)
                if d is not None:
                    pairs.append((d, -s["score"], i, j))
        for d, _, i, j in sorted(pairs):
            if i in used_e or j in used_s:
                continue
            used_e.add(i)
            used_s.add(j)
            rows.append({"type": E[i]["det"].type, "eyes": E[i]["det"], "eyes_px": E[i]["px"], "sam": S[j],
                         "verdict": "agree" if same else "conflict"})
    for i, e in enumerate(E):
        if i not in used_e:
            rows.append({"type": e["det"].type, "eyes": e["det"], "eyes_px": e["px"], "sam": None,
                         "verdict": "eyes_only"})
    for j, s in enumerate(S):
        if j not in used_s:
            rows.append({"type": s["ktype"], "eyes": None, "eyes_px": None, "sam": s, "verdict": "sam_only"})
    return rows


def counted(rows, view, Hinv, z_of):
    """What the counter gets: (detections, [(detection, why)] that are 'not sure').
    view 'sam': SAM masks only. view 'both': agree -> Eyes pose; eyes_only -> Eyes; sam_only -> the mask;
    conflict -> both tools 'not sure'."""
    dets, unsure = [], []
    for k, r in enumerate(rows):
        s = r["sam"]
        sd = sam_detection(s, r["type"] if r["verdict"] != "conflict" else s["ktype"], Hinv,
                           z_of(s["ktype"]), 100 + k) if s else None
        if view == "sam":
            if sd is not None:
                dets.append(sd)
            continue
        if r["verdict"] in ("agree", "eyes_only"):
            dets.append(r["eyes"])
        elif r["verdict"] == "sam_only":
            if sd is not None:
                dets.append(sd)
        else:
            why = "Eyes says type %d, SAM says %s" % (r["eyes"].type, s.get("tool"))
            unsure.append((r["eyes"], why))
            if sd is not None:
                unsure.append((sd, why))
    return dets, unsure


def who_sees_what(kit, rows, states):
    """One row per kit tool: Eyes yes/no | SAM score or None | final word."""
    out = []
    for it in kit:
        t = it["type"]
        mine = [r for r in rows if r["type"] == t or (r["verdict"] == "conflict" and r["sam"]["ktype"] == t)]
        mine.sort(key=lambda r: ("agree", "eyes_only", "sam_only", "conflict").index(r["verdict"]))
        for k in range(it["count"]):
            r = mine[k] if k < len(mine) else None
            eyes = bool(r and r["eyes"] is not None and r["eyes"].type == t)
            sam = r["sam"]["score"] if r and r["sam"] is not None and r["sam"]["ktype"] == t else None
            if r is None:
                final = "not seen"
            else:
                final = VERDICT_WORD[r["verdict"]]
            out.append({"name": it["name"] + ("" if it["count"] == 1 else " %d" % (k + 1)), "type": it["type"],
                        "eyes": eyes, "sam": sam, "final": final, "verdict": r["verdict"] if r else "none",
                        "state": states.get((it["type"], k))})
    return out


# ------------------------------------------------------------------------------------------------ one-shot pose
def yaw_to_rotvec(yaw_deg):
    """Eyes' tool-down orientation for a yaw: a half turn about a horizontal axis at yaw/2 (UR rotation vector).
    Inverse of brain.geometry.rotvec_to_yaw_deg for these poses."""
    h = math.radians(yaw_deg) / 2.0
    return math.pi * math.cos(h), math.pi * math.sin(h), 0.0


def angle_diff(a, b, period=360.0):
    d = (a - b) % period
    return min(d, period - d)


def sam_poses(tools, on_top, kit, Hinv, spec_of, z_of):
    """Per SAM tool: x, y (mask centroid through H^-1), z (resting height + the tools under it), Rx Ry Rz (Eyes'
    tool-down rotation vector for the yaw), yaw (mask axis through H^-1, minus the tool's axis offset, so it is in
    Eyes' own convention). None without a calibration."""
    if Hinv is None:
        return None
    out = []
    for i, s in enumerate(tools):
        typ = sam_type(s, kit)
        spec = spec_of(typ)
        u, v = s["centroid"]
        x, y = project(Hinv, u, v)
        yaw = None
        if s.get("axis") is not None and spec.kind != "round":
            a = math.radians(s["axis"])
            x2, y2 = project(Hinv, u + 20 * math.cos(a), v - 20 * math.sin(a))
            yaw = (math.degrees(math.atan2(y2 - y, x2 - x)) - spec.axis_deg) % 360.0
        mine = [r for r in on_top if (r["top_i"] == i if "top_i" in r else r["top"] == s["tool"])]
        under = [r["under"] for r in mine]
        z = z_of(typ) + sum(spec_of(sam_type({"tool": n}, kit)).thickness for n in under)
        rx, ry, rz = yaw_to_rotvec(yaw if yaw is not None else 0.0)
        out.append({"name": s["tool"], "type": typ, "score": s["score"], "x": round(x, 1), "y": round(y, 1),
                    "z": round(z, 1), "rx": round(rx, 3), "ry": round(ry, 3), "rz": round(rz, 3),
                    "yaw": round(yaw, 1) if yaw is not None else None, "directed": bool(s.get("directed")),
                    "under": under, "pieces": s.get("pieces", 1), "symmetry": spec.symmetry, "i": i,
                    "unsure_class": bool(s.get("unsure_class")), "scores": s.get("scores")})
    return out


def accuracy(rows, poses, on_top):
    """Tools Eyes and SAM both see ALONE (not on / under another tool): SAM minus Eyes, mm and degrees."""
    if not poses:
        return []
    if on_top and all("top_i" in t for t in on_top):
        busy = {t["top_i"] for t in on_top} | {t["under_i"] for t in on_top}
        is_busy = lambda p: p["i"] in busy                                       # noqa: E731
    else:
        names = {t["top"] for t in on_top} | {t["under"] for t in on_top}
        is_busy = lambda p: p["name"] in names                                   # noqa: E731
    out = []
    for r in rows:
        if r["verdict"] != "agree":
            continue
        p = next((q for q in poses if q["x"] is not None and q["name"] == r["sam"]["tool"]
                  and abs(q["score"] - r["sam"]["score"]) < 1e-9 and q["type"] == r["type"]), None)
        if p is None or is_busy(p):
            continue
        if p is None:
            continue
        e = r["eyes"]
        dx, dy = p["x"] - e.x, p["y"] - e.y
        if p["yaw"] is None:
            dd, period = None, None
        else:
            period = 360.0 if p["directed"] and p["symmetry"] >= 360 else 180.0
            dd = round(angle_diff(p["yaw"], e.yaw, period), 1)
        out.append({"name": p["name"], "eyes_x": round(e.x, 1), "eyes_y": round(e.y, 1), "eyes_yaw": round(e.yaw, 1),
                    "sam_x": p["x"], "sam_y": p["y"], "sam_yaw": p["yaw"], "dx": round(dx, 1), "dy": round(dy, 1),
                    "d_mm": round(math.hypot(dx, dy), 1), "d_deg": dd, "score": p["score"], "period": period,
                    "type": p["type"]})
    return out


def limit_to_area(tools, on_top, area_px, min_share=0.5):
    """Only SAM masks mostly inside the area (picture px polygon) count. Returns (tools, on_top, n dropped);
    on_top indices are renumbered to the kept list."""
    if not area_px:
        return tools, on_top, 0
    keep = []
    for s in tools:
        pts = [p for pg in (s.get("polygons") or [s.get("polygon") or []]) for p in pg]
        share = sum(1 for u, v in pts if inside(area_px, u, v)) / len(pts) if pts else 0.0
        keep.append(share >= min_share)
    new_i = {}
    for i, k in enumerate(keep):
        if k:
            new_i[i] = len(new_i)
    kept = [s for s, k in zip(tools, keep) if k]
    tops = []
    for t in on_top:
        if "top_i" in t:
            if t["top_i"] in new_i and t["under_i"] in new_i:
                tops.append(dict(t, top_i=new_i[t["top_i"]], under_i=new_i[t["under_i"]]))
        elif any(s["tool"] == t["top"] for s in kept) and any(s["tool"] == t["under"] for s in kept):
            tops.append(t)
    return kept, tops, len(tools) - len(kept)
