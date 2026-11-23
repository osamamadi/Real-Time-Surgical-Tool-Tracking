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
        if len(s.get("polygon") or []) >= 3 and inside(s["polygon"], u, v):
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
