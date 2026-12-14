"""/collect planning for 9 tools (standard library only): the tool registry, the coverage counters, the balanced card
sampler, the layouts that FIT in the crop, and the feasibility study ("can this category fit?").

Tools 1-3 keep their names, Eyes numbers and YOLO ids (stick 0, scissors 1, round box 2). New YOLO ids 3..8; the Eyes /
tools.json number is always yolo + 1.

Coverage = counted from EVERY scene.json under dataset/raw/<day>/ (all days: collecting resumes across days). Scenes of the
old 3-tool format (card top / under / relation) are counted too.

A card = a category + a random SUBSET of tools + the layers + the relations (on / through / touching) + the dressing face
+ the background (normal tray / dark matte sheet). The sampler always picks the candidate that fills the biggest gap
(per tool: seen / on top / under / alone; per pair: overlaps), and a candidate is only used if its layout FITS in the work
area (the crop) with the footprints measured in step 0 (collect_profile.py).
"""
import itertools
import math
import os
import json
import random
import time

# ------------------------------------------------------------------------------------------------ the tools
# key: yolo id, label (card words), ring (finger rings: a stick can go through them), round, default footprint in camera
# px (length x width; only until step 0 has measured the real one), rolls, faces, low = low contrast expected (white).
TOOLS = {
    "stick":             dict(yolo=0, label="stick", ring=False, round=False, L=218, W=12),
    "scissors":          dict(yolo=1, label="scissors", ring=True, round=False, L=203, W=60, rxy=(-0.36, 0.085)),
    "round box":         dict(yolo=2, label="round box", ring=False, round=True, L=80, W=80),
    "scissors_large":    dict(yolo=3, label="large scissors", ring=True, round=False, L=290, W=90, rxy=(-0.36, 0.10)),
    "scissors_small":    dict(yolo=4, label="small scissors", ring=True, round=False, L=150, W=40, rxy=(-0.36, 0.055)),
    "tweezers":          dict(yolo=5, label="tweezers", ring=False, round=False, L=190, W=24),
    "gauze_ball":        dict(yolo=6, label="gauze ball", ring=False, round=True, L=55, W=55, rolls=True, low=True),
    "dressing_pack":     dict(yolo=7, label="wrapped dressing", ring=False, round=False, L=160, W=100, faces=("A", "B"),
                              low=True),
    "sterile_wrap_blue": dict(yolo=8, label="blue sterile wrap", ring=False, round=False, L=230, W=170),
}
for _k, _t in TOOLS.items():
    _t.setdefault("rolls", False)
    _t.setdefault("faces", ())
    _t.setdefault("low", False)
    _t["type"] = _t["yolo"] + 1                      # Eyes camera number / tools.json id
ORDER = list(TOOLS)
RING_TOOLS = [k for k, t in TOOLS.items() if t["ring"]]
TYPES = {k: t["type"] for k, t in TOOLS.items()}
FACES = ("A", "B")

CATEGORIES = [   # key, label, default minimum scenes (the tool targets decide the real total), tools per card (min, max)
    ("apart", "All apart", 20, (2, 5)),
    ("touching", "Touching", 20, (2, 4)),
    ("on_top", "On top", 24, (2, 3)),
    ("stacked", "Stacked (3 levels)", 16, (3, 4)),
    ("through", "Through a ring", 8, (2, 3)),
    ("clutter", "Cluttered", 20, (5, 6)),
    ("alone", "One alone", 0, (1, 1)),               # its target = the per-tool "alone" targets
    ("empty", "Empty tray", 0, (0, 0)),
]
MULTI = ("apart", "touching", "on_top", "stacked", "through", "clutter")
CAT_LABEL = {k: lab for k, lab, _, _ in CATEGORIES}
CAT_LABEL["step0"] = "Step 0"
DEFAULT_TARGETS = {"seen": 60, "top": 12, "under": 12, "alone": 6, "empty": 5}
CAT_MIN = {k: m for k, _, m, _ in CATEGORIES if k in MULTI}
SIZE = {k: s for k, _, _, s in CATEGORIES}
RELATION_WORD = {"on_top": "on", "through": "through", "touching": "touching", "apart": "apart", "alone": "alone",
                 "empty": "empty", "stacked": "stacked", "clutter": "cluttered", "step0": "alone"}
SCENE_WORD = {"on": "overlap", "through": "overlap", "stacked": "overlap", "cluttered": "overlap",
              "touching": "touching", "apart": "apart", "alone": "apart", "empty": "apart"}
CLEARANCE = 14.0         # px kept free between tools that must be apart
WORK_MARGIN = 18         # px: the work area is the crop minus this on every side
LOW_LEVELS = ("low", "very_low")
YIELD = 0.0005           # s: the planning loops sleep a little so a robot look in the main thread is never starved


def label(k):
    return TOOLS[k]["label"] if k in TOOLS else k


def sep(card_tools):
    return ", ".join(label(t) for t in card_tools)


# ------------------------------------------------------------------------------------------------ card rules
def can_top(a, b):
    """May tool `a` lie ON TOP of tool `b` (a physically stable arrangement)?"""
    if a == b:
        return False
    if a == "gauze_ball":                              # a ball only rests on something flat
        return b in ("dressing_pack", "sterile_wrap_blue")
    if b == "gauze_ball":                              # only a flat thing over the ball (or the wrap draped over it)
        return a in ("dressing_pack", "sterile_wrap_blue")
    return True


def check_card(card):
    """"" if the card is acceptable, else the reason. Two items of the same kind are always refused."""
    tools = list(card.get("tools", []))
    if len(set(tools)) != len(tools):
        dup = sorted({t for t in tools if tools.count(t) > 1})
        return "two items of the same kind (%s): never on one card" % ", ".join(dup)
    for t in tools:
        if t not in TOOLS:
            return "unknown tool %r" % (t,)
    if card.get("category") not in ("step0",) and len(tools) != len(card.get("sketch", tools)):
        return "the sketch does not show the same tools as the card"
    for r in card.get("relations", []):
        if r["a"] not in tools or r["b"] not in tools or r["a"] == r["b"]:
            return "a relation names a tool that is not on the card"
        if r["kind"] in ("on", "through") and not can_top(r["a"], r["b"]):
            return "%s cannot lie on %s" % (r["a"], r["b"])
        if r["kind"] == "through" and not TOOLS[r["b"]]["ring"]:
            return "%s has no ring" % r["b"]
        if r["a"] == "sterile_wrap_blue" and r["kind"] == "on":
            if sum(1 for q in card["relations"] if q["a"] == "sterile_wrap_blue" and q["kind"] == "on") > 1:
                return "the blue wrap may lie on ONE tool only"
    for t, f in (card.get("faces") or {}).items():
        if t not in tools or f not in FACES or t != "dressing_pack":
            return "a face is only for the wrapped dressing"
    if "dressing_pack" in tools and "dressing_pack" not in (card.get("faces") or {}):
        return "the wrapped dressing needs a face (A or B)"
    return ""


# ------------------------------------------------------------------------------------------------ coverage
class Coverage:
    """The counters the sampler fills and the page shows. Built from scene.json files of ALL days."""

    def __init__(self):
        self.scenes = 0
        self.seen = dict.fromkeys(ORDER, 0)
        self.top = dict.fromkeys(ORDER, 0)
        self.under = dict.fromkeys(ORDER, 0)
        self.alone = dict.fromkeys(ORDER, 0)
        self.alone_face = {f: 0 for f in FACES}
        self.face_seen = {f: 0 for f in FACES}
        self.empty = 0
        self.bg = {k: {"light": 0, "dark": 0} for k in ORDER}
        self.pairs = {frozenset(p): [0, 0] for p in itertools.combinations(ORDER, 2)}    # [overlap, touching]
        self.cats = {k: 0 for k, _, _, _ in CATEGORIES}

    def copy(self):
        c = Coverage()
        c.scenes = self.scenes
        for n in ("seen", "top", "under", "alone", "alone_face", "face_seen"):
            getattr(c, n).update(getattr(self, n))
        c.empty = self.empty
        c.bg = {k: dict(v) for k, v in self.bg.items()}
        c.pairs = {k: list(v) for k, v in self.pairs.items()}
        c.cats = dict(self.cats)
        return c

    # -- one scene
    def add_scene(self, scene):
        """scene = a scene.json (new format with truth.relations, or the old 3-tool card format)."""
        cat = scene.get("category")
        card = scene.get("card") or {}
        truth = scene.get("truth") or {}
        tools = [t["tool"] for t in truth.get("on_tray", [])] if truth.get("on_tray") is not None else \
            list(card.get("tools", []))
        tools = [t for t in tools if t in TOOLS]
        if cat == "step0":
            if not tools:                              # an empty reference picture is an empty tray too
                self.empty += 1
            return
        self.scenes += 1
        if cat in self.cats:
            self.cats[cat] += 1
        if not tools:
            self.empty += 1
            return
        rels = truth.get("relations")
        if rels is None:                               # the old card format
            rels = []
            if card.get("top") and card.get("under") and card["top"] in TOOLS and card["under"] in TOOLS:
                rels.append({"a": card["top"], "b": card["under"],
                             "kind": "through" if card.get("relation") == "through" else "on"})
            elif card.get("relation") == "touching" and len(tools) >= 2:
                rels.append({"a": tools[0], "b": tools[1], "kind": "touching"})
        bg = truth.get("background", "light")
        face = (truth.get("faces") or {}).get("dressing_pack")
        for t in tools:
            self.seen[t] += 1
            self.bg[t][bg if bg in ("light", "dark") else "light"] += 1
        if "dressing_pack" in tools and face in FACES:
            self.face_seen[face] += 1
        if cat == "alone" or len(tools) == 1:
            self.alone[tools[0]] += 1
            if tools[0] == "dressing_pack" and face in FACES:
                self.alone_face[face] += 1
        tops, unders = set(), set()
        for r in rels:
            a, b = r.get("a"), r.get("b")
            if a not in TOOLS or b not in TOOLS:
                continue
            key = frozenset((a, b))
            if r.get("kind") in ("on", "through"):
                tops.add(a)
                unders.add(b)
                self.pairs[key][0] += 1
            else:
                self.pairs[key][1] += 1
        for t in tops:
            self.top[t] += 1
        for t in unders:
            self.under[t] += 1

    @classmethod
    def scan(cls, root):
        c = cls()
        if not os.path.isdir(root):
            return c
        for day in sorted(os.listdir(root)):
            dd = os.path.join(root, day)
            if not os.path.isdir(dd):
                continue
            for d in sorted(os.listdir(dd)):
                p = os.path.join(dd, d, "scene.json")
                if d.startswith("scene_") and os.path.isfile(p):
                    try:
                        with open(p, "r", encoding="utf-8") as f:
                            c.add_scene(json.load(f))
                    except (OSError, ValueError):
                        continue
        return c

    # -- needs (what is still missing)
    def need_alone(self, targets):
        """[(tool, face or None, missing)]"""
        out = []
        for t in ORDER:
            if TOOLS[t]["faces"]:
                for f in FACES:
                    m = targets["alone"] - self.alone_face[f]
                    if m > 0:
                        out.append((t, f, m))
            else:
                m = targets["alone"] - self.alone[t]
                if m > 0:
                    out.append((t, None, m))
        return out

    def gaps(self, targets):
        return {"seen": {t: max(0, targets["seen"] - self.seen[t]) for t in ORDER},
                "top": {t: max(0, targets["top"] - self.top[t]) for t in ORDER},
                "under": {t: max(0, targets["under"] - self.under[t]) for t in ORDER}}

    def multi_needs(self, targets):
        g = self.gaps(targets)
        return sum(sum(v.values()) for v in g.values())

    def done(self, targets, cat_min):
        if self.multi_needs(targets) or self.need_alone(targets) or self.empty < targets["empty"]:
            return False
        return all(self.cats[k] >= cat_min.get(k, 0) for k in MULTI)

    def snapshot(self, targets):
        return {
            "tools": [{"key": t, "label": TOOLS[t]["label"], "yolo": TOOLS[t]["yolo"], "seen": self.seen[t],
                       "top": self.top[t], "under": self.under[t], "alone": self.alone[t],
                       "alone_faces": dict(self.alone_face) if TOOLS[t]["faces"] else None,
                       "dark": self.bg[t]["dark"], "light": self.bg[t]["light"]} for t in ORDER],
            "pairs": [[(self.pairs[frozenset((a, b))][0] if a != b else None) for b in ORDER] for a in ORDER],
            "faces": dict(self.face_seen), "empty": self.empty, "scenes": self.scenes, "cats": dict(self.cats)}


# ------------------------------------------------------------------------------------------------ geometry
def rot(x, y, ang):
    """SVG convention: the tool is drawn with translate(u v) rotate(-ang): angle = degrees counter-clockwise, +x = tip."""
    a = math.radians(ang)
    c, s = math.cos(a), math.sin(a)
    return x * c + y * s, -x * s + y * c


def hull_poly(key, prof=None, face=None):
    """The outline used for fitting, in the tool frame (+x = tip): a convex polygon from step 0, else the default."""
    t = TOOLS[key]
    if prof:
        e = prof.entry(key, face)
        if e and e.get("hull"):
            return [tuple(p) for p in e["hull"]]
    L, W = footprint(key, prof, face)
    if t["round"]:
        r = L / 2.0
        return [(r * math.cos(2 * math.pi * i / 16), r * math.sin(2 * math.pi * i / 16)) for i in range(16)]
    return [(-L / 2, -W / 2), (L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2)]


def footprint(key, prof=None, face=None):
    """(length, width) in camera px: measured in step 0 (the bigger face for the dressing) or the default."""
    t = TOOLS[key]
    if prof:
        faces = [face] if face else (list(t["faces"]) or [None])
        es = [prof.entry(key, f) for f in faces]
        es = [e for e in es if e and e.get("length")]
        if es:
            return max(e["length"] for e in es), max(e["width"] for e in es)
    return float(t["L"]), float(t["W"])


def place(poly, u, v, ang):
    pts = []
    for x, y in poly:
        a, b = rot(x, y, ang)
        pts.append((u + a, v + b))
    return pts


def area_of(poly):
    s = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


def _axes(poly):
    out = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy) or 1.0
        out.append((-dy / L, dx / L))
    return out


def sat_gap(P, Q):
    """Largest gap along the edge normals of two convex polygons: > 0 = apart by at least that (a lower bound of the
    distance), < 0 = they overlap (-depth)."""
    best = -1e9
    for ax, ay in _axes(P) + _axes(Q):
        p = [x * ax + y * ay for x, y in P]
        q = [x * ax + y * ay for x, y in Q]
        best = max(best, max(min(q) - max(p), min(p) - max(q)))
    return best


def inside_convex(pt, poly):
    x, y = pt
    sign = 0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        c = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
        if abs(c) < 1e-9:
            continue
        s = 1 if c > 0 else -1
        if sign == 0:
            sign = s
        elif s != sign:
            return False
    return True


def covered_frac(small, big, n=7):
    """The share of `small` (a polygon) that lies inside `big` (grid sampling)."""
    xs = [p[0] for p in small]
    ys = [p[1] for p in small]
    hit = tot = 0
    for i in range(n):
        for j in range(n):
            pt = (min(xs) + (max(xs) - min(xs)) * (i + 0.5) / n, min(ys) + (max(ys) - min(ys)) * (j + 0.5) / n)
            if inside_convex(pt, small):
                tot += 1
                hit += inside_convex(pt, big)
    return hit / tot if tot else 0.0


# ------------------------------------------------------------------------------------------------ layouts
class Spec:
    """What the sampler decided (before any position is chosen)."""

    def __init__(self, category, tools, relations=None, faces=None, background="light", step0=None):
        self.category, self.tools = category, list(tools)
        self.relations = list(relations or [])           # [{"a","b","kind"}]  a on / through b ; touching: a-b
        self.faces = dict(faces or {})
        self.background = background
        self.step0 = step0

    def layers(self):
        """tool -> level (0 = on the tray; an 'on' / 'through' tool is one above what it lies on)."""
        lv = dict.fromkeys(self.tools, 0)
        for _ in range(len(self.tools)):
            for r in self.relations:
                if r["kind"] in ("on", "through"):
                    lv[r["a"]] = max(lv[r["a"]], lv[r["b"]] + 1)
        return lv

    def tops_unders(self):
        tops = {r["a"] for r in self.relations if r["kind"] in ("on", "through")}
        unders = {r["b"] for r in self.relations if r["kind"] in ("on", "through")}
        return tops, unders


def _rand_ang(rng):
    return rng.choice((0.0, 45.0, 90.0, 135.0)) + rng.uniform(-14, 14)


def _poly_in(poly, area, slack=0.0):
    u0, v0, u1, v1 = area
    return all(u0 - slack <= x <= u1 + slack and v0 - slack <= y <= v1 + slack for x, y in poly)


def _ring_points(key, L, ang, u, v):
    fx, fy = TOOLS[key]["rxy"]
    pts = []
    for s in (-1, 1):
        dx, dy = rot(fx * L, s * fy * L, ang)
        pts.append((u + dx, v + dy))
    return pts


def layout(spec, area, prof=None, rng=None, tries=30, inner=20, deadline=None):
    """[{"tool","u","v","angle","layer","face"?}] in camera-picture pixels, or None when the card does not FIT in `area`
    (the crop). Positions follow the relations: apart = at least CLEARANCE free, touching = hulls 0-4 px apart, on / through =
    the top tool covers 25-90 % of the smaller one (through: its middle in a finger ring)."""
    rng = rng or random.Random()
    tools = spec.tools
    if not tools:
        return []
    face = spec.faces.get("dressing_pack")
    polys0 = {t: hull_poly(t, prof, face if t == "dressing_pack" else None) for t in tools}
    foot = {t: footprint(t, prof, face if t == "dressing_pack" else None) for t in tools}
    aw, ah = area[2] - area[0], area[3] - area[1]
    lv = spec.layers()
    if sum(area_of(polys0[t]) * (0.5 if lv[t] else 1.0) for t in tools) * 1.25 > aw * ah:    # cheap: cannot lie side by side
        return None
    # order: relation graph, anchors first (tools nothing else lies on / that lie on nothing)
    rel_of = {t: [] for t in tools}
    for r in spec.relations:
        rel_of[r["a"]].append(r)
        rel_of[r["b"]].append(r)
    groups, seen = [], set()
    for t in tools:
        if t in seen:
            continue
        comp, stack = [], [t]
        while stack:
            x = stack.pop()
            if x in seen:
                continue
            seen.add(x)
            comp.append(x)
            for r in rel_of[x]:
                stack.append(r["a"] if r["b"] == x else r["b"])
        groups.append(comp)
    groups.sort(key=lambda g: -sum(area_of(polys0[t]) for t in g))
    for _ in range(tries):
        time.sleep(YIELD)
        if deadline is not None and time.monotonic() > deadline:
            return None                                      # out of time: this card is not used
        placed = {}
        ok = True
        for g in groups:
            res = _place_group(g, spec, polys0, foot, lv, area, rng, placed, inner)
            if res is None:
                ok = False
                break
            placed.update(res)
        if ok and _verify(placed, spec, polys0, area):
            out = []
            for t in tools:
                p = placed[t]
                item = {"tool": t, "u": round(p["u"], 1), "v": round(p["v"], 1), "angle": round(p["ang"] % 360.0, 1),
                        "layer": lv[t]}
                if t == "dressing_pack":
                    item["face"] = face
                out.append(item)
            return out
    return None


def _poly_of(placed_t, polys0, t):
    return place(polys0[t], placed_t["u"], placed_t["v"], placed_t["ang"])


def _place_group(g, spec, polys0, foot, lv, area, rng, placed, inner=20):
    """Place one connected group of tools (a single tool is a group of one). {tool: {u, v, ang}} or None."""
    order = sorted(g, key=lambda t: (lv[t], -area_of(polys0[t])))
    res = {}
    for t in order:
        rels = [r for r in spec.relations if t in (r["a"], r["b"]) and (r["b"] if r["a"] == t else r["a"]) in res]
        done = False
        for _ in range(inner):
            if not rels:
                cand = {"u": rng.uniform(area[0] + 40, area[2] - 40), "v": rng.uniform(area[1] + 30, area[3] - 30),
                        "ang": _rand_ang(rng)}
            else:
                r = rels[0]
                o = r["b"] if r["a"] == t else r["a"]
                cand = _relative(t, o, r, res[o], polys0, foot, rng)
                if cand is None:
                    continue
            pt = place(polys0[t], cand["u"], cand["v"], cand["ang"])
            if not _poly_in(pt, area):
                continue
            good = True
            for r in rels:                               # every relation to a tool already placed
                o = r["b"] if r["a"] == t else r["a"]
                if not _rel_ok(r, t, pt, place(polys0[o], res[o]["u"], res[o]["v"], res[o]["ang"]), polys0, foot):
                    good = False
                    break
            if not good:
                continue
            for o in list(res) + list(placed):           # everyone else: kept clear (stack members may overlap)
                if any((r["a"] == o or r["b"] == o) for r in rels):
                    continue
                q = res.get(o) or placed[o]
                po = place(polys0[o], q["u"], q["v"], q["ang"])
                if lv[t] != lv.get(o, 0) and o in res and _stacked_pair(spec, t, o):
                    continue
                if sat_gap(pt, po) < (CLEARANCE if o not in res else 3.0):
                    good = False
                    break
            if good:
                res[t] = cand
                done = True
                break
        if not done:
            return None
    return res


def _stacked_pair(spec, a, b):
    """a and b are in one stack (levels differ and a chain of on / through links joins them)."""
    links = {}
    for r in spec.relations:
        if r["kind"] in ("on", "through"):
            links.setdefault(r["a"], set()).add(r["b"])
            links.setdefault(r["b"], set()).add(r["a"])
    seen, st = set(), [a]
    while st:
        x = st.pop()
        if x == b:
            return True
        if x in seen:
            continue
        seen.add(x)
        st.extend(links.get(x, ()))
    return False


def _relative(t, o, r, po, polys0, foot, rng):
    """A candidate position of tool t from the relation r to the placed tool o (po = {u, v, ang})."""
    if r["kind"] == "on":                                  # t on o, or o on t: the top's middle lands within reach of the other
        R = (_circum(polys0[o]) + _circum(polys0[t])) * 0.85
        d = rng.uniform(0, 2 * math.pi)
        rr = R * math.sqrt(rng.random())
        return {"u": po["u"] + rr * math.cos(d), "v": po["v"] + rr * math.sin(d),
                "ang": po["ang"] + rng.choice((-1, 1)) * rng.uniform(35, 90)}
    if r["kind"] == "through":
        if r["a"] == t:                                   # t goes through a ring of o
            L = foot[o][0]
            rp = _ring_points(o, L, po["ang"], po["u"], po["v"])
            ru, rv = rng.choice(rp)
            return {"u": ru + rng.uniform(-3, 3), "v": rv + rng.uniform(-3, 3),
                    "ang": po["ang"] + rng.choice((-1, 1)) * rng.uniform(55, 85)}
        return None                                       # the ring tool is always placed first
    # touching: slide t towards o from a random direction until the hulls just touch (bisection on the distance)
    ang = po["ang"] + rng.uniform(-70, 70)
    d = rng.uniform(0, 2 * math.pi)
    dx, dy = math.cos(d), math.sin(d)
    far = (foot[t][0] + foot[o][0]) / 2.0 + 20
    Po = place(polys0[o], po["u"], po["v"], po["ang"])

    def gap(s_):
        return sat_gap(place(polys0[t], po["u"] + dx * s_, po["v"] + dy * s_, ang), Po)
    if gap(far) <= 0.5:                                       # even far away it overlaps / touches: not this direction
        return None
    lo, hi = 0.0, far                                         # gap(lo) < 0.5 <= gap(hi) (t at o's middle overlaps it)
    if gap(lo) >= 0.5:
        return None
    for _ in range(14):
        mid = (lo + hi) / 2.0
        if gap(mid) >= 0.5:
            hi = mid
        else:
            lo = mid
    return {"u": po["u"] + dx * hi, "v": po["v"] + dy * hi, "ang": ang}


def _circum(poly):
    return max(math.hypot(x, y) for x, y in poly)


def _random_inside(poly, rng):
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    for _ in range(30):
        pt = (rng.uniform(min(xs), max(xs)), rng.uniform(min(ys), max(ys)))
        if inside_convex(pt, poly):
            cu = sum(xs) / len(xs)
            cv = sum(ys) / len(ys)
            return (pt[0] + cu) / 2.0, (pt[1] + cv) / 2.0       # pulled a little to the middle
    return sum(xs) / len(xs), sum(ys) / len(ys)


def _rel_ok(r, t, pt, po, polys0, foot):
    if r["kind"] == "touching":
        g = sat_gap(pt, po)
        return -0.1 <= g <= 4.0
    a_is_t = r["a"] == t
    top_p, under_p = (pt, po) if a_is_t else (po, pt)
    if r["kind"] == "through":
        return sat_gap(top_p, under_p) < 0                       # crosses the ring tool
    on_it = covered_frac(top_p, under_p)                         # how much of the top lies on the other tool
    hidden = covered_frac(under_p, top_p)                        # how much of the under tool the top hides
    if area_of(top_p) <= 0.8 * area_of(under_p):                 # a small tool on a big one: it may sit fully on it
        return on_it >= 0.55 and hidden <= 0.85
    return 0.2 <= hidden <= 0.85                                 # a big / similar top: covers part, leaves the rest visible


def _verify(placed, spec, polys0, area):
    for t, p in placed.items():
        if not _poly_in(place(polys0[t], p["u"], p["v"], p["ang"]), area):
            return False
    return True


# ------------------------------------------------------------------------------------------------ the sampler
def _eligible_tops(under):
    return [t for t in ORDER if can_top(t, under)]


def _chain3(rng, pool):
    """Three tools bottom, middle, top where each lies on the one below. The blue wrap is never the top of a 3-stack."""
    for _ in range(40):
        a, b, c = rng.sample(pool, 3)
        if can_top(b, a) and can_top(c, b) and c != "sterile_wrap_blue":
            return [a, b, c]
    return None


def make_spec(category, rng, pool=None, size=None):
    """A random card structure of this category (no positions yet), or None. `pool` = the tools allowed."""
    pool = list(pool or ORDER)
    lo, hi = SIZE[category]
    k = size if size else rng.randint(lo, hi)
    k = max(lo, min(hi, k, len(pool)))
    if category == "empty":
        return Spec("empty", [])
    if category == "alone":
        return Spec("alone", [rng.choice(pool)])
    if len(pool) < k:
        return None
    rel = []
    if category == "apart":
        tools = rng.sample(pool, k)
    elif category == "touching":
        tools = rng.sample(pool, k)
        rel.append({"a": tools[0], "b": tools[1], "kind": "touching"})
        if k >= 4 and rng.random() < 0.35:
            rel.append({"a": tools[2], "b": tools[3], "kind": "touching"})
    elif category == "on_top":
        for _ in range(40):
            tools = rng.sample(pool, k)
            if can_top(tools[0], tools[1]):
                rel.append({"a": tools[0], "b": tools[1], "kind": "on"})      # tools[0] on top of tools[1]
                break
        else:
            return None
    elif category == "stacked":
        ch = _chain3(rng, pool)
        if not ch:
            return None
        rest = [t for t in pool if t not in ch]
        tools = ch + rng.sample(rest, k - 3)
        rel = [{"a": ch[1], "b": ch[0], "kind": "on"}, {"a": ch[2], "b": ch[1], "kind": "on"}]
    elif category == "through":
        rings = [t for t in pool if TOOLS[t]["ring"]]
        if not rings:
            return None
        ring = rng.choice(rings)
        others = [t for t in pool if t != ring and t in ("stick", "tweezers") or (t != ring and TOOLS[t]["ring"])]
        if not others:
            return None
        thr = rng.choice(others)
        rest = [t for t in pool if t not in (ring, thr)]
        tools = [thr, ring] + rng.sample(rest, k - 2)
        rel = [{"a": thr, "b": ring, "kind": "through"}]
    elif category == "clutter":
        ch = _chain3(rng, pool)
        if not ch:
            return None
        rest = [t for t in pool if t not in ch]
        extra = rng.sample(rest, k - 3)
        tools = ch + extra
        rel = [{"a": ch[1], "b": ch[0], "kind": "on"}, {"a": ch[2], "b": ch[1], "kind": "on"}]
        placed = list(ch)
        for t in extra:                                    # many contacts: most of the others touch something
            if rng.random() < 0.75:
                o = rng.choice(placed)
                rings = TOOLS[o]["ring"] and t in ("stick", "tweezers") and rng.random() < 0.4
                if rings:
                    rel.append({"a": t, "b": o, "kind": "through"})
                elif TOOLS[t]["ring"] and o in ("stick", "tweezers") and rng.random() < 0.4:
                    rel.append({"a": o, "b": t, "kind": "through"})
                else:
                    rel.append({"a": t, "b": o, "kind": "touching"})
            placed.append(t)
    else:
        return None
    faces = {}
    if "dressing_pack" in tools:
        faces["dressing_pack"] = rng.choice(FACES)
    return Spec(category, tools, rel, faces)


def score(spec, cov, targets):
    """How much this card fills the gaps (bigger = better) minus a small cost for big cards."""
    g = cov.gaps(targets)
    tops, unders = spec.tops_unders()
    s = 0.0
    for t in spec.tools:
        s += 1.0 if g["seen"][t] > 0 else 0.0
        if g["seen"][t] > 0:
            s += min(1.0, g["seen"][t] / float(targets["seen"]))      # the emptier tool wins
    for t in tops:
        s += 1.6 if g["top"][t] > 0 else 0.0
    for t in unders:
        s += 1.6 if g["under"][t] > 0 else 0.0
    for r in spec.relations:
        if r["kind"] in ("on", "through"):
            n = cov.pairs[frozenset((r["a"], r["b"]))][0]
            s += 0.8 if n < 2 else (0.2 if n < 4 else 0.0)
        else:
            n = cov.pairs[frozenset((r["a"], r["b"]))][1]
            s += 0.2 if n < 2 else 0.0
    if "dressing_pack" in spec.tools:                              # keep the two faces balanced
        f = spec.faces["dressing_pack"]
        other = "B" if f == "A" else "A"
        s += 0.5 if cov.face_seen[f] <= cov.face_seen[other] else -0.3
    return s - 0.12 * len(spec.tools)


def pick_background(tools, cov, levels):
    """"dark" or "light": balance the dark matte sheet for cards with a low-contrast tool. `levels` = {tool: (level, share)}
    where share = the wanted share of that tool's pictures on the dark sheet."""
    low = [t for t in tools if levels.get(t) and levels[t][0] in LOW_LEVELS]
    if not low:
        return "light"
    dark_def = light_def = 0.0
    for t in low:
        sh = levels[t][1]
        n = cov.seen[t] + 1
        dark_def += sh * n - cov.bg[t]["dark"]
        light_def += (1 - sh) * n - cov.bg[t]["light"]
    if abs(dark_def - light_def) < 1e-9:
        return "dark"
    return "dark" if dark_def > light_def else "light"


def choose_category(cov, targets, cat_min, rng, caps=None, rare_first=True):
    """Which category next: the one furthest below its minimum; when all are met but tool gaps remain, the multi-tool
    category with the fewest scenes relative to its minimum. None = everything is reached."""
    caps = caps or {}
    cands = []
    if cov.need_alone(targets):
        cands.append(("alone", cov.cats["alone"] / float(max(1, sum(m for _, _, m in cov.need_alone(targets))
                                                              + cov.cats["alone"]))))
    if cov.empty < targets["empty"]:
        cands.append(("empty", cov.empty / float(max(1, targets["empty"]))))
    multi_open = [k for k in MULTI if cov.cats[k] < cat_min.get(k, 0)]
    if multi_open:
        for k in multi_open:
            cands.append((k, cov.cats[k] / float(max(1, cat_min[k]))))
    elif cov.multi_needs(targets):
        for k in MULTI:
            cands.append((k, cov.cats[k] / float(max(1, cat_min.get(k, 1)))))
    cands = [(k, r) for k, r in cands if not (caps.get(k) is not None and caps[k] < SIZE[k][0])]
    if not cands:
        return None
    low = min(r for _, r in cands)
    return rng.choice([k for k, r in cands if r <= low + 1e-9])


def candidates(category, cov, targets, rng, n, pool=None, max_size=None):
    """n scored candidate specs of the category, best first."""
    out = []
    for _ in range(n):
        lo, hi = SIZE[category]
        size = None
        if max_size is not None:
            hi = min(hi, max_size)
            if hi < lo:
                return []
            size = rng.randint(lo, hi)
        sp = make_spec(category, rng, pool, size)
        if sp is None:
            continue
        out.append((score(sp, cov, targets) + rng.random() * 0.01, sp))
    out.sort(key=lambda x: -x[0])
    return [s for _, s in out]


def alone_spec(cov, targets, rng):
    need = cov.need_alone(targets)
    if not need:
        return None
    t, face, _ = rng.choice(need)
    sp = Spec("alone", [t], faces={"dressing_pack": face} if face else {})
    return sp


# ------------------------------------------------------------------------------------------------ fit study
def fit_study(area, prof, rng=None, samples=8, tries=14):
    """For every multi-tool category: how many tools can really FIT in the work area with these footprints?
    -> ({category: {"max": largest size that fitted, "ok_share": {size: share}, "spec_max": k}}, [warning, ...])"""
    rng = rng or random.Random(11)
    info, warns = {}, []
    for cat in MULTI:
        lo, hi = SIZE[cat]
        shares = {}
        for k in range(lo, hi + 1):
            hit = tot = 0
            for _ in range(samples):
                sp = make_spec(cat, rng, None, k)
                if sp is None:
                    continue
                tot += 1
                hit += layout(sp, area, prof, rng, tries) is not None
            shares[k] = (hit / tot) if tot else 0.0
        fit = [k for k, s in shares.items() if s > 0]
        mx = max(fit) if fit else 0
        info[cat] = {"max": mx, "spec_max": hi, "spec_min": lo, "ok_share": {str(k): round(v, 2) for k, v in shares.items()}}
        if not fit:
            warns.append("%s: NO card fits in the crop (needs %d+ tools; not even one random card of %d tools fitted). "
                         "Make the work area bigger, or lower the tool count." % (CAT_LABEL[cat], lo, lo))
        elif mx < hi:
            warns.append("%s: at most %d tools fit (the plan wanted up to %d); cards will be limited to %d." % (
                CAT_LABEL[cat], mx, hi, mx))
        elif min(shares.values()) < 0.25:
            worst = min(shares, key=shares.get)
            warns.append("%s: only %d%% of random %d-tool cards fit; they will be rare." % (
                CAT_LABEL[cat], round(100 * shares[worst]), worst))
    return info, warns


def estimate(cov, targets, cat_min, caps, rng=None, per_scene=None, n=30):
    """Scenes (and minutes) still to collect: the same sampler run on a COPY of the counters, no positions."""
    rng = rng or random.Random(3)
    c = cov.copy()
    left, per_cat = 0, {}
    t_alone = per_scene.get("alone", 40) if per_scene else 40
    t_multi = per_scene.get("multi", 70) if per_scene else 70
    secs = 0.0
    while left < 1200:
        time.sleep(YIELD)
        cat = choose_category(c, targets, cat_min, rng, caps)
        if cat is None:
            break
        if cat == "alone":
            sp = alone_spec(c, targets, rng)
            if sp is None:
                break
        elif cat == "empty":
            sp = Spec("empty", [])
        else:
            cs = candidates(cat, c, targets, rng, n, max_size=(caps or {}).get(cat))
            if not cs:
                break
            sp = cs[0]
        left += 1
        secs += t_alone if cat in ("alone", "empty") else t_multi
        per_cat[cat] = per_cat.get(cat, 0) + 1
        _apply(c, sp)
    return {"scenes": left, "pictures": left * 3, "minutes": int(round(secs / 60.0)), "per_category": per_cat}


def _apply(cov, spec):
    """Add one (planned) card to a Coverage."""
    cov.scenes += 1
    cov.cats[spec.category] = cov.cats.get(spec.category, 0) + 1
    if not spec.tools:
        cov.empty += 1
        return
    tops, unders = spec.tops_unders()
    for t in spec.tools:
        cov.seen[t] += 1
        cov.bg[t][spec.background if spec.background in ("light", "dark") else "light"] += 1
    if spec.category == "alone":
        t = spec.tools[0]
        cov.alone[t] += 1
        if t == "dressing_pack":
            cov.alone_face[spec.faces["dressing_pack"]] += 1
    for t in tops:
        cov.top[t] += 1
    for t in unders:
        cov.under[t] += 1
    for r in spec.relations:
        cov.pairs[frozenset((r["a"], r["b"]))][0 if r["kind"] in ("on", "through") else 1] += 1
    if "dressing_pack" in spec.tools:
        cov.face_seen[spec.faces["dressing_pack"]] += 1
