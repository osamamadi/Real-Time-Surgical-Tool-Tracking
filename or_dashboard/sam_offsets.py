"""Learned offset between Eyes' reference point and the SAM mask centre, per tool (standard library only).

Eyes reports its own reference point on a tool (set when the Eyes task was taught); SAM gives the centre of the
mask. From every one-shot where Eyes and SAM both see a tool ALONE we store the pair; the offset is the mean of
    o = R(-yaw_sam) * (sam_centre - eyes_point)        (mm, in the tool's own frame: it turns with the tool)
    dyaw = eyes_yaw - sam_yaw                          (degrees, in the tool's symmetry period)
and a SAM pose is corrected with  point = sam_centre - R(yaw_sam) * o,  yaw = yaw_sam + dyaw.
A round tool has no axis: its offset is in the robot frame.

Before / after is measured honestly: each pair is corrected with the offset learned from the OTHER pairs.

    python -m or_dashboard.sam_offsets            per tool: pairs, error before and after (mm, degrees)
File: or_dashboard/data/sam_offsets.json
"""
import json
import math
import os
import sys
import time

from . import DATA


def _rot(a_deg, x, y):
    a = math.radians(a_deg)
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def _wrap(d, period):
    d = (d + period / 2.0) % period - period / 2.0
    return d


class Offsets:
    def __init__(self, path=None):
        self.path = path
        self.pairs = {}                                  # str(type) -> [pair]
        if path and os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    self.pairs = json.load(f).get("pairs", {})
            except (OSError, ValueError):
                self.pairs = {}

    @staticmethod
    def make_pair(a):
        """An accuracy row (fusion.accuracy) -> the stored pair."""
        th = a["sam_yaw"] if a["sam_yaw"] is not None else 0.0
        ox, oy = _rot(-th, a["sam_x"] - a["eyes_x"], a["sam_y"] - a["eyes_y"])
        dyaw = _wrap(a["eyes_yaw"] - a["sam_yaw"], a["period"]) if a["sam_yaw"] is not None and a["period"] else None
        return {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "name": a["name"], "ox": round(ox, 2), "oy": round(oy, 2),
                "dyaw": round(dyaw, 2) if dyaw is not None else None, "period": a["period"],
                "sam_x": a["sam_x"], "sam_y": a["sam_y"], "sam_yaw": a["sam_yaw"],
                "eyes_x": a["eyes_x"], "eyes_y": a["eyes_y"], "eyes_yaw": a["eyes_yaw"]}

    def mean(self, typ, exclude=None):
        """(ox, oy, dyaw or None, n) from the stored pairs of this tool (leaving out index `exclude`), or None."""
        ps = [p for i, p in enumerate(self.pairs.get(str(typ), [])) if i != exclude]
        if not ps:
            return None
        ox = sum(p["ox"] for p in ps) / len(ps)
        oy = sum(p["oy"] for p in ps) / len(ps)
        ys = [p["dyaw"] for p in ps if p["dyaw"] is not None]
        return ox, oy, (sum(ys) / len(ys) if ys else None), len(ps)

    @staticmethod
    def correct(m, x, y, yaw, period=None):
        """Apply a mean offset m = (ox, oy, dyaw, n) to a SAM pose. Returns (x, y, yaw)."""
        ox, oy, dyaw, _ = m
        rx, ry = _rot(yaw if yaw is not None else 0.0, ox, oy)
        nyaw = yaw
        if yaw is not None and dyaw is not None:
            nyaw = (yaw + dyaw) % 360.0
        return x - rx, y - ry, nyaw

    @staticmethod
    def error(p, x, y, yaw):
        """(mm, degrees or None) between a pose and the Eyes pose of the pair."""
        mm = math.hypot(x - p["eyes_x"], y - p["eyes_y"])
        deg = abs(_wrap(yaw - p["eyes_yaw"], p["period"])) if yaw is not None and p["period"] else None
        return mm, deg

    def add(self, typ, pair):
        self.pairs.setdefault(str(typ), []).append(pair)
        if self.path:
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"pairs": self.pairs}, f, indent=1)
            os.replace(tmp, self.path)

    def stats(self):
        """Per tool: n, mean error before (raw SAM) and after (offset from the other pairs), mm and degrees."""
        out = {}
        for typ, ps in self.pairs.items():
            before = [self.error(p, p["sam_x"], p["sam_y"], p["sam_yaw"]) for p in ps]
            after = []
            for i, p in enumerate(ps):
                m = self.mean(typ, exclude=i)
                if m is not None:
                    after.append(self.error(p, *self.correct(m, p["sam_x"], p["sam_y"], p["sam_yaw"])))

            def avg(v):
                v = [x for x in v if x is not None]
                return round(sum(v) / len(v), 1) if v else None
            m = self.mean(typ)
            out[typ] = {"name": ps[0]["name"], "n": len(ps),
                        "before_mm": avg([b[0] for b in before]), "before_deg": avg([b[1] for b in before]),
                        "after_mm": avg([a[0] for a in after]), "after_deg": avg([a[1] for a in after]),
                        "after_n": len(after), "offset_mm": [round(m[0], 1), round(m[1], 1)],
                        "offset_deg": round(m[2], 1) if m[2] is not None else None}
        return out


def main(argv=None):
    path = (argv or sys.argv[1:] or [os.path.join(DATA, "sam_offsets.json")])[0]
    st = Offsets(path).stats()
    if not st:
        print("No pairs yet in %s (one-shot SAM where Eyes and SAM both see a tool alone)." % path)
        return 0
    print("SAM pose vs Eyes, per tool (after = offset learned from the OTHER pairs)")
    print("%-10s %4s %16s %16s %18s %10s" % ("tool", "n", "before mm / deg", "after mm / deg", "offset x,y (mm)",
                                            "offset deg"))
    for typ, r in sorted(st.items()):
        f = lambda v: "-" if v is None else "%.1f" % v                                          # noqa: E731
        print("%-10s %4d %16s %16s %18s %10s" % (r["name"], r["n"], "%s / %s" % (f(r["before_mm"]), f(r["before_deg"])),
              "%s / %s" % (f(r["after_mm"]), f(r["after_deg"])) if r["after_n"] else "(needs 2 pairs)",
              "%.1f, %.1f" % tuple(r["offset_mm"]), f(r["offset_deg"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
