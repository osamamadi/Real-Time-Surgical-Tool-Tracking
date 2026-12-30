"""tray_floor_check.py - everything that depends on the heights in the tray (TRAY_FLOOR, TRAY_PICK_FLOOR), checked OFFLINE. Sends nothing.

    .venv\\Scripts\\python -m robot.tools.tray_floor_check robot/versions/v14 robot/versions/v15          (about a minute each)

Per script: the static URScript check; tray_path.check (the PC's rules: rim clearance empty and holding, reach, joint limits) on a grid over the whole floor area and at
the 6 slots; the script's own text on the fake arm with the UR3e's nominal joints: pick, put-down, empty test at the slots and the corners, and tools carried
from the tray to the table and back. A passing fake arm is not proof.
"""
import json
import math
import os
import re
import sys
from unittest import mock

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
STRAIGHT = (115, -65)            # the two turns from REF that lie straight in the tray since the HOME of v13
ROUND = 114
HANGS = (1, 2, 4, 10)            # grasp heights, mm. (From about 17 mm on every script refuses in the tray, v14 too: the tool would hang too low over the rim)


def slots():
    with open(os.path.join(REPO, "data", "calib", "tray_slots.json"), encoding="utf-8") as f:
        return {k: (v["x_mm"], v["y_mm"]) for k, v in json.load(f)["slots"].items()}


def numbers(folder):
    with open(os.path.join(folder, "setup.script"), encoding="utf-8") as f:
        s = f.read()
    c = {k: float(v) for k, v in re.findall(r"^global (\w+)\s*=\s*(-?[\d.]+)\b", s, re.M)}
    for n in ("CAP_Q", "VIEW_Q3"):
        c[n] = [float(v) for v in re.search(r"^global %s\s*=\s*\[([^\]]*)\]" % n, s, re.M).group(1).split(",")]
    return c


def static(folder):
    from robot.urscript_check import check_files
    return check_files([os.path.join(folder, n + ".script") for n in ("setup", "wait_cmd", "collect", "report")])


def pc_check(folder, nx=8, ny=7):
    """tray_path.check everywhere -> {"n", "refused": {(kind, height): count and words}, "clear": {(kind, height): least mm above the rim}, "slots": [refusals]}"""
    from or_dashboard import tray as TR
    from or_dashboard import tray_path as TP
    from robot.tools import tray_path_check as K
    path = os.path.join(folder, "setup.script")
    n, c, a = numbers(folder), TP.constants(path), TR.area(path)
    k = K.load(path, back=True)
    ref, err, q = [n["REF_R" + s] for s in "XYZ"], (1000 * n["TCP_ERR_X"], 1000 * n["TCP_ERR_Y"]), k["VIEW_Q3"]
    spots = [(1000 * x, 1000 * y) for x, y in K.grid(k, nx, ny, opening=0.025)]
    at = [("grid", xy, t) for xy in spots for t in STRAIGHT] + [(s, xy, t) for s, xy in slots().items() for t in ((ROUND,) if s == "round box" else STRAIGHT)]
    out = {"n": len(at), "refused": {}, "clear": {}, "slots": [], "floor": (a["floor"], a["pick_floor"]), "joint": 0.0}
    for kind, heights in (("pick", HANGS), ("place", HANGS), ("move", (None,))):
        for dz in heights:
            for name, xy, t in at:
                put = None if dz is None else max(dz, 3) if kind == "place" else dz
                r = TP.check(q, ref, xy, t, 1000 * n["TABLE_Z"], kind, put, dz or 0, tcp_err_mm=err, c=c)
                out["clear"][kind, dz] = min(out["clear"].get((kind, dz), 1e9), 1e9 if r["clearance_mm"] is None else r["clearance_mm"])
                out["joint"] = max(out["joint"], r["max_joint_deg"] or 0.0)
                if not r["ok"]:
                    out["refused"].setdefault((kind, dz), []).append(r["why"])
                    if name != "grid":
                        out["slots"].append((name, kind, dz, t, r["why"]))
    return out


def arm_run(folder, commands, tray=True, force=None, **kw):
    """The commands on the fake arm with this folder's script text -> (rig, the answers)."""
    from or_dashboard.tests import fake_stack as F
    from robot.tests import kin_rig as KR
    h = F.home_of(folder)                                                # (an absolute folder works as a version)
    with mock.patch.object(KR, "TCP_ERR", h["TCP_ERR"]), mock.patch.object(KR, "CAP_Q", h["CAP_Q"]):
        r = KR.KinRig(list(commands), q=KR.VIEW_Q3 if tray else h["CAP_Q"], back=True, version=folder, **kw)
        if force:
            r.force_fn = force
        r.run()
    return r, [s for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


def z_of(line):
    m = re.search(r" z=(-?[\d.]+)", line)
    return float(m.group(1)) if m else math.nan


def script_check(folder):
    """-> [problems]: every answer and every height of the fake arm against what this floor asks for."""
    n = numbers(folder)
    table, floor, bad = 1000 * n["TABLE_Z"], 1000 * n["TRAY_FLOOR"], []
    pick = 1000 * n.get("TRAY_PICK_FLOOR", n["TRAY_FLOOR"])

    def want(cond, *what):
        if not cond:
            bad.append(what)
    spots = [(s, xy) for s, xy in slots().items()] + [("corner", xy) for xy in ((-375, -170), (-375, -20), (-192, -170), (-192, -20))]
    for name, (x, y) in spots:
        for turn in (ROUND,) if name == "round box" else STRAIGHT:
            x, y, g = int(round(x)), int(round(y)), 40 if name == "round box" else 163
            r, said = arm_run(folder, ["PICK#%d#%d#1#%d#%d#0#" % (x, y, turn, g), "PLACEAT#%d#%d#%d#%d#" % (x, y, turn, g)])
            want(len(said) == 2 and said[0].startswith("OK PICK") and said[1].startswith("OK PLACEAT"), name, turn, said)
            if len(said) == 2:
                want(abs(z_of(said[0]) - (table + pick + 1)) < 0.02 and abs(z_of(said[1]) - (table + floor + 3)) < 0.02, name, turn, "heights", said)
            want(abs(min(1000 * t[1][2] for t in r.trace) - (table + pick + 1)) < 0.02, name, turn, "the lowest point of the whole way")
    x, y = -294, -94
    r, said = arm_run(folder, ["PICK#%d#%d#2#115#150#0#" % (x, y)], at=None)
    want(said[0].startswith("MISS"), "miss", said)
    r, said = arm_run(folder, ["TDIP#%d#%d#115#" % (x, y)], at=None)
    want(said[0].startswith("OK TDIP") and abs(z_of(said[0]) - (table + floor + 20)) < 0.02, "TDIP", said)
    for dz in (1, 2, 4, 10):                                             # the same height above the surface it lies on, both ways, at least 3 mm
        r, said = arm_run(folder, ["PICK#%d#%d#%d#115#150#0#" % (x, y, dz), "HOME", "PLACEATG#-300#130#0#150#"])
        want(said[-1].startswith("OK PLACEAT") and abs(z_of(said[-1]) - (table + max(dz, 3))) < 0.02, "tray -> table", dz, said)
        r, said = arm_run(folder, ["PICKG#-300#130#%d#0#150#0#" % dz, "VIEW#3#", "PLACEAT#%d#%d#115#150#" % (x, y)], tray=False)
        want(said[-1].startswith("OK PLACEAT") and abs(z_of(said[-1]) - (table + floor + max(dz, 3))) < 0.02, "table -> tray", dz, said)
    for cmd in ("PICK#-294#-94#0#115#150#0#", "PICK#-294#-94#61#115#150#0#", "PICK#-410#-94#2#115#150#0#"):       # refused as before, nothing moves
        r, said = arm_run(folder, [cmd])
        want(said[0].startswith("ERR PICK") and not r.moves, cmd, said)
    touch = lambda x: 40.0 if x.tcp[2] < (table + pick + 20) / 1000.0 else 0.0                             # noqa: E731   something in the way 20 mm above the floor
    r, said = arm_run(folder, ["PICK#%d#%d#1#115#150#0#" % (x, y)], force=touch, step_s=0.04)
    want(said[0].startswith("ERR PICK contact") and len(r.stopls) == 1, "force guard", said)
    return bad


def report(folder, title):
    s, p = static(folder), pc_check(folder)
    b = script_check(folder)
    print("== %s: tray floor %.1f mm, picks from %.1f mm" % ((title,) + p["floor"]))
    print("  static check: %s" % (s or "OK"))
    print("  PC path rules, %d spots x turns: refused %s; at the slots %s; largest joint %.0f deg" % (p["n"], {"%s %s" % k: "%d %s" % (len(v), sorted(set(v))) for k, v in p["refused"].items()} or "none", p["slots"][:4] or "none", p["joint"]))
    print("  least mm above the rim (20 needed): " + ", ".join("%s %s: %.1f" % (k[0], "" if k[1] is None else k[1], v) for k, v in p["clear"].items()))
    print("  the script on the fake arm: %s" % (b or "OK"), flush=True)
    return not (s or p["slots"] or b)


def main(argv):
    return 0 if all([report(os.path.abspath(v), v) for v in argv]) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
