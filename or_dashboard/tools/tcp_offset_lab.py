"""Measure TCP_ERR (how far the real middle of the fingers is from the TCP point) with the round box: pick it one way, put it down turned, look where it landed.

This is only a CLIENT of the running dashboard (http://127.0.0.1:8080): every move is an ordinary click -> countdown -> go of the Manual page, with all
its checks. It never talks to the robot itself.

    .venv\\Scripts\\python -m or_dashboard.tools.tcp_offset_lab                                     measure (asks before the first motion)
    .venv\\Scripts\\python -m or_dashboard.tools.tcp_offset_lab --write-tcp-err data\\calib\\tcp_err_measured_....json --into robot\\versions\\v13     (never deploys)

Before: Manual mode, direction "Tray -> Table", arm at HOME, gripper empty, ONLY the round box on the table, near the middle of the picture, 12 cm free around
it, STOP within reach. Any refusal, error or STOP ends the run: nothing is ever tried again by itself. Ctrl+C sends STOP.

What is measured (docs/CAUGHT_MORE_REPORT.md, section 5). Everything in the calibration's frame, seen from HOME (wrist not turned, so the PC adds nothing).
e = real tip error - TCP_ERR of the script, d = what the fingers miss at turn 0. Fingers sent to X with the turn a really stand at  X + d - (I - R(a)) e.
Closing pushes the box to their middle along the closing line n and leaves it where it is across it. So for a pick at X1 (turn a, box at B) and a
put-down at X2 (turn b):   landed = X2 + d - (I - R(b)) e + R(b - a) (I - n n') (B - X1 - d + (I - R(a)) e).
With picks at one turn only, d across n cannot be told from e: only f = e - d is known fully. That is exactly the part that CHANGES with the turn (the rest
is a fixed offset, the same at every turn), and also exactly what the PC's correction of turned pictures needs. New TCP_ERR = old + f.
"""
import argparse
import datetime
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.request

import cv2
import numpy as np

from .. import grasp as G
from .. import grasp_orientation as O
from .. import paths
from .. import tray as TR

CALIB = os.path.join(paths.REPO, "data", "calib")
BOX = "round box"
TURNS = (180, 90, 270, 0)        # 0 = a control: it must land where it was sent
LOOKS = 8                        # pictures averaged for one position
SPREAD_MAX_MM = 1.0              # the pictures must agree this well
OUTLIER_MM = 1.5                 # a landing this far from the fit is a bad round ...
DROP_MAX = 0.25                  # ... and at most this share of them may be left out
RESIDUAL_MAX_MM = 1.2            # rms after that: more = no result
WORTH_MM = 1.5                   # a smaller correction is not worth a new script (it moves the fingers 2 x this at 180 deg)
FLOOR_MM = 0.3                   # never claim to be surer than this
PLAUSIBLE_MM = 10.0              # a bigger correction is a mistake somewhere, not a measurement
MOVE_TIMEOUT_S = 180.0
SETTLE_S = 4.0                   # a busy PC loses a robot reading now and then: "at HOME, still" may take this long to be seen (only looking, nothing is sent)
NOT_HOME = "press Home first"
LAST_FROZEN = 12                 # versions/v12 and older are never changed
REF_TILT_DEG = 0.2


class Stop(RuntimeError):
    """The run ends here. Nothing is tried again."""


# ------------------------------------------------------------------------------------------------ the maths
def rot(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def landing(m, e, d, jaw_ref_deg):
    """Where the box of one measurement lands (mm). m: box, pick, put (xy mm), pick_turn, put_turn (deg from REF)."""
    a, b = m["pick_turn"], m["put_turn"]
    n = rot(jaw_ref_deg + a)[:, 0]
    e, d, one = np.asarray(e, float), np.asarray(d, float), np.eye(2)
    across = (one - np.outer(n, n)) @ (np.subtract(m["box"], m["pick"]) - d + (one - rot(a)) @ e)
    return np.asarray(m["put"], float) + d - (one - rot(b)) @ e + rot(b - a) @ across


def _solve(ms, n, jaw_ref_deg):
    zero = [landing(m, (0, 0), (0, 0), jaw_ref_deg) for m in ms]
    basis = [((1, 0), (0, 0)), ((0, 1), (0, 0)), ((0, 0), n)]                      # e x, e y, d along the closing line at REF
    A = np.stack([np.concatenate([landing(m, e, d, jaw_ref_deg) - z for m, z in zip(ms, zero)]) for e, d in basis], 1)
    y = np.concatenate([np.subtract(m["landed"], z) for m, z in zip(ms, zero)])
    s = np.linalg.svd(A, compute_uv=False)
    if len(ms) < 3 or s[-1] < 0.3:
        return None
    v = np.linalg.lstsq(A, y, rcond=None)[0]
    return v, (y - A @ v).reshape(-1, 2), np.linalg.inv(A.T @ A)


def fit(ms, jaw_ref_deg):
    """Least squares over all measurements; a bad round (over OUTLIER_MM) is left out, the worst first, at most DROP_MAX of them.
    -> {"ok", "why", "f_mm" (add this to TCP_ERR), "uncertainty_mm" (2 sigma, per axis), "home_offset_mm" (d along the closing line), "rms_mm", "residual_mm", "left_out"}"""
    ms, left_out = list(ms), []
    index = list(range(len(ms)))
    n = rot(jaw_ref_deg)[:, 0]
    most = int(len(ms) * DROP_MAX)
    while True:
        got = _solve([ms[i] for i in index], n, jaw_ref_deg)
        if got is None:
            return {"ok": False, "why": "not enough different turns (180 and at least one of 90 / 270 are needed)", "left_out": left_out}
        v, r, cov = got
        size = np.linalg.norm(r, axis=1)
        if size.max() <= OUTLIER_MM or len(left_out) >= most:
            break
        tries = []                                                                     # a bad round pulls the fit: judge each by what the fit says WITHOUT it
        for k in index:
            g = _solve([ms[i] for i in index if i != k], n, jaw_ref_deg)
            if g is not None:
                tries.append((float((g[1] ** 2).sum()), k))
        if not tries:
            break
        left_out.append(min(tries)[1])
        index.remove(left_out[-1])
    rms = float(math.sqrt((r ** 2).sum() / max(1, r.size - 3)))
    to_f = np.array([[1, 0, -n[0]], [0, 1, -n[1]]], float)
    f, c = to_f @ v, to_f @ cov @ to_f.T * rms ** 2
    ok = bool(rms <= RESIDUAL_MAX_MM and size.max() <= 2 * OUTLIER_MM)
    return {"ok": ok, "why": "" if ok else "the landings do not agree with each other (%.1f mm rms, worst %.1f mm)" % (rms, size.max()),
            "f_mm": [float(x) for x in f], "uncertainty_mm": [max(FLOOR_MM, 2 * math.sqrt(max(0.0, x))) for x in np.diag(c)],
            "home_offset_mm": float(v[2]), "rms_mm": rms, "residual_mm": [[round(float(x), 2) for x in q] for q in r], "left_out": sorted(left_out), "used": index}


def verdict(result):
    """-> (is a new script worth it, sentence)"""
    if not result["ok"]:
        return False, "No result: %s. Change nothing." % result["why"]
    size, sure = math.hypot(*result["f_mm"]), math.hypot(*result["uncertainty_mm"])
    if size > PLAUSIBLE_MM:
        return False, "%.1f mm is too much to believe: check that the box is the only thing on the table and not slipping. Change nothing." % size
    if size < WORTH_MM:
        return False, "TCP_ERR is right within %.1f mm: no new script needed." % max(size, sure)
    if size <= sure:
        return False, "The difference (%.1f mm) is not bigger than its uncertainty (%.1f mm): measure more rounds." % (size, sure)
    return True, "TCP_ERR is %.1f mm off (+-%.1f): worth a new script." % (size, sure)


# ------------------------------------------------------------------------------------------------ the dashboard
class Dashboard:
    def __init__(self, url, timeout=20.0):
        self.url, self.timeout = url.rstrip("/"), timeout

    def _ask(self, path, body=None, timeout=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            if e.code == 404 and body is None:
                return None
            raise Stop("the dashboard answered %d to %s" % (e.code, path))
        except (OSError, ValueError) as e:
            raise Stop("no answer from the dashboard at %s (%s)" % (self.url, e))

    def state(self):
        s = self._ask("/api/control/state")
        if not s:
            raise Stop("this is not the tool dashboard")
        return s

    def menu(self):
        return self._ask("/api/menu/state")

    def post(self, act, **body):
        r = self._ask("/api/arm/" + act, body)
        if not r.get("ok"):
            raise Stop("refused: %s" % (r.get("error") or (r.get("status") or {}).get("text") or "no reason given"))
        return r

    def stop(self):
        return self._ask("/api/arm/stop", {}, timeout=5.0)


def why_not(state, menu=None):
    """"" or why the run may not start (or go on) now, holding nothing."""
    a = state.get("arm_move") or {}
    if not a.get("enabled"):
        return "click-to-move is off: %s" % (a.get("reason") or "no calibration")
    if a.get("dry_run"):
        return "the dashboard runs as a dry run: start it from the desktop icon"
    if not a.get("ready"):
        return "the robot is not ready: %s" % "; ".join(a.get("not_ready") or ["unknown"])
    if menu:
        manual = next((m for m in menu.get("modes") or [] if m.get("key") == "manual"), {})
        if not manual.get("ok"):
            return manual.get("why") or "Manual may not move the arm now"
    if not a.get("fixed"):
        return "the dashboard does not run in the fixed HOME mode"
    if a.get("direction") != TR_TO_TABLE:
        return 'switch the direction on the Manual page to "Tray -> Table" (then a box picked on the table waits at HOME)'
    if a.get("moving") or a.get("cycle") or a.get("gripping"):
        return "the arm is moving"
    if a.get("holding"):
        return "the gripper holds something: put it down first"
    v = state.get("view") or {}
    if a.get("at_tray") or v.get("moving") or not v.get("have_pose") or "not at HOME" in (v.get("warning") or ""):
        return NOT_HOME
    return ""


TR_TO_TABLE = "tray_to_table"


class Lab:
    """One run. dash: Dashboard (or a stand-in), calib: folder with hand_eye.json, say / ask: print and "press Enter"."""

    def __init__(self, dash, calib=CALIB, say=print, ask=None, looks=LOOKS, poll_s=0.1, look_timeout_s=15.0, script=None):
        self.dash, self.say, self.ask, self.looks, self.poll_s, self.look_timeout_s = dash, say, ask or input, looks, poll_s, look_timeout_s
        with open(os.path.join(calib, "hand_eye.json"), encoding="utf-8") as f:
            doc = json.load(f)
        self.T, self.intr, self.table_z = np.array(doc["T_base_cam"], float), doc["intrinsics"], float(doc["table_z_mm"])
        self.calibration = doc.get("saved")
        with open(os.path.join(calib, "grasp.json"), encoding="utf-8") as f:
            axis = json.load(f)["jaw_axis"]
        self.ref, self.home_deg = [float(v) for v in doc["reference_orientation"]["rotvec"]], doc["capture_pose"]["joints_deg"]
        self.jaw_ref = O.jaw_angle_deg(self.ref, axis)
        self.script, self.version = script or TR.SCRIPT, None      # the setup.script this PC works with: the TCP_ERR that is being checked
        self.started = False                                      # something was sent: from here on an unknown state means STOP
        self.measured = []

    # ---- looking
    def look(self):
        """The middle of the round box in the HOME picture (pixels), averaged over `looks` new pictures."""
        seen, seqs, end = [], set(), time.monotonic() + self.look_timeout_s
        first = None
        while len(seen) < self.looks:
            if time.monotonic() > end:
                raise Stop("the round box is not seen clearly from HOME (%d of %d pictures)" % (len(seen), self.looks))
            s = self.dash.state()
            det, seq = s.get("detections") or {}, (s.get("detections") or {}).get("seq")
            first = seq if first is None else first               # (the one that is there already may be from before the arm came to rest)
            if not seq or seq == first or seq in seqs or (s.get("overlay") or {}).get("cleared") or (s.get("view") or {}).get("moving"):
                time.sleep(self.poll_s)
                continue
            seqs.add(seq)
            boxes = [d for d in det.get("detections") or [] if d["class"] == BOX]
            if len(boxes) > 1:
                raise Stop("%d round boxes in the picture: only one may lie there" % len(boxes))
            if boxes and len(boxes[0].get("polygon") or []) >= 8:
                m = cv2.moments(np.float32(boxes[0]["polygon"]))
                if m["m00"]:
                    seen.append((m["m10"] / m["m00"], m["m01"] / m["m00"]))
        p = np.array(seen)
        mid = np.median(p, 0)
        mm = np.linalg.norm(self.base(p, 0.0) - self.base([mid], 0.0), axis=1)
        if np.percentile(mm, 80) > SPREAD_MAX_MM:
            raise Stop("the box moves in the picture (%.1f mm between pictures)" % np.percentile(mm, 80))
        return p[mm <= SPREAD_MAX_MM].mean(0)

    def base(self, px, above_mm):
        px = np.asarray(px, float)
        return G.table_points(px[:, 0], px[:, 1], self.T, self.intr, self.table_z + above_mm)[:, :2]

    def at_depth(self, px, depth):
        """Pixel + the depth the dashboard measured on the box's top -> base xy (as ArmMove._target)."""
        z = (depth or {}).get("z_mm")
        if (depth or {}).get("from") != "mask" or not z:
            raise Stop("no depth on the round box: its place would be some mm off")
        cam = np.array([(px[0] - self.intr["ppx"]) / self.intr["fx"] * z, (px[1] - self.intr["ppy"]) / self.intr["fy"] * z, z])
        return (self.T[:3, :3] @ cam + self.T[:3, 3])[:2]

    # ---- moving: only what a person does on the page
    def plan(self, px, what, **kw):
        p = self.dash.post("plan", u=float(px[0]), v=float(px[1]), source="tcp_offset_lab", **kw)["plan"]
        if not p.get("allowed"):
            raise Stop("%s refused: %s" % (what, p.get("refused")))
        return p

    def go(self, p, what):
        self.say("   %s   %s" % (what, p["command"]))
        time.sleep(float(p.get("countdown_s") or 0) + 0.15)
        self.started = True
        self.dash.post("go", token=p["token"])
        end = time.monotonic() + MOVE_TIMEOUT_S
        while True:
            a = self.dash.state().get("arm_move") or {}
            if not a.get("cycle") and not a.get("moving") and a.get("cycle_result"):
                break
            if time.monotonic() > end:
                raise Stop("%s did not end within %.0f s" % (what, MOVE_TIMEOUT_S))
            time.sleep(self.poll_s)
        self.started = False
        r = a["cycle_result"]
        if not r.get("ok"):
            raise Stop("%s: %s" % (what, r.get("text") or "it did not work"))
        return a

    def pick(self, px):
        p = self.plan(px, "the pick")
        if p.get("kind") != "pick" or p.get("class") != BOX:
            self.dash.post("cancel")
            raise Stop("the click did not hit the round box")
        return p

    def round(self, turn, spot):
        """Pick the box, put it down turned `turn` more at `spot` (xy mm; None: where it lies), look. Adds one measurement."""
        px = self.look()
        p = self.pick(px)
        box = self.at_depth(px, p["depth"])
        a = self.go(p, "pick")
        if not a.get("holding"):
            raise Stop("the robot says it holds nothing")
        want = [p["x_mm"], p["y_mm"]] if spot is None else spot
        q = self.plan(G.pixel_of([want[0], want[1], self.table_z], self.T, self.intr), "the put-down", put_turn=int(turn))
        pick_turn, put_turn = p.get("rot_deg") or 0, q.get("turn_deg") or 0
        if q.get("kind") != "place" or (put_turn - pick_turn - turn) % 360:
            self.dash.post("cancel")
            raise Stop("the dashboard planned another turn (%s instead of %s more): it needs the put_turn hook" % (put_turn - pick_turn, turn))
        a = self.go(q, "put down turned %d deg" % turn)
        if a.get("holding"):
            raise Stop("the robot says it still holds the box")
        px2 = self.look()
        depth = self.pick(px2)["depth"]                          # (only planned, for the depth: never sent)
        self.dash.post("cancel")
        landed = self.at_depth(px2, depth)
        m = {"box": box.tolist(), "pick": [p["x_mm"], p["y_mm"]], "pick_turn": pick_turn, "put": [q["x_mm"], q["y_mm"]], "put_turn": put_turn, "landed": landed.tolist()}
        self.measured.append(m)
        off = landed - m["put"]
        self.say("   sent to %d, %d - landed at %.1f, %.1f: off by %+.1f, %+.1f mm" % (*m["put"], *landed, *off))

    def check(self):
        end = time.monotonic() + SETTLE_S
        while True:
            state = self.dash.state()
            why = why_not(state, self.dash.menu())
            if why != NOT_HOME or time.monotonic() > end:
                break
            time.sleep(self.poll_s)
        if why:
            raise Stop(why)
        with open(self.script, encoding="utf-8") as f:
            m = re.search(r'^global VERSION\s*=\s*"([^"]*)"', f.read(), re.M)
        self.version = state["arm_move"].get("robot_script")
        if not m or self.version != m.group(1):
            raise Stop("the robot runs script %s, this PC's %s is another one" % (self.version, self.script))
        try:
            if abs(turn_between(self.ref, script_ref(self.script))) > REF_TILT_DEG:
                raise ValueError("REF is turned")
        except ValueError as e:
            raise Stop("the calibration and the robot script do not belong to the same HOME (%s)" % e)

    def run(self, rounds=2, turns=TURNS, second_mm=(30.0, 0.0)):
        """-> fit(). Raises Stop at anything unexpected."""
        self.check()
        px = self.look()
        self.say("Round box found at pixel %.1f, %.1f. %d pick-and-place rounds: turns %s, %d times." % (*px, rounds * len(turns), ", ".join(map(str, turns)), rounds))
        self.ask("The arm will MOVE. Hands off the table, STOP within reach. Press Enter to start (Ctrl+C = STOP) ")
        start = None
        for k in range(rounds):
            for turn in turns:
                self.check()
                self.say("%d / %d: turn %d deg" % (len(self.measured) + 1, rounds * len(turns), turn))
                spot = None if start is None else [start[0] + (k % 2) * second_mm[0], start[1] + (k % 2) * second_mm[1]]
                self.round(turn, spot)
                start = start or self.measured[0]["pick"]
        return fit(self.measured, self.jaw_ref)


# ------------------------------------------------------------------------------------------------ the result, and the numbers into a script folder
def script_numbers(path):
    from robot.motion_constants import script_value
    return [1000.0 * script_value(n, float("nan"), path) for n in ("TCP_ERR_X", "TCP_ERR_Y")]


def report(result, lab, old_mm):
    worth, sentence = verdict(result)
    new = [round(o + f, 1) for o, f in zip(old_mm, result["f_mm"])] if result["ok"] else None
    return {"kind": "tcp_err_measured", "saved": datetime.datetime.now().isoformat(timespec="seconds"), "old_mm": [round(v, 2) for v in old_mm], "measured_mm": new,
            "uncertainty_mm": [round(v, 2) for v in result["uncertainty_mm"]] if result["ok"] else None, "worth_it": worth, "sentence": sentence,
            "ref_rotvec": lab.ref, "home_joints_deg": lab.home_deg, "script": lab.version, "calibration": lab.calibration, "fit": result, "rounds": lab.measured}


def save(doc, folder):
    path = os.path.join(folder, "tcp_err_measured_%s.json" % doc["saved"].replace("-", "").replace(":", "").replace("T", "-"))
    with open(path, "x", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)
    return path


def script_ref(path):
    """The orientation the script's TCP_ERR belongs to (its REF rotation vector)."""
    from robot.motion_constants import script_value
    ref = [script_value(n, float("nan"), path) for n in ("REF_RX", "REF_RY", "REF_RZ")]
    if not all(math.isfinite(v) for v in ref):
        raise ValueError("no REF_RX / RY / RZ in %s" % path)
    return ref


def turn_between(ref_from, ref_to):
    """How far the second REF is turned from the first about base z (deg). ValueError when it is not only turned (TCP_ERR would mean something else)."""
    from robot.tcp_offset import rotvec_to_matrix
    R = rotvec_to_matrix(ref_to) @ rotvec_to_matrix(ref_from).T
    if math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2]))))) > REF_TILT_DEG:
        raise ValueError("the two REF orientations differ by more than a turn about base z")
    return math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))


def at_ref(xy_mm, ref_from, ref_to):
    """A TCP_ERR (mm) measured at ref_from, as it reads at ref_to: the offset is fixed to the hand, so it turns with it."""
    return [float(v) for v in rot(turn_between(ref_from, ref_to)) @ np.asarray(xy_mm, float)]


def write_tcp_err(measured, folder):
    """The two measured numbers into folder/setup.script (versions/v13 or later), turned to that script's REF. Never deploys. -> (the numbers mm, the changed
    lines). ValueError: refused, nothing written."""
    with open(measured, encoding="utf-8") as f:
        doc = json.load(f)
    if not isinstance(doc, dict) or doc.get("kind") != "tcp_err_measured":
        raise ValueError("this is not a result of tcp_offset_lab")
    if not doc.get("worth_it") or not doc.get("measured_mm"):
        raise ValueError("the measurement does not ask for a new script: %s" % doc.get("sentence"))
    if len(doc.get("ref_rotvec") or []) != 3:
        raise ValueError("the result does not say at which REF orientation it was measured")
    folder = os.path.realpath(folder)
    name = re.fullmatch(r"v(\d+)", os.path.basename(folder), re.I)
    if not name or int(name.group(1)) <= LAST_FROZEN:
        raise ValueError("%s: only a versions/v%d or later may be changed (v%d and older are frozen)" % (folder, LAST_FROZEN + 1, LAST_FROZEN))
    path = os.path.join(folder, "setup.script")
    now, mm = script_numbers(path), at_ref(doc["measured_mm"], doc["ref_rotvec"], script_ref(path))
    if not all(math.isfinite(v) for v in now + mm) or math.hypot(mm[0] - now[0], mm[1] - now[1]) > PLAUSIBLE_MM:
        raise ValueError("%s mm instead of %s is not believable" % ([round(v, 1) for v in mm], now))
    with open(path, encoding="utf-8", newline="") as f:
        before = f.read()
    after = before
    for key, v in zip(("TCP_ERR_X", "TCP_ERR_Y"), mm):
        after, n = re.subn(r"(?m)^(global %s\s*=\s*)-?[\d.]+(?:[eE]-?\d+)?" % key, lambda m, v=v: m.group(1) + "%.5f" % (v / 1000.0), after)
        if n != 1:
            raise ValueError("%s is set %d times in %s" % (key, n, path))
    a, b = before.split("\n"), after.split("\n")
    changed = [(x, y) for x, y in zip(a, b) if x != y]
    if len(a) != len(b) or not changed or any(not x.startswith(("global TCP_ERR_X", "global TCP_ERR_Y")) for x, _ in changed):
        raise ValueError("nothing to change" if a == b else "more than the two numbers would change")
    with open(path + ".part", "x", encoding="utf-8", newline="") as f:
        f.write(after)
    os.replace(path + ".part", path)
    return mm, [s.rstrip("\r") for pair in changed for s in ("-" + pair[0], "+" + pair[1])]


def main(argv=None):
    ap = argparse.ArgumentParser(description="Measure TCP_ERR with the round box (a client of the running dashboard)")
    ap.add_argument("--url", default="http://127.0.0.1:8080")
    ap.add_argument("--rounds", type=int, default=2, help="times all turns are done (default 2 = 8 pick-and-places)")
    ap.add_argument("--turns", default=",".join(map(str, TURNS)))
    ap.add_argument("--second-mm", default="30,0", help="the spot of every other round: this far (x,y mm) from where the box lay first")
    ap.add_argument("--calib", default=CALIB)
    ap.add_argument("--out", default=None, help="folder for the result (default: --calib)")
    ap.add_argument("--write-tcp-err", metavar="JSON", help="write a saved result into a script folder (--into); no motion, no deploy")
    ap.add_argument("--into", metavar="FOLDER", help="e.g. robot/versions/v13 (v12 and older are refused)")
    a = ap.parse_args(argv)
    if a.write_tcp_err or a.into:
        if not (a.write_tcp_err and a.into):
            ap.error("--write-tcp-err and --into belong together")
        try:
            mm, changed = write_tcp_err(a.write_tcp_err, a.into)
        except (OSError, ValueError) as e:
            print("Refused: %s" % e)
            return 1
        print("TCP_ERR %.2f %.2f mm written into %s. Only these lines changed:\n%s\nNOT deployed. What must be the same on the PC: docs/CAUGHT_MORE_REPORT.md, section 6." % (
            *mm, a.into, "\n".join(changed)))
        return 0
    turns = tuple(int(t) for t in a.turns.split(","))
    if a.rounds < 1 or any(t not in range(0, 360) for t in turns) or 180 not in turns or not {90, 270} & set(turns):
        print("The turns must be 0 ... 359 and include 180 and 90 or 270.")
        return 2
    dash = Dashboard(a.url)
    lab = None
    try:
        lab = Lab(dash, a.calib)
        result = lab.run(a.rounds, turns, tuple(float(v) for v in a.second_mm.split(",")))
    except KeyboardInterrupt:
        print("\nCtrl+C: sending STOP")
        try:
            print("STOP sent" if dash.stop().get("sent") else "STOP NOT SENT - use the e-stop")
        except Stop as e:
            print("STOP NOT SENT - use the e-stop (%s)" % e)
        return 130
    except Stop as e:
        print("Ended: %s" % e)
        if lab is not None and lab.started:                          # the arm may still be moving and we do not know why
            try:
                print("STOP sent" if dash.stop().get("sent") else "STOP NOT SENT - use the e-stop")
            except Stop:
                print("STOP NOT SENT - use the e-stop")
        if lab is not None and lab.measured:
            print("The %d rounds so far are not used." % len(lab.measured))
        return 1
    except OSError as e:
        print("Ended: cannot read the calibration (%s)" % e)
        return 1
    doc = report(result, lab, script_numbers(lab.script))
    path = save(doc, a.out or a.calib)
    print("\nTCP_ERR now       %6.1f %6.1f mm" % tuple(doc["old_mm"]))
    if result["ok"]:
        print("TCP_ERR measured  %6.1f %6.1f mm   (+- %.1f, %.1f; landings agree within %.1f mm rms, %d left out)" % (
            *doc["measured_mm"], *doc["uncertainty_mm"], result["rms_mm"], len(result["left_out"])))
        print("At turn 0 the fingers stand %+.1f mm off along their closing line (the calibration, not TCP_ERR)" % result["home_offset_mm"])
    print(doc["sentence"])
    print("Saved: %s" % path)
    if doc["worth_it"]:
        print("Next: python -m or_dashboard.tools.tcp_offset_lab --write-tcp-err \"%s\" --into robot/versions/v13" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
