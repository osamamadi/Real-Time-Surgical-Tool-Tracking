"""calib.py - camera -> robot calibration for the WRIST camera (case A: fixed capture pose). The /calib page talks to CalibApp.

NOTHING HERE MOVES THE ARM. You move it by hand (freedrive). The PC only reads (port 30013, RTDE tcp_offset) - plus the two
gripper words GRIP / RELEASE through the robot script, only on a button press that you confirm.

    1. camera points  click each sticker on the picture taken at the capture pose (pose gate open); 3D point in the camera frame
                      = median depth of a 5x5 window over >= 10 pictures + the intrinsics. Refused: the no-depth strip on the left
                      (~95 px) and any window with < 80 % valid depth. "Lock" saves them with the capture pose.
    2. robot points   for each sticker: freedrive the closed fingertip onto it (tool vertical, same rotation) and Record: the TCP
                      position is averaged over 0.5 s (the arm must stand still). Stored per point: the full TCP pose, the flange
                      pose, the active TCP offset, the tool tilt and a timestamp. The tool must keep the rotation of point 1
                      (<= 1.0 deg, else Record is blocked unless you say "record anyway").
    3. fit            Kabsch (rigid 3D-3D) camera -> robot base. Residual per point (xy and z), mean / max, leave-one-out. Saved to
                      data/calib/hand_eye.json (old file backed up first) ONLY if the largest error is <= 5 mm with >= 6 points.
    4. test           arm at the capture pose: click a pixel -> predicted base x, y, z. Freedrive the fingertip onto that spot and
                      press Compare -> error in mm against the current TCP pose. Results are kept in a small table.

Units: millimetres in the files (camera frame: x right, y down, z forward; robot: base frame). Full poses ("tcp_pose",
"flange_pose") are in the robot's own units: x y z in metres, rotation vector in rad. A rotation vector near 180 deg can flip its
signs between two readings of the same pose, so angles are always computed from rotation matrices, never from the raw numbers.
"""
import copy
import datetime
import json
import math
import os
import shutil
import threading
import time

import numpy as np

PATCH = 5                    # pixels, median of a PATCH x PATCH window of the aligned depth ...
MIN_FRAMES = 10              # ... pooled over at least this many different pictures
FRAME_TIMEOUT_S = 5.0        # give up collecting pictures after this long
MIN_VALID = 0.8              # share of the window (all pictures together) that must have a depth reading
MAX_SPREAD_MM = 15.0         # depth range inside the window; more = an edge, not a flat spot
NO_DEPTH_LEFT_PX = 95        # the D415 has no depth in the left strip of the colour picture: no points there
MAX_ERR_MM = 5.0             # save only if every point is within this
MIN_POINTS = 6
MAX_POINTS = 16
SAMPLE_S = 0.5               # a robot point is the mean of this long of readings
STILL_MM = 0.5               # ... and the TCP must not have moved more than this meanwhile
TILT_BLOCK_DEG = 1.0         # tool rotation differing from robot point 1 by more than this: Record is blocked (override possible)
SAME_TCP_MM = 0.5            # the active TCP offset must stay the same for every point
SAME_POSE_DEG = 0.01         # a saved calibration is only used with the capture pose it was made at
HAND_EYE_FILE = "hand_eye.json"


class CalibError(ValueError):
    pass


class TiltBlocked(CalibError):
    """The tool is turned more than TILT_BLOCK_DEG away from point 1: the page offers "record anyway"."""


def now_iso():
    return datetime.datetime.now().isoformat(timespec="seconds")


# ---------------------------------------------------------------------------------------------------------- maths
def _pixel_ok(u, v, w, h, patch=PATCH):
    r = patch // 2
    if not (r <= u < w - r and r <= v < h - r):
        raise CalibError("too close to the picture edge")
    if u < NO_DEPTH_LEFT_PX:
        raise CalibError("the camera has no depth in the left %d px of the picture (this click is at x = %d): click further right"
                         % (NO_DEPTH_LEFT_PX, u))


def camera_point(depth_mm, intr, u, v, patch=PATCH):
    """(x, y, z) in mm in the camera frame for pixel (u, v) of the colour picture (depth is aligned to colour), and facts.
    depth_mm: one depth picture or a list of them (the window of every picture is pooled; the median of all valid values)."""
    frames = list(depth_mm) if isinstance(depth_mm, (list, tuple)) else [depth_mm]
    if not frames or any(d is None for d in frames):
        raise CalibError("this picture has no depth")
    h, w = frames[0].shape
    r = patch // 2
    u, v = int(round(u)), int(round(v))
    _pixel_ok(u, v, w, h, patch)
    wins = [d[v - r:v + r + 1, u - r:u + r + 1].astype(np.float64) for d in frames]
    allv = np.concatenate([x.ravel() for x in wins])
    ok = allv[allv > 0]
    if ok.size < MIN_VALID * allv.size:
        raise CalibError("only %d%% of the %dx%d window has a depth reading (%d%% needed): click a flat, matt spot"
                         % (round(100.0 * ok.size / allv.size), patch, patch, round(100 * MIN_VALID)))
    spread = float(ok.max() - ok.min())
    if spread > MAX_SPREAD_MM:
        raise CalibError("the depth jumps by %.0f mm inside the window (an edge): click the centre of the sticker" % spread)
    z = float(np.median(ok))
    per = [float(np.median(x[x > 0])) for x in wins if (x > 0).any()]
    return [(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z], \
        {"valid": int(ok.size), "of": int(allv.size), "frames": len(frames), "valid_share": round(ok.size / allv.size, 3),
         "spread_mm": round(spread, 1), "sd_mm": round(float(np.std(per)), 2) if per else None}


def grab_frames(cam, n=MIN_FRAMES, timeout=FRAME_TIMEOUT_S, gate=None):
    """n different NEW pictures from the pose-gated camera, all taken while the arm stood at the capture pose (gate() is called
    before and after and raises if it is not). -> (list of frames, intrinsics). No lock should be held: this waits ~1 s.
    Used by /calib (camera points, test mode) and by the main page's click-to-move: ONE depth rule for both."""
    if gate is not None:
        gate()
    first = cam.newest()
    if first is None:
        raise CalibError("no good picture yet")
    seq = getattr(first, "seq", 0)
    end = time.time() + timeout
    frames = []
    while len(frames) < n:
        f = cam.wait_new(seq, timeout=max(0.05, end - time.time()))
        if f is None:
            raise CalibError("only %d of the %d pictures needed arrived at the capture pose within %.0f s (is the arm standing still there?)"
                             % (len(frames), n, timeout))
        seq = f.seq
        frames.append(f)
    if gate is not None:
        gate()
    return frames, dict(frames[-1].intr)


def kabsch(P, Q):
    """Rigid transform with  Q ~ R P + t  (no scale, no mirror). P, Q: n x 3."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    cp, cq = P.mean(axis=0), Q.mean(axis=0)
    U, _S, Vt = np.linalg.svd((P - cp).T @ (Q - cq))
    d = 1.0 if np.linalg.det(Vt.T @ U.T) >= 0 else -1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, cq - R @ cp


def fit_report(P, Q):
    """Fit and judge it. Per point: the residual vector (fitted - measured), its length, and two leave-one-out numbers:
    loo = that point predicted by a fit without it; loo_max / loo_mean = the largest / mean error of the OTHER points after
    refitting without it (a point whose removal makes the rest agree is the bad one)."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    R, t = kabsch(P, Q)
    resid = (P @ R.T + t) - Q
    err = np.linalg.norm(resid, axis=1)
    loo, loo_max, loo_mean = [], [], []
    for i in range(len(P)):
        keep = [j for j in range(len(P)) if j != i]
        Ri, ti = kabsch(P[keep], Q[keep])
        loo.append(float(np.linalg.norm(Ri @ P[i] + ti - Q[i])))
        rest = np.linalg.norm((P[keep] @ Ri.T + ti) - Q[keep], axis=1)
        loo_max.append(float(rest.max()))
        loo_mean.append(float(rest.mean()))
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return {"R": R, "t": t, "T": T, "resid": resid, "errors": [float(e) for e in err], "loo": loo, "loo_max": loo_max,
            "loo_mean": loo_mean, "mean": float(err.mean()), "max": float(err.max()), "rms": float(math.sqrt((err ** 2).mean()))}


def _rot(rv):
    from robot.tcp_offset import rotvec_to_matrix
    return rotvec_to_matrix(rv)


def angle_deg(rv1, rv2):
    """Angle between two orientations given as rotation vectors (from the matrices, so a sign flip near 180 deg does not matter)."""
    c = (np.trace(_rot(rv1).T @ _rot(rv2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def tilt_deg(rv):
    """Angle between the tool's Z axis and the base's -Z axis (0 = the tool points straight down)."""
    z = _rot(rv)[:, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, float(-z[2])))))


def flange_from_tcp(tcp_pose, offset_mm, offset_rotvec):
    """Flange pose (x y z m, rotvec rad) from the active TCP pose and the active TCP offset: T_flange = T_tcp * inverse(T_offset)."""
    from robot.tcp_offset import matrix_to_rotvec, pose_to_matrix
    off = pose_to_matrix(list(np.asarray(offset_mm, float) / 1000.0) + list(offset_rotvec))
    T = pose_to_matrix(tcp_pose) @ np.linalg.inv(off)
    return [float(v) for v in T[:3, 3]] + [float(v) for v in matrix_to_rotvec(T[:3, :3])]


def read_offset(ip):
    """The active TCP offset, read only: RTDE if the robot has it, else the labelled estimate. -> dict (offset_mm, source ...)."""
    from robot.tcp_offset import read_active_offset
    r = read_active_offset(ip)
    return {"offset_mm": [round(v, 2) for v in r["offset_mm"]], "rotvec": [round(v, 4) for v in r["rotvec"]],
            "source": r["source"], "exact": bool(r["exact"])}


def _write_json(path, doc):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)
    os.replace(tmp, path)


def _read_json(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _backup(path):
    """Copy an existing file to <name>_backup_<date-time>.json next to it. -> the backup's path, or None if there was no file."""
    if not os.path.exists(path):
        return None
    stem, ext = os.path.splitext(path)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    dst, k = "%s_backup_%s%s" % (stem, stamp, ext), 1
    while os.path.exists(dst):                          # two saves in one second must not overwrite each other
        k += 1
        dst = "%s_backup_%s_%d%s" % (stem, stamp, k, ext)
    shutil.copy2(path, dst)
    return dst


# ---------------------------------------------------------------------------------------------------------- the app
class CalibApp:
    def __init__(self, cam, arm, capture, folder, robot=None, offset_reader=None, log=print, sample_s=SAMPLE_S):
        """cam: the pose-gated camera (newest(), wait_new(), pose_status()). arm: ArmPose (latest_tcp, tcp_since, since).
        robot: RobotLink or None (only for GRIP / RELEASE). offset_reader: () -> {"offset_mm", "rotvec", ...} (read only)."""
        self.cam, self.arm, self.capture, self.robot = cam, arm, capture, robot
        self.offset_reader, self.log, self.sample_s = offset_reader or (lambda: read_offset(self.arm.ip)), log, sample_s
        self.dir = folder
        self.session_path = os.path.join(folder, "calib_session.json")
        self.out_path = os.path.join(folder, HAND_EYE_FILE)
        self.tests_path = os.path.join(folder, "calib_tests.jsonl")
        self.lock = threading.RLock()
        self.fit_result = None
        self.tests = []
        self.test_count = 0
        self.pending = None                              # a prediction waiting for its Compare
        self.s = self._load_session()
        self.calib = _read_json(self.out_path)

    # -- the session on disk (survives a page reload / restart)
    def _fresh(self):
        return {"created": now_iso(), "capture": copy.deepcopy(self.capture), "points": [], "locked": None, "intr": None, "robot": {}}

    def _load_session(self):
        s = _read_json(self.session_path)
        if not s or not self._same_pose(s.get("capture")):
            return self._fresh()                          # another capture pose: old points are worthless
        s.setdefault("robot", {})
        return s

    def _same_pose(self, other):
        try:
            return max(abs(a - b) for a, b in zip(other["joints_deg"], self.capture["joints_deg"])) <= SAME_POSE_DEG
        except (TypeError, KeyError, ValueError):
            return False

    def _save(self):
        _write_json(self.session_path, self.s)

    # -- helpers
    def _gate(self):
        st = self.cam.pose_status()
        if not st.get("at_pose"):
            raise CalibError("the arm is not at the capture pose (%s)" % (st.get("reason") or "unknown"))
        return st

    def _frame(self):
        f = self.cam.newest()
        if f is None:
            raise CalibError("no good picture yet")
        return f

    def _grab(self, n=MIN_FRAMES, timeout=FRAME_TIMEOUT_S):
        """n different NEW pictures, all taken at the capture pose (the gate stays open meanwhile). -> (frames, intrinsics).
        No lock is held while waiting: the page keeps polling."""
        return grab_frames(self.cam, n, timeout, gate=self._gate)

    def _find(self, pid):
        for p in self.s["points"]:
            if p["id"] == pid:
                return p
        raise CalibError("no camera point %s" % pid)

    def _ref(self):
        """The robot point the tool rotation is compared with: point 1."""
        return self.s["robot"].get("1")

    def _read_still_tcp(self, seconds, need=10, what="the arm"):
        """Average TCP position (mm) over the next `seconds`; refuses if the arm moved. -> (mean mm, spread mm, rows)."""
        t0 = time.time()
        time.sleep(seconds)                                  # (no lock held while waiting: the page keeps polling)
        rows = self.arm.tcp_since(t0)
        if len(rows) < need:
            raise CalibError("no readings from the robot (port 30013)")
        P = np.array([r[1][:3] for r in rows]) * 1000.0
        spread = float((P.max(axis=0) - P.min(axis=0)).max())
        if spread > STILL_MM:
            raise CalibError("%s is moving (%.1f mm in %.1f s): hold still and try again" % (what, spread, seconds))
        return P.mean(axis=0), spread, rows

    # -- 1. camera points
    def click(self, u, v, replace=None):
        with self.lock:
            self._gate()
            if self.s["locked"] and replace is None:
                raise CalibError("the camera points are locked: use Redo on a point, or Unlock")
            if replace is None and len(self.s["points"]) >= MAX_POINTS:
                raise CalibError("%d points are enough" % MAX_POINTS)
            f = self._frame()
            if f.depth_mm is None:
                raise CalibError("this picture has no depth")
            h, w = f.depth_mm.shape
            _pixel_ok(int(round(u)), int(round(v)), w, h)          # refuse the no-depth strip BEFORE waiting for pictures
        frames, intr = self._grab()
        with self.lock:
            if self.s["locked"] and replace is None:
                raise CalibError("the camera points are locked: use Redo on a point, or Unlock")
            xyz, facts = camera_point([f.depth_mm for f in frames], intr, u, v)
            e = {"u": round(float(u), 1), "v": round(float(v), 1), "cam_mm": [round(c, 2) for c in xyz], "depth": facts,
                 "time": now_iso()}
            if replace is None:
                e["id"] = len(self.s["points"]) + 1
                self.s["points"].append(e)
            else:
                e["id"] = self._find(int(replace))["id"]
                self.s["points"] = [e if p["id"] == e["id"] else p for p in self.s["points"]]
            self.fit_result = None
            self._save()
            return {"id": e["id"], "cam_mm": e["cam_mm"], "depth": facts}

    def delete(self, pid):
        with self.lock:
            if self.s["locked"]:
                raise CalibError("locked: Unlock first")
            self._find(int(pid))
            self.s["points"] = [p for p in self.s["points"] if p["id"] != int(pid)]
            for i, p in enumerate(self.s["points"], 1):
                p["id"] = i
            self.fit_result = None
            self._save()

    def lock_points(self):
        with self.lock:
            self._gate()
            if len(self.s["points"]) < MIN_POINTS:
                raise CalibError("at least %d camera points are needed (you have %d)" % (MIN_POINTS, len(self.s["points"])))
            f = self._frame()
            self.s.update(locked=now_iso(), capture=copy.deepcopy(self.capture), intr=dict(f.intr), robot={})
            self.fit_result = None
            self._save()

    def unlock(self):
        """Clear the CAMERA points' lock. The robot points belong to the locked camera points, so they go too."""
        with self.lock:
            self.s.update(locked=None, robot={})
            self.fit_result = None
            self._save()

    def clear_robot(self):
        """Forget every recorded robot point. The camera points stay as they are (locked stays locked)."""
        with self.lock:
            n = len(self.s["robot"])
            self.s["robot"] = {}
            self.fit_result = None
            self._save()
            return n

    # -- 2. robot points
    def gripper(self, word):
        if word not in ("GRIP", "RELEASE"):
            raise CalibError("only GRIP and RELEASE")
        if self.robot is None:
            raise CalibError("no robot link in this run (started with --no-robot): use the gripper buttons on the tablet")
        ok, text = self.robot.gripper(word)
        if not ok:
            raise CalibError(text)
        return {"reply": text}

    def record(self, pid, tcp_name="", anyway=False):
        with self.lock:
            if not self.s["locked"]:
                raise CalibError("lock the camera points first")
            pid = int(pid)
            self._find(pid)
            if pid != 1 and self._ref() is None:
                raise CalibError("record point 1 first: the tool-rotation check compares every point with it")
        mean, spread, rows = self._read_still_tcp(self.sample_s, need=20, what="the arm")
        t0 = rows[0][0]
        last = rows[-1][1]
        rv = last[3:6]
        cols = list(zip(*[q for _t, q in self.arm.since(t0)]))
        joints = [float(np.mean(c)) for c in cols] if cols else None
        off = self.offset_reader()
        off_rv = list(off.get("rotvec") or [0.0, 0.0, 0.0])
        tcp_pose = [float(v) / 1000.0 for v in mean] + [float(v) for v in rv]        # the rotation of the LAST reading (never averaged)
        flange = flange_from_tcp(tcp_pose, off["offset_mm"], off_rv)
        with self.lock:
            ref = self._ref() if pid != 1 else None
            if ref is not None and np.linalg.norm(np.array(off["offset_mm"]) - np.array(ref["tcp_offset_mm"])) > SAME_TCP_MM:
                raise CalibError("the active TCP changed (%s now, %s at point 1): same TCP for every point"
                                 % (off["offset_mm"], ref["tcp_offset_mm"]))
            diff = angle_deg(ref["rotvec"], rv) if ref is not None else 0.0
            if diff > TILT_BLOCK_DEG and not anyway:
                raise TiltBlocked("the tool is rotated %.2f deg away from point 1 (limit %.1f): put it back to the same rotation, "
                                  "or use Record anyway" % (diff, TILT_BLOCK_DEG))
            now = time.time()
            rec = {"id": pid, "robot_mm": [round(float(v), 2) for v in mean], "rotvec": [round(float(v), 4) for v in rv],
                   "tcp_pose": [round(v, 6) for v in tcp_pose], "flange_pose": [round(v, 6) for v in flange],
                   "joints_deg": None if joints is None else [round(j, 3) for j in joints], "readings": len(rows),
                   "still_mm": round(spread, 2), "tcp_offset_mm": off["offset_mm"], "tcp_offset_rotvec": off_rv,
                   "tcp_source": off["source"], "tcp_exact": off["exact"],
                   "tcp_name": (tcp_name or (self._ref() or {}).get("tcp_name") or "").strip(),
                   "tilt_deg": round(tilt_deg(rv), 2), "orient_diff_deg": round(diff, 2), "warn": diff > TILT_BLOCK_DEG,
                   "override": bool(diff > TILT_BLOCK_DEG), "time": now,
                   "time_iso": datetime.datetime.fromtimestamp(now).isoformat(timespec="milliseconds")}
            self.s["robot"][str(pid)] = rec
            self.fit_result = None
            self._save()
            return rec

    def _robot_view(self):
        """The recorded robot points as the page / fit see them: tilt (a) and rotation vs point 1 (b) are computed NOW, so
        re-recording point 1 is reflected in every other row."""
        ref = self._ref()
        out = {}
        for k, r in self.s["robot"].items():
            v = dict(r)
            v["tilt_deg"] = round(tilt_deg(r["rotvec"]), 2)
            d = 0.0 if ref is None or r is ref else angle_deg(ref["rotvec"], r["rotvec"])
            v["orient_diff_deg"], v["warn"] = round(d, 2), d > TILT_BLOCK_DEG
            out[k] = v
        return out

    # -- 3. fit
    def fit(self):
        with self.lock:
            if not self.s["locked"]:
                raise CalibError("lock the camera points first")
            view = self._robot_view()
            ids = [p["id"] for p in self.s["points"] if str(p["id"]) in view]
            if len(ids) < MIN_POINTS:
                raise CalibError("at least %d points need a robot position (%d recorded)" % (MIN_POINTS, len(ids)))
            cam = {p["id"]: p for p in self.s["points"]}
            P = [cam[i]["cam_mm"] for i in ids]
            Q = [view[str(i)]["robot_mm"] for i in ids]
            rep = fit_report(P, Q)
            rows = []
            for k, i in enumerate(ids):
                dx, dy, dz = (float(x) for x in rep["resid"][k])
                r = view[str(i)]
                rows.append({"id": i, "dx": round(dx, 2), "dy": round(dy, 2), "dz": round(dz, 2),
                             "xy_mm": round(math.hypot(dx, dy), 2), "z_mm": round(abs(dz), 2), "error_mm": round(rep["errors"][k], 2),
                             "loo_mm": round(rep["loo"][k], 2), "loo_max_mm": round(rep["loo_max"][k], 2),
                             "loo_mean_mm": round(rep["loo_mean"][k], 2), "tilt_deg": r["tilt_deg"],
                             "orient_diff_deg": r["orient_diff_deg"], "warn": r["warn"], "override": bool(r.get("override"))})
            bad = [r["id"] for r in rows if r["error_mm"] > MAX_ERR_MM]
            worst = max(rows, key=lambda r: r["error_mm"])["id"]
            best_drop = min(rows, key=lambda r: r["loo_max_mm"])["id"]
            xy, zz = [r["xy_mm"] for r in rows], [r["z_mm"] for r in rows]
            res = {"n": len(ids), "mean_mm": round(rep["mean"], 2), "max_mm": round(rep["max"], 2), "rms_mm": round(rep["rms"], 2),
                   "mean_xy_mm": round(sum(xy) / len(xy), 2), "max_xy_mm": max(xy), "mean_z_mm": round(sum(zz) / len(zz), 2), "max_z_mm": max(zz),
                   "rows": rows, "bad": bad, "worst": worst, "best_drop": best_drop, "saved": False, "limit_mm": MAX_ERR_MM,
                   "file": self.out_path, "backup": None, "time": now_iso()}
            if rep["max"] <= MAX_ERR_MM and len(ids) >= MIN_POINTS:
                ref = view.get("1") or view[str(ids[0])]
                points = []
                for i, e in zip(ids, rep["errors"]):
                    r = view[str(i)]
                    points.append({"id": i, "pixel": [cam[i]["u"], cam[i]["v"]], "cam_mm": cam[i]["cam_mm"], "depth": cam[i].get("depth"),
                                   "robot_mm": r["robot_mm"], "tcp_pose": r.get("tcp_pose"), "flange_pose": r.get("flange_pose"),
                                   "joints_deg": r["joints_deg"], "tool_rotvec": r["rotvec"], "tilt_deg": r["tilt_deg"],
                                   "orient_diff_deg": r["orient_diff_deg"], "tilt_override": bool(r.get("override")),
                                   "time": r.get("time_iso"), "error_mm": round(e, 2)})
                doc = {"saved": now_iso(), "method": "Kabsch 3D-3D, camera (at the capture pose) -> robot base", "units": "mm",
                       "T_base_cam": [[round(float(v), 6) for v in row] for row in rep["T"]], "n_points": len(ids),
                       "mean_mm": res["mean_mm"], "max_mm": res["max_mm"], "rms_mm": res["rms_mm"],
                       "mean_xy_mm": res["mean_xy_mm"], "max_xy_mm": res["max_xy_mm"], "mean_z_mm": res["mean_z_mm"], "max_z_mm": res["max_z_mm"],
                       "reference_orientation": {"point": int(ref["id"]), "rotvec": ref["rotvec"], "note": "rx, ry, rz of robot point 1 (rad)"},
                       "tcp_name": ref["tcp_name"], "tcp_offset_mm": ref["tcp_offset_mm"], "tcp_offset_rotvec": ref.get("tcp_offset_rotvec"),
                       "tcp_source": ref["tcp_source"], "tcp_exact": ref["tcp_exact"],
                       "table_z_mm": round(float(np.mean([view[str(i)]["robot_mm"][2] for i in ids])), 2),
                       "table_z_note": "mean base Z of ALL robot points: the table height ONLY if every point was on the tabletop (check the z spread; a raised-block point would stand out by tens of mm)",
                       "capture_pose": self.s["capture"], "intrinsics": self.s["intr"],
                       "camera_points_locked": self.s["locked"], "points": points}
                try:                                   # eye-in-hand: the fixed camera -> flange transform, for pictures from any pose
                    from .viewpose import flange_cam_from
                    doc["T_flange_cam"] = [[round(float(v), 6) for v in row] for row in flange_cam_from(doc)]
                except ValueError as e:
                    self.log("calibration: no camera-to-flange transform (%s)" % e)
                try:
                    res["backup"] = _backup(self.out_path)
                except OSError as e:
                    raise CalibError("not saved: could not back up the old %s (%s)" % (HAND_EYE_FILE, e))
                _write_json(self.out_path, doc)
                self.calib = doc
                res["saved"] = True
            self.fit_result = res
            return res

    # -- 4. test: predict (arm at the capture pose), then Compare (fingertip on the spot)
    def _calibrated(self):
        if self.calib is None:
            raise CalibError("no saved calibration yet: Fit first (max error <= %.0f mm, >= %d points)" % (MAX_ERR_MM, MIN_POINTS))
        if not self._same_pose(self.calib.get("capture_pose")):
            raise CalibError("the saved calibration was made at another capture pose")

    def predict(self, u, v):
        with self.lock:
            self._calibrated()
            self._gate()
            f = self._frame()
            if f.depth_mm is not None:
                h, w = f.depth_mm.shape
                _pixel_ok(int(round(u)), int(round(v)), w, h)
        frames, intr = self._grab()
        with self.lock:
            xyz, facts = camera_point([f.depth_mm for f in frames], intr, u, v)
            T = np.array(self.calib["T_base_cam"])
            pred = T[:3, :3] @ np.array(xyz) + T[:3, 3]
            self.test_count += 1
            self.pending = {"n": self.test_count, "pixel": [round(float(u), 1), round(float(v), 1)], "cam_mm": [round(c, 1) for c in xyz],
                            "predicted_mm": [round(float(x), 1) for x in pred], "depth": facts, "time": now_iso()}
            return self.pending

    def compare(self):
        with self.lock:
            self._calibrated()
            pend = self.pending
            if pend is None:
                raise CalibError("click a pixel first (arm at the capture pose): that gives the prediction to compare with")
            if self.cam.pose_status().get("at_pose"):
                raise CalibError("the arm is still at the capture pose: freedrive the fingertip onto the spot first")
        real, _spread, rows = self._read_still_tcp(min(self.sample_s, 0.3), need=10, what="the arm")
        off = self.offset_reader()
        cal_off = self.calib.get("tcp_offset_mm")
        if cal_off is not None and np.linalg.norm(np.array(off["offset_mm"]) - np.array(cal_off)) > SAME_TCP_MM:
            raise CalibError("the active TCP (%s) is not the one the calibration was made with (%s)" % (off["offset_mm"], cal_off))
        with self.lock:
            if self.pending is not pend:
                raise CalibError("the prediction changed meanwhile: press Compare again")
            d = real - np.array(pend["predicted_mm"])
            e = {"n": pend["n"], "pixel": pend["pixel"], "predicted_mm": pend["predicted_mm"], "real_mm": [round(float(x), 1) for x in real],
                 "diff_mm": [round(float(x), 1) for x in d], "xy_mm": round(float(np.hypot(d[0], d[1])), 1), "z_mm": round(abs(float(d[2])), 1),
                 "total_mm": round(float(np.linalg.norm(d)), 1), "tcp_pose": [round(float(v), 6) for v in rows[-1][1]],
                 "tcp_offset_mm": off["offset_mm"], "predicted_at": pend["time"], "time": now_iso()}
            self.tests.append(e)
            self.tests = self.tests[-30:]
            self.pending = None
            os.makedirs(self.dir, exist_ok=True)
            with open(self.tests_path, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(e) + "\n")
            return e

    # -- what the page shows
    def state(self):
        with self.lock:
            st = self.cam.pose_status()
            tcp, t = self.arm.latest_tcp()
            view = self._robot_view()
            ref = self._ref()
            live = None
            if tcp is not None and time.time() - t < 1.0:
                live = {"xyz_mm": [round(v * 1000.0, 1) for v in tcp[:3]], "rotvec": [round(v, 4) for v in tcp[3:]],
                        "tilt_deg": round(tilt_deg(tcp[3:]), 2),
                        "orient_diff_deg": None if ref is None else round(angle_deg(ref["rotvec"], tcp[3:]), 2)}
            link = None
            if self.robot is not None:
                link = bool(self.robot.state().get("linked"))
            return {"enabled": True, "gate": {"at_pose": bool(st.get("at_pose")), "reason": st.get("reason", ""),
                                               "max_diff_deg": st.get("max_diff_deg")},
                    "capture_saved": self.capture.get("saved"), "points": self.s["points"], "locked": self.s["locked"],
                    "robot": view, "live_tcp": live, "robot_link": link,
                    "fit": self.fit_result, "limits": {"min_points": MIN_POINTS, "max_err_mm": MAX_ERR_MM, "tilt_limit_deg": TILT_BLOCK_DEG,
                                                       "min_frames": MIN_FRAMES, "no_depth_left_px": NO_DEPTH_LEFT_PX},
                    "calibration": None if self.calib is None else {k: self.calib.get(k) for k in
                                                                    ("saved", "n_points", "mean_mm", "max_mm", "tcp_name", "tcp_offset_mm")},
                    "calibration_matches_pose": self.calib is not None and self._same_pose(self.calib.get("capture_pose")),
                    "pending": self.pending, "tests": self.tests[-10:]}

    # -- HTTP (called by ControlApp for /api/calib/*; local requests only for POST)
    def http_get(self, h, path):
        if path == "/api/calib/state":
            return h._json(self.state())
        return h._send(404, "not found", "text/plain")

    def http_post(self, h, path, body):
        act = path[len("/api/calib/"):]
        try:
            if act == "click":
                return h._json(dict(ok=True, **self.click(float(body["u"]), float(body["v"]), body.get("replace"))))
            if act == "delete":
                self.delete(body["id"])
            elif act == "lock":
                self.lock_points()
            elif act == "unlock":
                self.unlock()
            elif act == "clear_robot":
                if body.get("confirm") is not True:
                    raise CalibError("not confirmed")
                return h._json({"ok": True, "cleared": self.clear_robot()})
            elif act == "record":
                return h._json({"ok": True, "point": self.record(body["id"], str(body.get("tcp_name") or ""), body.get("anyway") is True)})
            elif act == "fit":
                return h._json({"ok": True, "fit": self.fit()})
            elif act == "predict":
                return h._json({"ok": True, "pending": self.predict(float(body["u"]), float(body["v"]))})
            elif act == "compare":
                return h._json({"ok": True, "test": self.compare()})
            elif act == "gripper":
                if body.get("confirm") is not True:
                    raise CalibError("not confirmed")
                return h._json(dict(ok=True, **self.gripper(str(body.get("word")))))
            else:
                return h._send(404, "not found", "text/plain")
        except TiltBlocked as e:
            return h._json({"ok": False, "error": str(e), "tilt_blocked": True})
        except CalibError as e:
            return h._json({"ok": False, "error": str(e)})
        except (KeyError, TypeError, ValueError):
            return h._json({"ok": False, "error": "bad request"}, 400)
        except (OSError, ConnectionError) as e:
            return h._json({"ok": False, "error": "robot not reachable: %s" % e})
        return h._json({"ok": True})
