"""calib.py - camera -> robot calibration for the WRIST camera (case A: fixed capture pose). The /calib page talks to CalibApp.

NOTHING HERE MOVES THE ARM. You move it by hand (freedrive). The PC only reads (port 30013, RTDE tcp_offset) - plus the two
gripper words GRIP / RELEASE through the robot script, only on a button press that you confirm.

    1. camera points  click each sticker on the picture taken at the capture pose (pose gate open); 3D point in the camera frame
                      = median depth of a 5x5 patch + the intrinsics. "Lock" saves them with the capture pose.
    2. robot points   for each sticker: freedrive the closed fingertip onto it (tool vertical, same rotation) and Record: the TCP
                      position is averaged over 0.5 s (the arm must stand still), stored with the active TCP offset.
    3. fit            Kabsch (rigid 3D-3D) camera -> robot base. Saved to data/calib/camera_to_robot_usb.json ONLY if the
                      largest point error is <= 5 mm; otherwise the bad points are shown so they can be redone.
    4. test           freedrive the fingertip anywhere, click that spot in the (capture-pose) picture: predicted vs real, in mm.

Units: millimetres everywhere in the files (camera frame: x right, y down, z forward; robot: base frame).
"""
import copy
import datetime
import json
import math
import os
import threading
import time

import numpy as np

PATCH = 5                    # pixels, median of a PATCH x PATCH window of the aligned depth
MIN_VALID = 0.6              # share of the patch that must have a depth reading
MAX_SPREAD_MM = 15.0         # depth range inside the patch; more = an edge, not a flat spot
MAX_ERR_MM = 5.0             # save only if every point is within this
MIN_POINTS = 6
MAX_POINTS = 16
SAMPLE_S = 0.5               # a robot point is the mean of this long of readings
STILL_MM = 0.5               # ... and the TCP must not have moved more than this meanwhile
WARN_DEG = 3.0               # tool orientation differing from the first robot point by more than this: warning
SAME_TCP_MM = 0.5            # the active TCP offset must stay the same for every point
SAME_POSE_DEG = 0.01         # a saved calibration is only used with the capture pose it was made at


class CalibError(ValueError):
    pass


def now_iso():
    return datetime.datetime.now().isoformat(timespec="seconds")


# ---------------------------------------------------------------------------------------------------------- maths
def camera_point(depth_mm, intr, u, v, patch=PATCH):
    """(x, y, z) in mm in the camera frame for pixel (u, v) of the colour picture (depth is aligned to colour), and facts."""
    if depth_mm is None:
        raise CalibError("this picture has no depth")
    h, w = depth_mm.shape
    r = patch // 2
    u, v = int(round(u)), int(round(v))
    if not (r <= u < w - r and r <= v < h - r):
        raise CalibError("too close to the picture edge")
    win = depth_mm[v - r:v + r + 1, u - r:u + r + 1].astype(np.float64)
    ok = win[win > 0]
    if ok.size < MIN_VALID * win.size:
        raise CalibError("no depth reading here (%d of %d pixels valid): click a flat, matt spot" % (ok.size, win.size))
    spread = float(ok.max() - ok.min())
    if spread > MAX_SPREAD_MM:
        raise CalibError("the depth jumps by %.0f mm inside the patch (an edge): click the centre of the sticker" % spread)
    z = float(np.median(ok))
    return [(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z], \
        {"valid": int(ok.size), "of": int(win.size), "spread_mm": round(spread, 1)}


def kabsch(P, Q):
    """Rigid transform with  Q ~ R P + t  (no scale, no mirror). P, Q: n x 3."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    cp, cq = P.mean(axis=0), Q.mean(axis=0)
    U, _S, Vt = np.linalg.svd((P - cp).T @ (Q - cq))
    d = 1.0 if np.linalg.det(Vt.T @ U.T) >= 0 else -1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, cq - R @ cp


def fit_report(P, Q):
    """Fit and judge it: per-point error, mean / max / rms, and leave-one-out error (that point predicted by a fit without it)."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    R, t = kabsch(P, Q)
    err = np.linalg.norm((P @ R.T + t) - Q, axis=1)
    loo = []
    for i in range(len(P)):
        keep = [j for j in range(len(P)) if j != i]
        Ri, ti = kabsch(P[keep], Q[keep])
        loo.append(float(np.linalg.norm(Ri @ P[i] + ti - Q[i])))
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return {"R": R, "t": t, "T": T, "errors": [float(e) for e in err], "loo": loo, "mean": float(err.mean()),
            "max": float(err.max()), "rms": float(math.sqrt((err ** 2).mean()))}


def _rot(rv):
    from robot.tcp_offset import rotvec_to_matrix
    return rotvec_to_matrix(rv)


def angle_deg(rv1, rv2):
    """Angle between two orientations given as rotation vectors."""
    c = (np.trace(_rot(rv1).T @ _rot(rv2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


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


# ---------------------------------------------------------------------------------------------------------- the app
class CalibApp:
    def __init__(self, cam, arm, capture, folder, robot=None, offset_reader=None, log=print, sample_s=SAMPLE_S):
        """cam: the pose-gated camera (newest(), pose_status()). arm: ArmPose (latest_tcp, tcp_since, since).
        robot: RobotLink or None (only for GRIP / RELEASE). offset_reader: () -> {"offset_mm", ...} (read only)."""
        self.cam, self.arm, self.capture, self.robot = cam, arm, capture, robot
        self.offset_reader, self.log, self.sample_s = offset_reader or (lambda: read_offset(self.arm.ip)), log, sample_s
        self.dir = folder
        self.session_path = os.path.join(folder, "calib_session.json")
        self.out_path = os.path.join(folder, "camera_to_robot_usb.json")
        self.tests_path = os.path.join(folder, "calib_tests.jsonl")
        self.lock = threading.RLock()
        self.fit_result = None
        self.tests = []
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

    def _find(self, pid):
        for p in self.s["points"]:
            if p["id"] == pid:
                return p
        raise CalibError("no camera point %s" % pid)

    # -- 1. camera points
    def click(self, u, v, replace=None):
        with self.lock:
            self._gate()
            if self.s["locked"] and replace is None:
                raise CalibError("the camera points are locked: use Redo on a point, or Unlock")
            if replace is None and len(self.s["points"]) >= MAX_POINTS:
                raise CalibError("%d points are enough" % MAX_POINTS)
            f = self._frame()
            xyz, facts = camera_point(f.depth_mm, f.intr, u, v)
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
            return {"id": e["id"], "cam_mm": e["cam_mm"]}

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
        with self.lock:
            self.s.update(locked=None, robot={})
            self.fit_result = None
            self._save()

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

    def record(self, pid, tcp_name=""):
        with self.lock:
            if not self.s["locked"]:
                raise CalibError("lock the camera points first")
            pid = int(pid)
            self._find(pid)
        t0 = time.time()
        time.sleep(self.sample_s)                           # (no lock held while waiting: the page keeps polling)
        rows = self.arm.tcp_since(t0)
        if len(rows) < 20:
            raise CalibError("no readings from the robot (port 30013)")
        P = np.array([r[1][:3] for r in rows]) * 1000.0
        spread = float((P.max(axis=0) - P.min(axis=0)).max())
        if spread > STILL_MM:
            raise CalibError("the arm is moving (%.1f mm in %.1f s): hold still and press Record again" % (spread, self.sample_s))
        rv = rows[-1][1][3:6]
        cols = list(zip(*[q for _t, q in self.arm.since(t0)]))
        joints = [float(np.mean(c)) for c in cols] if cols else None
        off = self.offset_reader()
        with self.lock:
            others = sorted((r for k, r in self.s["robot"].items() if int(k) != pid), key=lambda r: r["time"])
            ref = others[0] if others else None
            if ref is not None and np.linalg.norm(np.array(off["offset_mm"]) - np.array(ref["tcp_offset_mm"])) > SAME_TCP_MM:
                raise CalibError("the active TCP changed (%s now, %s at the first point): same TCP for every point"
                                 % (off["offset_mm"], ref["tcp_offset_mm"]))
            diff = angle_deg(ref["rotvec"], rv) if ref is not None else 0.0
            rec = {"id": pid, "robot_mm": [round(float(v), 2) for v in P.mean(axis=0)], "rotvec": [round(float(v), 4) for v in rv],
                   "joints_deg": None if joints is None else [round(j, 3) for j in joints], "readings": len(rows),
                   "still_mm": round(spread, 2), "tcp_offset_mm": off["offset_mm"], "tcp_source": off["source"],
                   "tcp_exact": off["exact"], "tcp_name": (tcp_name or (ref or {}).get("tcp_name") or "").strip(),
                   "orient_diff_deg": round(diff, 2), "warn": diff > WARN_DEG, "time": time.time()}
            self.s["robot"][str(pid)] = rec
            self.fit_result = None
            self._save()
            return rec

    # -- 3. fit
    def fit(self):
        with self.lock:
            if not self.s["locked"]:
                raise CalibError("lock the camera points first")
            ids = [p["id"] for p in self.s["points"] if str(p["id"]) in self.s["robot"]]
            if len(ids) < MIN_POINTS:
                raise CalibError("at least %d points need a robot position (%d recorded)" % (MIN_POINTS, len(ids)))
            cam = {p["id"]: p for p in self.s["points"]}
            P = [cam[i]["cam_mm"] for i in ids]
            Q = [self.s["robot"][str(i)]["robot_mm"] for i in ids]
            rep = fit_report(P, Q)
            rows = [{"id": i, "error_mm": round(e, 2), "loo_mm": round(l, 2), "orient_diff_deg": self.s["robot"][str(i)]["orient_diff_deg"],
                     "warn": self.s["robot"][str(i)]["warn"]} for i, e, l in zip(ids, rep["errors"], rep["loo"])]
            bad = [r["id"] for r in rows if r["error_mm"] > MAX_ERR_MM]
            worst = max(rows, key=lambda r: r["error_mm"])["id"]
            res = {"n": len(ids), "mean_mm": round(rep["mean"], 2), "max_mm": round(rep["max"], 2), "rms_mm": round(rep["rms"], 2),
                   "rows": rows, "bad": bad, "worst": worst, "saved": False, "limit_mm": MAX_ERR_MM, "time": now_iso()}
            if rep["max"] <= MAX_ERR_MM:
                first = self.s["robot"][str(ids[0])]
                points = []
                for i, e in zip(ids, rep["errors"]):
                    r = self.s["robot"][str(i)]
                    points.append({"id": i, "pixel": [cam[i]["u"], cam[i]["v"]], "cam_mm": cam[i]["cam_mm"], "robot_mm": r["robot_mm"],
                                   "joints_deg": r["joints_deg"], "tool_rotvec": r["rotvec"], "orient_diff_deg": r["orient_diff_deg"],
                                   "error_mm": round(e, 2)})
                doc = {"saved": now_iso(), "method": "Kabsch 3D-3D, camera (at the capture pose) -> robot base", "units": "mm",
                       "T_base_cam": [[round(float(v), 6) for v in row] for row in rep["T"]], "n_points": len(ids),
                       "mean_mm": res["mean_mm"], "max_mm": res["max_mm"], "rms_mm": res["rms_mm"],
                       "tcp_name": first["tcp_name"], "tcp_offset_mm": first["tcp_offset_mm"], "tcp_source": first["tcp_source"],
                       "tcp_exact": first["tcp_exact"], "capture_pose": self.s["capture"], "intrinsics": self.s["intr"],
                       "camera_points_locked": self.s["locked"], "points": points}
                _write_json(self.out_path, doc)
                self.calib = doc
                res["saved"] = True
            self.fit_result = res
            return res

    # -- 4. test
    def test(self, u, v):
        with self.lock:
            if self.calib is None:
                raise CalibError("no saved calibration yet: Fit first (max error <= %.0f mm)" % MAX_ERR_MM)
            if not self._same_pose(self.calib.get("capture_pose")):
                raise CalibError("the saved calibration was made at another capture pose")
            f = self._frame()                       # the last good picture: the one taken at the capture pose
            xyz, _facts = camera_point(f.depth_mm, f.intr, u, v)
            T = np.array(self.calib["T_base_cam"])
        pred = (T[:3, :3] @ np.array(xyz) + T[:3, 3])
        t0 = time.time()
        time.sleep(min(self.sample_s, 0.3))
        rows = self.arm.tcp_since(t0)
        if len(rows) < 10:
            raise CalibError("no readings from the robot (port 30013)")
        P = np.array([r[1][:3] for r in rows]) * 1000.0
        if float((P.max(axis=0) - P.min(axis=0)).max()) > STILL_MM:
            raise CalibError("the arm is moving: hold still and click again")
        real = P.mean(axis=0)
        d = real - pred
        with self.lock:
            e = {"n": len(self.tests) + 1, "pixel": [round(float(u), 1), round(float(v), 1)], "predicted_mm": [round(float(x), 1) for x in pred],
                 "real_mm": [round(float(x), 1) for x in real], "diff_mm": [round(float(x), 1) for x in d],
                 "xy_mm": round(float(np.hypot(d[0], d[1])), 1), "total_mm": round(float(np.linalg.norm(d)), 1), "time": now_iso()}
            self.tests.append(e)
            self.tests = self.tests[-30:]
            os.makedirs(self.dir, exist_ok=True)
            with open(self.tests_path, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(e) + "\n")
            return e

    # -- what the page shows
    def state(self):
        with self.lock:
            st = self.cam.pose_status()
            tcp, t = self.arm.latest_tcp()
            ref = sorted(self.s["robot"].values(), key=lambda r: r["time"])
            live = None
            if tcp is not None and time.time() - t < 1.0:
                live = {"xyz_mm": [round(v * 1000.0, 1) for v in tcp[:3]], "rotvec": [round(v, 4) for v in tcp[3:]],
                        "orient_diff_deg": None if not ref else round(angle_deg(ref[0]["rotvec"], tcp[3:]), 2)}
            link = None
            if self.robot is not None:
                link = bool(self.robot.state().get("linked"))
            return {"enabled": True, "gate": {"at_pose": bool(st.get("at_pose")), "reason": st.get("reason", ""),
                                               "max_diff_deg": st.get("max_diff_deg")},
                    "capture_saved": self.capture.get("saved"), "points": self.s["points"], "locked": self.s["locked"],
                    "robot": {k: v for k, v in self.s["robot"].items()}, "live_tcp": live, "robot_link": link,
                    "fit": self.fit_result, "limits": {"min_points": MIN_POINTS, "max_err_mm": MAX_ERR_MM, "warn_deg": WARN_DEG},
                    "calibration": None if self.calib is None else {k: self.calib.get(k) for k in
                                                                    ("saved", "n_points", "mean_mm", "max_mm", "tcp_name", "tcp_offset_mm")},
                    "calibration_matches_pose": self.calib is not None and self._same_pose(self.calib.get("capture_pose")),
                    "tests": self.tests[-10:]}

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
            elif act == "record":
                return h._json({"ok": True, "point": self.record(body["id"], str(body.get("tcp_name") or ""))})
            elif act == "fit":
                return h._json({"ok": True, "fit": self.fit()})
            elif act == "test":
                return h._json({"ok": True, "test": self.test(float(body["u"]), float(body["v"]))})
            elif act == "gripper":
                if body.get("confirm") is not True:
                    raise CalibError("not confirmed")
                return h._json(dict(ok=True, **self.gripper(str(body.get("word")))))
            else:
                return h._send(404, "not found", "text/plain")
        except CalibError as e:
            return h._json({"ok": False, "error": str(e)})
        except (KeyError, TypeError, ValueError):
            return h._json({"ok": False, "error": "bad request"}, 400)
        except (OSError, ConnectionError) as e:
            return h._json({"ok": False, "error": "robot not reachable: %s" % e})
        return h._json({"ok": True})
