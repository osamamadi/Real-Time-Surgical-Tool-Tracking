"""The main screen (monitor mode, the default): watch + plan + grab.
Between Start and Stop the robot takes one picture every few seconds and the kit is counted automatically.
After every look the brain (tray_brain: Brain, planner, priority.py) gives the removal plan 1 -> 2 -> 3.
ONE action: "Grab <plan step 1>" = countdown -> HOVER above the tool -> 2 s -> HOME -> watching resumes.
A tool that leaves after its Grab is "Out" (expected); one that disappears without a Grab is MISSING.
AUTO (toggle, only while watching): plan step 1 steady -> countdown + beep -> the same Grab sequence -> "Take the
<tool>" -> the next cycle only after that tool is seen gone (OUT_N looks). Any doubt turns AUTO off.

Safety (real robot):
  * Start: a COUNTDOWN-second "Hands out of the tray", then ONE LOCATE (the arm may go to its camera pose).
  * every look after that: WATCH - the robot itself refuses unless the arm is ALREADY at the camera pose
    ("ERR WATCH not_at_camera_pose"): watching stops, the screen says "Arm moved - press Start".
  * automatic looks: PING / LOCATE / WATCH / QUIT only. HOVER / HOME are sent ONLY by grab() (after the
    countdown) and by Start when the arm is away (countdown -> HOME). Each through robot_guard (exact match).
  * Stop, E-stop, protective stop, lost link: watching stops; Start again.

Counting, per kit tool (no flicker):
  on tray   seen (passing the phantom guard) in PRESENT_N looks in a row
  MISSING   absent in ABSENT_N looks in a row ("missing since" = the first absent look)
  not sure  in between
  back      a MISSING tool seen again PRESENT_N looks in a row (shown for BACK_SHOW looks, then on tray)
Phantom guard: a detection counts only if its type is in the kit, its height fits the tool, and it lies inside the
camera's workspace. A kit tool that IS in the camera's list but fails the guard is "not sure" - never MISSING
(MISSING needs the tool to be absent from the list itself). One look where it passes again takes it out of
MISSING at once (to "not sure"); "back" after PRESENT_N looks in a row.
"""
import datetime
import json
import math
import re
import threading
import time

import priority as P
from brain.tools import ToolLibrary, world_shape

from . import count as C
from . import fusion as F
from .calib import project
from .engine import ARM, ARM_VERSIONS
from .sources import ArmInterrupted, LookFailed, NotAtPose, NotReady

EVERY = 3.0
COUNTDOWN = 3.0
ABSENT_N = 3
PRESENT_N = 2
BACK_SHOW = 3
STEADY_MM = 5.0            # Grab: seen in the last 2 looks, moved less than this
HOLD = 2.0                 # Grab: seconds above the tool (stage B: the gripper closes / opens here)
OUT_N = 2                  # a grabbed tool unseen in this many looks in a row = "Out" (the AUTO handshake)
TAKE_WAIT = 60.0           # AUTO: the grabbed tool still on the tray after this many seconds -> AUTO off
UNSTEADY_WAIT = 15.0       # AUTO: plan step 1 not steady / not seen for this long -> AUTO off
# resting height bands (mm), by tool name. Real Eyes readings 17-18 Nov 2026: stick 6.1-9.0, scissors 7.7-9.3,
# round box 17.9-29.3 (it reads lower in some places of the tray). Wide on purpose: the band only has to keep
# a flat tool and the box apart. A detection outside its band is "not sure", never "missing".
Z_BAND = {"stick": (3.0, 13.0), "scissors": (3.0, 14.0), "round box": (15.0, 35.0)}
# the Eyes workspace (yellow rectangle on the picture), robot mm, from the calibration of 18 Nov
WORKSPACE = [(-508.0, -221.0), (-540.0, 346.0), (-215.0, 336.0), (-186.0, -236.0)]
WORDS = {"watching": "Watching", "taking": "Taking a picture", "stopped": "Stopped", "notready": "Robot not ready",
         "safety": "Safety stop", "moved": "Arm away - press Start", "away": "Arm away - press Start",
         "countdown": "Starting", "paused": "Paused", "offline": "Offline pictures"}
VIEWS = ("eyes", "sam", "both")
SAM_WATCH_ONLY = "SAM mode: watching only"
NOT_AGREED = "Eyes+SAM not agreed"
AGREE_MM = 30.0            # Both: the plan's tool and an Eyes+SAM "agree" row this close = the same tool


def inside(poly, x, y):
    n, c = len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def _now():
    return datetime.datetime.now().strftime("%H:%M:%S")


class Monitor:
    page = "monitor.html"
    manual = True

    def __init__(self, source, store, names_path=None, calib=None, every=EVERY, countdown=COUNTDOWN,
                 z_band=None, workspace=None, absent_n=ABSENT_N, present_n=PRESENT_N, auto_start=False,
                 make_brain=None, hold=HOLD, take_wait=TAKE_WAIT, unsteady_wait=UNSTEADY_WAIT):
        self.source, self.store, self.calib = source, store, calib
        self.every, self.countdown = every, countdown
        self.absent_n, self.present_n = absent_n, present_n
        self.lib = ToolLibrary(names_path) if names_path else ToolLibrary(None)
        if hasattr(source, "specs") and source.specs():
            self.lib.specs.update(source.specs())
        names = {t: s.name for t, s in self.lib.specs.items() if s.name != "type%d" % t}
        self.kit = [dict(it, name=names.get(it["type"], it["name"])) for it in store.active_kit(C.DEFAULT_KIT)]
        self.z_band = Z_BAND if z_band is None else z_band
        self.workspace = WORKSPACE if workspace is None else workspace
        self.lock = threading.RLock()
        self.stop_ev = threading.Event()
        self.thread = None
        self.camera = None
        self.phase = "stopped"            # stopped | countdown | watching
        self.reason = "stopped"           # why it is stopped: stopped | notready | safety | moved
        self.busy = False
        self.due = None                   # countdown end (monotonic)
        self.next_look = 0.0
        self.look_no = 0
        self.run_id = None
        self.last_dets, self.ignored = [], []
        self.events = []
        self.updated = None
        self.pic_look = None              # the look the picture on screen belongs to
        self.auto_start = auto_start      # replay / sim: start by itself
        self.make_brain, self.brain, self.rep = make_brain, None, None
        self.hold = hold
        self.press = None                 # Grab countdown: {"kind": "grab" | "start", "due", "where", "track", "type"}
        self.where = None                 # while the arm moves: "Arm -> above stick" / "Arm -> camera pose"
        self.away = False                 # the arm is not (known to be) at the camera pose
        self.message = ""
        self.stop_seq = False
        self.take_wait, self.unsteady_wait = take_wait, unsteady_wait
        self.auto, self.auto_off, self.auto_n = False, "", 0
        self.waiting = None               # {"key", "name", "since"}: the grabbed tool the person must take now
        self.unsteady_since = None
        # SAM 3 (optional, robot mode): the source switch Eyes | SAM | Both, see fusion.py
        self.sam = None                   # sam_client.SamClient
        self.frames = None                # sam_client.FrameLog (dataset: every picture + Eyes + SAM)
        self.view = "eyes"
        self.frame_seq = int(time.time())  # picture ids, unique across runs (the service keeps its last result)
        self.frame_look = {}              # picture id -> {"look", "eyes": [Detection], "taken"}
        self.last_eyes = []               # Eyes detections of the latest look (before the phantom guard)
        self.fusion, self.sam_frame, self.sam_res = [], None, None
        # one-shot SAM (laptop): "SAM on this picture" - the result is only SHOWN: never counted, never planned,
        # never sent to the arm. sam_mode "live" = the Eyes | SAM | Both switch (GPU PC).
        self.sam_mode = "oneshot"
        self.sam_area = None              # robot-mm polygon SAM masks must lie in (None: the Eyes workspace)
        self.offsets = None               # sam_offsets.Offsets: Eyes point vs mask centre, learned per tool
        self.shot = None                  # {"fid", "look", "eyes", "started", "taken", "state", "res", "rows", "error"}
        self._reset_tools()

    # ------------------------------------------------------------------ one-shot SAM
    SHOT_TIMEOUT = 600.0

    def sam_shot(self):
        """Send the picture on screen to SAM once. Returns at once; the count goes on."""
        with self.lock:
            if self.sam is None:
                return False, "SAM is not connected (start the dashboard with --sam-url)."
            if self.shot is not None and self.shot["state"] == "working":
                return False, "SAM is still working on the last picture."
            jpeg = self.camera.latest()[0] if self.camera is not None else None
            if not jpeg:
                return False, "No picture yet: press Start first."
            st = self.sam.status()["state"]
            if st in ("off", "error"):
                return False, "SAM off: start the SAM service first."
            if st == "loading":
                return False, "SAM is still loading its model, try again in a minute."
            self.frame_seq += 1
            fid = self.frame_seq
            same = self.pic_look is not None and self.pic_look == self.look_no
            eyes = list(self.last_eyes) if same else []
            self.frame_look[fid] = {"look": self.pic_look, "eyes": eyes, "taken": time.time()}
            self.shot = {"fid": fid, "look": self.pic_look, "eyes": eyes, "started": time.monotonic(),
                         "taken": self.camera.taken if self.camera is not None else None, "state": "working",
                         "res": None, "rows": [], "error": ""}
            self.sam.submit(fid, jpeg)
            self._event("sam", "-", "SAM on the picture of look %s" % self.pic_look)
            return True, ""

    def open_picture(self, key):
        """Offline (--source pictures): show a saved picture with the Eyes items saved with it."""
        src = self.source
        if getattr(src, "kind", "") != "pictures":
            return False, "Only offline (python -m or_dashboard --source pictures)."
        with self.lock:
            if self.shot is not None and self.shot["state"] == "working":
                return False, "SAM is still working."
            try:
                jpeg, eyes, meta = src.load(key)
                look = int(str(key).rsplit("look_", 1)[1])
            except (OSError, ValueError, IndexError):
                return False, "No such picture."
            self.camera.show(jpeg, (meta.get("time") or "")[11:19])
            self.look_no = self.pic_look = look
            self.last_eyes, self.shot, self.picture_key = eyes, None, key
            if self.frames is not None:                   # the SAM result goes into THIS picture's .json
                import os
                self.frames.dir = os.path.join(src.root, str(key).split("/")[0])
            self._pic_list = None
            return True, ""

    def _pictures(self):
        if getattr(self.source, "kind", "") != "pictures":
            return None
        if getattr(self, "_pic_list", None) is None:
            self._pic_list = self.source.pictures()
        return {"list": self._pic_list, "key": getattr(self, "picture_key", None)}

    def sam_close(self):
        with self.lock:
            if self.shot is None:
                return False, "Nothing to close."
            if self.shot["state"] == "working":
                return False, "SAM is still working."
            self.shot = None
            return True, ""

    def _on_shot(self, res):
        """The one-shot result (under the lock): shown and saved, NOTHING else."""
        s = self.shot
        if s is None or res.get("frame_id") != s["fid"]:
            return False
        H = self._H()
        tools, tops = res.get("tools") or [], res.get("on_top") or []
        area = self.sam_area or self.workspace
        area_px = [project(H, x, y) for x, y in area] if H is not None and area else None
        tools, tops, outside = F.limit_to_area(tools, tops, area_px)       # the bag beside the tray does not count
        res = dict(res, tools=tools, on_top=tops)
        rows = F.fuse(s["eyes"], tools, H, self.kit)
        poses = F.sam_poses(tools, tops, self.kit, F.invert(H) if H else None, self.lib.get, self._z_of)
        acc = F.accuracy(rows, poses, tops)                # raw SAM vs Eyes
        self._apply_offsets(poses, acc)
        s.update(state="error" if res.get("error") else "done", res=res, rows=rows, error=res.get("error") or "",
                 secs=round(time.monotonic() - s["started"], 1), poses=poses, acc=acc, tops=tops, outside=outside)
        if self.frames is not None and s["look"] is not None:
            self.frames.sam(s["look"], res, rows, poses=poses, accuracy=acc, on_top=tops)
            self._save_accuracy(s, acc)
        self._pic_list = None
        self.source.log.add("SAMSHOT look=%s frame=%d run_s=%s %s" % (s["look"], s["fid"], res.get("run_s"), " ".join(
            "%s:%s:%s" % (r["type"], r["verdict"], r["sam"]["score"] if r["sam"] else "-") for r in rows)))
        return True

    def _apply_offsets(self, poses, acc):
        """Correct the SAM poses with the offsets learned so far; for each tool both saw alone, the error after that
        correction (offset from EARLIER pairs only), then store the new pair."""
        if not poses or self.offsets is None:
            return
        from .sam_offsets import Offsets
        for p in poses:
            m = self.offsets.mean(p["type"])
            p["raw"] = {"x": p["x"], "y": p["y"], "yaw": p["yaw"]}
            p["offset_n"] = m[3] if m else 0
            if m is None:
                continue
            x, y, yaw = Offsets.correct(m, p["x"], p["y"], p["yaw"])
            rx, ry, rz = F.yaw_to_rotvec(yaw if yaw is not None else 0.0)
            p.update(x=round(x, 1), y=round(y, 1), yaw=round(yaw, 1) if yaw is not None else None,
                     rx=round(rx, 3), ry=round(ry, 3), rz=round(rz, 3))
        for a in acc:
            pair = Offsets.make_pair(a)
            m = self.offsets.mean(a["type"])
            a["offset_n"] = m[3] if m else 0
            if m is not None:
                mm, deg = Offsets.error(pair, *Offsets.correct(m, a["sam_x"], a["sam_y"], a["sam_yaw"]))
                a["d_mm_corr"], a["d_deg_corr"] = round(mm, 1), (round(deg, 1) if deg is not None else None)
            else:
                a["d_mm_corr"] = a["d_deg_corr"] = None
            try:
                self.offsets.add(a["type"], pair)
            except OSError:
                pass

    def _save_accuracy(self, s, acc):
        """data/sam_accuracy.csv: one line per tool Eyes and SAM both saw alone (for the report)."""
        if not acc:
            return
        import csv
        import os
        path = os.path.join(os.path.dirname(self.frames.root), "sam_accuracy.csv")
        new = not os.path.exists(path)
        try:
            with open(path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["time", "frames", "look", "tool", "eyes_x", "eyes_y", "eyes_yaw", "sam_x", "sam_y",
                                "sam_yaw", "dx_mm", "dy_mm", "d_mm", "d_deg", "sam_score", "d_mm_corrected",
                                "d_deg_corrected", "offset_pairs_before"])
                for a in acc:
                    w.writerow([datetime.datetime.now().isoformat(timespec="seconds"),
                                os.path.basename(self.frames.dir or ""), s["look"], a["name"], a["eyes_x"],
                                a["eyes_y"], a["eyes_yaw"], a["sam_x"], a["sam_y"], a["sam_yaw"], a["dx"], a["dy"],
                                a["d_mm"], a["d_deg"], a["score"], a.get("d_mm_corr"), a.get("d_deg_corr"),
                                a.get("offset_n", 0)])
        except OSError:
            pass                                       # the report file must never stop the screen

    def _shot_info(self):
        s = self.shot
        if self.sam is None or self.sam_mode != "oneshot":
            return None
        st = self.sam.status()
        if s is None:
            return {"state": "idle", "sam": st}
        if s["state"] == "working":
            el = time.monotonic() - s["started"]
            if el > self.SHOT_TIMEOUT or st["state"] in ("off", "error"):
                s.update(state="error", error="SAM did not answer" if el > self.SHOT_TIMEOUT else st["word"])
            else:
                return {"state": "working", "elapsed": int(el), "sam": st}
        out = {"state": s["state"], "error": s["error"], "sam": st, "taken": s["taken"], "look": s["look"],
               "secs": s.get("secs"), "run_s": (s["res"] or {}).get("run_s")}
        if s["state"] == "done":
            H = self._H()
            out["image"] = "/sam.jpg?f=%d" % s["fid"] if self.sam.frame(s["fid"]) is not None else None
            out["size"] = s["res"].get("size")
            out["sam_marks"] = [{"poly": t["polygon"], "polys": t.get("polygons") or [t["polygon"]], "score": t["score"],
                                 "name": t["tool"], "c": t["centroid"]} for t in s["res"].get("tools") or []]
            out["eyes_marks"] = []
            if H is not None:
                for d in s["eyes"]:
                    u, v = project(H, d.x, d.y)
                    out["eyes_marks"].append({"u": round(u, 1), "v": round(v, 1), "name": self._name(d.type)})
            out["who"] = F.who_sees_what(self.kit, s["rows"], {})
            out["poses"] = s.get("poses")
            out["on_top"] = ["%s on %s" % (t["top"], t["under"]) for t in s.get("tops") or []]
            out["accuracy"] = s.get("acc") or []
            out["outside"] = s.get("outside", 0)
            for m in out["sam_marks"]:
                t = next((x for x in s["res"].get("tools") or [] if x["centroid"] == m["c"]), {})
                m["unsure"] = bool(t.get("unsure_class"))
                m["scores"] = t.get("scores")
        return out

    # ------------------------------------------------------------------ SAM 3 / source switch
    def _H(self):
        return self.calib.H if self.calib is not None and self.calib.valid else None

    def sam_drives(self):
        """SAM results drive the count (views SAM / Both) only while the service answers and a calibration exists;
        otherwise Eyes counts as before - the count never stops."""
        return self.sam_mode == "live" and self.view in ("sam", "both") and self.sam is not None and \
            self._H() is not None and self.sam.live()

    def set_source(self, view):
        view = str(view).lower()
        if view not in VIEWS:
            return False, "Source must be eyes, sam or both."
        if self.sam_mode != "live" and view != "eyes":
            return False, "One-shot SAM: the count always comes from Eyes."
        with self.lock:
            if view == self.view:
                return True, ""
            self.view = view
            if view == "sam":
                if self.press is not None and self.press.get("kind") in ("grab", "auto"):
                    self.press = None
                    if self.phase == "grab":
                        self.phase = "watching"
                self._auto_stop(SAM_WATCH_ONLY)
            self._event("source", "-", "Source: %s" % {"eyes": "Eyes", "sam": "SAM", "both": "Both"}[view])
            return True, ""

    def _z_of(self, typ):
        """A SAM mask has no height: the tool's learned resting height, else the middle of its band."""
        try:
            z = self.brain.mem.nominal_z(typ) if self.brain is not None else None
        except Exception:                                # noqa: BLE001 - a height guess must not stop the count
            z = None
        if z is not None:
            return z
        band = self.z_band.get(self._name(typ))
        return (band[0] + band[1]) / 2.0 if band else 10.0

    def _new_frame(self, n, dets):
        """A real camera picture of look n: to SAM (never waits) and to the dataset."""
        jpeg = self.camera.latest()[0] if self.camera is not None else None
        if not jpeg:
            return
        self.frame_seq += 1
        fid = self.frame_seq
        self.frame_look[fid] = {"look": n, "eyes": list(dets), "taken": time.time()}
        for old in sorted(self.frame_look)[:-40]:
            del self.frame_look[old]
        if self.sam is not None and self.sam_mode == "live":   # one-shot: only the button sends a picture
            self.sam.submit(fid, jpeg)
        if self.frames is not None:
            self.frames.frame(n, jpeg, dets, self.view)

    def _count(self, dets, unsure=()):
        self._update(dets, unsure)
        self.updated = _now()
        if self.brain is not None:                   # the brain's plan, recomputed after every counted look
            self.rep = self.brain.observe([list(self.last_dets)])    # only what passed the phantom guard

    def _on_sam(self, res):
        """A SAM result arrived (under the lock): fuse it with the Eyes detections of the SAME picture."""
        info = self.frame_look.get(res.get("frame_id"))
        if info is None:
            return False
        H = self._H()
        rows = F.fuse(info["eyes"], res.get("tools") or [], H, self.kit)
        self.fusion, self.sam_frame, self.sam_res = rows, res["frame_id"], res
        if self.frames is not None:
            self.frames.sam(info["look"], res, rows)
        if self.phase != "watching" or not self.sam_drives():
            return False
        dets, unsure = F.counted(rows, self.view, F.invert(H), self._z_of)
        self._count(dets, unsure)
        self.source.log.add("SAM look=%d frame=%d view=%s %s" % (info["look"], res["frame_id"], self.view, " ".join(
            "%s:%s" % (r["type"], r["verdict"]) for r in rows)))
        if self.auto:
            self._auto_tick(look=True)
        return True

    def poll_sam(self):
        """One check for a new SAM result (the monitor thread calls it every tick; never waits)."""
        if self.sam is None:
            return False
        res = self.sam.take_new()
        if res is None:
            return False
        with self.lock:
            if self.sam_mode != "live":
                return self._on_shot(res)
            return self._on_sam(res)

    def _agreed(self, r):
        """Both: the plan's tool is an Eyes+SAM 'agree' row of the newest SAM picture."""
        return any(row["verdict"] == "agree" and row["eyes"].type == r["type"] and
                   math.hypot(row["eyes"].x - r["x"], row["eyes"].y - r["y"]) <= AGREE_MM for row in self.fusion)

    def _overlay(self):
        """(picture url, Eyes marks, SAM marks): the SAM marks are drawn only on the picture SAM used."""
        H = self._H()
        cam_url = self.camera.page_url() if self.camera else None
        f = self.frame_look.get(self.sam_frame) if self.sam_frame is not None else None
        sam_pic = self.sam is not None and f is not None and self.sam.frame(self.sam_frame) is not None
        if self.view in ("sam", "both") and sam_pic:
            url, eyes, show_sam = "/sam.jpg?f=%d" % self.sam_frame, f["eyes"], True
        else:
            url, eyes = cam_url, self.last_eyes
            show_sam = sam_pic and f["look"] == self.pic_look and self.pic_look == self.look_no
        em = []
        if H is not None and url:
            for d in eyes:
                u, v = project(H, d.x, d.y)
                em.append({"u": round(u, 1), "v": round(v, 1), "name": self._name(d.type)})
        sm = []
        if show_sam and self.sam_res:
            for s in self.sam_res.get("tools") or []:
                sm.append({"poly": s["polygon"], "score": s["score"], "name": s["tool"],
                           "c": s["centroid"]})
        return url, em, sm, (self.sam_res or {}).get("size") if show_sam else None

    def _source_info(self):
        st = self.sam.status() if self.sam is not None else {"state": "none", "word": "SAM not connected"}
        drives = self.sam_drives()
        note = ""
        if self.view != "eyes" and not drives:
            note = ("no camera calibration - counting from Eyes" if self.sam is not None and self._H() is None
                    else "%s - counting from Eyes" % st["word"])
        elif self.view == "sam":
            note = SAM_WATCH_ONLY
        return {"view": self.view, "sam": st, "drives": drives, "watch_only": self.view == "sam", "note": note,
                "mode": self.sam_mode}

    # ------------------------------------------------------------------ kit state
    def _reset_tools(self):
        self.tools = {}
        for it in self.kit:
            for k in range(it["count"]):
                self.tools[(it["type"], k)] = {"type": it["type"], "name": it["name"], "state": "unsure",
                                               "since": None, "absent": 0, "present": 0, "back_left": 0,
                                               "counted": False, "x": None, "y": None, "yaw": 0.0,
                                               "steady": False, "grabbed": False}

    def guard(self, d):
        """'' = counts; otherwise why this detection is ignored (phantom guard)."""
        kit_types = {it["type"] for it in self.kit}
        if d.type not in kit_types:
            return "type %d is not in the kit" % d.type
        name = next(it["name"] for it in self.kit if it["type"] == d.type)
        band = self.z_band.get(name)
        if band and not band[0] <= d.z <= band[1]:
            return "height %.1f mm does not fit the %s (%.0f-%.0f)" % (d.z, name, band[0], band[1])
        if self.workspace and not inside(self.workspace, d.x, d.y):
            return "outside the camera workspace"
        return ""

    def _update(self, dets, unsure=()):
        accepted, ignored = [], []
        for d in dets:
            why = self.guard(d)
            (ignored if why else accepted).append((d, why))
        ignored += [(d, why) for d, why in unsure if d.type in {it["type"] for it in self.kit}]
        self.last_dets, self.ignored = [d for d, _ in accepted], [(d, why) for d, why in ignored]
        t_now = _now()
        for it in self.kit:
            seen = [d for d, _ in accepted if d.type == it["type"]]
            filtered = [d for d, _ in ignored if d.type == it["type"]]
            for k in range(it["count"]):
                tool = self.tools[(it["type"], k)]
                if k >= len(seen) and k - len(seen) < len(filtered):
                    # in the camera's list, but the guard is not sure about it: never counted as absent
                    d = filtered[k - len(seen)]
                    tool.update(x=d.x, y=d.y, yaw=d.yaw)
                    tool["absent"], tool["present"] = 0, 0
                    if tool["state"] in ("on", "back", "missing"):
                        tool["was_missing"] = tool["state"] == "missing" or tool.get("was_missing", False)
                        tool["state"] = "unsure"
                    continue
                if k < len(seen):
                    d = seen[k]
                    tool["steady"] = tool["present"] >= 1 and tool["x"] is not None and \
                        math.hypot(d.x - tool["x"], d.y - tool["y"]) <= STEADY_MM
                    tool.update(x=d.x, y=d.y, yaw=d.yaw, z=d.z)
                    tool["present"] += 1
                    tool["absent"] = 0
                    if tool["state"] in ("missing", "out"):  # seen and passing: it does not stay MISSING / Out
                        tool["state"], tool["was_missing"], tool["grabbed"] = "unsure", True, False
                    if tool["state"] == "back" and tool["back_left"] > 0:
                        tool["back_left"] -= 1
                        if tool["back_left"] == 0:
                            tool["state"] = "on"
                    elif tool["present"] >= self.present_n and tool["state"] == "unsure":
                        was_missing = tool.pop("was_missing", False)
                        tool["state"], tool["counted"], tool["since"] = ("back" if was_missing else "on"), True, None
                        if was_missing:
                            tool["back_left"] = BACK_SHOW
                            self._event("back", tool["name"], "%s is back on the tray" % tool["name"])
                else:
                    tool["absent"] += 1
                    tool["present"], tool["steady"] = 0, False
                    if tool["absent"] == 1:
                        tool["first_absent"] = t_now
                    need = min(OUT_N, self.absent_n) if tool["grabbed"] else self.absent_n
                    if tool["absent"] >= need and tool["state"] not in ("missing", "out"):
                        tool["counted"] = False
                        tool["since"] = tool.get("first_absent") or t_now
                        if tool["grabbed"]:                  # it left after its Grab: expected
                            tool["state"], tool["out_at"] = "out", t_now
                            self._event("out", tool["name"], "%s out (taken after Grab)" % tool["name"])
                        else:
                            tool["state"] = "missing"
                            self._event("missing", tool["name"], "%s MISSING since %s" % (tool["name"], tool["since"]))
                    elif tool["state"] in ("on", "back"):
                        tool["state"] = "unsure"          # stays counted until it is really missing

    def _event(self, kind, tool, text):
        at = datetime.datetime.now()
        self.events.append({"time": at.strftime("%H:%M:%S"), "kind": kind, "tool": tool, "text": text,
                            "look": self.look_no})
        self.source.log.add("EV look=%d monitor=%s:%s" % (self.look_no, tool, kind))
        if self.run_id is not None:
            self.store.event(self.run_id, kind, text, look=self.look_no, data={"tool": tool})
        if kind == "missing" and self.auto:
            self._auto_stop("MISSING: %s" % tool)

    # ------------------------------------------------------------------ start / stop
    def start(self):
        with self.lock:
            if self.phase != "stopped":
                return False, "Already watching."
            col = getattr(self, "collector", None)
            if col is not None and col.active:           # /collect owns the robot looks right now
                return False, "Collect data is running (/collect): press STOP there first."
            st = self.source.state()
            if not st.get("ready"):
                return False, "Robot not ready."
            self._reset_tools()
            self.events = []
            self.look_no = 0
            self.brain, self.rep, self.message, self.stop_seq = (self.make_brain() if self.make_brain else None), \
                None, "", False
            self.auto, self.auto_off, self.auto_n, self.waiting, self.unsteady_since = False, "", 0, None, None
            self.fusion, self.sam_frame, self.sam_res, self.frame_look, self.last_eyes = [], None, None, {}, []
            self.run_id = self.store.start_run("monitor", self.source.kind, self.kit)
            if self.frames is not None:
                self.frames.new_run("run%s_%s" % (self.run_id, datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
            self.source.log.add("==== or_dashboard monitor started %s ====" % datetime.datetime.now().strftime(
                "%Y-%m-%d %H:%M:%S"))
            self._event("start", "-", "Watching started")
            self.phase, self.due = "countdown", time.monotonic() + self.countdown
            self.home_first = self.away and self.source.kind == "robot"     # Start from "Arm away": HOME first
            return True, ""

    def stop(self, reason="stopped"):
        with self.lock:
            self.stop_seq = True                 # STOP: cancel a countdown and the rest of a Grab sequence
            self.press = None
            if self.auto:
                self._auto_stop("STOP" if reason == "stopped" else WORDS.get(reason, reason))
            if self.phase == "stopped" and reason == "stopped":
                return False, "Not watching."
            if reason == "moved":
                self.away = True
            self.phase, self.reason, self.due = "stopped", ("away" if self.away and reason != "safety" else reason), None
            self._event("stop", "-", "Watching stopped (%s)" % WORDS.get(reason, reason))
            if self.run_id is not None:
                self.store.set_run(self.run_id, status="stopped",
                                   ended_at=datetime.datetime.now().isoformat(timespec="seconds"))
            return True, ""

    # ------------------------------------------------------------------ looks
    def run_forever(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name="monitor")
        self.thread.start()

    def shutdown(self):
        self.stop_ev.set()
        if self.thread:
            self.thread.join(5)

    def _loop(self):
        while not self.stop_ev.is_set():
            self.step()
            self.poll_sam()
            time.sleep(0.05)

    def step(self):
        """One tick: start the first look after the countdown, or the next automatic look when it is due."""
        with self.lock:
            if self.phase == "stopped" and self.auto_start and self.source.state().get("ready"):
                self.start()
            if self.auto and self.waiting is not None and self.phase == "watching":
                self._auto_tick(look=False)
            if self.press is not None and time.monotonic() >= self.press["due"]:
                p, self.press = self.press, None
                self.phase = "grab"
            else:
                p = None
        if p is not None:
            return self._grab_sequence(p)
        home = False
        with self.lock:
            if self.phase == "countdown" and time.monotonic() >= self.due:
                home, self.home_first = getattr(self, "home_first", False), False
                self.phase = "grab" if home else "watching"
                first = True
            elif self.phase == "watching" and self.press is None and time.monotonic() >= self.next_look:
                first = False
            else:
                return False
        if home:                                          # Start from "Arm away": HOME first (after the countdown)
            self.busy = True
            try:
                self._arm("HOME", "Arm -> camera pose", "start: arm away")   # refused: LOCATE takes it there
            finally:
                self.busy = False
            with self.lock:
                if self.phase == "stopped":
                    return False
                self.phase = "watching"
        return self.look(first)

    def cancel(self):
        """Cancel on the countdown: the Grab does not happen, watching goes on."""
        with self.lock:
            if self.press is None:
                return False, "Nothing to cancel."
            self.press = None
            if self.auto:
                self._auto_stop("Cancel")
            if self.phase == "grab":
                self.phase = "watching"
            return True, ""

    def look(self, first):
        src = self.source
        with self.lock:
            self.busy = True
            self.look_no += 1
            n = self.look_no
        try:
            if src.kind == "robot":
                shots = src.shots(1, n, watch=not first)    # first: LOCATE (may move); then WATCH (never moves)
            else:
                shots = src.shots(1, n)
        except NotAtPose:
            self.stop("moved")
            return False
        except NotReady as e:
            word = (getattr(src, "state", lambda: {})() or {}).get("word", "")
            self.stop("safety" if word == "Safety stop" else ("stopped" if "recording" in str(e) else "notready"))
            return False
        except LookFailed:
            self.stop("notready")
            return False
        finally:
            with self.lock:
                self.busy = False
                self.next_look = time.monotonic() + self.every
        got_pic = self.camera is not None and src.kind == "robot" and self.camera.grab()
        if got_pic:
            self.pic_look = n
        with self.lock:
            dets = shots[-1] if shots else []
            self.last_eyes = list(dets)
            if got_pic:
                self._new_frame(n, dets)
            drives = self.sam_drives()
            if not drives:                               # Eyes view, or SAM off / loading: Eyes counts as before
                self._count(dets)
            if not first:
                self.away = False                        # a WATCH answered: the arm IS at the camera pose
            elif src.kind == "robot":
                self.away = False
            if hasattr(src, "after_look"):
                src.after_look("running", None, [])
            if self.auto and self.phase == "watching":
                self._auto_tick(look=not drives)         # SAM drives: AUTO moves on with the SAM result
        return True

    # ------------------------------------------------------------------ AUTO
    def auto_on(self):
        with self.lock:
            if self.view == "sam":
                return False, SAM_WATCH_ONLY
            if self.view == "both" and not self.sam_drives():
                return False, "SAM is not running: AUTO only from Eyes."
            if self.phase != "watching":
                return False, "Press Start first: AUTO works only while watching."
            if getattr(self.source, "version", None) not in ARM_VERSIONS:
                return False, "The robot program cannot move the arm (no arm script)."
            if self.tools and all(t["state"] == "out" for t in self.tools.values()):
                return False, "All tools are out. Press New tray."
            self.auto, self.auto_off, self.unsteady_since, self.message = True, "", None, ""
            if self.waiting is not None:             # AUTO on again while a tool waits: a fresh 60 s to take it
                self.waiting.update(since=time.monotonic(), late=False)
            self._event("auto", "-", "AUTO on")
            return True, ""

    def auto_off_(self):
        with self.lock:
            if not self.auto:
                return False, "AUTO is off."
            self._auto_stop("turned off")
            return True, ""

    def _auto_stop(self, why):
        if not self.auto:
            return
        self.auto, self.auto_off, self.unsteady_since = False, why, None
        if self.press is not None and self.press.get("kind") == "auto":
            self.press = None
        self._event("auto", "-", "AUTO off: %s" % why)

    def _all_out(self):
        return bool(self.tools) and all(t["state"] == "out" for t in self.tools.values())

    def _auto_tick(self, look):
        """AUTO, under the lock. The handshake: no new cycle while the last grabbed tool is not seen gone."""
        if self.waiting is not None:
            tool = self.tools.get(self.waiting["key"])
            if tool is None or tool["state"] == "out":
                self.waiting = None
            elif time.monotonic() - self.waiting["since"] > self.take_wait:
                self.waiting["late"] = True
                self._auto_stop("%s still on the tray" % self.waiting["name"])
                return
            else:
                return
        if self._all_out():
            self._auto_stop("all out")
            return
        if not look or self.press is not None or self.busy:
            return
        rows = self.plan()[:1]
        if not rows:
            return
        ok, why = self.grab_state(rows[0])
        if ok:
            self.unsteady_since = None
            self.auto_n += 1
            self._press(rows[0], "auto", "auto step %d (%s)" % (self.auto_n, rows[0]["name"]))
            return
        if why in ("not steady", "not seen", "not sure", NOT_AGREED):
            if self.unsteady_since is None:
                self.unsteady_since = time.monotonic()
            elif time.monotonic() - self.unsteady_since > self.unsteady_wait:
                self._auto_stop("%s %s" % (rows[0]["name"], why))
            return
        if why in ("busy", "not watching", "no plan"):
            return
        self._auto_stop(why)                     # check by eye / out of reach / no arm script

    # ------------------------------------------------------------------ the plan (the brain decides)
    def _name(self, typ):
        """The kit's own name for a type (the same word as in the count)."""
        return next((it["name"] for it in self.kit if it["type"] == typ), self.lib.name(typ))

    def _tool_of_track(self, t):
        """The kit tool a brain track belongs to (same type, nearest last position)."""
        cands = [tool for tool in self.tools.values() if tool["type"] == t.type and tool["x"] is not None]
        return min(cands, key=lambda tool: math.hypot(tool["x"] - t.x, tool["y"] - t.y)) if cands else None

    def _short_reason(self, why, rel):
        """The planner's own explanation -> a few plain words ("free", "on top of the scissors", "check by eye")."""
        w = self.brain.world

        def nm(m):
            i = int(m.group(1))
            return self._name(w.tracks[rel.ids[i]].type) if i < len(rel.ids) else "tool"
        if "interlocked" in why or "order unclear" in why:
            return "check by eye", True
        m = re.search(r"lies on \{(\d+)\}", why)
        if m:
            return "on top of the " + nm(m), False
        m = re.search(r"under \{(\d+)\}", why)
        if m:
            return "under the " + nm(m), False
        return "free", False

    def plan(self):
        """[{"n", "track", "type", "name", "reason", "unsure", "x", "y"}] - only tools on the tray (not MISSING / Out)."""
        b, rep = self.brain, self.rep
        if b is None or rep is None or rep.plan is None or rep.plan.status != "act":
            return []
        rel, rows, seen = rep.rel, [], set()
        first_text, first_unsure = P.plain_reason(b, rep, self._name)
        for st in rep.plan.steps:
            tid = rel.ids[st.i]
            t = b.world.tracks[tid]
            tool = self._tool_of_track(t)
            if tid in seen or tool is None or tool["state"] in ("missing", "out"):
                continue
            seen.add(tid)
            if not rows:
                reason, unsure = first_text, first_unsure
                if not unsure and reason.startswith("lies on"):
                    reason = "on top of the " + reason[len("lies on "):]
                if not unsure and reason.startswith("free"):
                    reason = "free"
            else:
                reason, unsure = self._short_reason(st.why, rel)
            rows.append({"n": len(rows) + 1, "track": tid, "type": t.type, "name": self._name(t.type),
                         "reason": "check by eye" if unsure else reason, "unsure": unsure, "x": t.x, "y": t.y})
        return rows

    def grab_state(self, row=None):
        """(enabled, two-word reason) for "Grab <plan step 1>"."""
        rows = [row] if row else self.plan()[:1]
        if not rows:
            return False, "no plan"
        r = rows[0]
        if self.view == "sam":                            # SAM poses are not validated: never move the arm on them
            return False, SAM_WATCH_ONLY
        if self.view == "both" and not self.sam_drives():
            return False, "SAM off: Grab from Eyes"
        if self.phase != "watching" or self.busy or self.press is not None:
            return False, "busy" if self.phase == "grab" or self.press else "not watching"
        if getattr(self.source, "version", None) not in ARM_VERSIONS:
            return False, "no arm script"
        if r["unsure"]:
            return False, "check by eye"
        t = self.brain.world.tracks.get(r["track"])
        tool = self._tool_of_track(t) if t is not None else None
        if tool is None or tool["state"] not in ("on", "back"):
            return False, "not sure"
        if not any(d.type == r["type"] and math.hypot(d.x - tool["x"], d.y - tool["y"]) <= STEADY_MM
                   for d in self.last_dets):
            return False, "not seen"                      # not passing the phantom guard in the last look
        if not tool["steady"]:
            return False, "not steady"
        if self.view == "both" and not self._agreed(r):
            return False, NOT_AGREED
        x, y, z = tool["x"], tool["y"], tool.get("z", 10.0)
        rr = math.hypot(x, y)
        hz = max(ARM["hover_z"], z + ARM["tool_clear"], ARM["hover_min"])
        if abs(x) > ARM["box"] or abs(y) > ARM["box"] or not ARM["min_r"] <= rr <= ARM["max_r"] or \
                math.sqrt(x * x + y * y + (hz - ARM["shoulder_z"]) ** 2) > ARM["reach"]:
            return False, "out of reach"
        return True, ""

    def grab(self):
        """The ONE arm action: Grab <plan step 1>. Starts the countdown; the arm moves only when it ends."""
        with self.lock:
            rows = self.plan()[:1]
            ok, why = self.grab_state(rows[0] if rows else None)
            if not ok:
                return False, why
            if self.auto:
                return False, "AUTO is on"
            self._press(rows[0], "grab", "manual grab (%s)" % rows[0]["name"])
            return True, ""

    def _press(self, r, kind, reason):
        self.stop_seq, self.message = False, ""
        self.press = {"kind": kind, "due": time.monotonic() + self.countdown, "track": r["track"], "type": r["type"],
                      "where": "Arm -> above %s" % r["name"], "name": r["name"], "reason": reason}

    def _arm(self, cmd, where, reason):
        """One arm command through the guard. False = refused (nothing moved) or interrupted (stopped).
        Every motion is logged with its reason (auto step n / manual grab / start: arm away)."""
        self.where = where
        self.source.log.add("MOTION reason=%s cmd=%s" % (reason, cmd))
        try:
            final = self.source.arm(cmd)
        except ArmInterrupted as e:
            self.where = None
            self.away = True
            self.message = "Robot stopped during the move."
            self.stop("away")
            return False
        except NotReady as e:
            self.where = None
            self.message = "No motion: %s." % e
            return False
        self.where = None
        if not final.startswith("OK"):
            self.message = "Out of reach, nothing moved." if "reach" in final else "Refused, nothing moved."
            return False
        self.away = cmd != "HOME"
        return True

    def _grab_sequence(self, p):
        """HOVER above the tool (100 mm) -> 2 s -> HOME -> watching resumes. Never automatic: only after grab()."""
        src = self.source
        with self.lock:
            if self.view == "sam":                        # switched to SAM during the countdown: no motion
                self.message = "SAM mode: nothing moved."
                if self.phase == "grab":
                    self.phase = "watching"
                return False
            t = self.brain.world.tracks.get(p["track"]) if self.brain else None
            items = getattr(src, "last_items", [])
            k = None
            if t is not None:
                for i, d in enumerate(items):
                    if d.type == t.type and math.hypot(d.x - t.x, d.y - t.y) <= 15.0:
                        k = i + 1
                        break
            if k is None or src.look_id is None:
                self.message = "The tool moved. Nothing moved."
                self.phase = "watching"
                self._auto_stop("the tool moved")
                return False
            cmd = "HOVER#%d#L%d#" % (k, src.look_id)
        self.busy = True
        try:
            if not self._arm(cmd, p["where"], p["reason"]):
                with self.lock:
                    if self.phase != "stopped":
                        self.phase = "watching"
                    self._auto_stop(self.message.rstrip(".") or "refused")
                return False
            tool = self._tool_of_track(t)
            if tool is not None:
                tool["grabbed"] = True                   # if it now leaves the tray, it is "Out", not MISSING
            self._event("grab", p["name"], "Grab %s: the arm is above it" % p["name"])
            self.where = "Above the %s" % p["name"]
            end = time.monotonic() + self.hold
            # --- stage B (later): lower to 50 mm, close the gripper, lift - here. Stage A: just wait. ---
            while time.monotonic() < end and not self.stop_seq:
                time.sleep(0.05)
            if self.stop_seq:                            # STOP: no further move; the arm stays above the tool
                self.where = None
                self.away = True
                with self.lock:
                    if self.phase != "stopped":
                        self.stop("away")
                return False
            if not self._arm("HOME", "Arm -> camera pose", p["reason"]):
                with self.lock:
                    self._auto_stop(self.message.rstrip(".") or "refused")
                return False
            with self.lock:
                if tool is not None:                     # "Take the <tool>": the handshake waits for it to be gone
                    self.waiting = {"key": next(k for k, v in self.tools.items() if v is tool),
                                    "name": p["name"], "since": time.monotonic(), "late": False}
                if self.phase == "grab":
                    self.phase, self.next_look = "watching", 0.0     # watching resumes at once
            return True
        finally:
            self.busy = False

    # ------------------------------------------------------------------ screens
    def new_tray(self):
        """End screen: New tray = a fresh Start (countdown, LOCATE, watching)."""
        with self.lock:
            if self.phase != "stopped":
                self.stop()
            return self.start()

    def _chip(self, st):
        if self.source.kind == "pictures":
            return "offline"
        if self.source.kind == "robot":
            word = st.get("word", "")
            if word == "Safety stop":
                return "safety"
            if not st.get("ready") and self.phase != "stopped":
                return "notready"
        if self.where and self.where.startswith("Arm"):
            return "moving"
        if self.phase == "grab" or self.press is not None:
            return "paused"
        if self.busy:
            return "taking"
        if self.phase == "watching":
            return "watching"
        if self.phase == "countdown":
            return "countdown"
        if self.source.kind == "robot" and not st.get("ready"):
            return "notready"
        return self.reason

    def snapshot(self):
        with self.lock:
            st = self.source.state()
            chip = self._chip(st)
            tools = [{"name": t["name"], "type": t["type"], "state": t["state"], "since": t["since"]}
                     for t in self.tools.values()]
            on = sum(1 for t in self.tools.values() if t["counted"])
            total = len(self.tools)
            press = None
            if self.phase == "countdown":
                left = max(0.0, self.due - time.monotonic())
                press = {"kind": "start", "left": round(left, 1), "n": int(math.ceil(left)),
                         "where": "Arm -> camera pose"}
            elif self.press is not None:
                left = max(0.0, self.press["due"] - time.monotonic())
                press = {"kind": self.press["kind"], "left": round(left, 1), "n": int(math.ceil(left)),
                         "where": self.press["where"]}
            take = None
            if self.waiting is not None:
                wt = self.tools.get(self.waiting["key"])
                take = {"name": self.waiting["name"], "late": bool(self.waiting.get("late")),
                        "gone": min(wt["absent"], OUT_N) if wt else 0, "need": OUT_N}
            allout = None
            if self._all_out():
                allout = {"n": len(self.tools), "list": [{"name": t["name"], "time": t.get("out_at") or t["since"]}
                                                         for t in sorted(self.tools.values(),
                                                                         key=lambda t: t.get("out_at") or "")]}
            rows = self.plan()
            grab_ok, grab_why = self.grab_state(rows[0] if rows else None)
            pic_url, eye_marks, sam_marks, sam_size = self._overlay()
            states = {k: t["state"] for k, t in self.tools.items()}
            who = []
            if self.sam is not None and self.sam_mode == "live":   # SAM off / no SAM picture yet: Eyes, SAM "-"
                rows_w = self.fusion if self.fusion and self.sam.live() else F.fuse(self.last_eyes, [], self._H(),
                                                                                    self.kit)
                who = F.who_sees_what(self.kit, rows_w, states)
            out = [t["name"] for t in self.tools.values() if t["state"] == "out"]
            missing = [{"name": t["name"], "since": t["since"]} for t in self.tools.values() if t["state"] == "missing"]
            unsure = [t["name"] for t in self.tools.values() if t["state"] == "unsure" and t["counted"] is False
                      and self.look_no > 0 and self.source.kind != "pictures"]
            return {"mode": "monitor", "phase": self.phase, "chip": {"state": chip, "word": (self.where.replace("->", "→")
                                                                          if self.where and chip in ("moving", "paused")
                                                                          else WORDS.get(chip, chip))},
                    "image": pic_url,
                    "picture": {"taken": self.camera.taken if self.camera else None},
                    "source": self._source_info(), "who": who, "shot": self._shot_info(),
                    "pictures": self._pictures(),
                    "overlay": {"eyes": eye_marks, "sam": sam_marks, "size": sam_size},
                    "count": {"on": on, "kit": total, "ok": on == total and all(
                        t["state"] in ("on", "back") for t in self.tools.values())},
                    "tools": tools, "map": self._map(), "press": press, "updated": self.updated,
                    "look": self.look_no, "picture_look": self.pic_look,
                    "plan": [{"n": r["n"], "name": r["name"], "reason": r["reason"], "unsure": r["unsure"],
                              "x": r["x"], "y": r["y"]} for r in rows],
                    "grab": {"enabled": grab_ok, "why": grab_why, "name": rows[0]["name"] if rows else None},
                    "out": out, "missing": missing, "unsure": unsure, "message": self.message,
                    "auto": {"on": self.auto, "off": self.auto_off,
                             "can": self.phase == "watching" and getattr(self.source, "version", None) in ARM_VERSIONS
                             and self.view != "sam" and (self.view == "eyes" or self.sam_drives())},
                    "take": take, "allout": allout,
                    "H": self.calib.H if self.calib is not None and self.calib.valid else None,
                    "can_start": self.phase == "stopped" and bool(st.get("ready")) and not (
                        getattr(self, "collector", None) is not None and self.collector.active),
                    "can_stop": self.phase != "stopped" or self.press is not None}

    def _map(self):
        out = []
        for t in self.tools.values():
            if t["x"] is None:
                continue
            spec = self.lib.get(t["type"])
            caps = [[round(c[0], 1), round(c[1], 1), round(c[2], 1), round(c[3], 1), round(c[4], 1)]
                    for c in world_shape(spec, t["x"], t["y"], t["yaw"]).caps] if spec.calibrated else []
            state = {"missing": "lost", "unsure": "unsure"}.get(t["state"], "waiting")
            out.append({"name": t["name"], "x": t["x"], "y": t["y"], "caps": caps, "state": state, "order": None})
        return {"tools": out, "H": self.calib.H if self.calib is not None and self.calib.valid else None} if out else None

    def engineer(self):
        runs = self.store.runs(10)
        with self.lock:
            st = self.source.state()
            return {"mode": "monitor", "source": self.source.kind, "phase": self.phase, "robot": st, "look": self.look_no,
                    "picture_look": self.pic_look,
                    "run_id": self.run_id, "message": WORDS.get(self._chip(st), ""), "busy": self.busy,
                    "updated": self.updated, "age": None, "stale": False, "tray": {"cx": -350, "cy": 0, "w": 300,
                                                                                   "h": 220, "rotate": 0},
                    "tools": [], "marks": [], "map": self._map(), "kit": self.kit,
                    "shots": [[{"type": d.type, "x": round(d.x, 1), "y": round(d.y, 1), "z": round(d.z, 2),
                                "yaw": round(d.yaw, 1), "reach": d.reach} for d in self.last_dets]],
                    "tracks": [{"id": t["type"], "type": t["type"], "name": t["name"], "status": t["state"],
                                "x": round(t["x"], 1) if t["x"] is not None else None,
                                "y": round(t["y"], 1) if t["y"] is not None else None, "z": None, "yaw": None,
                                "seen": "present %d / absent %d" % (t["present"], t["absent"]), "misses": t["absent"],
                                "tentative": False, "maybe_taken": False, "reach": "ok", "taught": True}
                               for t in self.tools.values()],
                    "report": "Look %d, picture of look %s.\n" % (self.look_no, self.pic_look) + "\n".join(
                        ["Phantom guard: not sure about (not counted, never MISSING):"] + [
                        "  type %d at x=%.0f y=%.0f z=%.1f: %s" % (d.type, d.x, d.y, d.z, why)
                        for d, why in self.ignored] if self.ignored else ["Phantom guard: nothing ignored this look."]),
                    "events": [{"time": e["time"], "kind": e["kind"], "text": e["text"], "look": e["look"]}
                               for e in self.events][::-1],
                    "log": self.source.log.tail(200), "log_file": self.source.log.path, "runs": runs,
                    "picture": None, "image": self.camera.page_url() if self.camera else None,
                    "calib": None, "calib_tracks": [], "shapes": None,
                    "config": {"every": self.every, "absent_n": self.absent_n, "present_n": self.present_n,
                               "z_band": self.z_band, "workspace": self.workspace}}

    def set_kit(self, items):
        kit, err = C.clean_kit(items)
        if err:
            return False, err
        with self.lock:
            if self.phase != "stopped":
                return False, "Stop watching first."
            self.store.save_kit(kit)
            self.kit = kit
            self._reset_tools()
            return True, ""
