"""/collect "Tray" mode: pictures of the tools lying in the green TRAY, from the TRAY pose, to label and retrain the model (it learnt only the white table).

    Go to TRAY   the ONE button of /collect that moves the arm: the same move and checks as Tray on the Manual page (ArmMove.tray), empty fingers only
    the tools    the person switches on what lies in the tray; that list is never a label (shot.json says so), it only counts
    Space        saves one picture, the same files as the Overlap mode, in its own folder data/collect_tray/<day>/scene_<nnn>_shot_1/, with the model's
                 own detections as pre-labels. labelling/make_overlap_pack.py packs the day for labelling as it does the overlap pictures.
"""
import datetime
import json
import os
import time

from .overlap import CLASSES, COLORS, FRESH_WAIT_S, OverlapCollector, scan_day


class TrayGate:
    """What the collector asks a pose gate, answered for the TRAY pose by the still gate and the arm."""

    def __init__(self, cam, arm):
        self.cam, self._arm, self.arm = cam, arm, self
        self.capture = None

    def latest(self):
        return self._arm.joints_now(), time.time()

    def pose_status(self):
        still = self.cam.status()
        at = bool(self._arm.at_tray() and still["still"])
        return {"at_pose": at, "reason": "" if at else "the arm moves" if not still["still"] else "press Go to TRAY", "max_diff_deg": None, "capture_deg": self._arm.tray_deg()}

    def wait_new(self, seq, timeout=1.0):
        return self.cam.wait_new(seq, timeout=timeout)


class _Whole:
    """The current detector on the WHOLE picture (the training crop belongs to the table view)."""

    def __init__(self, det):
        self._d = det

    def info(self):
        return dict(self._d.info(), crop=None)

    def detect(self, bgr):
        return self._d.detect(bgr, full=True) if getattr(self._d, "crop", None) else self._d.detect(bgr)


class TrayCollector(OverlapCollector):
    def __init__(self, cam, arm, get_detector, root, blocked=lambda: "", **kw):
        """blocked(): why the arm may not be used from here now (control.mode_block("collect")), or ""."""
        self.arm_move, self.blocked, self.on = arm, blocked, list(CLASSES)
        super().__init__(TrayGate(cam, arm), lambda: _Whole(get_detector()), root, **kw)

    def _new_card(self, avoid=()):
        self.card = {"scene": self._next_number(), "tools": [c for c in CLASSES if c in self.on], "shot": 1}

    def _write(self, card, f, q, st):
        """The files of an overlap shot; shot.json says that this is the tray."""
        name = super()._write(card, f, q, st)
        path = os.path.join(self.day_dir, name, "shot.json")
        with open(path, "r", encoding="utf-8") as fh:
            doc = json.load(fh)
        doc.update(kind="tray_shot", shots_per_scene=1, card_note="the tools the person switched on; it is NOT a label")
        doc["robot"]["note"] = "the arm stood at the TRAY pose (VIEW#3#)"
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, indent=1)
        return name

    def export(self):
        """The day as a labelling pack on the desktop: tray_pack_<day>.zip."""
        from types import SimpleNamespace
        if self.exporter is None:
            from labelling import make_overlap_pack as M
            self.exporter = SimpleNamespace(pack=lambda day_dir: M.pack(day_dir, os.path.join(M.DESKTOP, "tray_pack_%s.zip" % self.day)))
        return super().export()

    def go(self):
        why = self.blocked()
        if why:
            return False, why
        if self.arm_move.holding():
            return False, "The gripper holds a tool - put it down in Manual first."
        try:
            self.arm_move.owner = "manual"
            self.arm_move.tray()
        except ValueError as e:                                   # ArmError: not ready, not at HOME ...
            m = self.arm_move.msg
            return False, (m[0] if m else str(e)) + "."
        self.message = "Going to the tray - keep your hands away."
        return True, ""

    def toggle(self, tool):
        if tool not in CLASSES:
            return False, "no such tool"
        with self.lock:
            self.on = [c for c in CLASSES if (c in self.on) != (c == tool)]
            self._new_card()
        return True, ""

    def capture(self):
        if not self.on:
            return False, "Switch on the tools that lie in the tray."
        if self.arm_move.busy():
            return False, "The arm is moving - wait."
        with self.lock:
            self._new_card()
        ok, err = super().capture()
        if ok:
            with self.lock:
                self.message = "Saved %s." % self._last
                self._new_card()
        elif "No new picture" in err:
            err = "No new picture from the tray within %.0f s." % FRESH_WAIT_S
        return ok, err

    def snapshot(self):
        with self.lock:
            st, days = self.gate.pose_status(), 0
            total = {c: self.cov.cls[c] for c in CLASSES}
            shots = self.shots
        for d in sorted(os.listdir(self.root)) if os.path.isdir(self.root) else []:       # the days before
            if d.isdigit() and d != self.day:
                cov, _scenes, n, _new = scan_day(os.path.join(self.root, d))
                days, shots = days + 1, shots + n
                for c in CLASSES:
                    total[c] += cov.cls[c]
        return {"available": True, "why": "", "folder": self.day_dir, "message": self.message, "busy_elsewhere": bool(self.other_active()), "blocked": self.blocked(),
                "pose": {"at_pose": st["at_pose"], "reason": st["reason"]}, "moving": bool(self.arm_move.busy()), "shots": shots, "days": days + 1, "has_last": self._last is not None,
                "last": self._last, "tools": [{"tool": c, "color": COLORS[c], "on": c in self.on, "n": total[c]} for c in CLASSES],
                "time": datetime.datetime.now().isoformat(timespec="seconds")}
