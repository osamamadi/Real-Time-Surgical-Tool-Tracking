"""/arm "Robot demo": a simulated pick with no gripper (stage A: the deployed HOVER + HOME only).

Flow: Look (countdown, 3 LOCATEs) -> choose a tool -> Simulate pick (countdown) -> HOVER above it (100 mm) ->
wait 2 s -> HOME (camera pose). "Back to camera" = countdown -> HOME (if the arm is away) -> back to the monitor
screen, which then needs Start again.

Safety:
  * opening /arm stops watching; the monitor cannot be started while /arm is open or the arm is away from the
    camera pose; closing the page moves nothing.
  * only tools that pass the phantom guard AND were seen in all 3 shots, at the same place, can be chosen.
  * every target is checked on the PC (box, 200-400 mm, height) and again on the robot (IK + workspace).
  * HOVER / HOME go through robot_guard with allow_arm (exact patterns); nothing else is ever sent.
  * STOP cancels a countdown and the rest of the sequence. It cannot stop a move already running: that is the
    tablet's Stop / E-stop.
"""
import math
import threading
import time

from .engine import ARM, ARM_VERSIONS
from .sources import ArmInterrupted, LookFailed, NotReady

COUNTDOWN = 3.0
HOLD = 2.0                 # seconds above the tool ("grip" in stage B)
SHOTS = 3
SAME_PLACE_MM = 15.0


class ArmDemo:
    def __init__(self, source, monitor, calib=None, countdown=COUNTDOWN, hold=HOLD):
        self.source, self.monitor, self.calib = source, monitor, calib
        self.countdown, self.hold = countdown, hold
        self.lock = threading.RLock()
        self.active = False
        self.press = None          # {"kind": look | pick | back, "due", "where"}
        self.busy = False
        self.where = None          # while moving: "Arm -> above stick" / "Arm -> camera pose"
        self.away = False          # the arm is not at the camera pose (above a tool, or stopped mid-way)
        self.tools = []            # last look: [{"type", "name", "k", "x", "y", "z", "ok", "why"}]
        self.chosen = None
        self.message = ""
        self.look_id = None
        self.stop_seq = False
        self.thread = threading.Thread(target=self._loop, daemon=True, name="armdemo")
        self.thread.start()

    # ------------------------------------------------------------------ page
    def enter(self):
        with self.lock:
            if self.monitor.phase != "stopped":
                self.monitor.stop("stopped")         # opening /arm stops watching
            self.active = True
            return True, ""

    def _start(self, kind, where):
        with self.lock:
            if not self.active:
                return False, "Open the Robot demo page first."
            if self.busy or self.press is not None:
                return False, "Busy."
            if not self.source.state().get("ready"):
                return False, "Robot not ready."
            if getattr(self.source, "version", None) not in ARM_VERSIONS:
                return False, "The robot script does not support the demo."
            self.stop_seq = False
            self.message = ""
            self.press = {"kind": kind, "due": time.monotonic() + self.countdown, "where": where}
            return True, ""

    def look(self):
        if self.away:
            return False, "Press Back to camera first."
        return self._start("look", "Arm -> camera pose")

    def choose(self, typ):
        with self.lock:
            t = next((t for t in self.tools if t["type"] == typ), None)
            if t is None or not t["ok"]:
                return False, "Not seen clearly."
            self.chosen = typ
            return True, ""

    def pick(self):
        with self.lock:
            t = next((t for t in self.tools if t["type"] == self.chosen), None)
            if t is None:
                return False, "Choose a tool."
            if self.away:
                return False, "Press Back to camera first."
            why = self._check(t)
            if why:
                self.message = why
                return False, why
        return self._start("pick", "Arm -> above %s" % t["name"])

    def back(self):
        with self.lock:
            if not self.away:                        # already at the camera pose: no motion at all
                self.active, self.press = False, None
                return True, ""
        return self._start("back", "Arm -> camera pose")

    def stop(self):
        with self.lock:
            self.press = None
            self.stop_seq = True
            self.message = "Stopped." if not self.busy else "STOP: no further move after this one. Tablet = real stop."
            return True, ""

    # ------------------------------------------------------------------ checks
    def _check(self, t):
        """PC check before HOVER (the robot checks again, with IK). '' = OK."""
        src = self.source
        if src.look_id is None or self.look_id != src.look_id:
            return "Press Look first."
        items = getattr(src, "last_items", [])
        if t["k"] > len(items) or items[t["k"] - 1].type != t["type"]:
            return "Press Look first."
        r = math.hypot(t["x"], t["y"])
        hz = max(ARM["hover_z"], t["z"] + ARM["tool_clear"], ARM["hover_min"])
        if abs(t["x"]) > ARM["box"] or abs(t["y"]) > ARM["box"]:
            return "Outside the robot's box, nothing moved."
        if r > ARM["max_r"]:
            return "Out of reach (%.0f mm from the base), nothing moved." % r
        if r < ARM["min_r"]:
            return "Too close to the base, nothing moved."
        if math.sqrt(t["x"] ** 2 + t["y"] ** 2 + (hz - ARM["shoulder_z"]) ** 2) > ARM["reach"]:
            return "Out of reach, nothing moved."
        return ""

    # ------------------------------------------------------------------ the sequence
    def _loop(self):
        while True:
            p = None
            with self.lock:
                if self.press is not None and time.monotonic() >= self.press["due"] and not self.busy:
                    p, self.press = self.press, None
                    self.busy = True
            if p is None:
                time.sleep(0.05)
                continue
            try:
                getattr(self, "_do_" + p["kind"])()
            finally:
                with self.lock:
                    self.busy, self.where = False, None

    def _do_look(self):
        src = self.source
        self.where = "Taking a picture"
        try:
            shots = src.shots(SHOTS, 0)
        except (NotReady, LookFailed) as e:
            self.message = "No picture: %s." % e
            return
        if self.monitor.camera is not None:
            self.monitor.camera.grab()
        names = {it["type"]: it["name"] for it in self.monitor.kit}
        last = shots[-1]
        tools = []
        for typ, name in names.items():
            in_last = [i for i, d in enumerate(last) if d.type == typ]
            if not in_last:
                continue
            k = in_last[0]
            d = last[k]
            why = self.monitor.guard(d)
            seen = all(any(e.type == typ and math.hypot(e.x - d.x, e.y - d.y) <= SAME_PLACE_MM for e in s)
                       for s in shots)
            if not why and not seen:
                why = "not seen clearly"
            tools.append({"type": typ, "name": name, "k": k + 1, "x": d.x, "y": d.y, "z": d.z,
                          "ok": not why, "why": why and "not seen clearly"})
        with self.lock:
            self.tools, self.look_id = tools, src.look_id
            if self.chosen not in [t["type"] for t in tools if t["ok"]]:
                self.chosen = None

    def _arm(self, cmd, where):
        self.where = where
        self.away = True                             # from the first command on, assume the arm may be away
        try:
            final = self.source.arm(cmd)
        except ArmInterrupted as e:
            self.message = "Robot stopped (%s). Press Back to camera." % e
            return False
        except NotReady as e:
            self.message = "No motion: %s." % e
            if cmd == "HOME":
                return False
            self.away = False
            return False
        if not final.startswith("OK"):
            self.message = ("Out of reach, nothing moved." if "unreachable" in final or "reach" in final
                            else "Refused: %s. Nothing moved." % final)
            if cmd != "HOME":
                self.away = False                    # a refused HOVER did not move
            return False
        if cmd == "HOME":
            self.away = False
        return True

    def _do_pick(self):
        t = next((t for t in self.tools if t["type"] == self.chosen), None)
        if t is None:
            return
        if not self._arm("HOVER#%d#L%d#" % (t["k"], self.look_id), "Arm -> above %s" % t["name"]):
            return
        self.look_id = None                          # the robot's look is used up by the move
        self.where = "Above the %s" % t["name"]
        end = time.monotonic() + self.hold           # stage B: here the gripper will close / open
        while time.monotonic() < end:
            time.sleep(0.05)
        if self.stop_seq:
            self.message = "STOP: the arm stays above the %s. Press Back to camera." % t["name"]
            return
        self._arm("HOME", "Arm -> camera pose")

    def _do_back(self):
        if self._arm("HOME", "Arm -> camera pose"):
            with self.lock:
                self.active = False

    # ------------------------------------------------------------------ screen
    def snapshot(self):
        with self.lock:
            st = self.source.state()
            word = st.get("word", "")
            if word == "Safety stop":
                chip = ("safety", "Safety stop")
            elif not st.get("ready"):
                chip = ("stopped", "Stopped")
            elif self.busy:
                chip = ("moving" if self.where and self.where.startswith("Arm") else "taking",
                        self.where or "Taking a picture")
            elif self.away:
                chip = ("pose", "Not at camera pose")
            else:
                chip = ("ready", "Ready")
            press = None
            if self.press is not None:
                left = max(0.0, self.press["due"] - time.monotonic())
                press = {"kind": self.press["kind"], "n": int(math.ceil(left)), "where": self.press["where"]}
            cam = self.monitor.camera
            idle = not self.busy and self.press is None and bool(st.get("ready"))
            return {"active": self.active, "chip": {"state": chip[0], "word": chip[1]},
                    "image": cam.page_url() if cam else None, "picture": {"taken": cam.taken if cam else None},
                    "tools": [{"type": t["type"], "name": t["name"], "ok": t["ok"], "why": t["why"],
                               "x": t["x"], "y": t["y"]} for t in self.tools],
                    "chosen": self.chosen, "H": self.calib.H if self.calib is not None and self.calib.valid else None,
                    "press": press, "message": self.message, "away": self.away,
                    "can_look": idle and not self.away, "can_pick": idle and self.chosen is not None and not self.away,
                    "can_back": idle}
