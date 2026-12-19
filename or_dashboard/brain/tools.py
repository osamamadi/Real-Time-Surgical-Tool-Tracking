"""Tool library: what each camera `type` number looks like on the tray.

Each tool is described by a few ruler measurements in tools.json. A tool that is not calibrated yet
(axis direction unknown) is treated as a circle: safe, but the planner then knows much less about it.
"""
import json
import math
import os

from .geometry import Shape, cap

GRIPPER = {"finger_len": 18.0, "finger_thick": 8.0, "finger_gap": 4.0}


class ToolSpec:
    def __init__(self, type_id, d=None):
        d = d or {}
        self.type = int(type_id)
        self.name = d.get("name", "type%d" % self.type)
        self.kind = d.get("kind", "straight")            # "straight" | "ring_handle" | "round"
        self.length = float(d.get("length", 150.0))      # mm, end to end
        self.width = float(d.get("width", 10.0))         # mm, at the place the gripper holds it
        self.diameter = float(d.get("diameter", 0.0))    # mm, "round" only: one circle (a small box, a cup)
        if self.kind == "round":
            if self.diameter <= 0.0:
                self.diameter = float(d.get("length", 50.0))
            self.length = self.width = self.diameter     # a circle is as long as it is wide
        self.thickness = float(d.get("thickness", 4.0))  # mm, how much it raises a tool lying on it
        self.axis_deg = float(d.get("axis_deg", 0.0))    # tool axis (tail -> tip) minus the camera's reported angle
        self.symmetry = float(d.get("symmetry", 360.0))  # 180 if the camera cannot tell tip from tail
        if self.kind == "round":
            self.symmetry = 1.0                          # a circle looks the same at any angle: a turn is not a move
        self.origin = tuple(d.get("origin", (0.0, 0.0)))  # where the detected point sits; (0,0) = middle of the tool
        self.ring_d = float(d.get("ring_d", 27.0))       # outer diameter of a finger ring
        self.ring_rim = float(d.get("ring_rim", 4.0))
        self.ring_gap = float(d.get("ring_gap", self.ring_d + 2.0))  # distance between the two ring centres
        self.pivot = float(d.get("pivot", 0.55))         # where the two arms meet, as a fraction of the length
        self.calibrated = bool(d.get("calibrated", False))
        self.estimated = bool(d.get("estimated", False))   # sizes are typical values, not measured (kept on save)
        self.gripper = dict(GRIPPER)
        self._local = None

    def to_dict(self):
        d = {"name": self.name, "kind": self.kind, "length": self.length, "width": self.width,
             "axis_deg": round(self.axis_deg, 1), "symmetry": self.symmetry, "calibrated": self.calibrated}
        if self.estimated:
            d["estimated"] = True
        if self.kind == "ring_handle":
            d["ring_d"] = self.ring_d
        if self.kind == "round":
            d["diameter"] = self.diameter
        if self.thickness != 4.0:
            d["thickness"] = self.thickness
        if tuple(self.origin) != (0.0, 0.0):
            d["origin"] = list(self.origin)
        return d

    def local_shape(self):
        """Shape in the tool frame: X runs from tail (-L/2) to tip (+L/2)."""
        if self._local is not None:
            return self._local
        half = self.length / 2.0
        w = self.width
        if not self.calibrated:
            # axis unknown: a circle that contains the tool whatever its direction
            self._local = Shape([cap(0.0, 0.0, 0.0, 0.0, half, False)])
            return self._local
        caps, holes = [], []
        if self.kind == "ring_handle":
            d, rim, gap = self.ring_d, self.ring_rim, self.ring_gap
            px = -half + self.pivot * self.length
            for sgn in (1.0, -1.0):
                cx, cy = -half + d / 2.0, sgn * gap / 2.0
                rho = d / 2.0 - rim / 2.0
                pts = [(cx + rho * math.cos(math.radians(a)), cy + rho * math.sin(math.radians(a)))
                       for a in range(0, 360, 45)]
                for i in range(8):
                    a, b = pts[i], pts[(i + 1) % 8]
                    caps.append(cap(a[0], a[1], b[0], b[1], rim / 2.0, False))
                holes.append((cx, cy, d / 2.0 - rim, d / 2.0))
                caps.append(cap(-half + d - rim / 2.0, cy, px, 0.0, 3.0, True))        # arm: ring -> pivot
            caps.append(cap(px, 0.0, half - w / 2.0, 0.0, w / 2.0, True))             # pivot -> tip
        elif self.kind == "round":
            caps.append(cap(0.0, 0.0, 0.0, 0.0, self.diameter / 2.0, False))          # one disc, too wide for a ring
        else:
            caps.append(cap(-half + w / 2.0, 0.0, half - w / 2.0, 0.0, w / 2.0, True))
        g = self.gripper
        ox, oy = self.origin
        off = w / 2.0 + g["finger_gap"] + g["finger_thick"] / 2.0
        pads = [cap(ox - g["finger_len"] / 2.0, oy + s * off, ox + g["finger_len"] / 2.0, oy + s * off,
                    g["finger_thick"] / 2.0, False) for s in (1.0, -1.0)]
        self._local = Shape(caps, holes, pads)
        return self._local


def world_shape(spec, x, y, yaw_det):
    """Footprint of a detected tool in the robot base frame."""
    return spec.local_shape().placed(x, y, yaw_det + spec.axis_deg, spec.origin[0], spec.origin[1])


def grip_pad_sets(spec, shape, step=15.0):
    """Finger-pad placements the gripper could use on a placed tool, as [(grip_deg, pads), ...].

    A round tool has no axis: the camera's angle for it is noise and the gripper may close at any angle, so one
    placement per `step` degrees is returned (half a turn is enough, the two fingers are symmetric).
    Any other tool is gripped across its axis: one placement."""
    x, y, psi, ox, oy = shape.pose
    if spec.kind != "round" or not spec.calibrated or not shape.pads:
        return [(psi, shape.pads)]
    local = spec.local_shape()
    out, a = [], 0.0
    while a < 180.0 - 1e-9:
        out.append(((psi + a) % 360.0, local.placed(x, y, psi + a, ox, oy).pads))
        a += step
    return out


def extract_move(spec, shape, hx, hy, rout):
    """How to slide a tool out of a ring it passes through: (direction_deg in the base frame, distance mm).

    A ring-handled tool can only leave tip-last (its own rings do not fit), so it is pulled backwards.
    A straight tool leaves by its shorter side."""
    u, _ = shape.to_local(hx, hy)
    half = spec.length / 2.0
    d_tip, d_tail = half - u, u + half
    psi = shape.pose[2]
    if spec.kind == "ring_handle" or d_tip <= d_tail:
        return (psi + 180.0) % 360.0, d_tip + rout + 10.0
    return psi % 360.0, d_tail + rout + 10.0


class ToolLibrary:
    def __init__(self, path=None):
        self.path = path
        self.specs = {}
        if path and os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            GRIPPER.update(data.get("gripper", {}))
            for k, v in data.get("tools", {}).items():
                self.specs[int(k)] = ToolSpec(int(k), v)

    def get(self, type_id):
        """Spec for a camera type. Unknown types get a safe default so new tools work without any setup."""
        if type_id not in self.specs:
            self.specs[type_id] = ToolSpec(type_id)
        return self.specs[type_id]

    def name(self, type_id):
        return self.get(type_id).name

    def save(self, path=None):
        path = path or self.path
        data = {"gripper": GRIPPER, "tools": {str(k): s.to_dict() for k, s in sorted(self.specs.items())}}
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
