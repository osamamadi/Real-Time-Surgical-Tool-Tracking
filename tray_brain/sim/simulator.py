"""A deliberately rough simulator of a tray of flat tools, used only to test the brain.

It knows things the brain never sees (which tool is really on top, which pairs are really interlocked) and
answers two questions: what would the camera report, and what really happens when the robot tries something.
Its numbers are plausible guesses, not measurements. The brain's own assumptions are set to different values
on purpose, so a good score here cannot come from the two agreeing by construction.
"""
import math
from itertools import combinations

from brain.geometry import pair_gap, caps_gap, covered_fraction, threads, point_gap
from brain.tools import world_shape
from brain.world import Detection


class Truth:
    # what really happens to an attempt
    miss = 0.07            # a free pick misses anyway
    q_over = 0.60          # pick fails when another tool lies on the target
    finger_fail = 0.55     # pick fails when a tool sits where a finger must go
    finger_on_top = 0.4    # ... times this if the target lies on that tool
    sorted_list = True     # the camera lists best matches first (unknown for the real camera: test both)
    lock_drag = 0.72       # straight pick of an interlocked tool: both get dragged, nothing leaves
    lock_double = 0.10     # ... or both get carried away together (bad: two tools counted as one)
    ext_pin = 0.80         # slide-out works for the tool that is threaded through the ring
    ext_other = 0.25       # slide-out attempted on the ring tool
    ext_over_fail = 0.30   # slide-out from under another tool fails
    push_ok = 0.90
    # what the camera does
    det_p = 0.93           # chance to see a fully visible tool in one shot
    occ_lo = 0.20
    occ_span = 0.45
    sig_xy = 1.0           # mm
    sig_yaw = 1.2          # deg
    sig_z = 1.5            # mm
    flip = 0.30            # symmetric tools reported turned by 180 deg
    type_conf = 0.02
    phantom = 0.03         # a detection of something that is not there, per shot
    p_thread = 0.45        # a slender part through a ring is really interlocked this often


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class TraySim:
    def __init__(self, rng, specs, types, tray=(300.0, 220.0), centre=(-350.0, 0.0), truth=None):
        """specs: {type: ToolSpec} true shapes. types: list of tool types to put on the tray, bottom first."""
        self.rng, self.specs, self.T = rng, specs, truth or Truth()
        self.tray, self.centre = tray, centre
        self.tools = {}
        self.top = 0
        self.nz = {t: 6.0 + 1.7 * (t % 5) for t in specs}       # resting height differs by tool type
        for k, typ in enumerate(types):
            self.top += 1
            self.tools[k + 1] = {"type": typ, "x": centre[0] + rng.uniform(-0.5, 0.5) * (tray[0] - 40.0),
                                 "y": centre[1] + rng.uniform(-0.5, 0.5) * (tray[1] - 40.0),
                                 "yaw": rng.uniform(0.0, 360.0), "layer": self.top, "locked": set()}
        self._cache = None
        sh = self._shapes()
        for a, b in combinations(list(self.tools), 2):
            if (threads(sh[a], sh[b]) or threads(sh[b], sh[a])) and rng.random() < self.T.p_thread:
                self.tools[a]["locked"].add(b)
                self.tools[b]["locked"].add(a)
        self.n0 = len(self.tools)
        self.locked0 = sum(1 for t in self.tools.values() if t["locked"])
        self.robot_steps = self.assists = self.incidents = self.failed = 0
        self.last_map = []
        self.log = []

    # ----------------------------------------------------------------- truth
    def _shapes(self):
        return {i: world_shape(self.specs[t["type"]], t["x"], t["y"], t["yaw"]) for i, t in self.tools.items()}

    def _rel(self):
        if self._cache is not None:
            return self._cache
        ids = list(self.tools)
        sh = self._shapes()
        R = {"shapes": sh, "above": {i: set() for i in ids}, "below": {i: set() for i in ids},
             "occ": {i: 0.0 for i in ids}, "under_origin": {i: set() for i in ids}, "fb": {i: set() for i in ids}}
        for a, b in combinations(ids, 2):
            g, _ = pair_gap(sh[a], sh[b], 30.0)
            if g >= 30.0:
                continue
            if caps_gap(sh[a].pads, sh[b].caps, 0.0)[0] < 0.0:
                R["fb"][a].add(b)
            if caps_gap(sh[b].pads, sh[a].caps, 0.0)[0] < 0.0:
                R["fb"][b].add(a)
            if g >= 0.0:
                continue
            hi, lo = (a, b) if self.tools[a]["layer"] > self.tools[b]["layer"] else (b, a)
            R["below"][hi].add(lo)
            if lo not in self.tools[hi]["locked"]:
                R["above"][lo].add(hi)
            R["occ"][lo] = min(1.0, R["occ"][lo] + covered_fraction(sh[lo], sh[hi]))
            t = self.tools[hi]
            if point_gap(t["x"], t["y"], self.specs[t["type"]].width / 2.0, sh[lo]) < 0.0:
                R["under_origin"][hi].add(lo)
        for i in ids:
            R["fb"][i] -= R["under_origin"][i]      # a tool underneath the grasp point is not "beside" it
        self._cache = R
        return R

    def is_pin(self, a, b):
        """Is tool a the one threaded through a ring of tool b?"""
        sh = self._rel()["shapes"]
        return bool(threads(sh[a], sh[b]))

    # ---------------------------------------------------------------- camera
    def observe(self):
        """One camera shot: a list of Detection, best match first (assumed camera behaviour)."""
        T, rng, R = self.T, self.rng, self._rel()
        rows = []
        for i, t in self.tools.items():
            occ = R["occ"][i]
            p = max(0.03, T.det_p * (1.0 - clamp((occ - T.occ_lo) / T.occ_span, 0.0, 1.0)))
            if rng.random() > p:
                continue
            k = 1.0 + 4.0 * occ
            spec = self.specs[t["type"]]
            yaw = t["yaw"] + rng.gauss(0.0, T.sig_yaw * k)
            if spec.symmetry <= 180.0 and rng.random() < T.flip:
                yaw += 180.0
            rise = sum(self.specs[self.tools[j]["type"]].thickness for j in R["under_origin"][i])
            if R["below"][i] and not R["under_origin"][i]:
                rise += 0.4 * spec.thickness          # resting on something away from the middle: tilted a little
            typ = t["type"]
            if rng.random() < T.type_conf * (1.0 + 3.0 * occ):
                typ = rng.choice(list(self.specs))
            rows.append(((1.0 - occ) + rng.gauss(0.0, 0.05),
                         Detection(typ, t["x"] + rng.gauss(0.0, T.sig_xy * k), t["y"] + rng.gauss(0.0, T.sig_xy * k),
                                   self.nz[t["type"]] + rise + rng.gauss(0.0, T.sig_z), yaw), i))
        if rng.random() < T.phantom:
            typ = rng.choice(list(self.specs))
            rows.append((0.3, Detection(typ, self.centre[0] + rng.uniform(-0.5, 0.5) * self.tray[0],
                                        self.centre[1] + rng.uniform(-0.5, 0.5) * self.tray[1],
                                        self.nz[typ] + rng.gauss(0.0, T.sig_z), rng.uniform(0.0, 360.0)), None))
        if T.sorted_list:
            rows.sort(key=lambda r: -r[0])
        else:
            rng.shuffle(rows)
        dets, self.last_map = [], []
        for k, (_, d, i) in enumerate(rows[:10]):
            d.index = k
            dets.append(d)
            self.last_map.append(i)
        return dets

    # --------------------------------------------------------------- actions
    def _inside(self, t):
        t["x"] = clamp(t["x"], self.centre[0] - self.tray[0] / 2 + 15, self.centre[0] + self.tray[0] / 2 - 15)
        t["y"] = clamp(t["y"], self.centre[1] - self.tray[1] / 2 + 15, self.centre[1] + self.tray[1] / 2 - 15)

    def _unlock(self, i):
        for j in list(self.tools[i]["locked"]):
            if j in self.tools:
                self.tools[j]["locked"].discard(i)
        self.tools[i]["locked"] = set()

    def _shove(self, i, lo, hi, rot=25.0):
        """Tool i gets knocked on its own: lands somewhere near, on top of whatever is there."""
        t = self.tools[i]
        a, d = self.rng.uniform(0.0, 2 * math.pi), self.rng.uniform(lo, hi)
        t["x"] += d * math.cos(a)
        t["y"] += d * math.sin(a)
        t["yaw"] = (t["yaw"] + self.rng.uniform(-rot, rot)) % 360.0
        self._inside(t)
        self.top += 1
        t["layer"] = self.top
        self._unlock(i)

    def _nudge(self, i, lo, hi, rot=5.0):
        """Tool i shifts a little but keeps its place in the pile (a failed grip does not un-bury a tool)."""
        t = self.tools[i]
        a, d = self.rng.uniform(0.0, 2 * math.pi), self.rng.uniform(lo, hi)
        t["x"] += d * math.cos(a)
        t["y"] += d * math.sin(a)
        t["yaw"] = (t["yaw"] + self.rng.uniform(-rot, rot)) % 360.0
        self._inside(t)

    def _drag(self, ids, lo, hi):
        """Several tools hanging together move by the same vector and stay interlocked."""
        a, d = self.rng.uniform(0.0, 2 * math.pi), self.rng.uniform(lo, hi)
        for i in sorted(ids, key=lambda k: self.tools[k]["layer"]):
            t = self.tools[i]
            t["x"] += d * math.cos(a)
            t["y"] += d * math.sin(a)
            self._inside(t)
            self.top += 1
            t["layer"] = self.top

    def _remove(self, i):
        self._unlock(i)
        del self.tools[i]

    def _nearest(self, xy, limit=45.0):
        best = None
        for i, t in self.tools.items():
            d = math.hypot(t["x"] - xy[0], t["y"] - xy[1])
            if d < limit and (best is None or d < best[0]):
                best = (d, i)
        return best[1] if best else None

    def execute(self, action):
        """Carry out an Action on the real (simulated) tray. Returns a short description of what happened."""
        out = self._execute(action)
        self._cache = None
        self.log.append((action.kind, out))
        return out

    def _execute(self, action):
        T, rng = self.T, self.rng
        if action.kind == "human":
            self.assists += 1
            i = self._nearest(action.xy) if action.xy else None
            if i is None:
                return "human: nothing there"
            self._remove(i)
            return "human took it"
        self.robot_steps += 1
        i = self.last_map[action.index] if action.index is not None and action.index < len(self.last_map) else None
        if i is None or i not in self.tools:
            self.failed += 1
            return "nothing there"
        R = self._rel()
        partners = [j for j in self.tools[i]["locked"] if j in self.tools]
        blockers = list(R["above"][i])
        fingers = list(R["fb"][i])

        if action.kind == "push":
            if partners:
                if rng.random() < 0.3:
                    self._shove(i, 40.0, 80.0)
                    return "push: separated"
                self._drag([i] + partners, 10.0, 30.0)
                self.failed += 1
                return "push: dragged partner along"
            if blockers and rng.random() < 0.5:
                for j in blockers:
                    self._shove(j, 5.0, 25.0)
                self.failed += 1
                return "push: knocked the tool on top"
            if rng.random() > T.push_ok:
                self.failed += 1
                return "push: missed"
            best = None
            t = self.tools[i]
            for _ in range(30):                      # put it on the freest spot of the tray
                x = self.centre[0] + rng.uniform(-0.5, 0.5) * (self.tray[0] - 40.0)
                y = self.centre[1] + rng.uniform(-0.5, 0.5) * (self.tray[1] - 40.0)
                s = world_shape(self.specs[t["type"]], x, y, t["yaw"])
                g = min([pair_gap(s, R["shapes"][j], 30.0)[0] for j in self.tools if j != i] or [99.0])
                if best is None or g > best[0]:
                    best = (g, x, y)
            t["x"], t["y"] = best[1], best[2]
            self.top += 1
            t["layer"] = self.top
            self._unlock(i)
            return "push: moved clear"

        if action.kind == "extract":
            if partners:
                j = partners[0]
                if rng.random() < (T.ext_pin if self.is_pin(i, j) else T.ext_other):
                    self._remove(i)
                    self._shove(j, 0.0, 8.0, rot=6.0)
                    return "extract: slid out"
                self._drag([i] + partners, 10.0, 30.0)
                self.failed += 1
                return "extract: dragged partner along"
            if rng.random() < T.miss + 0.03:
                self.failed += 1
                return "extract: missed"
            if blockers and rng.random() < T.ext_over_fail:
                for j in blockers:
                    self._shove(j, 5.0, 20.0)
                self._nudge(i, 5.0, 15.0, rot=8.0)
                self.failed += 1
                return "extract: tool on top got in the way"
            self._remove(i)
            for j in blockers:
                self._shove(j, 5.0, 25.0)
            return "extract: ok"

        # straight pick
        if partners:
            r = rng.random()
            if r < T.lock_drag:
                self._drag([i] + partners, 20.0, 50.0)
                self.failed += 1
                return "pick: interlocked, both dragged"
            if r < T.lock_drag + T.lock_double:
                self._remove(partners[0])
                self._remove(i)
                self.incidents += 1
                return "pick: TWO tools carried away together"
            self._remove(i)
            for j in partners:
                self._shove(j, 5.0, 20.0)
            return "pick: came free"
        if rng.random() < T.miss:
            self.failed += 1
            return "pick: missed"
        f_ok = 1.0
        for j in fingers:       # a neighbour the target lies ON is less of a problem than one beside it
            f_ok *= 1.0 - T.finger_fail * (T.finger_on_top if j in R["below"][i] else 1.0)
        if fingers and rng.random() > f_ok:
            for j in fingers:
                self._shove(j, 10.0, 25.0)
            self._nudge(i, 0.0, 5.0, rot=4.0)
            self.failed += 1
            return "pick: finger hit a neighbour"
        if blockers:
            if rng.random() < T.q_over:
                for j in blockers:
                    if rng.random() < 0.6:
                        self._shove(j, 5.0, 30.0)
                self._nudge(i, 3.0, 10.0, rot=6.0)
                self.failed += 1
                return "pick: tool on top got in the way"
            self._remove(i)
            for j in blockers:
                self._shove(j, 15.0, 50.0, rot=30.0)
            return "pick: ok, knocked the tool on top"
        self._remove(i)
        return "pick: ok"
