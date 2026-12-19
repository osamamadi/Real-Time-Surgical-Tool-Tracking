"""What the system learns from experience and keeps between runs (a small JSON file).

Every number is a success/failure count (a Beta distribution), so a handful of real attempts already
moves the estimate, and a wrong starting guess is corrected instead of trusted forever.
"""
import json
import os

# name -> (starting guess, how many attempts that guess is worth)
PRIORS = {
    "pick": (0.90, 6.0),          # a free tool is picked
    "q_over": (0.60, 6.0),        # a pick FAILS because another tool lies on top
    "p_ext_pin": (0.70, 4.0),     # sliding a threaded tool out of a ring works
    # How often each clue about "which tool is on top" turns out right. Checked against what really happened
    # when the robot picked, so a clue that does not work on the real camera fades out by itself.
    "cue:z": (0.80, 6.0),         # the higher tool is the one on top
    "cue:hits": (0.65, 6.0),      # the tool seen in every shot is the one on top
    "cue:landed": (0.80, 6.0),    # a tool the robot just knocked lies on top of what it landed on
    "cue:rank": (0.50, 6.0),      # the tool the camera lists first is on top  (0.50 = unknown, starts switched off)
}


class Memory:
    def __init__(self, path=None):
        self.path = path
        self.counts = {}      # key -> [successes, failures]
        self.z = {}           # tool type -> recent heights seen when the tool lay alone
        if path and os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    d = json.load(f)
                self.counts = {k: list(v) for k, v in d.get("counts", {}).items()}
                self.z = {int(k): list(v) for k, v in d.get("z", {}).items()}
            except (ValueError, OSError):
                pass          # a damaged memory file must never stop the robot

    def save(self):
        if not self.path:
            return
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"counts": self.counts, "z": {str(k): v for k, v in self.z.items()}}, f, indent=1)
        os.replace(tmp, self.path)

    def rate(self, name, key=None):
        """Current estimate of a probability, e.g. rate("pick", tool_type)."""
        mean, weight = PRIORS[name]
        s, f = self.counts.get(self._k(name, key), (0.0, 0.0))
        return (mean * weight + s) / (weight + s + f)

    def record(self, name, success, key=None):
        c = self.counts.setdefault(self._k(name, key), [0.0, 0.0])
        c[0 if success else 1] += 1.0

    @staticmethod
    def _k(name, key):
        return name if key is None else "%s:%s" % (name, key)

    def cue_factor(self, name):
        """0 = ignore this clue, 1 = trust it as designed (it is right about 80% of the time), up to 1.5."""
        return max(0.0, min(1.5, (self.rate("cue:" + name) - 0.5) / 0.3))

    def see_z_spread(self, var):
        """Variance of the height readings of one tool across repeated shots of the same scene."""
        c = self.counts.setdefault("z_var", [0.0, 0.0])      # [sum of variances, how many]
        c[0] += var
        c[1] += 1.0

    def z_sigma(self, default):
        """Noise of one height reading, measured from repeated shots once there is enough data."""
        c = self.counts.get("z_var")
        if not c or c[1] < 10:
            return default
        return max(0.2, (c[0] / c[1]) ** 0.5)

    def see_z(self, tool_type, z):
        v = self.z.setdefault(tool_type, [])
        v.append(round(z, 2))
        del v[:-30]

    def nominal_z(self, tool_type):
        """Resting height of a tool type (median of the heights seen when it lay alone), or None."""
        v = self.z.get(tool_type)
        if not v:
            return None
        s = sorted(v)
        return s[len(s) // 2]
