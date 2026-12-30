"""auto_memory.py - what Auto tried and how it went, one line per try in data/app/auto_memory.jsonl (no database). It survives Pause and a restart.

A line: tool, before (where it lay), angle_deg, turn_deg, height_mm, grasp_mm, way = [mm along the tool, other way round, mm higher], result, after
({"where": "same place" | "moved" | "in the tray" | "on the table" | "not seen anywhere", "xy_mm"}). {"end": phase} closes a run.
A missing, bad or unwritable file only means: nothing remembered. It never raises.
"""
import json
import math
import os
import threading
from collections import deque

KEEP = 3000                  # the newest lines that are read
SAME_MM = 20.0
RECENT_S = 3600.0


class Memory:
    def __init__(self, path, clock, now_iso, log=print):
        self.path, self.clock, self.now_iso, self.log = path, clock, now_iso, log
        self._lock, self.rows = threading.Lock(), deque(maxlen=KEEP)
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                lines = deque(f, maxlen=KEEP)
        except (OSError, TypeError):
            lines = []
        for line in lines:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if isinstance(r, dict) and ("end" in r or self._good(r)):
                self.rows.append(r)

    @staticmethod
    def _good(r):
        w, b, t = r.get("way"), r.get("before"), r.get("t")
        number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)          # noqa: E731
        return (isinstance(r.get("tool"), str) and isinstance(r.get("result"), str) and isinstance(w, list) and len(w) == 3 and number(w[0]) and number(w[2])
                and isinstance(b, list) and len(b) == 2 and all(number(v) for v in b) and number(t))

    def add(self, **row):
        row = dict(row, t=round(self.clock(), 1), time=self.now_iso())
        with self._lock:
            self.rows.append(row)
            if not self.path:
                return
            try:
                os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
                with open(self.path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(row, default=str) + "\n")
            except (OSError, ValueError) as e:
                self.log("auto: the memory was not written (%s)" % e)

    def _tries(self, tool):
        return [r for r in list(self.rows) if r.get("tool") == tool]

    @staticmethod
    def way(r, usual=None):
        """(mm along the tool, the other way round, mm above the usual height). usual: today's height - it was 3 mm once, so the real height counts."""
        h, up = r.get("height_mm"), int(r["way"][2])
        if usual is not None and isinstance(h, (int, float)) and math.isfinite(h):
            up = int(round(h - usual))
        return float(r["way"][0]), bool(r["way"][1]), up

    def worked(self, tool, usual=None, grip=None):
        """{way: how often it worked} for this tool type."""
        out = {}
        for r in self._tries(tool):
            if r["result"] == "ok" and r.get("grip") == grip:      # (scissors: tries at the old middle say nothing about the blades)
                out[self.way(r, usual)] = out.get(self.way(r, usual), 0) + 1
        return out

    def failed_here(self, tool, xy, usual=None, grip=None):
        """The ways that failed for this tool at this very place within the last hour, since it last worked."""
        out = set()
        for r in reversed([r for r in self._tries(tool) if r.get("grip") == grip]):
            if r["result"] == "ok" or self.clock() - r["t"] > RECENT_S:
                break
            if math.hypot(r["before"][0] - xy[0], r["before"][1] - xy[1]) <= SAME_MM:
                out.add(self.way(r, usual))
        return out

    def lost(self):
        """[(tool, where it lay)] that were not seen anywhere at the end of a run that never got done (a restart in the middle)."""
        last = {}
        for r in list(self.rows):
            if r.get("end") == "done":
                last = {}
            elif "tool" in r:
                last[r["tool"]] = r
        return [(c, r["before"]) for c, r in last.items()
                if isinstance(r.get("after"), dict) and r["after"].get("where") == "not seen anywhere" and self.clock() - r["t"] < RECENT_S]
