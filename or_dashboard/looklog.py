"""The look log: every line sent to and received from the robot, kept in memory (last 400) and appended to a text file
(or_dashboard/data/looks_*.txt). Moved here from the old sources.py (2026-12-19 cleanup)."""
import collections
import datetime
import threading


class LookLog:
    """The robot log: every line sent and received. Kept in memory for the engineer page and appended to a file."""

    def __init__(self, path=None, keep=400):
        self.lines = collections.deque(maxlen=keep)
        self.lock = threading.Lock()
        self.f = open(path, "a", encoding="utf-8") if path else None
        self.path = path
        if self.f:
            self.f.write("==== or_dashboard started %s ====\n" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
            self.f.flush()

    def add(self, line, to_file=True):
        stamp = datetime.datetime.now().strftime("%H:%M:%S")
        with self.lock:
            self.lines.append("%s  %s" % (stamp, line))
            if self.f and to_file:
                self.f.write(line + "\n")
                self.f.flush()

    def raw(self, look, shot, line):
        self.add("RAW look=%d shot=%d %s" % (look, shot, line))

    def tail(self, n=200):
        with self.lock:
            return list(self.lines)[-n:]

    def close(self):
        if self.f:
            self.f.close()
            self.f = None
