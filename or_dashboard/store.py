"""SQLite storage: one file, or_dashboard/data/or_dashboard.sqlite3 (git-ignored).

Tables
    kits, kit_items   the kit lists (one is active)
    runs              one row per run: label, kit as it was, start/end time, status, start count
    events            everything that happened in a run, in order
    final_counts      the confirmed count per tool, and who confirmed it
    settings          small things the engineer page can change (tray outline, view rotation, label)
"""
import datetime
import json
import os
import queue
import sqlite3
import threading

SCHEMA = """
CREATE TABLE IF NOT EXISTS kits (
    id INTEGER PRIMARY KEY, name TEXT NOT NULL, created_at TEXT NOT NULL, active INTEGER NOT NULL DEFAULT 0);
CREATE TABLE IF NOT EXISTS kit_items (
    id INTEGER PRIMARY KEY, kit_id INTEGER NOT NULL REFERENCES kits(id), position INTEGER NOT NULL,
    name TEXT NOT NULL, type INTEGER NOT NULL, count INTEGER NOT NULL);
CREATE TABLE IF NOT EXISTS runs (
    id INTEGER PRIMARY KEY, label TEXT, source TEXT, kit_json TEXT NOT NULL,
    started_at TEXT NOT NULL, ended_at TEXT, status TEXT NOT NULL, start_count_json TEXT);
CREATE TABLE IF NOT EXISTS events (
    id INTEGER PRIMARY KEY, run_id INTEGER NOT NULL REFERENCES runs(id), at TEXT NOT NULL,
    look INTEGER, kind TEXT NOT NULL, text TEXT NOT NULL, data_json TEXT);
CREATE TABLE IF NOT EXISTS final_counts (
    id INTEGER PRIMARY KEY, run_id INTEGER NOT NULL REFERENCES runs(id), tool_name TEXT NOT NULL,
    type INTEGER, in_kit INTEGER NOT NULL, counted INTEGER NOT NULL, how TEXT, ok INTEGER NOT NULL,
    confirmed_by TEXT NOT NULL, confirmed_at TEXT NOT NULL, note TEXT);
CREATE TABLE IF NOT EXISTS settings (key TEXT PRIMARY KEY, value TEXT NOT NULL);
CREATE INDEX IF NOT EXISTS events_run ON events(run_id);
"""


def now():
    return datetime.datetime.now().isoformat(timespec="seconds")


class Store:
    """Event rows are written by a background thread, so a slow disk never holds up a look or the screen.
    Everything else (runs, final counts, kit, settings) is written at once. Reads wait for queued events first."""

    def __init__(self, path):
        if path != ":memory:":
            os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.lock = threading.Lock()
        with self.lock, self.db:
            if path != ":memory:":
                self.db.execute("PRAGMA journal_mode=WAL")    # fewer disk syncs per write; still crash-safe
            self.db.executescript(SCHEMA)
        self.queue = queue.Queue()
        self.writer = threading.Thread(target=self._write_events, daemon=True, name="store-events")
        self.writer.start()

    def _write_events(self):
        while True:
            item = self.queue.get()
            try:
                if item is None:
                    return
                with self.lock, self.db:
                    self.db.execute("INSERT INTO events (run_id, at, look, kind, text, data_json) "
                                    "VALUES (?, ?, ?, ?, ?, ?)", item)
            except sqlite3.Error:
                pass                     # a lost log line must never stop the count
            finally:
                self.queue.task_done()

    def flush(self):
        """Wait until every queued event is in the file."""
        if self.writer.is_alive():
            self.queue.join()

    def close(self):
        self.flush()
        self.queue.put(None)
        self.writer.join(5)
        with self.lock:
            self.db.close()

    # ------------------------------------------------------------- kit
    def active_kit(self, default=None):
        with self.lock:
            row = self.db.execute("SELECT id FROM kits WHERE active = 1 ORDER BY id DESC LIMIT 1").fetchone()
            if row is None:
                kit = None
            else:
                kit = [{"name": r["name"], "type": r["type"], "count": r["count"]} for r in self.db.execute(
                    "SELECT name, type, count FROM kit_items WHERE kit_id = ? ORDER BY position", (row["id"],))]
        if kit is None and default is not None:
            self.save_kit(default, "default kit")
            return [dict(it) for it in default]
        return kit

    def save_kit(self, kit, name="kit"):
        """A new version of the kit list becomes the active one. Old versions stay, so old runs still make sense."""
        with self.lock, self.db:
            self.db.execute("UPDATE kits SET active = 0")
            cur = self.db.execute("INSERT INTO kits (name, created_at, active) VALUES (?, ?, 1)", (name, now()))
            for k, it in enumerate(kit):
                self.db.execute("INSERT INTO kit_items (kit_id, position, name, type, count) VALUES (?, ?, ?, ?, ?)",
                                (cur.lastrowid, k, it["name"], it["type"], it["count"]))
            return cur.lastrowid

    # ------------------------------------------------------------- runs
    def start_run(self, label, source, kit):
        with self.lock, self.db:
            cur = self.db.execute("INSERT INTO runs (label, source, kit_json, started_at, status) VALUES (?, ?, ?, ?, ?)",
                                  (label, source, json.dumps(kit), now(), "counting"))
            return cur.lastrowid

    def set_run(self, run_id, **fields):
        allowed = {"label", "ended_at", "status", "start_count_json"}
        keys = [k for k in fields if k in allowed]
        if not keys:
            return
        with self.lock, self.db:
            self.db.execute("UPDATE runs SET %s WHERE id = ?" % ", ".join("%s = ?" % k for k in keys),
                            [fields[k] for k in keys] + [run_id])

    def event(self, run_id, kind, text, look=None, data=None, at=None):
        self.queue.put((run_id, at or now(), look, kind, text, json.dumps(data) if data is not None else None))

    def save_final(self, run_id, rows, who, ok, note=""):
        at = now()
        with self.lock, self.db:
            self.db.execute("DELETE FROM final_counts WHERE run_id = ?", (run_id,))
            for r in rows:
                self.db.execute(
                    "INSERT INTO final_counts (run_id, tool_name, type, in_kit, counted, how, ok, confirmed_by, "
                    "confirmed_at, note) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                    (run_id, r["name"], r["type"], r["in_kit"], r["counted"], r["how"], 1 if r["ok"] else 0, who, at,
                     note))
            self.db.execute("UPDATE runs SET status = ?, ended_at = COALESCE(ended_at, ?) WHERE id = ?",
                            ("confirmed" if ok else "confirmed_with_problems", at, run_id))
        return at

    def runs(self, limit=20):
        with self.lock:
            return [dict(r) for r in self.db.execute("SELECT * FROM runs ORDER BY id DESC LIMIT ?", (limit,))]

    def events(self, run_id):
        self.flush()
        with self.lock:
            return [dict(r) for r in self.db.execute("SELECT * FROM events WHERE run_id = ? ORDER BY id", (run_id,))]

    def final_counts(self, run_id):
        with self.lock:
            return [dict(r) for r in self.db.execute("SELECT * FROM final_counts WHERE run_id = ? ORDER BY id",
                                                     (run_id,))]

    # --------------------------------------------------------- settings
    def setting(self, key, default=None):
        with self.lock:
            row = self.db.execute("SELECT value FROM settings WHERE key = ?", (key,)).fetchone()
        return json.loads(row["value"]) if row else default

    def set_setting(self, key, value):
        with self.lock, self.db:
            self.db.execute("INSERT OR REPLACE INTO settings (key, value) VALUES (?, ?)", (key, json.dumps(value)))
