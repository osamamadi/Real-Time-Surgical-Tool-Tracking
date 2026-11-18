""""Please check": the moments the brain is unsure, and what a person's answer does to the brain.

A check is open while one of these is true (all come from the brain's own state, nothing is guessed here):
    unseen    a tool on the tray was not seen for a look or more and nothing covers it
              (it may have been taken, or the camera may just be missing it)
    lost      the brain lost sight of a tool without seeing it leave (brain.unaccounted)
    double    a tool vanished at the same moment as the one that was taken (two may have left as one)
    glimpse   something was seen in one shot only and never again (brain.glimpsed): a false detection,
              or a tool that left before the camera was sure

Answers:  "present" = Still there,  "removed" = I took it out,  "nothing" = There was nothing (glimpse only).
"""
from brain.world import Detection, Diff, Track

UNSEEN_LOOKS = 2       # an uncovered tool not seen for this many looks gets a check ...
QUIET_LOOKS = 2        # ... and after "Still there" it is not asked about again for this many looks


def glimpse_id(g):
    typ, x, y = g
    return "g%d_%d_%d" % (typ, round(x), round(y))


class Checks:
    def __init__(self):
        self.double = set()        # track ids flagged by the brain as "may have left with another"
        self.quiet = {}            # track id -> look number until which "Still there" holds
        self.staff_present = set() # staff said "Still there" and the camera has not seen it since
        self.contested = set()     # ... and the brain then wanted to call it gone: ask the person again

    def accept_removals(self, brain, rep):
        """The brain's removals this look, minus the ones that contradict a person.

        If staff said a tool is still there and the camera never saw it again, the brain may later decide it
        left. That must not be counted silently: the removal is undone and the person is asked again."""
        w = brain.world
        for t in w.live():
            if t.id in self.staff_present and t.status == "present" and t.hits > 0:
                self.staff_present.discard(t.id)       # the camera sees it again: back to normal
                self.contested.discard(t.id)
        keep = []
        for tid in rep.diff.removed:
            t = w.tracks[tid]
            if tid in self.staff_present and not t.sure_gone:
                t.status, t.removed_step, t.misses, t.maybe_taken = "unseen", None, 0, False
                brain.removed[t.type] -= 1
                self.contested.add(tid)
                continue
            keep.append(tid)
        return keep

    def after_look(self, brain, rep):
        w = brain.world
        for tid in rep.diff.double:
            self.double.add(tid)
        for tid in list(self.double):
            t = w.tracks.get(tid)
            if t is None or t.status in ("gone",) or (t.status == "present" and t.hits > 0):
                self.double.discard(tid)          # seen again, or settled: nothing left to ask

    def open(self, brain, name_of, where=None):
        """All open checks, most serious first. name_of(type) -> tool name. where(x, y) -> 'near the left'."""
        w = brain.world
        out = []
        for tid in list(brain.unaccounted):
            t = w.tracks.get(tid)
            if t is None or t.status != "lost":
                continue
            out.append(self._track_check(t, "lost", name_of,
                       "The %s (#%d) has not been seen for several looks, and I did not see it leave. "
                       "Is it still on the tray?" % (name_of(t.type), t.id)))
        for tid in sorted(self.contested):
            t = w.tracks.get(tid)
            if t is None or t.status not in ("present", "unseen"):
                continue
            out.append(self._track_check(t, "unseen", name_of,
                       "You said the %s (#%d) is still on the tray, but the camera has not seen it since. "
                       "Is it still there?" % (name_of(t.type), t.id)))
        for tid in sorted(self.double):
            t = w.tracks.get(tid)
            if t is None or t.status not in ("present", "unseen") or any(c["track_id"] == tid for c in out):
                continue
            out.append(self._track_check(t, "double", name_of,
                       "The %s (#%d) disappeared at the same moment as the tool that was taken. "
                       "Did it leave the tray too?" % (name_of(t.type), t.id)))
        for t in w.live():
            if t.status != "unseen" or t.tentative or any(c["track_id"] == t.id for c in out):
                continue
            if self.quiet.get(t.id, -1) >= brain.look:
                continue
            if t.misses >= UNSEEN_LOOKS or (t.maybe_taken and t.misses >= 1):
                looks = "1 look" if t.misses == 1 else "%d looks" % t.misses
                out.append(self._track_check(t, "unseen", name_of,
                           "The %s (#%d) has not been seen for %s. Is it still on the tray?" % (
                               name_of(t.type), t.id, looks)))
        for g in brain.glimpsed:
            typ, x, y = g
            place = (" " + where(x, y)) if where else ""
            out.append({"id": glimpse_id(g), "kind": "glimpse", "track_id": None, "type": typ,
                        "name": name_of(typ), "x": x, "y": y,
                        "question": "Something that looked like a %s was seen once%s and never again. "
                                    "Is there a %s on the tray?" % (name_of(typ), place, name_of(typ)),
                        "answers": ["present", "removed", "nothing"]})
        return out

    @staticmethod
    def _track_check(t, kind, name_of, question):
        return {"id": "t%d" % t.id, "kind": kind, "track_id": t.id, "type": t.type, "name": name_of(t.type),
                "x": t.x, "y": t.y, "question": question, "answers": ["present", "removed"]}

    def answer(self, brain, check, answer):
        """Put a person's answer into the brain. Returns (removed_type or None, plain-words note)."""
        w = brain.world
        if check["kind"] == "glimpse":
            g = next((g for g in brain.glimpsed if glimpse_id(g) == check["id"]), None)
            if g is None:
                return None, "already answered"
            brain.glimpsed.remove(g)
            typ, x, y = g
            if answer == "removed":
                brain.removed[typ] += 1
                return typ, "taken out by staff"
            if answer == "present":
                # A real tool the camera barely sees: the brain keeps it on the tray and keeps looking for it.
                z = brain.mem.nominal_z(typ)
                t = Track(w.next_id, Detection(typ, x, y, z if z is not None else 0.0, 0.0, shots=1, hits=0), w.step)
                w.next_id += 1
                t.status, t.hits, t.index, t.seen_n = "unseen", 0, None, 0.0
                w.tracks[t.id] = t
                self.quiet[t.id] = brain.look + QUIET_LOOKS
                self.staff_present.add(t.id)
                return None, "still on the tray (staff), now followed as #%d" % t.id
            return None, "nothing was there (staff)"

        t = w.tracks.get(check["track_id"])
        if t is None or t.status == "gone":
            return None, "already answered"
        self.double.discard(t.id)
        self.contested.discard(t.id)
        if answer == "removed":
            self.staff_present.discard(t.id)
            w._remove(t, Diff(), sure=True)          # a person's word: a look-alike seen there later is another tool
            brain.removed[t.type] += 1
            if t.id in brain.unaccounted:
                brain.unaccounted.remove(t.id)
            return t.type, "taken out by staff"
        # "present": it is on the tray; the brain must not count it as gone, nor keep asking at once
        if t.status == "lost":
            t.status, t.lost_step = "unseen", None
        if t.id in brain.unaccounted:
            brain.unaccounted.remove(t.id)
        t.misses, t.maybe_taken = 0, False
        self.quiet[t.id] = brain.look + QUIET_LOOKS
        self.staff_present.add(t.id)
        return None, "still on the tray (staff)"
