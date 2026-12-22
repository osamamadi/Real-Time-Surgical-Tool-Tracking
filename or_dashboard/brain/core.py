"""Brain: the one object the robot program talks to.

    brain = Brain(tools_path="tools.json", memory_path="brain_memory.json")
    report = brain.observe(shots)      # shots = list of camera shots, each a list of Detection
    print(report.text())
    action = report.action             # pick / extract / human / look / done
    ... execute it ...
    brain.commit(action)               # tell the brain it was really executed, then observe() again
"""
import copy
import math
from collections import Counter

from .memory import Memory
from .planner import Params, Problem, solve
from .tools import ToolLibrary
from .world import Cfg, WorldModel, merge_shots


class Action:
    def __init__(self, kind, track_id=None, index=None, p=1.0, why="", name="", slide=None, xy=None):
        self.kind = kind            # pick | extract | push | human | look | done
        self.track_id = track_id
        self.index = index          # position in the camera's latest list (0-based) -> what the robot is told
        self.p = p
        self.why = why
        self.name = name
        self.slide = slide          # extract: (direction_deg, distance_mm) to slide before lifting
        self.xy = xy
        self.held = None            # set by the robot program after acting, if the gripper can tell:
                                    # True = it is holding a tool, False = it closed on nothing

    def text(self):
        if self.kind == "done":
            return "DONE - nothing left to take"
        if self.kind == "look":
            return "LOOK AGAIN - " + self.why
        s = "%s #%d %s" % (self.kind.upper(), self.track_id, self.name)
        if self.kind == "human":
            return s + "  (please take it out by hand: %s)" % self.why
        if self.index is not None:
            s += "  (robot item %d)" % (self.index + 1)
        if self.slide:
            s += "  slide %.0f mm toward %.0f deg first" % (self.slide[1], self.slide[0])
        return s


class Report:
    def __init__(self):
        self.look = 0
        self.shots = 1
        self.tracks = []        # live tracks, id order
        self.rel = None
        self.diff = None
        self.plan = None
        self.action = None
        self.lines = []

    def text(self):
        return "\n".join(self.lines)


class Brain:
    more_for_glimpse = True       # extra camera shot when something was seen in one shot only
    more_for_missing = True       # extra camera shot when a known tool is not seen

    def __init__(self, tools_path=None, memory_path=None, caps=("pick",), mode="robot",
                 params=None, cfg=None, expected=None, learn=True):
        self.lib = ToolLibrary(tools_path)
        self.mem = Memory(memory_path)
        self.world = WorldModel(self.lib, cfg or Cfg())
        self.P = params or Params()
        self.caps = tuple(caps)       # what the robot can do: "pick", "extract" (slide-out pick), "push"
        self.mode = mode              # "robot": the robot acts. "human": a person removes the suggested tool.
        self.expected = expected      # optional kit list {type: count} -> lets the brain say what is missing
        self.goal = None              # None = clear the tray. A set of tool types = only fetch those
                                      # (tools lying on them are still moved out of the way first).
        self.learn = learn and mode == "robot"
        self.pending = None
        self.rel = None
        self.hints_above = {}         # (id_top, id_bottom) -> probability, from an image model if there is one
        self.hints_lock = {}
        self.removed = Counter()      # tool type -> how many left the tray
        self.unaccounted = []         # tools the camera lost sight of without seeing them leave (count them by hand)
        self.glimpsed = []            # (type, x, y) seen in one shot and never again: false detection, or a tool
                                      # that left before the camera confirmed it
        self.robot_steps = 0
        self.human_assists = 0
        self.empty_looks = 0
        self.look = 0
        self.attempts = []            # (kind, predicted chance, worked) for every judged attempt

    # ------------------------------------------------------------------ API
    def observe(self, shots):
        """Take the camera's view of the tray (one list of Detection per shot) and decide what to do next."""
        world = self.world
        dets = merge_shots(shots, self.lib, world.cfg)
        for d in dets:
            if d.zvar is not None:
                self.mem.see_z_spread(d.zvar)       # how noisy the camera's height is, measured for free
        action, rel_before = self.pending, self.rel
        def above(id_a, id_b):          # last look's belief that tool a lies on tool b
            if rel_before is None or id_a not in rel_before.index or id_b not in rel_before.index:
                return 0.5
            i, j = rel_before.index[id_a], rel_before.index[id_b]
            return rel_before.pab[i][j] if rel_before.overlap[i][j] else 0.5

        diff = world.update(dets, action, self.mode, shots=max(1, len(shots)), above=above)
        for tid in diff.removed:
            self.removed[world.tracks[tid].type] += 1
        for tid in diff.back:
            self.removed[world.tracks[tid].type] -= 1
        for tid in diff.lost:
            t = world.tracks[tid]
            if t.tentative:
                self.glimpsed.append((t.type, t.x, t.y))
            else:
                self.unaccounted.append(tid)
        for tid in diff.found:
            if tid in self.unaccounted:
                self.unaccounted.remove(tid)
        if action is not None and rel_before is not None and diff.removed and action.track_id in rel_before.index:
            i = rel_before.index[action.track_id]
            for tid in diff.unseen:      # a tool that touched the picked one and vanished in the same moment
                j = rel_before.index.get(tid)
                if j is not None and rel_before.overlap[i][j] and action.track_id in diff.removed:
                    diff.double.append(tid)
        if action is not None and self.learn:
            self._learn(action, diff, rel_before)
        self.pending = None
        for hints in (self.hints_above, self.hints_lock):     # what was said about a pair holds until one of them moves
            for key in list(hints):
                if any(t in diff.moved or world.tracks[t].status not in ("present", "unseen")
                       for t in key if t in world.tracks):
                    del hints[key]

        rel = world.relations(self.mem, self.hints_above, self.hints_lock)
        self._learn_z(rel)
        pr = self._problem(rel)
        plan = solve(pr, self._params(), self.caps)
        self.rel = rel
        self.look += 1

        rep = Report()
        rep.look, rep.shots = self.look, max(1, len(shots))
        rep.tracks = [world.tracks[t] for t in rel.ids]
        rep.rel, rep.diff, rep.plan = rel, diff, plan
        rep.action = self._action(plan, rel)
        rep.lines = self._text(rep, action)
        if self.learn:
            self.mem.save()
        return rep

    def want_more(self, shots, max_shots=6):
        """Should the camera take one more shot before deciding?

        Yes while something was seen in a single shot only (a real tool the camera blinked on, or a false
        detection: one more shot tells), or a tool that should be there is missing (worth being sure before
        calling it removed). A steady camera never triggers this; a blinking one gets the extra shots it needs."""
        if len(shots) >= max_shots or len(shots) < 2:
            return False
        cfg = self.world.cfg
        dets = merge_shots(shots, self.lib, cfg)
        if self.more_for_glimpse and any(d.hits < 2 for d in dets):
            return True
        if not self.more_for_missing or len(shots) >= max_shots - 1:
            return False
        for t in self.world.live():
            if not t.tentative and not any(d.type == t.type and math.hypot(d.x - t.x, d.y - t.y) < cfg.gate
                                           for d in dets):
                return True
        return False

    def replan(self):
        """Plan again on the same look, e.g. after adding hints from an image model."""
        rel = self.world.relations(self.mem, self.hints_above, self.hints_lock)
        plan = solve(self._problem(rel), self._params(), self.caps)
        self.rel = rel
        rep = Report()
        rep.look = self.look
        rep.tracks = [self.world.tracks[t] for t in rel.ids]
        rep.rel, rep.diff, rep.plan = rel, None, plan
        if plan.status == "done":
            self.empty_looks = max(0, self.empty_looks - 1)     # _action() counts this look once already
        rep.action = self._action(plan, rel)
        return rep

    def commit(self, action):
        """Call after the action was really carried out, so the next observe() can judge the result."""
        self.pending = action
        if self.mode == "human":
            return                    # a person is doing the moving; nothing to count or learn
        if action.kind in ("pick", "extract", "push"):
            self.robot_steps += 1
        elif action.kind == "human":
            self.human_assists += 1

    def tell_on_top(self, top_id, bottom_id):
        """A person says which of two touching tools lies on top.

        Two uses: the plan gets it right now, and every clue (height, camera order, ...) is graded against
        the answer, so the brain learns which clues to trust on this camera - no gripper needed."""
        rel = self.rel
        if rel is None or top_id not in rel.index or bottom_id not in rel.index:
            return False
        i, j = rel.index[top_id], rel.index[bottom_id]
        if not rel.overlap[i][j]:
            return False
        for name, vote in rel.cues.get((min(i, j), max(i, j)), {}).items():
            if abs(vote) >= 0.3:                              # the clue had an opinion
                self.mem.record("cue:" + name, (vote > 0) == (i < j))
        self.hints_above.pop((bottom_id, top_id), None)
        self.hints_above[(top_id, bottom_id)] = 0.99
        return True

    def hint_above(self, top_id, bottom_id, p):
        """An outside source (an image model, a person) says how likely `top_id` lies on `bottom_id`."""
        self.hints_above[(top_id, bottom_id)] = p

    def hint_lock(self, id_a, id_b, p):
        self.hints_lock[(id_a, id_b)] = p

    # ------------------------------------------------------------ internals
    def _params(self):
        P = copy.copy(self.P)
        P.q_over = self.mem.rate("q_over")
        P.p_ext_pin = self.mem.rate("p_ext_pin")
        return P

    def _problem(self, rel):
        pr = Problem(rel.n)
        for i, tid in enumerate(rel.ids):
            t = self.world.tracks[tid]
            pr.p0[i] = self.mem.rate("pick", t.type)
            pr.fails[i] = t.blind_fails
            pr.tried[i] = t.tried
            pr.reachable[i] = t.reach == "ok"
            pr.targetable[i] = (t.status == "present" and t.index is not None and pr.reachable[i]
                                and not t.tentative)
            pr.goal[i] = not t.tentative and (self.goal is None or t.type in self.goal)
            pr.reach_margin[i] = self.P.safe_r - math.hypot(t.x, t.y)
        pr.overlap, pr.pab, pr.plock, pr.fb, pr.pin = rel.overlap, rel.pab, rel.plock, rel.fb, rel.pin
        return pr

    def _learn_z(self, rel):
        """Remember each tool type's resting height from the moments it lies alone and is seen in every shot."""
        for i, tid in enumerate(rel.ids):
            t = self.world.tracks[tid]
            if t.status == "present" and t.hits == t.shots and not t.tentative and \
                    all(rel.gap[i][j] > 5.0 for j in range(rel.n) if j != i):
                self.mem.see_z(t.type, t.z)

    def _learn(self, act, diff, rb):
        """Use the result of the last action: update success rates and beliefs about the tools around the target."""
        if act.kind not in ("pick", "extract") or rb is None or act.track_id not in rb.index:
            return
        if diff.outcome not in ("success", "fail_unchanged", "fail_moved"):
            return                        # verdict still open: learning from a guess would teach the wrong thing
        P, w = self._params(), self.world
        i = rb.index[act.track_id]
        t = w.tracks[act.track_id]
        ok = diff.outcome == "success"
        near = [j for j in range(rb.n) if j != i and (rb.overlap[i][j] or rb.fb[i][j] or rb.plock[i][j] > 0.05)]
        if act.kind == "pick":
            if not near:
                self.mem.record("pick", ok, t.type)
            else:
                blockers = [j for j in near if rb.overlap[i][j] and rb.pab[j][i] >= 0.75]
                others = [j for j in near if j not in blockers and
                          (rb.fb[i][j] or rb.plock[i][j] > 0.3 or (rb.overlap[i][j] and rb.pab[j][i] > 0.4))]
                if len(blockers) == 1 and not others:
                    self.mem.record("q_over", not ok)      # q_over is a failure rate
        else:
            if any(rb.plock[i][j] >= 0.5 and rb.pin[i][j] is not None for j in near):
                self.mem.record("p_ext_pin", ok)
        self.attempts.append((act.kind, act.p, ok))
        self._grade_cues(i, rb, diff, ok)
        if ok:
            return
        if not near:
            t.blind_fails += 1
        p0 = self.mem.rate("pick", t.type)
        mi = diff.moved.get(t.id)
        tol = w.cfg.together_tol
        # chance each neighbour, on its own, lets the pick through (as believed before the attempt)
        lets = {}
        for j in near:
            f = 1.0
            if rb.overlap[i][j]:
                f *= 1.0 - rb.pab[j][i] * P.q_over
            if rb.fb[i][j]:
                f *= 1.0 - P.q_finger
            f *= 1.0 - rb.plock[i][j] * P.q_lock
            lets[j] = f
        for j in near:
            tj = rb.ids[j]
            other = w.tracks.get(tj)
            if other is None or other.status not in ("present", "unseen"):
                continue
            mj = diff.moved.get(tj)
            if rb.overlap[i][j]:
                # How much more likely is this failure if j lies on the target? If other neighbours already
                # explain the failure, j gets little of the blame.
                rest = p0
                for k in near:
                    if k != j:
                        rest *= lets[k]
                if rb.fb[i][j]:
                    rest *= 1.0 - P.q_finger
                llr = math.log((1.0 - rest * (1.0 - P.q_over)) / max(1.0 - rest, 0.05))
                if mj:
                    llr += math.log(0.75 / 0.30)       # and the neighbour got knocked: it was in the way
                w.add_evidence(tj, t.id, above=llr)
            if mi and mj and min(mi[0], mj[0]) >= 8.0 and math.hypot(mi[2] - mj[2], mi[3] - mj[3]) < tol:
                w.add_evidence(tj, t.id, lock=2.8)     # both dragged by the same vector: they hang together

    def _grade_cues(self, i, rb, diff, ok):
        """Check each clue about "who is on top" against what the attempt just showed.

        Only clear cases count: the target touched exactly one other tool. It came away cleanly -> it was on top.
        The other tool got knocked -> that one was on top."""
        touching = [j for j in range(rb.n) if j != i and rb.overlap[i][j]]
        if len(touching) != 1:
            return
        j = touching[0]
        m = diff.moved.get(rb.ids[j])
        knocked = m is not None and m[0] >= 8.0
        if ok and not knocked:
            target_on_top = True
        elif knocked:
            target_on_top = False
        else:
            return
        cue = rb.cues.get((min(i, j), max(i, j)), {})
        for name, vote in cue.items():
            if abs(vote) < 0.3:
                continue                                  # the clue had no real opinion
            says_low_on_top = vote > 0                    # stored as "lower index on higher index"
            says_target = says_low_on_top if i < j else not says_low_on_top
            self.mem.record("cue:" + name, says_target == target_on_top)

    def _action(self, plan, rel):
        w = self.world
        if plan.status == "done":
            self.empty_looks += 1
            if self.empty_looks < 2:
                return Action("look", why="confirming the tray is empty")
            return Action("done")
        self.empty_looks = 0
        if plan.status == "look" or plan.first is None:
            return Action("look", why="tools were not seen clearly in the last shot")
        st = plan.first
        t = w.tracks[rel.ids[st.i]]
        act = Action(st.kind, t.id, t.index, st.p, self._names(st.why, rel), self.lib.name(t.type), xy=(t.x, t.y))
        if st.kind == "extract":
            best = None
            for j in range(rel.n):
                info = rel.pin[st.i][j]
                if info is not None and (best is None or rel.plock[st.i][j] > best[0]):
                    best = (rel.plock[st.i][j], info)
            if best is not None:
                act.slide = (best[1][0], min(best[1][1], 120.0))
            else:       # sliding out from under a tool: pull backwards along its own axis
                spec = self.lib.get(t.type)
                act.slide = ((t.yaw + spec.axis_deg + 180.0) % 360.0, 60.0)
        return act

    def _names(self, s, rel):
        """Replace the planner's {index} placeholders with '#id name'."""
        for i, tid in enumerate(rel.ids):
            s = s.replace("{%d}" % i, "#%d" % tid)
        return s

    def _label(self, tid):
        return "#%d %s" % (tid, self.lib.name(self.world.tracks[tid].type))

    def _text(self, rep, last_action):
        w, rel, diff, plan = self.world, rep.rel, rep.diff, rep.plan
        L = []
        L.append("LOOK %d | %d shot%s | on tray: %d | removed: %d | robot steps: %d | human assists: %d" % (
            rep.look, rep.shots, "" if rep.shots == 1 else "s", rel.n, sum(self.removed.values()),
            self.robot_steps, self.human_assists))
        if rel.n:
            L.append("  id  tool          x mm    y mm   z mm   rise  angle  seen  notes")
        for i, tid in enumerate(rel.ids):
            t = w.tracks[tid]
            notes = []
            if t.reach != "ok":
                notes.append("OUT OF REACH")
            if t.status == "unseen":
                notes.append("not seen this look")
            if t.tentative:
                notes.append("not confirmed yet")
            if not self.lib.get(t.type).calibrated:
                notes.append("shape not taught")
            for j in range(rel.n):
                if j == i or not rel.overlap[i][j]:
                    continue
                o = "#%d" % rel.ids[j]
                if rel.plock[i][j] >= 0.2:
                    notes.append("interlocked with %s? %d%%" % (o, round(100 * rel.plock[i][j])))
                if rel.pab[i][j] >= 0.6:
                    notes.append("on %s %d%%" % (o, round(100 * rel.pab[i][j])))
                elif rel.pab[j][i] >= 0.6:
                    notes.append("under %s %d%%" % (o, round(100 * rel.pab[j][i])))
                else:
                    notes.append("touches %s" % o)
            for j in range(rel.n):
                if j != i and rel.fb[i][j] and not rel.overlap[i][j]:
                    notes.append("fingers blocked by #%d" % rel.ids[j])
            nz = self.mem.nominal_z(t.type)       # "rise" = height above where this tool rests when it lies alone
            rise = "%+5.1f" % (t.z - nz) if nz is not None and t.status == "present" else "    ?"
            L.append("  #%-2d %-11s %7.1f %7.1f %6.1f  %s  %5.0f  %d/%d   %s" % (
                tid, self.lib.name(t.type)[:11], t.x, t.y, t.z, rise, t.yaw, t.hits, max(t.shots, 1),
                ", ".join(notes)))

        ch = []
        if diff.outcome and last_action is not None:
            word = {"success": "worked", "fail_unchanged": "FAILED (tool did not move)",
                    "fail_moved": "FAILED (tool moved but is still on the tray)",
                    "unsure": "NOT SURE YET (not visible, but it blinks or may be hidden under another tool)"
                    }[diff.outcome]
            ch.append("last action %s #%d: %s" % (last_action.kind, last_action.track_id, word))
        for tid in diff.removed:
            if tid in diff.removed_other:
                ch.append("removed: %s  (not the suggested one - fine, replanning)" % self._label(tid))
            elif tid not in diff.late and (last_action is None or tid != last_action.track_id or not diff.outcome):
                ch.append("removed: %s" % self._label(tid))
        for tid, m in diff.moved.items():
            ch.append("moved: %s by %.0f mm, turned %.0f deg" % (self._label(tid), m[0], m[1]))
        for tid in diff.appeared:
            if rep.look > 1:
                ch.append("NEW: %s (was hidden or just added)" % self._label(tid))
        for tid in diff.back:
            ch.append("still there after all: %s (earlier 'removed' was wrong)" % self._label(tid))
        for tid in diff.found:
            ch.append("found again: %s (it had only been moved)" % self._label(tid))
        for tid in diff.late:
            ch.append("confirmed now: %s really is gone (it was 'not sure' before)" % self._label(tid))
        for tid in diff.double:
            ch.append("WARNING: %s vanished together with the picked tool - check that two tools did not leave as one"
                      % self._label(tid))
        for tid in diff.unseen:
            if tid not in diff.double:
                ch.append("not seen this look, assumed still there: %s" % self._label(tid))
        for tid in diff.lost:
            ch.append("LOST: %s (not seen for several looks)" % self._label(tid))
        if rep.look > 1:
            L.append("CHANGES")
            L.extend("  " + c for c in ch)
            if diff.unchanged:
                L.append("  unchanged: " + " ".join("#%d" % t for t in diff.unchanged))
            elif not ch:
                L.append("  nothing")

        if self.expected:
            miss = []
            for typ, cnt in sorted(self.expected.items()):
                have = self.removed[typ] + sum(1 for t in rep.tracks if t.type == typ and not t.tentative)
                if have < cnt:
                    miss.append("%d x %s" % (cnt - have, self.lib.name(typ)))
            if miss:
                L.append("KIT CHECK: not found yet -> " + ", ".join(miss))

        if plan.status == "act":
            L.append("PLAN  minimum %d steps, expected %.1f" % (plan.minimum, plan.expected))
            for k, st in enumerate(plan.steps):
                tid = rel.ids[st.i]
                L.append("  %d. %-7s %-15s %3d%%  %s" % (k + 1, st.kind.upper(), self._label(tid),
                                                         round(100 * st.p), self._names(st.why, rel)))
        if plan.status == "act" and plan.tie:
            L.append("TIE between %s -> broken by %s" % (
                ", ".join(self._label(rel.ids[i]) for i in plan.tie[0]), plan.tie[1]))
        L.append("NEXT -> " + rep.action.text())
        if rep.action.kind == "done":
            L.extend(self.summary())
        return L

    def summary(self):
        """What left the tray, for the instrument count."""
        L = ["COUNT  left the tray: %d  (%s)" % (sum(self.removed.values()), ", ".join(
            "%d x %s" % (n, self.lib.name(t)) for t, n in sorted(self.removed.items()) if n) or "nothing")]
        if self.unaccounted:
            L.append("       NOT ACCOUNTED FOR: %s  - the camera lost them without seeing them leave. Count by hand." % ", ".join(
                self._label(t) for t in self.unaccounted))
        if self.glimpsed:
            L.append("       seen once and never again: %s  - a false detection, or a tool that left before I was sure." % ", ".join(
                "%s near x=%.0f y=%.0f" % (self.lib.name(t), x, y) for t, x, y in self.glimpsed))
        if self.mode == "robot":
            L.append("       robot steps: %d, human assists: %d" % (self.robot_steps, self.human_assists))
        return L
