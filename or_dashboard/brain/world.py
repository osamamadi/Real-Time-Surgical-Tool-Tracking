"""World model: turns raw camera detections into tracked tools, a list of what changed, and pairwise relations.

Nothing here knows about planning. It answers: which tools are on the tray now, which one is which compared
with the last look, what moved, and for every touching pair how likely each one is on top / interlocked.
"""
import math
from collections import Counter

from .geometry import ang_diff, pair_gap, caps_gap, covered_fraction, threads, point_gap
from .tools import world_shape, extract_move, grip_pad_sets

BIG = 1e6


class Cfg:
    """Tunable numbers. The camera-noise ones should be re-checked against real data."""
    tol_pos = 5.0          # mm: a tool that moved less than this is "unchanged"
    tol_yaw = 7.0          # deg
    gate = 60.0            # mm: max distance to call two detections the same tool
    glimpse_gate = 18.0    # mm: same, when one of them was seen in a single shot only (false detections land anywhere)
    far_gate = 160.0       # mm: same, for a tool of the same type that got knocked far away
    type_pen = 25.0        # cost of matching detections of different types (the camera sometimes mislabels)
    yaw_w = 0.3            # mm of cost per degree of rotation
    merge_gate = 22.0      # mm: detections from repeated shots closer than this are one tool
    max_misses = 2         # looks a tool may stay unseen before it is declared lost
    confirm_hits = 2       # shots (of 3) a new tool needs before the planner trusts it
    det_p = 0.9            # chance the camera sees a fully visible tool in one shot
    occ_lo = 0.15          # covered fraction below which detection is not affected
    occ_span = 0.55        # detection chance falls to ~0 over this much extra coverage
    w_hits = 1.0           # weight of the "seen reliably => probably on top" cue
    z_mu = 2.0             # mm: typical height gain of the tool on top
    z_sigma = 1.5          # mm: noise of one height reading in one shot (measure it: spread of z over repeated shots)
    z_slop = 1.0           # mm: everything else that makes heights disagree (tilt, tray not flat)
    w_z = 1.0
    w_chain = 0.5          # how much "A on B, B on C => A on C" reasoning is mixed into each pair
    verdict_doubt = 0.05   # if a picked tool could still be on the tray unseen with more than this chance
                           # (it blinks, or other tools may cover it), the pick is "not sure yet", not "worked"
    memory_shots = 9       # a tool that has not moved keeps the readings of its last ~3 looks (less noise)
    z_jump = 3.0           # mm: a height change this big on an unmoved tool means its support changed: start over
    w_landed = 1.2         # a tool the robot just knocked lies on top of whatever it landed on
    w_rank = 1.2           # weight of "listed earlier by the camera => better match => probably on top".
                           # Starts switched off by its learned reliability; turns itself on if it proves right.
    p_thread = 0.30        # prior: slender part through a ring => really interlocked
    p_lock_ring = 0.03     # prior for touching pairs with a ring but no visible threading
    p_lock_unknown = 0.08  # prior when a tool is not calibrated
    contact_margin = 1.5   # mm: footprints closer than this count as touching
    together_tol = 8.0     # mm: two tools that moved by the same vector moved "together"


def logit(p):
    p = min(max(p, 1e-4), 1 - 1e-4)
    return math.log(p / (1 - p))


def sigmoid(x):
    return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, x))))


class Detection:
    """One tool as the camera reported it. mm / degrees, robot base frame."""
    __slots__ = ("type", "x", "y", "z", "yaw", "reach", "hits", "shots", "index", "rank", "zvar")

    def __init__(self, type_, x, y, z, yaw, reach="ok", hits=1, shots=1, index=None, rank=None, zvar=None):
        self.type, self.x, self.y, self.z, self.yaw = int(type_), x, y, z, yaw % 360.0
        self.reach, self.hits, self.shots, self.index = reach, hits, shots, index
        self.rank = rank       # average position in the camera's list over the shots that saw it
        self.zvar = zvar       # spread of the height readings over those shots (None if seen once)


def hungarian(cost):
    """Minimum-cost assignment for a square matrix. Returns col index for each row."""
    n = len(cost)
    inf = float("inf")
    u, v, p, way = [0.0] * (n + 1), [0.0] * (n + 1), [0] * (n + 1), [0] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [inf] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0, delta, j1 = p[j0], inf, 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j], way[j] = cur, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    ans = [-1] * n
    for j in range(1, n + 1):
        ans[p[j] - 1] = j - 1
    return ans


def match(a_items, b_items, cost_fn, unmatched):
    """Best one-to-one pairing of two lists. A pair is only made if it costs less than leaving both unmatched."""
    na, nb = len(a_items), len(b_items)
    if na == 0 or nb == 0:
        return []
    n = na + nb
    m = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i < na and j < nb:
                c = cost_fn(a_items[i], b_items[j])
                m[i][j] = BIG if c is None else c
            elif i < na or j < nb:
                m[i][j] = unmatched
    col = hungarian(m)
    return [(i, col[i]) for i in range(na) if col[i] < nb and m[i][col[i]] < 2 * unmatched]


def circ_mean(angles, period):
    k = 360.0 / period
    sx = sum(math.cos(math.radians(a * k)) for a in angles)
    sy = sum(math.sin(math.radians(a * k)) for a in angles)
    return (math.degrees(math.atan2(sy, sx)) / k) % period


def sym_of(lib, tool_type):
    """After how many degrees a tool looks the same to the camera. Unknown (not taught) is treated as 180:
    a report that flips by half a turn is far more often the camera than a real half-turn."""
    spec = lib.get(tool_type)
    return spec.symmetry if spec.calibrated else 180.0


def assoc_cost(a, b, lib, cfg, gate):
    """Cost of calling two detections the same tool. A half-turn costs nothing here: the camera often cannot
    tell tip from tail, and one tool reported both ways must not become two tools."""
    d = math.hypot(a.x - b.x, a.y - b.y)
    if d > gate:
        return None
    return d + cfg.yaw_w * ang_diff(a.yaw, b.yaw, 180.0) + (0.0 if a.type == b.type else cfg.type_pen)


def merge_shots(shots, lib, cfg):
    """Fuse several camera shots of the same scene into one list, with how many shots saw each tool.

    This is the cure for a camera that "blinks": a tool seen in 1 of 3 shots is still on the tray."""
    clusters = []
    for si, shot in enumerate(shots):
        reps = [c[-1][1] for c in clusters]
        pairs = match(reps, shot, lambda a, b: assoc_cost(a, b, lib, cfg, cfg.merge_gate), cfg.merge_gate)
        used = set()
        for ci, di in pairs:
            clusters[ci].append((si, shot[di]))
            used.add(di)
        for di, d in enumerate(shot):
            if di not in used:
                clusters.append([(si, d)])
    out, k = [], len(shots)
    for c in clusters:
        ds = [d for _, d in c]
        typ = Counter(d.type for d in ds).most_common(1)[0][0]
        last = [d for si, d in c if si == k - 1]
        out.append(Detection(typ,
                             sum(d.x for d in ds) / len(ds), sum(d.y for d in ds) / len(ds),
                             sum(d.z for d in ds) / len(ds),
                             circ_mean([d.yaw for d in ds], sym_of(lib, typ)),
                             (last[0] if last else ds[-1]).reach,
                             hits=len(set(si for si, _ in c)), shots=k,
                             index=last[0].index if last else None,
                             rank=(sum(d.index for d in ds if d.index is not None) / float(len(ds))
                                   if all(d.index is not None for d in ds) else None),
                             zvar=(sum((d.z - sum(e.z for e in ds) / len(ds)) ** 2 for d in ds) / (len(ds) - 1.0)
                                   if len(ds) >= 2 else None)))
    return out


class Track:
    """One physical tool followed across looks."""

    def __init__(self, tid, d, step):
        self.id = tid
        self.type = d.type
        self.votes = Counter({d.type: 1})
        self.x, self.y, self.z, self.yaw = d.x, d.y, d.z, d.yaw
        self.reach, self.hits, self.shots, self.index = d.reach, d.hits, d.shots, d.index
        self.rank = d.rank
        self.z_n = d.hits              # how many shot readings are averaged in self.z
        self.seen_n = float(d.hits)    # shots that saw it / shots taken, since it last moved
        self.shot_n = float(d.shots)
        self.status = "present"        # present | unseen | gone | lost
        self.tentative = False
        self.misses = 0
        self.looks = 1
        self.born = step
        self.removed_step = None
        self.fails = 0                 # failed attempts since it last changed pose
        self.blind_fails = 0           # failed attempts that no neighbouring tool could explain
        self.tried = 0                 # failed attempts in total (a person is only asked after real failures)
        self.landed = -1               # step at which the robot last knocked it somewhere
        self.maybe_taken = False       # a pick may have removed it, but it could also be hidden: verdict pending
        self.sure_gone = False         # removal confirmed by the gripper or a person, not only by the camera
        self.lost_step = None
        self.note = ""


class Diff:
    """What changed between two looks."""

    def __init__(self):
        self.outcome = None            # success | fail_unchanged | fail_moved (for the robot's last action)
        self.removed = []              # track ids that left the tray
        self.removed_other = []        # human mode: a tool other than the suggested one was taken
        self.moved = {}                # id -> (distance, rotation, dx, dy)
        self.unchanged = []
        self.unseen = []               # not detected this look, still believed to be there
        self.lost = []                 # unseen too many times
        self.appeared = []             # new tools (revealed or added)
        self.back = []                 # tools wrongly counted as removed that are still there
        self.double = []               # tools that vanished together with the picked one (two carried as one?)
        self.found = []                # tools counted as lost that turned up again (they had only been moved)
        self.unsure = []               # picked tools that are not visible but may still be there (hidden / blinking)
        self.late = []                 # earlier "not sure" picks now confirmed: the tool really left


class Rel:
    """Pairwise beliefs for the tools on the tray. Index = position in `ids`."""

    def __init__(self, ids):
        n = len(ids)
        self.ids = list(ids)
        self.index = {t: i for i, t in enumerate(ids)}
        self.n = n
        self.overlap = [[False] * n for _ in range(n)]
        self.gap = [[1e9] * n for _ in range(n)]
        self.pab = [[0.5] * n for _ in range(n)]      # pab[i][j] = P(i lies on top of j)
        self.plock = [[0.0] * n for _ in range(n)]    # P(i and j are interlocked)
        self.fb = [[False] * n for _ in range(n)]     # j is where i's gripper fingers must go
        self.pin = [[None] * n for _ in range(n)]     # pin[i][j] = (dir_deg, dist_mm, path_free) if i passes through j's ring
        self.grip_deg = [None] * n                    # angle the fingers should close at (the freest grip)
        self.cues = {}     # (i, j) with i < j -> {clue name: its vote that i is on j, before weighting}


class WorldModel:
    def __init__(self, lib, cfg=None):
        self.lib = lib
        self.cfg = cfg or Cfg()
        self.tracks = {}
        self.step = 0
        self.next_id = 1
        self.evidence = {}     # (id_low, id_high) -> [llr that id_low is above id_high, llr that they are interlocked]

    # ---------------------------------------------------------------- update
    def live(self):
        return [t for t in sorted(self.tracks.values(), key=lambda t: t.id) if t.status in ("present", "unseen")]

    def update(self, dets, action=None, mode="robot", shots=1, above=None):
        """Match new detections to known tools and report what changed.

        action: the Action the robot just executed (or, in human mode, the tool that was suggested).
        shots: how many camera shots were fused into `dets`.
        above(id_a, id_b): believed chance that tool a lies on tool b (used to judge what could be hidden)."""
        cfg, lib = self.cfg, self.lib
        self.step += 1
        diff = Diff()
        live = self.live()
        target = action.track_id if action is not None and action.kind in ("pick", "extract", "human") else None
        held = getattr(action, "held", None) if mode == "robot" else None
        if target is not None and held is True and self.tracks[target].status in ("present", "unseen"):
            # The gripper itself reports a grip: the tool left the tray, whatever the camera shows in that spot now
            # (a look-alike tool that was hidden underneath must not be mistaken for it).
            self._remove(self.tracks[target], diff, sure=True)
            live = [t for t in live if t.id != target]

        def cost(t, d):
            near = math.hypot(t.x - d.x, t.y - d.y) <= cfg.glimpse_gate
            glimpse = d.shots >= 3 and d.hits < 2          # seen in one shot only: real, or a false detection
            # The tool the robot just tried to take either stays (same type, about the same place) or is gone.
            # Letting it "become" a different kind of tool, or a one-shot glimpse some way off, would hide a
            # successful pick.
            if t.id == target and (d.type != t.type or (glimpse and not near)):
                return None
            # A glimpse may keep a known tool alive only if it is right where that tool is; and a tool that is
            # itself only a glimpse so far cannot claim detections further away.
            if (glimpse or t.tentative) and not (near and d.type == t.type):
                return None
            return assoc_cost(t, d, lib, cfg, cfg.gate)

        pairs = match(live, dets, cost, cfg.gate * 0.75)
        got = {live[ti].id: dets[di] for ti, di in pairs}
        used = set(di for _, di in pairs)
        # A tool that was knocked far keeps its type. Not for the action target: a carried tool does not land 10 cm away.
        cand = sorted((math.hypot(t.x - dets[di].x, t.y - dets[di].y), t.id, di)
                      for t in live if t.id not in got and t.id != target and not t.tentative
                      for di in range(len(dets)) if di not in used and dets[di].type == t.type
                      and not (dets[di].shots >= 3 and dets[di].hits < 2))
        for dist, tid, di in cand:
            if dist <= cfg.far_gate and tid not in got and di not in used:
                got[tid] = dets[di]
                used.add(di)

        missing = []
        confirmed = []                     # tools that became certain this look (new, or glimpsed before)
        for t in live:
            d = got.get(t.id)
            if d is None:
                missing.append(t)
                continue
            sym = sym_of(lib, t.type)
            dist, rot = math.hypot(d.x - t.x, d.y - t.y), ang_diff(d.yaw, t.yaw, sym)
            if dist > cfg.tol_pos or rot > cfg.tol_yaw:
                diff.moved[t.id] = (dist, rot, d.x - t.x, d.y - t.y)
                t.x, t.y, t.yaw = d.x, d.y, d.yaw
                if t.id != target:
                    t.fails = 0
                if dist >= 10.0 and mode == "robot":
                    t.landed = self.step
                t.z, t.z_n, t.seen_n, t.shot_n, t.rank = d.z, d.hits, float(d.hits), float(d.shots), d.rank
            else:
                # same place as before: pool this look with the earlier ones, the camera noise averages out
                diff.unchanged.append(t.id)
                t.x, t.y = 0.5 * (t.x + d.x), 0.5 * (t.y + d.y)
                t.yaw = circ_mean([t.yaw, d.yaw], sym)
                if abs(d.z - t.z) > cfg.z_jump:
                    t.z, t.z_n = d.z, d.hits
                else:
                    t.z = (t.z * t.z_n + d.z * d.hits) / float(t.z_n + d.hits)
                    t.z_n = min(t.z_n + d.hits, cfg.memory_shots)
                if t.rank is not None and d.rank is not None:
                    t.rank = (t.rank * t.shot_n + d.rank * d.shots) / (t.shot_n + d.shots)
                else:
                    t.rank = d.rank
                self._count_shots(t, d.hits, d.shots)
            t.reach, t.hits, t.shots, t.index = d.reach, d.hits, d.shots, d.index
            if t.maybe_taken:              # it is still here: that earlier pick had failed
                t.maybe_taken = False
                t.fails += 1
                t.tried += 1
            t.votes[d.type] += 1
            t.type = t.votes.most_common(1)[0][0]
            t.misses, t.status = 0, "present"
            t.looks += 1
            if t.tentative:
                t.tentative = False        # seen again in the same spot (the match above required that): it is real
                confirmed.append(t)

        # --- tools that were not detected
        if mode == "human":
            # A person is taking tools by hand. Whatever disappeared and could not just be hiding was taken,
            # whether or not it was the suggested one. Anything doubtful waits for more looks.
            for t in missing:
                drop = self._hidden(t, live, got, diff, above)
                seen_rate = min(0.97, max(0.3, t.seen_n / max(t.shot_n, 1.0)))
                doubt = (1.0 - max(0.05, seen_rate * (1.0 - drop))) ** shots
                if not t.tentative and doubt <= cfg.verdict_doubt:
                    self._remove(t, diff)
                    if t.id != target:
                        diff.removed_other.append(t.id)
                else:
                    if drop < 0.5 and not t.tentative:
                        t.maybe_taken = True          # not covered, yet unseen: probably taken, confirm later
                    self._miss(t, diff, shots, hidden=drop >= 0.5)
        else:
            for t in missing:
                drop = self._hidden(t, live, got, diff, above)
                if t.id == target and held is not False:
                    # Not seen after the pick. "It left" is only safe to conclude if the camera would almost
                    # certainly have seen it had it stayed. A person's removal is taken at their word.
                    seen_rate = min(0.97, max(0.3, t.seen_n / max(t.shot_n, 1.0)))
                    doubt = (1.0 - max(0.05, seen_rate * (1.0 - drop))) ** shots
                    if action.kind == "human" or doubt <= cfg.verdict_doubt:
                        self._remove(t, diff, sure=action.kind == "human")
                        continue
                    t.maybe_taken = True
                    diff.unsure.append(t.id)
                self._miss(t, diff, shots, hidden=drop >= 0.5)

        # --- detections that match no live tool
        for di, d in enumerate(dets):
            if di in used:
                continue
            ghost = [t for t in self.tracks.values()
                     if t.status == "gone" and not t.sure_gone and self.step - t.removed_step <= 2 and t.type == d.type
                     and math.hypot(t.x - d.x, t.y - d.y) < 15.0]
            if ghost:      # we thought it was removed, but it is still exactly there
                t = ghost[0]
                t.status, t.misses, t.removed_step = "present", 0, None
                t.x, t.y, t.z, t.yaw, t.hits, t.shots, t.index, t.reach = d.x, d.y, d.z, d.yaw, d.hits, d.shots, d.index, d.reach
                t.z_n, t.seen_n, t.shot_n, t.rank = d.hits, float(d.hits), float(d.shots), d.rank
                t.fails += 1
                t.tried += 1
                diff.back.append(t.id)
                continue
            t = Track(self.next_id, d, self.step)
            self.next_id += 1
            t.tentative = d.shots >= 3 and d.hits < cfg.confirm_hits
            self.tracks[t.id] = t
            diff.appeared.append(t.id)
            if not t.tentative:
                confirmed.append(t)

        # --- a "new" tool right after a known one of the same kind went missing nearby is that tool, moved
        for t in confirmed:
            self._reidentify(t, diff, got)

        # --- result of the robot's action
        if action is not None and action.kind in ("pick", "extract") and mode == "robot":
            t = self.tracks.get(action.track_id)
            if t is not None:
                if t.status == "gone":
                    diff.outcome = "success"
                elif t.id in diff.unsure:
                    diff.outcome = "unsure"
                else:
                    diff.outcome = "fail_moved" if t.id in diff.moved else "fail_unchanged"
                    t.fails += 1
                    t.tried += 1

        # --- keep what we learned about a pair only while the pair still sits the same way
        for key in list(self.evidence):
            a, b = self.tracks.get(key[0]), self.tracks.get(key[1])
            if a is None or b is None or a.status not in ("present", "unseen") or b.status not in ("present", "unseen"):
                del self.evidence[key]
                continue
            ma, mb = diff.moved.get(a.id), diff.moved.get(b.id)
            va = (ma[2], ma[3]) if ma else (0.0, 0.0)
            vb = (mb[2], mb[3]) if mb else (0.0, 0.0)
            if math.hypot(va[0] - vb[0], va[1] - vb[1]) > cfg.together_tol:
                del self.evidence[key]
        return diff

    def _reidentify(self, t, diff, got):
        """If `t` is really a known tool that got knocked and was briefly out of sight, give it its identity back.

        Without this the old one would end as "not accounted for" and the same tool would live on under a new
        number. The tool the robot just tried to take is left out: for that one a look-alike is a real risk."""
        cfg = self.cfg
        best = None
        for o in self.tracks.values():
            if o.id == t.id or o.type != t.type or o.tentative or o.maybe_taken or o.id in got or o.born >= t.born:
                continue
            recent_lost = o.status == "lost" and o.lost_step is not None and self.step - o.lost_step <= 3
            if o.status != "unseen" and not recent_lost:
                continue
            d = math.hypot(o.x - t.x, o.y - t.y)
            if d <= cfg.far_gate / 2.0 and (best is None or d < best[0]):
                best = (d, o)
        if best is None:
            return
        d, o = best
        diff.moved[o.id] = (d, ang_diff(t.yaw, o.yaw, sym_of(self.lib, o.type)), t.x - o.x, t.y - o.y)
        if o.status == "lost":
            diff.found.append(o.id)
        if o.id in diff.unseen:
            diff.unseen.remove(o.id)
        if o.id in diff.lost:
            diff.lost.remove(o.id)
        o.x, o.y, o.z, o.yaw = t.x, t.y, t.z, t.yaw
        o.reach, o.hits, o.shots, o.index, o.rank = t.reach, t.hits, t.shots, t.index, t.rank
        o.z_n, o.seen_n, o.shot_n = t.z_n, t.seen_n, t.shot_n
        o.status, o.misses, o.fails, o.lost_step = "present", 0, 0, None
        o.landed = self.step
        del self.tracks[t.id]
        diff.moved.pop(t.id, None)
        for lst in (diff.appeared, diff.unchanged):
            if t.id in lst:
                lst.remove(t.id)

    def _remove(self, t, diff, sure=False):
        """sure: the gripper or a person confirmed it left, so a look-alike seen there later is another tool."""
        t.status, t.removed_step, t.index, t.sure_gone = "gone", self.step, None, sure
        diff.removed.append(t.id)

    def _count_shots(self, t, hits, shots):
        """Running tally of how reliably an unmoved tool is detected, limited to the last few looks."""
        t.seen_n += hits
        t.shot_n += shots
        if t.shot_n > self.cfg.memory_shots:
            k = self.cfg.memory_shots / t.shot_n
            t.seen_n, t.shot_n = t.seen_n * k, t.shot_n * k

    def _hidden(self, t, live, got, diff, above):
        """How much the camera's chance of seeing tool t is cut by the tools visible on it right now (0..1)."""
        cfg, lib = self.cfg, self.lib
        if not lib.get(t.type).calibrated:
            return 0.0
        shape = world_shape(lib.get(t.type), t.x, t.y, t.yaw)
        cover = 0.0
        for o in live:
            if o.id == t.id or o.id not in got or not lib.get(o.type).calibrated:
                continue
            f = covered_fraction(shape, world_shape(lib.get(o.type), o.x, o.y, o.yaw))
            if f > 0.0:
                if o.id in diff.moved and o.landed == self.step:
                    p = 1.0                      # just knocked there: it lies on top
                else:
                    p = above(o.id, t.id) if above is not None else 0.5
                cover += f * p
        return min(1.0, max(0.0, (min(1.0, cover) - cfg.occ_lo) / cfg.occ_span))

    def _miss(self, t, diff, shots, hidden=False):
        t.hits, t.shots, t.index = 0, shots, None
        self._count_shots(t, 0, shots)
        if not hidden:
            t.misses += 1          # a tool that other tools may be covering is not expected to be seen
        if t.misses > self.cfg.max_misses or (t.tentative and t.misses >= 1):
            if t.maybe_taken:      # nothing covers the spot any more and it is empty: that pick did take it
                t.maybe_taken = False
                self._remove(t, diff)
                diff.late.append(t.id)
            else:
                t.status, t.lost_step = "lost", self.step
                diff.lost.append(t.id)
        else:
            t.status = "unseen"
            diff.unseen.append(t.id)

    def add_evidence(self, top_id, bottom_id, above=0.0, lock=0.0):
        key = (min(top_id, bottom_id), max(top_id, bottom_id))
        e = self.evidence.setdefault(key, [0.0, 0.0])
        e[0] += above if top_id == key[0] else -above
        e[1] += lock
        e[0] = max(-6.0, min(6.0, e[0]))
        e[1] = max(-6.0, min(6.0, e[1]))

    # ------------------------------------------------------------- relations
    def _det_llr(self, t, covered):
        """Evidence that a tool is NOT underneath: it was detected although `covered` of it would be hidden."""
        cfg = self.cfg
        drop = min(1.0, max(0.0, (covered - cfg.occ_lo) / cfg.occ_span))
        if drop <= 0.0:
            return 0.0
        p_over, p_under = cfg.det_p, max(0.05, cfg.det_p * (1.0 - drop))
        h, k = t.seen_n, max(t.shot_n, 1.0)
        return h * math.log(p_over / p_under) + (k - h) * math.log((1 - p_over) / (1 - p_under))

    def relations(self, mem, hints_above=None, hints_lock=None):
        """Beliefs for every pair of tools on the tray. mem: Memory (resting heights, noise, clue reliabilities)."""
        cfg, lib = self.cfg, self.lib
        order = self.live()
        rel = Rel([t.id for t in order])
        specs = [lib.get(t.type) for t in order]
        shapes = [world_shape(specs[i], t.x, t.y, t.yaw) for i, t in enumerate(order)]
        n = rel.n
        z_sigma = mem.z_sigma(cfg.z_sigma)
        weight = {"hits": cfg.w_hits * mem.cue_factor("hits"), "z": cfg.w_z * mem.cue_factor("z"),
                  "landed": cfg.w_landed * mem.cue_factor("landed"), "rank": cfg.w_rank * mem.cue_factor("rank")}
        raw = [[0.0] * n for _ in range(n)]      # evidence (log-odds) that i lies on j, pair by pair
        for i in range(n):
            for j in range(i + 1, n):
                gap, _ = pair_gap(shapes[i], shapes[j], 30.0)     # exact whenever the tools are within 30 mm
                rel.gap[i][j] = rel.gap[j][i] = gap
                if gap >= cfg.contact_margin or order[i].tentative or order[j].tentative:
                    continue                 # an unconfirmed detection must not change the plan for real tools
                rel.overlap[i][j] = rel.overlap[j][i] = True
                a, b = order[i], order[j]
                cal = specs[i].calibrated and specs[j].calibrated
                cue = {}
                if cal:
                    ci, cj = covered_fraction(shapes[i], shapes[j]), covered_fraction(shapes[j], shapes[i])
                    cue["hits"] = max(-4.0, min(4.0, self._det_llr(a, ci) - self._det_llr(b, cj)))
                if a.status == "present" and b.status == "present":
                    dz = None
                    if a.type == b.type:
                        dz = a.z - b.z
                    else:
                        za, zb = mem.nominal_z(a.type), mem.nominal_z(b.type)
                        if za is not None and zb is not None:
                            dz = (a.z - za) - (b.z - zb)
                    if dz is not None:
                        var = z_sigma ** 2 * (1.0 / max(a.z_n, 1) + 1.0 / max(b.z_n, 1)) + cfg.z_slop ** 2
                        cue["z"] = max(-4.0, min(4.0, 2.0 * cfg.z_mu * dz / var))
                if a.landed != b.landed:
                    cue["landed"] = 1.0 if a.landed > b.landed else -1.0
                if a.rank is not None and b.rank is not None and a.rank != b.rank:
                    cue["rank"] = 1.0 if a.rank < b.rank else -1.0
                rel.cues[(i, j)] = cue
                llr = sum(weight[k] * v for k, v in cue.items())
                ev = self.evidence.get((a.id, b.id), (0.0, 0.0))
                llr += ev[0]
                lock_llr = ev[1]
                if hints_above:
                    if (a.id, b.id) in hints_above:
                        llr += logit(hints_above[(a.id, b.id)])
                    if (b.id, a.id) in hints_above:
                        llr -= logit(hints_above[(b.id, a.id)])
                if hints_lock:
                    h = hints_lock.get((a.id, b.id), hints_lock.get((b.id, a.id)))
                    if h is not None:
                        lock_llr += logit(h)
                raw[i][j], raw[j][i] = llr, -llr

                th_ij = threads(shapes[i], shapes[j]) if cal else []
                th_ji = threads(shapes[j], shapes[i]) if cal else []
                if th_ij or th_ji:
                    prior = cfg.p_thread
                elif not cal:
                    prior = cfg.p_lock_unknown
                elif specs[i].kind == "ring_handle" or specs[j].kind == "ring_handle":
                    prior = cfg.p_lock_ring
                else:
                    prior = 0.0
                if prior > 0.0 or lock_llr > 0.5:
                    pl = sigmoid(logit(max(prior, 0.004)) + lock_llr)
                    rel.plock[i][j] = rel.plock[j][i] = pl
                for (p_i, r_i, th) in ((i, j, th_ij), (j, i, th_ji)):
                    if th:
                        _, _, hx, hy, rout = th[0]
                        ddir, dist = extract_move(specs[p_i], shapes[p_i], hx, hy, rout)
                        rel.pin[p_i][r_i] = (ddir, dist, self._path_free(order, specs, shapes, p_i, r_i, ddir, dist))
        self._stack_beliefs(rel, raw)
        for i in range(n):
            if not shapes[i].pads or order[i].tentative:
                continue
            near = [j for j in range(n) if j != i and not order[j].tentative and rel.gap[i][j] < 30.0]
            # a tool right under (or over) the grasp point is a stacking question, not a finger question
            near = [j for j in near if point_gap(order[i].x, order[i].y, specs[i].width / 2.0, shapes[j]) >= 0.0]
            # Every grip the gripper could use (one for a long tool; one per 15 deg for a round one). The freest
            # one counts: a neighbour is "in the way of a finger" only if every possible grip touches something.
            best = None
            for deg, pads in grip_pad_sets(specs[i], shapes[i]):
                blocked = [j for j in near if caps_gap(pads, shapes[j].caps, 0.0)[0] < 0.0]
                if best is None or len(blocked) < len(best[1]):
                    best = (deg, blocked)
                if not blocked:
                    break
            rel.grip_deg[i] = best[0]
            for j in best[1]:
                rel.fb[i][j] = True
        return rel

    def _stack_beliefs(self, rel, raw):
        """Turn pairwise evidence into P(i on j), keeping a pile consistent.

        A pile has one stacking order, so the pairs are not independent: if A is clearly on B and B clearly on C,
        then A is on C even when nothing was measured for that pair. We fit one "height" per tool that explains
        all the pairwise evidence at once (least squares), and blend that back into each pair."""
        n, w = rel.n, self.cfg.w_chain
        h = [0.0] * n
        nbr = [[j for j in range(n) if rel.overlap[i][j]] for i in range(n)]
        if w > 0.0:
            for _ in range(40):
                for i in range(n):
                    if nbr[i]:
                        h[i] = sum(h[j] + raw[i][j] for j in nbr[i]) / (len(nbr[i]) + 0.5)
        for i in range(n):
            for j in nbr[i]:
                if i < j:
                    llr = (1.0 - w) * raw[i][j] + w * (h[i] - h[j])
                    p = sigmoid(max(-6.0, min(6.0, llr)))
                    rel.pab[i][j], rel.pab[j][i] = p, 1.0 - p

    def _path_free(self, order, specs, shapes, i, partner, ddir, dist):
        """Can tool i slide `dist` mm in direction `ddir` without running into a third tool?"""
        t = order[i]
        for frac in (0.5, 1.0):
            dx = frac * dist * math.cos(math.radians(ddir))
            dy = frac * dist * math.sin(math.radians(ddir))
            moved = world_shape(specs[i], t.x + dx, t.y + dy, t.yaw)
            for k in range(len(order)):
                if k in (i, partner):
                    continue
                g, _ = pair_gap(moved, shapes[k], 0.0)
                if g < 0.0:
                    return False
        return True
