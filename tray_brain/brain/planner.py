"""Planner: which tool to take next so the whole tray is cleared in the fewest expected steps.

The tray holds at most ~10 tools, so instead of a heuristic we solve it exactly: dynamic programming over
every subset of remaining tools. For a set S,

    steps(S) = min over tools i and actions a of   cost(a) / P(a works on i | S)  +  steps(S without i)

P(...) drops when another tool probably lies on top of i, is interlocked with it, or sits where the fingers go.
Removing the top tool first makes the next pick likely to work, so the minimum naturally removes tools top-down,
slides a threaded tool out of its ring, and asks a person only when that is cheaper than more failed attempts.
The plan is recomputed after every look, so a wrong belief costs one step, not the whole run.
"""
import math
from functools import lru_cache


class Params:
    pick_cost = 1.0
    extract_cost = 1.1      # slide-out pick: a bit slower than a straight pick
    push_cost = 1.0
    human_cost = 5.0        # asking a person is worth this many robot steps
    double_cost = 2.0       # extra cost of lifting a probably-interlocked tool straight up: two tools may leave
                            # the tray as one, which is exactly the counting error this project exists to prevent
    q_over = 0.60           # P(pick fails | another tool lies on top)
    q_lock = 0.85           # P(straight pick fails | interlocked)
    q_finger = 0.50         # P(pick fails | another tool is where a finger must go)
    extract_base = 0.95
    p_ext_pin = 0.70        # P(slide-out works | this tool is the one threaded through the ring, path free)
    p_ext_other = 0.20      # P(slide-out works | interlocked but this is the ring tool or the path is blocked)
    q_over_ext = 0.35       # P(slide-out fails | another tool lies on top)
    p_push = 0.85
    q_over_push = 0.50
    q_lock_push = 0.80
    q_finger_on_top = 0.4   # the finger problem shrinks to this fraction when the target lies ON the neighbour
    fail_discount = 0.60    # each failure nothing around the tool can explain multiplies its chance by this
    human_after = 2         # a person is asked only about a tool that already failed this many times
    min_p = 0.02
    tie_eps = 0.01          # expected costs this close are a tie, broken by: fewest contacts, best reach, id
    safe_r = 400.0          # mm from the base: the safe reach zone used by the "best reach" tie rule


class Problem:
    """Everything the planner needs, indexed 0..n-1."""

    def __init__(self, n):
        self.n = n
        self.p0 = [0.9] * n              # chance a free pick of this tool works
        self.fails = [0] * n             # failures nothing around the tool explains
        self.tried = [0] * n             # failed attempts in total
        self.reachable = [True] * n
        self.targetable = [True] * n     # detected in the latest shot and confirmed -> can be acted on now
        self.goal = [True] * n           # must leave the tray (False = only an obstacle)
        self.overlap = [[False] * n for _ in range(n)]
        self.pab = [[0.5] * n for _ in range(n)]
        self.plock = [[0.0] * n for _ in range(n)]
        self.fb = [[False] * n for _ in range(n)]
        self.pin = [[None] * n for _ in range(n)]
        self.reach_margin = [0.0] * n    # mm left inside the safe reach zone (safe_r - distance from base)


class Step:
    def __init__(self, kind, i, p, q=0.0):
        self.kind, self.i, self.p, self.q = kind, i, p, q
        self.why = ""


class Plan:
    def __init__(self):
        self.status = "act"      # act | look | done
        self.steps = []          # most likely sequence if every action works
        self.expected = 0.0      # expected total cost (robot steps + human_cost per human assist)
        self.minimum = 0         # one step per tool: the floor nobody can beat
        self.alternatives = []   # other first moves with their expected totals
        self.ranking = []        # every first move considered: (expected total, kind, i, p), best first
        self.tie = None          # (tool indices that tied for first, rule that broke the tie) or None

    @property
    def first(self):
        return self.steps[0] if self.steps else None


def solve(pr, P=None, caps=("pick",)):
    P = P or Params()
    n = pr.n
    plan = Plan()
    if n == 0:
        plan.status = "done"
        return plan
    nb = [[j for j in range(n) if j != i and (pr.overlap[i][j] or pr.fb[i][j] or pr.plock[i][j] > 1e-3)]
          for i in range(n)]
    goal_mask = sum(1 << i for i in range(n) if pr.goal[i])
    use_ext = "extract" in caps
    use_push = "push" in caps and n <= 9          # push squares the state space; keep it exact but bounded
    full = (1 << n) - 1

    def active(i, S, I):
        """Neighbours still coupled to i: present, and neither was pushed clear."""
        if (I >> i) & 1:
            return ()
        return [j for j in nb[i] if (S >> j) & 1 and not (I >> j) & 1]

    def finger(i, j):
        """Chance the fingers still get a grip although tool j is where one of them must go."""
        if pr.overlap[i][j]:
            return 1.0 - P.q_finger * (1.0 - (1.0 - P.q_finger_on_top) * pr.pab[i][j])
        return 1.0 - P.q_finger

    @lru_cache(maxsize=None)
    def prob(kind, i, S, I):
        act = active(i, S, I)
        base = pr.p0[i] * (P.fail_discount ** pr.fails[i])
        if kind == "pick":
            p = base
            for j in act:
                if pr.overlap[i][j]:
                    p *= 1.0 - pr.pab[j][i] * P.q_over
                if pr.fb[i][j]:
                    p *= finger(i, j)
                p *= 1.0 - pr.plock[i][j] * P.q_lock
        elif kind == "extract":
            p = base * P.extract_base
            for j in act:
                lk = pr.plock[i][j]
                info = pr.pin[i][j]
                s = P.p_ext_pin if (info is not None and info[2]) else P.p_ext_other
                if pr.overlap[i][j] or lk > 0.0:
                    over = pr.pab[j][i] * P.q_over_ext if pr.overlap[i][j] else 0.0
                    p *= lk * s + (1.0 - lk) * (1.0 - over)
                if pr.fb[i][j]:
                    p *= finger(i, j)
        else:   # push
            p = P.p_push
            for j in act:
                if pr.overlap[i][j]:
                    p *= 1.0 - pr.pab[j][i] * P.q_over_push
                p *= 1.0 - pr.plock[i][j] * P.q_lock_push
        return max(p, P.min_p)

    def options(i, S, I):
        out = []
        if pr.reachable[i]:
            out.append("pick")
            act = active(i, S, I)
            if use_ext and any(pr.plock[i][j] > 0.05 or (pr.overlap[i][j] and pr.pab[j][i] > 0.5) for j in act):
                out.append("extract")
            if use_push and act:
                out.append("push")
        out.append("human")
        return out

    def q_value(kind, i, S, I):
        b = 1 << i
        if kind == "human":
            return P.human_cost + V(S & ~b, I & ~b), 1.0
        p = prob(kind, i, S, I)
        if kind == "push":
            return P.push_cost / p + V(S, I | b), p
        c = P.extract_cost
        if kind == "pick":
            c = P.pick_cost + P.double_cost * sum(pr.plock[i][j] for j in active(i, S, I))
        return c / p + V(S & ~b, I & ~b), p

    @lru_cache(maxsize=None)
    def V(S, I):
        if S & goal_mask == 0:
            return 0.0
        best = math.inf
        for i in range(n):
            if (S >> i) & 1:
                for kind in options(i, S, I):
                    q, _ = q_value(kind, i, S, I)
                    if q < best:
                        best = q
        return best

    def ranked(S, I, root):
        """All moves from a state, best first. Ties: robot before human, then the surer move."""
        out = []
        for i in range(n):
            if not (S >> i) & 1:
                continue
            for kind in options(i, S, I):
                if root and kind != "human" and not pr.targetable[i]:
                    continue                       # cannot act on a tool the camera did not just see
                if root and kind == "human" and pr.reachable[i] and \
                        (not pr.targetable[i] or pr.tried[i] < P.human_after):
                    continue                       # a person is asked only after real failed attempts
                q, p = q_value(kind, i, S, I)
                out.append((round(q, 6), kind == "human", -p, i, kind))
        out.sort()
        if len(out) > 1:
            # Equal costs (within tie_eps): robot before human, then fewest contacts, best reach, lowest id.
            best = out[0][0]
            tied = [c for c in out if c[0] - best <= P.tie_eps]
            tied.sort(key=lambda c: tie_key(c, S, I))
            out = tied + out[len(tied):]
        return out

    def tie_key(c, S, I):
        return (c[1], len(active(c[3], S, I)), -round(pr.reach_margin[c[3]]), c[3], c[2])

    def tie_rule(a, b):
        """Which rule decided between first move a and runner-up b."""
        ka, kb = tie_key(a, full, 0), tie_key(b, full, 0)
        for k, name in ((0, "robot before human"), (1, "fewest contacts"), (2, "best reach"), (3, "id")):
            if ka[k] != kb[k]:
                return name
        return "id"

    plan.minimum = bin(full & goal_mask).count("1")
    cands = ranked(full, 0, True)
    if not cands:
        plan.status = "look" if full & goal_mask else "done"
        plan.expected = V(full, 0)
        return plan
    if full & goal_mask == 0:
        plan.status = "done"
        return plan
    plan.expected = cands[0][0]
    plan.ranking = [(q, kind, i, -negp) for q, _, negp, i, kind in cands]
    tied = [c for c in cands if c[0] - cands[0][0] <= P.tie_eps]
    others = [c for c in tied if c[3] != cands[0][3]]
    if others:
        tools = []
        for c in tied:
            if c[3] not in tools:
                tools.append(c[3])
        plan.tie = (tools, tie_rule(cands[0], others[0]))
    seen = set()
    for q, _, negp, i, kind in cands:
        if (i, kind) not in seen and len(plan.alternatives) < 6:
            seen.add((i, kind))
            plan.alternatives.append((q, kind, i, -negp))

    # most likely sequence: follow the best move, assume it works
    S, I, root = full, 0, True
    while S & goal_mask:
        c = ranked(S, I, root)
        if not c:
            break
        q, _, negp, i, kind = c[0]
        st = Step(kind, i, -negp, q)
        st.why = explain(pr, i, kind, active(i, S, I))
        plan.steps.append(st)
        if kind == "push":
            I |= 1 << i
        else:
            S &= ~(1 << i)
            I &= ~(1 << i)
        root = False
        if len(plan.steps) > 3 * n:
            break
    return plan


def explain(pr, i, kind, act):
    """One short reason for a step, in terms of the tools still around it."""
    on, under, lock, fingers = [], [], [], []
    for j in act:
        if pr.plock[i][j] >= 0.2:
            lock.append((j, pr.plock[i][j]))
        if pr.overlap[i][j]:
            if pr.pab[i][j] >= 0.6:
                on.append((j, pr.pab[i][j]))
            elif pr.pab[j][i] >= 0.6:
                under.append((j, pr.pab[j][i]))
        if pr.fb[i][j]:
            fingers.append(j)
    parts = []
    if kind == "human":
        parts.append("out of reach" if not pr.reachable[i] else "cheaper than more failed attempts")
    if lock:
        parts.append("may be interlocked with " + ", ".join("{%d} %d%%" % (j, round(100 * p)) for j, p in lock))
    if on:
        parts.append("lies on " + ", ".join("{%d} %d%%" % (j, round(100 * p)) for j, p in on))
    if under:
        parts.append("probably under " + ", ".join("{%d} %d%%" % (j, round(100 * p)) for j, p in under))
    if fingers:
        parts.append("fingers blocked by " + ", ".join("{%d}" % j for j in fingers))
    touching = [j for j in act if pr.overlap[i][j]]
    if not parts:
        parts.append("free" if not touching else "touches " + ", ".join("{%d}" % j for j in touching) + ", order unclear")
    return "; ".join(parts)
