"""Compare ways of choosing the next tool on simulated trays.

    python -m sim.benchmark            (about a minute)
    python -m sim.benchmark --quick

Policies (all see exactly the same camera output and use the same tracking):
    first      take the first tool the camera lists          (what the robot did before the brain)
    isolated   take the tool with the most free space around it
    ztop       take the tool that sits highest above its resting height
    brain      the planner in brain/
    oracle     knows the truth (who is on top, who is interlocked): the best any perception could do
"""
import argparse
import random
import sys
import time

from brain import Brain, Action
from brain.tools import ToolSpec
from sim.simulator import TraySim, Truth

HUMAN = 5.0     # one human assist is counted as this many robot steps (same number the planner uses)

TRUE = {
    1: {"name": "scissors", "kind": "ring_handle", "length": 145, "width": 9, "ring_d": 27, "axis_deg": 37, "calibrated": True},
    2: {"name": "probe", "kind": "straight", "length": 150, "width": 6, "symmetry": 180, "axis_deg": -20, "calibrated": True},
    3: {"name": "forceps", "kind": "straight", "length": 140, "width": 10, "axis_deg": 110, "calibrated": True},
    4: {"name": "clamp", "kind": "ring_handle", "length": 160, "width": 8, "ring_d": 26, "axis_deg": -75, "calibrated": True},
}


# The three tools actually used in the lab (scissors, a stick, a small round box). Sizes are ruler guesses
# until each tool is taught; the type numbers are placeholders until the Eyes task tells which is which.
OR_KIT = {
    1: {"name": "scissors", "kind": "ring_handle", "length": 145, "width": 9, "ring_d": 27, "axis_deg": 37, "calibrated": True},
    2: {"name": "stick", "kind": "straight", "length": 150, "width": 6, "symmetry": 180, "axis_deg": -20, "calibrated": True},
    3: {"name": "round box", "kind": "round", "diameter": 50, "calibrated": True},
}


def true_specs():
    return {k: ToolSpec(k, v) for k, v in TRUE.items()}


def or_kit_specs():
    return {k: ToolSpec(k, v) for k, v in OR_KIT.items()}


def taught_specs(rng, calibrated=True):
    """What a person would teach: right shape, slightly wrong axis and length."""
    out = {}
    for k, v in TRUE.items():
        d = dict(v)
        d["axis_deg"] = v["axis_deg"] + rng.gauss(0.0, 4.0)
        d["length"] = v["length"] * (1.0 + rng.gauss(0.0, 0.03))
        d["calibrated"] = calibrated
        out[k] = ToolSpec(k, d)
    return out


class RuleBrain(Brain):
    """Same eyes and memory of the scene as the brain, but a one-line rule instead of the planner."""
    rule = "first"
    nz = None

    def _action(self, plan, rel):
        base = super()._action(plan, rel)
        if base.kind in ("done", "look"):
            return base
        w = self.world
        c = [(i, w.tracks[t]) for i, t in enumerate(rel.ids)]
        c = [(i, t) for i, t in c if t.status == "present" and t.index is not None and not t.tentative]
        if not c:
            return Action("look", why="nothing targetable")
        if self.rule == "first":
            i, t = min(c, key=lambda e: e[1].index)
        elif self.rule == "isolated":
            i, t = max(c, key=lambda e: min([rel.gap[e[0]][j] for j in range(rel.n) if j != e[0]] or [999.0]))
        else:
            i, t = max(c, key=lambda e: e[1].z - self.nz[e[1].type])
        if t.fails >= 3:
            return Action("human", t.id, None, why="3 failed attempts", name=self.lib.name(t.type), xy=(t.x, t.y))
        return Action("pick", t.id, t.index, name=self.lib.name(t.type), xy=(t.x, t.y))


def give_hints(sim, brain, rng, acc):
    """Stand-in for an image model that can tell who is on top with accuracy `acc`."""
    w = brain.world
    live = w.live()
    tid = {t.id: sim._nearest((t.x, t.y), 25.0) for t in live}
    R = sim._rel()
    brain.hints_above, brain.hints_lock = {}, {}
    for a in live:
        for b in live:
            ta, tb = tid[a.id], tid[b.id]
            if a.id >= b.id or ta is None or tb is None or ta == tb:
                continue
            if tb in sim.tools[ta]["locked"]:
                brain.hint_lock(a.id, b.id, 0.85 if rng.random() < acc else 0.05)
            elif tb in R["below"][ta] or ta in R["below"][tb]:
                a_top = tb in R["below"][ta]
                if rng.random() > acc:
                    a_top = not a_top
                brain.hint_above(a.id, b.id, 0.9 if a_top else 0.1)
                brain.hint_lock(a.id, b.id, 0.05)


DIAG = {"pairs": [], "attempts": []}     # filled while running: used to check that the brain's beliefs are honest


def note_beliefs(sim, brain, rel):
    """Record, for every touching pair the brain sees, its belief 'a is on b' next to the truth."""
    R = sim._rel()
    w = brain.world
    tid = {t: sim._nearest((w.tracks[t].x, w.tracks[t].y), 25.0) for t in rel.ids}
    for i in range(rel.n):
        for j in range(i + 1, rel.n):
            a, b = tid[rel.ids[i]], tid[rel.ids[j]]
            if not rel.overlap[i][j] or a is None or b is None or a == b or b in sim.tools[a]["locked"]:
                continue
            if b in R["below"][a]:
                DIAG["pairs"].append((rel.pab[i][j], 1))
            elif a in R["below"][b]:
                DIAG["pairs"].append((rel.pab[i][j], 0))


def run_brain(sim, brain, shots, rng, hints=None, diag=False, grip=False):
    idle, looks = 0, 0
    budget = 6 * sim.n0 + 10
    while True:
        view = [sim.observe() for _ in range(shots)]
        while shots > 1 and brain.want_more(view):
            view.append(sim.observe())
        rep = brain.observe(view)
        looks += 1
        if hints is not None:
            give_hints(sim, brain, rng, hints)
            rep = brain.replan()
        if diag:
            note_beliefs(sim, brain, rep.rel)
        a = rep.action
        if a.kind == "done":
            break
        if a.kind == "look":
            idle += 1
            if idle > 6:
                break
            continue
        idle = 0
        before = len(sim.tools)
        sim.execute(a)
        if grip and a.kind in ("pick", "extract"):
            a.held = len(sim.tools) < before       # a gripper that can tell whether it closed on something
        brain.commit(a)
        if sim.robot_steps + sim.assists >= budget:
            break
    if diag:
        DIAG["attempts"].extend(brain.attempts)
    return looks


def run_oracle(sim, caps, shots):
    looks, idle = 0, 0
    budget = 6 * sim.n0 + 10
    while sim.tools and sim.robot_steps + sim.assists < budget:
        for _ in range(shots):
            sim.observe()
        looks += 1
        idx = {t: k for k, t in enumerate(sim.last_map) if t is not None}
        R = sim._rel()
        top = [i for i in sim.tools if not R["above"][i] and i in idx]
        free = [i for i in top if not sim.tools[i]["locked"]]
        clean = [i for i in free if not R["fb"][i]]
        act = None
        if clean or free:
            act = Action("pick", index=idx[(clean or free)[0]])
        else:
            locked = [i for i in top if sim.tools[i]["locked"]]
            pins = [i for i in locked if any(sim.is_pin(i, j) for j in sim.tools[i]["locked"])]
            if "extract" in caps and pins:
                act = Action("extract", index=idx[pins[0]])
            elif locked:
                t = sim.tools[locked[0]]
                act = Action("human", xy=(t["x"], t["y"]))
        if act is None:
            idle += 1
            if idle > 5:
                t = next(iter(sim.tools.values()))
                act = Action("human", xy=(t["x"], t["y"]))
            else:
                continue
        idle = 0
        sim.execute(act)
    return looks


def episode(policy, seed, n, tray, caps, shots=3, truth=None, calibrated=True, mix=(1, 2, 3, 4),
            mem=None, cfg=None, diag=False):
    rng = random.Random(seed)
    types = [rng.choice(mix) for _ in range(n)]
    sim = TraySim(rng, true_specs(), types, tray=tray, truth=truth)
    hints = None
    counted = None
    if policy == "oracle":
        looks = run_oracle(sim, caps, shots)
    else:
        if policy in ("first", "isolated", "ztop"):
            b = RuleBrain(caps=caps, cfg=cfg)
            b.rule, b.nz = policy, sim.nz
        else:
            b = Brain(caps=caps, learn=policy != "brain_nolearn", cfg=cfg)
            if mem is not None:
                b.mem = mem                 # what was learned on earlier trays carries over, as on the real robot
            if policy.startswith("brain+img"):
                hints = float(policy.split("=")[1])      # an image model that knows who is on top this often
        b.lib.specs.update(taught_specs(rng, calibrated))
        for typ, z in sim.nz.items():           # teaching a tool (alone on the tray) also records its resting height
            if b.mem.nominal_z(typ) is None:
                for _ in range(3):
                    b.mem.see_z(typ, z + rng.gauss(0.0, sim.T.sig_z / 3 ** 0.5))
        looks = run_brain(sim, b, 1 if policy == "brain_1shot" else shots, rng, hints, diag,
                          grip=policy.endswith("+grip"))
        counted = sum(b.removed.values())
    return {"n0": sim.n0, "robot": sim.robot_steps, "human": sim.assists, "failed": sim.failed,
            "miscount": 0 if counted is None else int(counted != sim.n0 - len(sim.tools)),
            "double": sim.incidents, "left": len(sim.tools), "looks": looks, "locked0": sim.locked0,
            "cost": sim.robot_steps + HUMAN * sim.assists + HUMAN * len(sim.tools)}


def summarise(rows):
    k = float(len(rows))
    return {"cost": sum(r["cost"] for r in rows) / k,
            "robot": sum(r["robot"] for r in rows) / k,
            "human": sum(r["human"] for r in rows) / k,
            "failed": sum(r["failed"] for r in rows) / k,
            "perfect": 100.0 * sum(1 for r in rows if r["robot"] == r["n0"] and r["human"] == 0 and r["left"] == 0) / k,
            "double": 100.0 * sum(r["double"] for r in rows) / k,
            "miscount": 100.0 * sum(r["miscount"] for r in rows) / k,
            "left": sum(r["left"] for r in rows) / k}


def table(title, policies, episodes, quiet=False, **kw):
    from brain.memory import Memory
    if not quiet:
        print("\n" + title)
        print("  %-14s %8s %8s %8s %8s %9s %8s %10s" % ("policy", "cost", "robot", "human", "failed", "perfect%",
                                                         "double%", "miscount%"))
    out = {}
    for p in policies:
        mem = Memory()
        s = summarise([episode(p, seed, mem=mem, **kw) for seed in range(episodes)])
        out[p] = s
        if not quiet:
            print("  %-14s %8.2f %8.2f %8.2f %8.2f %9.0f %8.1f %10.1f" % (
                p, s["cost"], s["robot"], s["human"], s["failed"], s["perfect"], s["double"], s["miscount"]))
    sys.stdout.flush()
    return out


def honesty(episodes, **kw):
    """Are the brain's percentages honest? Compare what it believed with what was true / what happened."""
    from brain.memory import Memory
    DIAG["pairs"], DIAG["attempts"] = [], []
    mem = Memory()
    for seed in range(episodes):
        episode("brain", seed, mem=mem, diag=True, **kw)
    print("\nIs 'A lies on B' right?  (belief -> how often true)")
    for lo, hi in ((0.0, 0.2), (0.2, 0.4), (0.4, 0.6), (0.6, 0.8), (0.8, 1.01)):
        v = [t for p, t in DIAG["pairs"] if lo <= p < hi]
        if v:
            print("  believed %3.0f-%3.0f%%: true %3.0f%%   (%d pairs)" % (100 * lo, min(100, 100 * hi), 100.0 * sum(v) / len(v), len(v)))
    sure = [(p, t) for p, t in DIAG["pairs"] if abs(p - 0.5) > 0.1]
    if sure:
        print("  when it has an opinion it is right %.0f%% of the time (%d of %d pairs had one)" % (
            100.0 * sum(1 for p, t in sure if (p > 0.5) == (t == 1)) / len(sure), len(sure), len(DIAG["pairs"])))
    print("  learned reliability of each clue: " + ", ".join(
        "%s %.0f%%" % (k, 100 * mem.rate("cue:" + k)) for k in ("z", "hits", "landed", "rank")))
    print("Is 'this pick will work' right?  (predicted -> how often it worked)")
    for lo, hi in ((0.0, 0.3), (0.3, 0.5), (0.5, 0.7), (0.7, 0.85), (0.85, 1.01)):
        v = [ok for k, p, ok in DIAG["attempts"] if lo <= p < hi]
        if v:
            print("  predicted %3.0f-%3.0f%%: worked %3.0f%%   (%d attempts)" % (100 * lo, min(100, 100 * hi), 100.0 * sum(v) / len(v), len(v)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--episodes", type=int, default=0)
    a = ap.parse_args()
    E = a.episodes or (40 if a.quick else 200)
    t0 = time.time()
    base = ["first", "ztop", "brain", "oracle"]
    crowded8 = dict(n=8, tray=(280.0, 200.0))
    unsorted = Truth()
    unsorted.sorted_list = False
    print("cost = robot steps + %.0f x human assists (lower is better). The floor is one step per tool." % HUMAN)
    print("miscount% = trays where the program's own count of removed tools was wrong.")
    table("A. 3 tools, roomy tray (360x260 mm), straight pick only", base, E, n=3, tray=(360.0, 260.0), caps=("pick",))
    table("B. 5 tools, crowded tray (260x190 mm), straight pick only", base, E, n=5, tray=(260.0, 190.0), caps=("pick",))
    table("C. 8 tools, crowded tray (280x200 mm), camera lists the most visible tool first", base, E,
          caps=("pick",), **crowded8)
    table("D. same trays, camera lists tools in no particular order", ["first", "isolated", "ztop", "brain", "oracle"], E,
          caps=("pick",), truth=unsorted, **crowded8)
    table("E. as D, plus things the robot does not have yet", ["brain+grip", "brain+img=0.9"], E,
          caps=("pick",), truth=unsorted, **crowded8)
    table("F. as D, robot can also slide a tool out of a ring", ["first", "brain", "brain+grip", "oracle"], E,
          caps=("pick", "extract"), truth=unsorted, **crowded8)
    honesty(E, caps=("pick",), truth=unsorted, **crowded8)
    print("\n(%d trays per row, %.0f s)" % (E, time.time() - t0))


if __name__ == "__main__":
    main()
