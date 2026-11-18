"""Watch the brain clear a simulated tray, step by step, without the robot.

    python -m sim.demo                      6 tools, straight pick only
    python -m sim.demo --tools 8 --seed 4   another tray
    python -m sim.demo --extract            the simulated robot can also slide a tool out of a ring
    python -m sim.demo --or-kit             the three lab tools: scissors, stick, round box

After every action the line starting with "=>" says what really happened on the (simulated) tray.
"""
import argparse
import random

from brain import Brain
from sim.benchmark import true_specs, taught_specs, or_kit_specs
from sim.simulator import TraySim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tools", type=int, default=6)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--extract", action="store_true")
    ap.add_argument("--or-kit", action="store_true", help="scissors, stick and round box, one each")
    ap.add_argument("--tray", default="280x200", help="tray size in mm; smaller = more tools on top of each other")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    w, h = [float(v) for v in a.tray.split("x")]
    if a.or_kit:
        sim = TraySim(rng, or_kit_specs(), [1, 2, 3], tray=(w, h))
    else:
        sim = TraySim(rng, true_specs(), [rng.choice((1, 2, 3, 4)) for _ in range(a.tools)], tray=(w, h))
    caps = ("pick", "extract") if a.extract else ("pick",)
    brain = Brain(caps=caps)
    brain.lib.specs.update(or_kit_specs() if a.or_kit else taught_specs(rng))
    for typ, z in sim.nz.items():
        brain.mem.see_z(typ, z)             # as if every tool had been taught once
    print("Simulated tray with %d tools (%d of them really interlocked). Robot can: %s\n" % (
        sim.n0, sim.locked0, ", ".join(caps)))
    idle = 0
    while idle < 7 and sim.robot_steps + sim.assists < 6 * sim.n0 + 10:
        view = [sim.observe() for _ in range(3)]
        while brain.want_more(view):            # extra shots only when the first three disagree
            view.append(sim.observe())
        rep = brain.observe(view)
        print(rep.text())
        act = rep.action
        if act.kind == "done":
            break
        if act.kind == "look":
            idle += 1
            print()
            continue
        idle = 0
        print("  => " + sim.execute(act) + "\n")
        brain.commit(act)
    print("\nRESULT: %d tools, %d robot steps, %d human assists, %d left on the tray (minimum possible: %d steps)" % (
        sim.n0, sim.robot_steps, sim.assists, len(sim.tools), sim.n0))


if __name__ == "__main__":
    main()
