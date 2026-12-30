"""move_times.py - how long the commands of a script version take, and how far the arm still goes after STOP. Calculation only (trapezoid speeds, nominal
kinematics, the legs the real script text makes on the fake arm); the constants that cannot be calculated are fitted to the real v13 times of 30 Dec 2026.

    .venv\\Scripts\\python -m robot.tools.move_times            v13 against the real log, then v13 -> v14
"""
import math
import os
import re
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
OVERHEAD_S = 0.5            # command, checks, settling, reply
GRIP_S = {"open": 0.5, "close": 0.8}
TURN_S_PER_RAD = 0.30       # a turn takes about this / v seconds per radian (v13: 3.0 s per rad at V_ROT 0.10)
# (command, real seconds) of 30 Dec 2026 with v13; the HOME / VIEW between them are joint moves
REAL = [("PICKG#-305#142#3#17#19#183#", 12.9), ("PICKG#-347#219#3#40#45#55#", 13.6), ("PICKG#-350#264#3#127#181#184#", 18.4), ("PICKG#-267#224#3#91#112#183#", 15.8),
        ("PICKG#-244#171#3#55#0#187#", 13.7), ("PLACEAT#-346#-165#114#37#", 13.5), ("PLACEAT#-380#-95#115#163#", 13.1), ("PLACEAT#-177#-95#115#163#", 17.4), ("HOME", 5.5), ("VIEW#3#", 5.5)]


def ramp(dist, v, a):
    """Seconds for a move that starts and ends standing."""
    return dist / v + v / a if dist > v * v / a else 2.0 * math.sqrt(dist / a)


def consts(version):
    with open(os.path.join(REPO, "robot", "versions", version, "setup.script"), encoding="utf-8") as f:
        return {k: float(v) for k, v in re.findall(r"^global (\w+)\s*=\s*(-?[\d.]+)\b", f.read(), re.M)}


def run(version, commands, tray=False):
    """The commands on the fake arm with the script's own text -> its moves."""
    from unittest import mock
    from or_dashboard.tests import fake_stack as F
    from robot.tests import kin_rig as KR
    h = F.home_of(version)
    with mock.patch.object(KR, "TCP_ERR", h["TCP_ERR"]), mock.patch.object(KR, "CAP_Q", h["CAP_Q"]):
        r = KR.KinRig(commands, q=KR.VIEW_Q3 if tray else h["CAP_Q"], back=True, version=version, at=200)
        log, mj, ml, gs = [], r.movej, r.movel, r.gripper.set

        def movej(q, a, v):
            log.append(("j", max(abs(x - y) for x, y in zip(q, r.q)), a, v))
            return mj(q, a=a, v=v)

        def movel(p, a, v, **k):
            from robot.tcp_offset import rotvec_to_matrix
            A, B = rotvec_to_matrix(list(r.tcp[3:6])), rotvec_to_matrix(list(p[3:6]))
            log.append(("l", float(np.linalg.norm(np.subtract(list(p[:3]), list(r.tcp[:3])))), a, v, math.acos(max(-1.0, min(1.0, (np.trace(A.T @ B) - 1) / 2)))))
            return ml(p, a=a, v=v, **k)

        def grip(line):
            if "POS" in line:
                log.append(("g", "close" if "POS 255" in line else "open", line))
            return gs(line)
        r.movej, r.movel, r.gripper.set = movej, movel, grip
        r.run()
    return log, [s for s in r.sent if s.startswith(("OK", "ERR", "MISS"))]


def seconds(log, c):
    t = OVERHEAD_S
    for m in log:
        if m[0] == "g":
            t += GRIP_S[m[1]]
        elif m[0] == "j":
            t += ramp(m[1], m[3], m[2]) if m[1] > 1e-4 else 0.0
        else:
            t += max(ramp(m[1], m[3], m[2]) if m[1] > 1e-4 else 0.0, m[4] * TURN_S_PER_RAD / m[3])
    return t


def main():
    old, new = consts("v13"), consts("v14")
    print("%-34s %6s %6s %6s" % ("command", "real", "v13", "v14"))
    for cmd, real in REAL:
        tray = cmd.startswith(("PLACEAT#", "HOME"))
        before = ["PICK#-300#-100#3#115#150#0#"] if cmd.startswith("PLACEAT#") else []
        row = []
        for v, c in (("v13", old), ("v14", new)):
            whole, said = run(v, before + [cmd], tray)
            first = run(v, before, tray)[0] if before else []
            row.append(seconds(whole[len(first):], c))
        print("%-34s %6.1f %6.1f %6.1f   %s" % (cmd, real, row[0], row[1], said[-1][:40]))
    print("\nafter STOP (reaction = the script's loops, then stopl(5.0)):")
    for v, c in (("v13", old), ("v14", new)):
        for name, w, r in (("joint move, empty", c["JV_HOME"], 0.45), ("joint move, holding", min(c["JV_HOME"], c.get("JV_HELD", 9)), 0.45), ("straight move", None, None)):
            speed = c["V_MOVE"] if w is None else w * r * 1.0
            rows = ["%.0f mm" % (1000 * (speed * t + speed * speed / (2 * c["A_STOP"]))) for t in (0.10, 0.25)]
            print("  %s %-20s %.2f m/s at the fingers: %s (typical) ... %s (slowest)" % (v, name, speed, rows[0], rows[1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
