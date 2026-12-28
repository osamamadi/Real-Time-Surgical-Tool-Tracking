"""ur3e_ik.py - OFFLINE inverse kinematics of the UR3e (nominal DH from robot/tcp_offset.py), only for studying reach on the PC. Sends nothing.

Numeric (damped least squares from many seeds), so it finds EVERY solution family, not only the nearest one. The real robot uses its own
calibrated kinematics: results are good to about 1-2 mm (the nominal FK of the capture joints is 0.7 mm / 0.37 deg off the robot's own TCP pose).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from robot.tcp_offset import flange_pose, matrix_to_rotvec, pose_to_matrix, rotvec_to_matrix   # noqa: E402

TCP = [0.025, 0.0, 0.2, 0, 0, 0]
LIM = 2 * math.pi                                     # joint limits +-360 deg (the UR3e's own; PolyScope may restrict them further)


def tcp_to_flange(tcp_pose, tcp=TCP):
    return pose_to_matrix(tcp_pose) @ np.linalg.inv(pose_to_matrix(tcp))


def _err(T, Tt):
    dp = Tt[:3, 3] - T[:3, 3]
    dR = Tt[:3, :3] @ T[:3, :3].T
    return np.concatenate([dp, 0.15 * matrix_to_rotvec(dR)])          # 1 rad of orientation counts like 150 mm


def solve(Tt, q0, iters=80):
    q = np.array(q0, float)
    lam = 1e-3
    for _ in range(iters):
        T = flange_pose(q)
        e = _err(T, Tt)
        if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) < 1e-6:
            return q, True
        J = np.zeros((6, 6))
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = 1e-6
            J[:, i] = (_err(flange_pose(q + dq), Tt) - e) / -1e-6 * -1.0 if False else (e - _err(flange_pose(q + dq), Tt)) / 1e-6
        q = q + np.linalg.solve(J.T @ J + lam * np.eye(6), J.T @ e)
    T = flange_pose(q)
    e = _err(T, Tt)
    return q, bool(np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-5)


def all_solutions(tcp_pose, seeds=150, rng=None, tcp=TCP):
    """Distinct solutions (mod 2 pi, then every turn that fits +-360 deg) for a TCP pose [x y z rx ry rz] (m, rad)."""
    rng = rng or np.random.default_rng(7)
    Tt = tcp_to_flange(tcp_pose, tcp)
    found = []
    for _ in range(seeds):
        q, ok = solve(Tt, rng.uniform(-math.pi, math.pi, 6))
        if not ok:
            continue
        q = (q + math.pi) % (2 * math.pi) - math.pi
        if not any(np.allclose(np.sin(q), np.sin(f)) and np.allclose(np.cos(q), np.cos(f)) for f in found):
            found.append(q)
    return found


def turns(q, near):
    """The representation of q (each joint +- k * 2 pi, inside +-360 deg) closest to `near`."""
    out = []
    for a, b in zip(q, near):
        k = round((b - a) / (2 * math.pi))
        v = a + 2 * math.pi * k
        while abs(v) > LIM:
            v -= math.copysign(2 * math.pi, v)
        out.append(v)
    return np.array(out)


def reachable(tcp_pose, near=None, **kw):
    sols = all_solutions(tcp_pose, **kw)
    if near is None:
        return sols
    return sorted((turns(q, near) for q in sols), key=lambda q: np.linalg.norm(q - near))


def closed_form(Tt):
    """Every solution (up to 8, each joint in -pi..pi) for a FLANGE pose Tt (4x4), in closed form and checked by forward kinematics. [] = out of reach."""
    from robot.tcp_offset import A, D
    a2, a3, d4, d5, d6 = A[1], A[2], D[3], D[4], D[5]
    out = []
    c5 = Tt[:3, 3] - d6 * Tt[:3, 2]                                    # the centre of joint 5
    r = math.hypot(c5[0], c5[1])
    if r < d4:
        return out
    for s1 in (1.0, -1.0):
        q1 = math.atan2(c5[1], c5[0]) + s1 * math.acos(d4 / r) + math.pi / 2
        n = np.array([math.sin(q1), -math.cos(q1), 0.0])                 # the axis of joints 2, 3 and 4
        k = (float(Tt[:3, 3] @ n) - d4) / d6
        if abs(k) > 1.0:
            continue
        for s5 in (1.0, -1.0):
            q5 = s5 * math.acos(k)
            if abs(math.sin(q5)) < 1e-6:
                continue
            q6 = math.atan2(-float(Tt[:3, 1] @ n) / math.sin(q5), float(Tt[:3, 0] @ n) / math.sin(q5))
            T1 = _link(0, q1)
            T14 = np.linalg.inv(T1) @ Tt @ np.linalg.inv(_link(4, q5) @ _link(5, q6))
            x, y = T14[0, 3], T14[1, 3]
            c3 = (x * x + y * y - a2 * a2 - a3 * a3) / (2 * a2 * a3)
            if abs(c3) > 1.0:
                continue
            for s3 in (1.0, -1.0):
                q3 = s3 * math.acos(c3)
                q2 = math.atan2(y, x) - math.atan2(a3 * math.sin(q3), a2 + a3 * math.cos(q3))
                q4 = math.atan2(T14[1, 0], T14[0, 0]) - q2 - q3
                q = np.array([(v + math.pi) % (2 * math.pi) - math.pi for v in (q1, q2, q3, q4, q5, q6)])
                if np.allclose(flange_pose(q), Tt, atol=1e-6):
                    out.append(q)
    return out


def _link(i, q):
    from robot.tcp_offset import A, ALPHA, D
    ct, st, ca, sa = math.cos(q), math.sin(q), math.cos(ALPHA[i]), math.sin(ALPHA[i])
    return np.array([[ct, -st * ca, st * sa, A[i] * ct], [st, ct * ca, -ct * sa, A[i] * st], [0.0, sa, ca, D[i]], [0.0, 0.0, 0.0, 1.0]])


def nearest(tcp_pose, near, tcp=TCP):
    """The solution nearest `near` (joints 1-5 by whole turns to the nearest value, wrist 3 left in -pi..pi: the caller winds it), or None."""
    best = None
    for q in closed_form(tcp_to_flange(tcp_pose, tcp)):
        d = (q - near + math.pi) % (2 * math.pi) - math.pi
        c = float(np.linalg.norm(d))
        if best is None or c < best[0]:
            best = (c, np.concatenate([np.array(near)[:5] + d[:5], q[5:]]))
    return None if best is None else best[1]
