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
