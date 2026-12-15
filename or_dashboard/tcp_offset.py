"""Which TCP is active on the robot? Compare NUMBERS, not names (stage 3 needs the gripper TCP, not the pen).

READ ONLY: one read of the robot's real-time port 30013 (the same port gripper_test.py teach reads). Nothing is sent.

The 30013 packet holds the joint angles (q actual) and the active TCP pose (tool vector actual). The flange pose follows
from the UR3e forward kinematics, so   active TCP offset = inverse(flange pose) * TCP pose   (translation in mm = what the
tablet shows under Installation > TCP). The kinematics here are the NOMINAL ones (the robot uses its own calibrated
values), so the result is an ESTIMATE good to about a millimetre or two. If it is not good enough the exact value is
get_tcp_offset() inside a robot script (needs a deploy: only with the user's OK).

    python -m or_dashboard.tcp_offset                 print the estimate (robot IP from robot/.env)
    python -m or_dashboard.tcp_offset --measured 0 0 174     also compare with the measured offset (mm)

Stage 3 wizard rule: it asks for the MEASURED flange-to-fingertip offset (x y z in mm) and refuses to start when
the active offset differs from it by more than TOL_MM (2 mm).
"""
import argparse
import math
import socket
import struct
import sys

import numpy as np

STATE_PORT = 30013
TOL_MM = 2.0
# UR3e, nominal DH parameters (UR "Parameters for calculations of kinematics and dynamics")
D = (0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921)
A = (0.0, -0.24355, -0.2132, 0.0, 0.0, 0.0)
ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)


# ------------------------------------------------------------------------------------------------ maths
def rotvec_to_matrix(r):
    r = np.asarray(r, float)
    th = float(np.linalg.norm(r))
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)


def matrix_to_rotvec(R):
    c = (np.trace(R) - 1.0) / 2.0
    th = math.acos(max(-1.0, min(1.0, c)))
    if th < 1e-9:
        return np.zeros(3)
    if abs(th - math.pi) < 1e-6:                                   # 180 degrees: take the axis from R + I
        k = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        k[1] = math.copysign(k[1], R[0, 1] + R[1, 0]) if k[1] else 0.0
        k[2] = math.copysign(k[2], R[0, 2] + R[2, 0]) if k[2] else 0.0
        return k / (np.linalg.norm(k) or 1.0) * th
    k = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(th))
    return k * th


def pose_to_matrix(p):
    T = np.eye(4)
    T[:3, :3] = rotvec_to_matrix(p[3:6])
    T[:3, 3] = p[:3]
    return T


def flange_pose(q):
    """The UR3e flange in the base frame (4x4, metres), from 6 joint angles (rad), nominal kinematics."""
    T = np.eye(4)
    for i in range(6):
        ct, st = math.cos(q[i]), math.sin(q[i])
        ca, sa = math.cos(ALPHA[i]), math.sin(ALPHA[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct],
                          [st, ct * ca, -ct * sa, A[i] * st],
                          [0.0, sa, ca, D[i]],
                          [0.0, 0.0, 0.0, 1.0]])
    return T


def implied_offset(q, tcp_pose):
    """Active TCP offset from joints + TCP pose: ([x, y, z] in mm, rotation vector in rad)."""
    rel = np.linalg.inv(flange_pose(q)) @ pose_to_matrix(tcp_pose)
    return (rel[:3, 3] * 1000.0).tolist(), matrix_to_rotvec(rel[:3, :3]).tolist()


def compare(active_mm, measured_mm, tol_mm=TOL_MM):
    """(ok, difference in mm, plain message). `measured_mm` = [x, y, z] you measured flange -> fingertip."""
    diff = float(np.linalg.norm(np.asarray(active_mm, float) - np.asarray(measured_mm, float)))
    a = "active %.1f %.1f %.1f mm" % tuple(active_mm)
    m = "measured %.1f %.1f %.1f mm" % tuple(measured_mm)
    if diff > tol_mm:
        return False, diff, "REFUSED: %s, %s - differ by %.1f mm (limit %.1f). The active TCP is not the gripper TCP." % (a, m, diff, tol_mm)
    return True, diff, "OK: %s, %s - differ by %.1f mm (limit %.1f)." % (a, m, diff, tol_mm)


# ------------------------------------------------------------------------------------------------ the read
def _exactly(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("the robot closed the connection")
        data += chunk
    return data


def parse_packet(packet):
    """(joints [rad], TCP pose [x y z rx ry rz] of the active TCP) - the same offsets gripper_test.py teach uses."""
    return list(struct.unpack(">6d", packet[252:300])), list(struct.unpack(">6d", packet[444:492]))


def read_state(ip, port=STATE_PORT, timeout=5):
    """One packet from the read-only real-time port. Sends nothing."""
    with socket.create_connection((ip, port), timeout=timeout) as s:
        s.settimeout(timeout)
        head = _exactly(s, 4)
        size = struct.unpack(">i", head)[0]
        if not 492 <= size <= 4096:
            raise ConnectionError("unexpected state packet (%d bytes)" % size)
        return parse_packet(head + _exactly(s, size - 4))


def read_active_offset(ip):
    q, tcp = read_state(ip)
    mm, rv = implied_offset(q, tcp)
    return {"offset_mm": mm, "rotvec": rv, "tcp_pose": tcp, "joints": q}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only: estimate the robot's active TCP offset from the 30013 data")
    ap.add_argument("--ip", default=None, help="default: ROBOT_IP from robot/.env")
    ap.add_argument("--measured", nargs=3, type=float, metavar=("X", "Y", "Z"), help="your measured flange-to-fingertip offset, mm")
    a = ap.parse_args(argv)
    from .__main__ import ROBOT_IP, robot_ip_from_env
    ip = a.ip or robot_ip_from_env() or ROBOT_IP
    try:
        r = read_active_offset(ip)
    except (OSError, ConnectionError) as e:
        print("cannot read %s:%d (%s)" % (ip, STATE_PORT, e))
        return 1
    print("robot %s, joints [deg]: %s" % (ip, " ".join("%.1f" % math.degrees(v) for v in r["joints"])))
    print("active TCP pose (base): x y z [mm] %.1f %.1f %.1f   rotvec [rad] %.3f %.3f %.3f" % (
        r["tcp_pose"][0] * 1000, r["tcp_pose"][1] * 1000, r["tcp_pose"][2] * 1000, *r["tcp_pose"][3:]))
    print("ESTIMATED active TCP offset [mm]: x %.1f  y %.1f  z %.1f   (nominal kinematics: +-1-2 mm; compare with the tablet's"
          " Installation > TCP)" % tuple(r["offset_mm"]))
    if a.measured:
        ok, diff, msg = compare(r["offset_mm"], a.measured)
        print(msg)
        return 0 if ok else 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
