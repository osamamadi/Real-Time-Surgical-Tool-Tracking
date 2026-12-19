"""Which TCP is active on the robot? Compare NUMBERS, not names (stage 3 needs the gripper TCP, not the pen).

READ ONLY, two sources:

1. MAIN: RTDE (port 30004), output field `tcp_offset` = the robot's own active TCP offset (x y z rx ry rz, m / rad), exact.
   Only OUTPUTS are set up (never inputs) and nothing is sent to the robot program: the PC sends protocol-version, setup-outputs,
   start and pause, through tray_brain/robot_guard.py (`guarded_rtde_send` refuses every other packet type). If this robot's
   software does not have the field, the controller answers NOT_FOUND and we go to 2.
2. FALLBACK, labelled ESTIMATE: one read of the real-time port 30013 (nothing is sent). It holds the joint angles and the
   active TCP pose; the flange pose follows from the NOMINAL UR3e kinematics, so  offset = inverse(flange) * TCP pose.
   The robot uses its own calibrated kinematics, so this is good to about 1-2 mm only.

    python -m or_dashboard.tcp_offset                 print the offset and where it came from (robot IP from robot/.env)
    python -m or_dashboard.tcp_offset --measured 0 0 174     also compare with the measured offset (mm)

Stage 3 wizard rule: it asks for the MEASURED flange-to-fingertip offset (x y z in mm) and refuses to start when
the active offset differs from it by more than TOL_MM (2 mm).
"""
import argparse
import math
import socket
import struct
import sys
import time

import numpy as np

from robot_guard import guarded_rtde_send        # tray_brain/robot_guard.py (on the path through the package)

STATE_PORT = 30013
RTDE_PORT = 30004
RTDE_VARS = "tcp_offset,actual_TCP_pose,actual_q"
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


def compare(active_mm, measured_mm, tol_mm=TOL_MM, exact=True):
    """(ok, difference in mm, plain message). `measured_mm` = [x, y, z] you measured flange -> fingertip.
    exact=False (the 30013 estimate): the message says ESTIMATE; the caller decides whether that is good enough."""
    diff = float(np.linalg.norm(np.asarray(active_mm, float) - np.asarray(measured_mm, float)))
    a = "active %.1f %.1f %.1f mm%s" % (*active_mm, "" if exact else " (ESTIMATE, +-1-2 mm)")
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


class RtdeUnavailable(Exception):
    """RTDE cannot give the TCP offset on this robot (field not found, refused, or not reachable)."""


def _rtde_packet(sock, timeout):
    """(type, payload) of the next RTDE packet."""
    sock.settimeout(timeout)
    head = _exactly(sock, 3)
    size, ptype = struct.unpack(">HB", head)
    return ptype, _exactly(sock, size - 3)


def _rtde_expect(sock, want, timeout):
    """The next packet of type `want` (text messages are skipped)."""
    end = time.monotonic() + timeout
    while True:
        ptype, payload = _rtde_packet(sock, max(0.2, end - time.monotonic()))
        if ptype == want:
            return payload
        if ptype != 77 and time.monotonic() > end:               # 77 = RTDE_TEXT_MESSAGE
            raise RtdeUnavailable("unexpected RTDE packet type %d" % ptype)


def read_rtde(ip, port=RTDE_PORT, timeout=5.0):
    """Active TCP offset straight from the robot over RTDE. -> {"offset_mm", "rotvec", "tcp_pose", "joints"}.
    Raises RtdeUnavailable (with the reason) when it cannot. Sends only the four read-only packet types."""
    try:
        with socket.create_connection((ip, port), timeout=timeout) as s:
            guarded_rtde_send(s, 86, struct.pack(">H", 2))                          # protocol version 2
            if _rtde_expect(s, 86, timeout)[:1] != b"\x01":
                raise RtdeUnavailable("the robot did not accept RTDE protocol version 2")
            guarded_rtde_send(s, 79, struct.pack(">d", 10.0) + RTDE_VARS.encode("ascii"))    # OUTPUTS only, 10 Hz
            reply = _rtde_expect(s, 79, timeout)
            rid, types = reply[0], reply[1:].decode("ascii", "replace").split(",")
            if rid == 0 or "NOT_FOUND" in types or len(types) != 3:
                missing = [n for n, t in zip(RTDE_VARS.split(","), types) if t == "NOT_FOUND"] or ["?"]
                raise RtdeUnavailable("this robot's RTDE has no %s (answered NOT_FOUND)" % "/".join(missing))
            guarded_rtde_send(s, 83)                                                  # start the output
            if _rtde_expect(s, 83, timeout)[:1] != b"\x01":
                raise RtdeUnavailable("the robot did not start the RTDE output")
            data = _rtde_expect(s, 85, timeout)                                       # one data package is enough
            try:
                guarded_rtde_send(s, 80)                                              # pause, then wait for its answer
                _rtde_expect(s, 80, 1.0)                                              # (data packages in between are skipped)
            except (OSError, RtdeUnavailable, struct.error):
                pass                                                                  # we have our value; closing is enough
    except (OSError, ConnectionError, struct.error) as e:
        raise RtdeUnavailable("RTDE on port %d not usable: %s" % (port, e)) from e
    if len(data) != 1 + 3 * 48:
        raise RtdeUnavailable("unexpected RTDE data package (%d bytes)" % len(data))
    off = struct.unpack(">6d", data[1:49])
    pose = list(struct.unpack(">6d", data[49:97]))
    q = list(struct.unpack(">6d", data[97:145]))
    return {"offset_mm": [v * 1000.0 for v in off[:3]], "rotvec": list(off[3:]), "tcp_pose": pose, "joints": q}


def read_estimate(ip, port=STATE_PORT):
    """FALLBACK: the offset estimated from the 30013 data (nominal kinematics). Sends nothing."""
    q, tcp = read_state(ip, port=port)
    mm, rv = implied_offset(q, tcp)
    return {"offset_mm": mm, "rotvec": rv, "tcp_pose": tcp, "joints": q}


def read_active_offset(ip, rtde_port=RTDE_PORT, state_port=STATE_PORT):
    """The active TCP offset: RTDE if the robot has it (source "rtde", exact), else the 30013 estimate (source "estimate").
    -> {"offset_mm", "rotvec", "tcp_pose", "joints", "source", "exact", "label", "why_not_rtde"}"""
    why = ""
    try:
        r = read_rtde(ip, port=rtde_port)
        r.update(source="rtde", exact=True, label="from the robot (RTDE tcp_offset)", why_not_rtde="")
        return r
    except RtdeUnavailable as e:
        why = str(e)
    r = read_estimate(ip, port=state_port)
    r.update(source="estimate", exact=False, label="ESTIMATE from joints + TCP pose (nominal kinematics, +-1-2 mm)", why_not_rtde=why)
    return r


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only: the robot's active TCP offset (RTDE, else an estimate from 30013)")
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
    print("active TCP offset [mm]: x %.1f  y %.1f  z %.1f   rotvec [rad] %.3f %.3f %.3f   <- %s" % (
        *r["offset_mm"], *r["rotvec"], r["label"]))
    if r["why_not_rtde"]:
        print("  (RTDE not used: %s)" % r["why_not_rtde"])
    else:
        try:
            est = read_estimate(ip)["offset_mm"]
            print("  for reference, the nominal-kinematics estimate is x %.1f y %.1f z %.1f mm: it is off by %.1f mm" % (
                *est, float(np.linalg.norm(np.array(est) - np.array(r["offset_mm"])))))
        except (OSError, ConnectionError):
            pass
    print("  compare with the tablet's Installation > TCP.")
    if a.measured:
        ok, diff, msg = compare(r["offset_mm"], a.measured, exact=r["exact"])
        print(msg)
        return 0 if ok else 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
