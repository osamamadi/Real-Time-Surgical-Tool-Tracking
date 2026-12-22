"""Save / show the capture pose of the wrist camera. READ ONLY on the robot: it only listens on the real-time port 30013.

    .venv\\Scripts\\python -m or_dashboard.tools.capture_pose show      joints now vs the saved capture pose
    .venv\\Scripts\\python -m or_dashboard.tools.capture_pose save      save the CURRENT joints -> data/calib/capture_pose.json
                                                                         (refuses if the arm moves; --force replaces an existing file)

Move the arm to the pose by hand (freedrive) first; this program never moves it.
"""
import argparse
import datetime
import json
import math
import os
import sys
import time

from .. import paths
from ..camera.pose_gate import NAMES, STATE_PORT, TOL_DEG, ArmPose, load_capture

SAMPLE_S = 1.5            # how long the arm must stand still while it is read
MAX_SPREAD_DEG = 0.02     # largest movement of any joint during that time


def robot_ip():
    from robot.config import DEFAULT_ROBOT_IP, robot_ip as from_env
    return from_env() or DEFAULT_ROBOT_IP


def read_joints(ip, seconds=SAMPLE_S):
    """-> (mean joints in degrees, spread per joint, number of readings). Raises RuntimeError if nothing could be read."""
    arm = ArmPose(ip).start()
    try:
        time.sleep(seconds)
        rows = [q for _t, q in arm.since(time.time() - seconds)]
        if len(rows) < 20:
            raise RuntimeError(arm.error or "no readings from %s:%d" % (ip, STATE_PORT))
    finally:
        arm.close()
    mean = [sum(r[i] for r in rows) / len(rows) for i in range(6)]
    spread = [max(r[i] for r in rows) - min(r[i] for r in rows) for i in range(6)]
    return mean, spread, len(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Save / show the wrist camera's capture pose (read only)")
    ap.add_argument("action", choices=("show", "save"))
    ap.add_argument("--force", action="store_true", help="replace an existing capture_pose.json")
    a = ap.parse_args(argv)
    ip = robot_ip()
    try:
        q, spread, n = read_joints(ip)
    except RuntimeError as e:
        print("cannot read the robot: %s" % e)
        return 1
    print("joints now [deg] (%d readings, %.1f s): %s" % (n, SAMPLE_S, "  ".join("%s %.3f" % (k, v) for k, v in zip(NAMES, q))))
    saved = load_capture(paths.CAPTURE_POSE)
    if a.action == "show":
        if saved is None:
            print("no capture pose saved yet (%s)" % paths.CAPTURE_POSE)
            return 0
        d = [x - y for x, y in zip(q, saved["joints_deg"])]
        print("saved %s: %s" % (saved.get("saved"), "  ".join("%s %.3f" % (k, v) for k, v in zip(NAMES, saved["joints_deg"]))))
        print("difference [deg]:  %s   max %.3f  (limit %.2f) -> %s" % (
            "  ".join("%+.3f" % v for v in d), max(abs(v) for v in d), TOL_DEG, "AT the capture pose" if max(abs(v) for v in d) <= TOL_DEG else "NOT at the capture pose"))
        return 0
    if max(spread) > MAX_SPREAD_DEG:
        print("the arm is moving (largest change %.3f deg in %.1f s, limit %.2f). Nothing saved. Hold still and run it again."
              % (max(spread), SAMPLE_S, MAX_SPREAD_DEG))
        return 1
    if saved is not None and not a.force:
        print("a capture pose is already saved (%s). Nothing saved; use --force to replace it." % saved.get("saved"))
        return 1
    from robot.tcp_offset import read_state
    _q, tcp = read_state(ip)
    doc = {"saved": datetime.datetime.now().isoformat(timespec="seconds"), "robot_ip": ip,
           "joints_deg": [round(v, 4) for v in q], "joints_rad": [round(math.radians(v), 6) for v in q],
           "tcp_pose": [round(v, 5) for v in tcp], "tolerance_deg": TOL_DEG,
           "still_spread_deg": round(max(spread), 4), "readings": n,
           "note": "wrist-mounted D415 capture pose, read only from port 30013 (the TCP pose is the ACTIVE TCP of that moment: "
                   "x y z in metres, rotation vector in rad). Frames are used only within tolerance_deg of joints_deg on every joint."}
    os.makedirs(os.path.dirname(paths.CAPTURE_POSE), exist_ok=True)
    with open(paths.CAPTURE_POSE, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)
    print("saved -> %s" % paths.CAPTURE_POSE)
    return 0


if __name__ == "__main__":
    sys.exit(main())
