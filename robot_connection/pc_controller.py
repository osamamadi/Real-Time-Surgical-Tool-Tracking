"""
pc_controller.py - LOCATE all tools, MOVE ITEM the first one a few cm (no gripper).
1) python pc_controller.py   2) Press Play on the pendant.
Everything printed is also saved to log_YYYYMMDD.txt
"""
import datetime
import math
import re
import socket
import time

import config

_ENV = config.load_env(required=("ROBOT_IP", "PC_IP"))
ROBOT_IP = _ENV["ROBOT_IP"]
PC_IP = _ENV["PC_IP"]
DASH_PORT = config.DASH_PORT
LISTEN_PORT = config.LISTEN_PORT
CONNECT_TIMEOUT = 300   # s to wait for Play
REPLY_TIMEOUT = 90      # s max for one command

LOG = open(f"log_{datetime.date.today():%Y%m%d}.txt", "a", encoding="utf-8")
POSE_RE = re.compile(r"pose=p\[([^\]]+)\]")
TYPE_RE = re.compile(r"type=(-?\d+)")


def log(tag, msg):
    line = f"[{datetime.datetime.now():%H:%M:%S}] [{tag}] {msg}"
    print(line)
    LOG.write(line + "\n")
    LOG.flush()


def robot_ready():
    """Motion only if robot RUNNING, safety NORMAL and test.urp PLAYING."""
    try:
        with socket.create_connection((ROBOT_IP, DASH_PORT), timeout=3) as s:
            f = s.makefile("rw", encoding="utf-8", newline="\n")
            f.readline()
            st = {}
            for cmd in ("robotmode", "safetystatus", "programState"):
                f.write(cmd + "\n")
                f.flush()
                st[cmd] = f.readline().strip().upper()
    except OSError as e:
        log("FAIL", f"Dashboard unreachable: {e}")
        return False
    problems = []
    if "RUNNING" not in st["robotmode"]:
        problems.append("robot not RUNNING")
    if "NORMAL" not in st["safetystatus"]:
        problems.append("safety not NORMAL (protective stop / E-stop?)")
    if "PLAYING" not in st["programState"]:
        problems.append("test.urp not playing")
    if problems:
        log("FAIL", "Not ready: " + "; ".join(problems))
        return False
    return True


class RobotLink:
    def __init__(self, conn):
        self.conn = conn
        self.buf = b""

    def readline(self, timeout):
        self.conn.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self.conn.recv(1024)
            if not chunk:
                raise ConnectionError("robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def command(self, cmd, timeout=REPLY_TIMEOUT):
        """Send a command, return (ok, final_line, item_lines)."""
        log("STEP", cmd)
        self.conn.sendall((cmd + "\n").encode())
        items = []
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"no answer to {cmd} within {timeout}s")
            line = self.readline(remaining)
            if line.startswith("ITEM"):
                items.append(line)
            elif line.startswith("STEP"):
                log("ROBOT", line[4:].strip())
            elif line.startswith("OK"):
                log("OK", line)
                return True, line, items
            elif line.startswith("ERR"):
                log("FAIL", line)
                return False, line, items
            elif line:
                log("ROBOT", line)


def wait_for_robot():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", LISTEN_PORT))
    srv.listen(1)
    srv.settimeout(CONNECT_TIMEOUT)
    log("STEP", "Waiting for robot - press Play on test.urp")
    try:
        conn, addr = srv.accept()
    except socket.timeout:
        log("FAIL", f"Robot did not connect (Play pressed? is this PC really {PC_IP}? firewall {LISTEN_PORT}?)")
        return None
    finally:
        srv.close()
    if addr[0] != ROBOT_IP:
        log("FAIL", f"Unexpected connection from {addr[0]}")
        conn.close()
        return None
    link = RobotLink(conn)
    log("OK", link.readline(10))
    return link


def print_items(items, target=0):
    """Table of everything the camera saw: type, x/y/z in mm, rotation around vertical in deg."""
    if not items:
        return
    print("\n   #  type      x mm      y mm      z mm    angle  reach")
    for i, line in enumerate(items, 1):
        t = TYPE_RE.search(line)
        m = POSE_RE.search(line)
        r = re.search(r"reach=(\S+)", line)
        if not m:
            print(f"  {i:>2}  {line}")
            continue
        x, y, z, rx, ry, rz = [float(v) for v in m.group(1).split(",")]
        # tool points down (~180 deg flip): yaw = 2 * direction of the flip axis
        yaw = math.degrees(2 * math.atan2(ry, rx)) % 360
        mark = "  <- MOVE target" if i == target else ""
        print(f"  {i:>2}  {t.group(1) if t else '?':>4}  {x*1000:8.1f}  {y*1000:8.1f}  {z*1000:8.1f}  {yaw:6.1f}  {r.group(1) if r else '?'}{mark}")
        LOG.write(f"    {line}\n")
    print()


MENU = """
------------------------------------
  1  LOCATE      show all tools the camera sees
  2  MOVE ITEM   move the first tool a few cm (auto direction)
  q  QUIT
------------------------------------"""


def main():
    log("INFO", "==== pc_controller started ====")
    link = wait_for_robot()
    if not link:
        return
    try:
        while True:
            print(MENU)
            choice = input("  Choice: ").strip().lower()

            if choice == "1":
                if robot_ready():
                    _, line, items = link.command("LOCATE")
                    t = re.search(r"target=(\d+)", line)
                    print_items(items, int(t.group(1)) if t else 0)
            elif choice == "2":
                if robot_ready():
                    ok, line, _ = link.command("MOVE")
                    m = POSE_RE.search(line)
                    if ok and m:
                        x, y, z = [float(v) * 1000 for v in m.group(1).split(",")[:3]]
                        log("INFO", f"Placed at x={x:.1f} y={y:.1f} z={z:.1f} mm - run LOCATE to see it again")
            elif choice == "q":
                link.command("QUIT", 10)
                break

    except KeyboardInterrupt:
        log("INFO", "Ctrl+C")
        try:
            link.command("QUIT", 5)
        except Exception:
            pass
    except (ConnectionError, TimeoutError, OSError) as e:
        log("FAIL", f"Link lost: {e} - check the pendant (error? protective stop?)")
    finally:
        link.conn.close()
        log("INFO", "==== stopped ====")


if __name__ == "__main__":
    main()
