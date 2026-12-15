"""gripper_test.py - hand-driven tests of the Robotiq gripper, small arm nudges and ONE pick from a taught spot.

    python gripper_test.py             the menu; start this BEFORE pressing Play (nothing else on port 50007)
    python gripper_test.py teach [n]   save grasp pose n (1..5, default 1); the robot program must be STOPPED

The menu needs robot scripts v8 (the robot greets with "v4-monitor-pick"). One choice = one command; nothing is
ever sent on its own. If the robot does not answer, the tool stops: press Stop on the tablet.

teach only READS: it asks the dashboard whether a program runs and reads the robot's read-only real-time port
(30013). It never sends anything that could move the arm. It saves taught_poses.json and writes the joints into
the TAUGHT block of setup.script; `python deploy.py` then puts that on the robot.
"""
import json
import math
import os
import re
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tray_brain"))
sys.path.insert(0, HERE)

import config                                   # noqa: E402
import deploy                                   # noqa: E402  (dashboard(): it refuses anything that starts motion)
from ports import PortBusy, listen              # noqa: E402
from robot_guard import guarded_send            # noqa: E402

VERSION = "v4-monitor-pick"
REPLY_TIMEOUT = 120                             # s between two lines: one slow move at a 10% speed slider fits
STATE_PORT = 30013                              # real-time interface, read only
POSES_FILE = os.path.join(HERE, "taught_poses.json")
SETUP_FILE = os.path.join(HERE, "setup.script")
BLOCK_RE = re.compile(r"(# TAUGHT-BEGIN[^\n]*\n)(.*?)(# TAUGHT-END)", re.S)

CAMERA = "CHECK FIRST: is the arm's path clear of the camera mount above the tray?"

MENU = """
  1  Release (open fingers)
  2  Grip (close fingers)
  3  Nudge DOWN 10 mm                 ** THE ARM MOVES **   (needs a camera position: not available now)
  4  Nudge UP 10 mm                   ** THE ARM MOVES **   (same)
  5  HOME (back to camera position)   ** THE ARM MOVES **   (same)
  p  Pick test, taught spot 1         ** THE ARM MOVES **
  q  Quit (also stops the robot program)
"""
COMMANDS = {"1": "RELEASE", "2": "GRIP", "3": "NUDGE#z#-10#", "4": "NUDGE#z#10#", "5": "HOME", "p": "PICKTEST#1#"}
MOVES_THE_ARM = ("3", "4", "5", "p")


class Link:
    def __init__(self, conn):
        self.conn, self.buf = conn, b""

    def readline(self, timeout):
        self.conn.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self.conn.recv(1024)
            if not chunk:
                raise ConnectionError("the robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode(errors="replace").strip()

    def command(self, cmd):
        """Send one command, print everything up to its own OK / ERR line."""
        guarded_send(self.conn, cmd, allow_gripper=True)
        word = cmd.split("#")[0]
        while True:
            line = self.readline(REPLY_TIMEOUT)
            print("   robot: " + line)
            if line.startswith(("OK " + word, "ERR " + word, "ERR unknown_command")):
                return line


def forget_typed_keys():
    """Keys pressed while the robot was busy must not become the next command."""
    if not sys.stdin.isatty():
        return
    try:
        import msvcrt
    except ImportError:
        return
    while msvcrt.kbhit():
        msvcrt.getwch()


def wait_for_robot(server):
    server.settimeout(1.0)                      # short steps so Ctrl+C works on Windows
    while True:
        try:
            conn, addr = server.accept()
            return conn, addr
        except socket.timeout:
            continue


# ------------------------------------------------------------------ teach (read only)
def _exactly(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("the robot closed the connection")
        data += chunk
    return data


def read_state(ip, port=STATE_PORT):
    """(joints [rad], TCP pose of the active TCP) from the read-only real-time interface. Sends nothing."""
    with socket.create_connection((ip, port), timeout=5) as s:
        head = _exactly(s, 4)
        size = struct.unpack(">i", head)[0]
        if not 492 <= size <= 4096:
            raise ConnectionError("unexpected state packet (%d bytes)" % size)
        packet = head + _exactly(s, size - 4)
    return list(struct.unpack(">6d", packet[252:300])), list(struct.unpack(">6d", packet[444:492]))


def program_state(ip):
    return deploy.dashboard(ip, "programState")["programState"]


def taught_block(poses):
    """The URScript lines between the TAUGHT markers, for the poses {"1": {"q": [...]}, ...} numbered 1, 2, ..."""
    n = 0
    while str(n + 1) in poses:
        n += 1
    out = ["global N_TAUGHT = %d" % n, "def taught_q(n):"]
    for i in range(1, n + 1):
        out += ["  if n == %d:" % i, "    return [%s]" % ", ".join("%.6f" % v for v in poses[str(i)]["q"]), "  end"]
    out += ["  return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]", "end"]
    return "\n".join(out) + "\n"


def write_block(path, poses):
    """Put the block into setup.script; False if this script has no TAUGHT markers (older than v8)."""
    with open(path, "rb") as f:
        raw = f.read().decode("utf-8")
    text = raw.replace("\r\n", "\n")
    if not BLOCK_RE.search(text):
        return False
    text = BLOCK_RE.sub(lambda m: m.group(1) + taught_block(poses) + m.group(3), text)
    with open(path, "wb") as f:
        f.write((text.replace("\n", "\r\n") if "\r\n" in raw else text).encode("utf-8"))
    return True


def teach(number=1, ask=input, state=None, running=None, poses_file=POSES_FILE, setup_file=SETUP_FILE):
    if number not in (1, 2, 3, 4, 5):
        print("The pose number is 1..5.")
        return 1
    if state is None or running is None:
        try:
            ip = config.load_env()["ROBOT_IP"]
        except RuntimeError as e:
            print(e)
            return 1
        state = state or (lambda: read_state(ip))
        running = running or (lambda: program_state(ip))
    try:
        if not running().upper().startswith("STOPPED"):
            print("A program is running on the robot. Press Stop on the tablet first (Freedrive needs it).")
            return 1
        print(CAMERA)
        print("Freedrive the arm so the OPEN fingers are around the tool, gripper pointing straight down,")
        print("then let go of the Freedrive button.")
        while True:
            choice = ask("T = save grasp pose %d, q = cancel: " % number).strip().lower()
            if choice == "q":
                print("Nothing saved.")
                return 0
            if choice != "t":
                continue
            q1, _ = state()
            time.sleep(0.5)
            q, pose = state()
            if max(abs(a - b) for a, b in zip(q, q1)) > 0.001:
                print("The arm is still moving. Let go, wait, and type T again.")
                continue
            break
    except (OSError, ConnectionError, deploy.Stop) as e:
        print("Could not read the robot: %s" % e)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("\nNothing saved.")
        return 1
    poses = {}
    if os.path.exists(poses_file):
        with open(poses_file, encoding="utf-8") as f:
            poses = json.load(f)
    poses[str(number)] = {"q": q, "tcp_pose": pose, "taught": time.strftime("%Y-%m-%d %H:%M:%S")}
    missing = [str(i) for i in range(1, number) if str(i) not in poses]
    if missing:
        print("Teach pose %s first. Nothing saved." % ", ".join(missing))
        return 1
    with open(poses_file, "w", encoding="utf-8") as f:
        json.dump(poses, f, indent=2)
    print("Saved pose %d." % number)
    print("   joints (deg):  " + "  ".join("%.1f" % math.degrees(v) for v in q))
    print("   TCP (mm):      x %.0f  y %.0f  z %.0f   (of whatever TCP is active now)" % tuple(v * 1000 for v in pose[:3]))
    if not write_block(setup_file, poses):
        print("setup.script has no TAUGHT block (v8 is not deployed yet): the pose is only in taught_poses.json.")
        return 1
    print("Written into setup.script. Now:")
    print("  1. Freedrive STRAIGHT UP 10-15 cm and check the camera mount is clear.")
    print("  2. python deploy.py      (program stopped)")
    print("  3. python gripper_test.py, press Play, then p.")
    return 0


# ------------------------------------------------------------------ menu
def main(port=None, ask=input, server=None):
    try:
        server = server or listen(port or config.LISTEN_PORT)
    except PortBusy as e:
        print(e)
        return 1
    print("Waiting for the robot. Press Play on the tablet (Ctrl+C to give up).")
    conn = None
    try:
        conn, addr = wait_for_robot(server)
        link = Link(conn)
        hello = link.readline(10.0)
        print("Robot connected from %s: %s" % (addr[0], hello))
        if VERSION not in hello:
            print("This robot program does not run the v8 scripts. Nothing was sent. Press Stop.")
            return 1
        while True:
            print(MENU)
            forget_typed_keys()
            choice = ask("choice: ").strip().lower()
            if choice == "q":
                link.command("QUIT")
                return 0
            if choice not in COMMANDS:
                print("Not a menu choice. Nothing was sent.")
                continue
            if choice in MOVES_THE_ARM:
                print(CAMERA)
                if ask("The arm will move. E-stop in hand. Type yes: ").strip().lower() != "yes":
                    print("Nothing was sent.")
                    continue
            link.command(COMMANDS[choice])
    except (socket.timeout, ConnectionError, OSError) as e:
        print("\nLost the robot or no answer (%s). Press STOP on the tablet." % e)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("\nClosed. Nothing more is sent. Press Stop on the tablet.")
        return 1
    finally:
        if conn is not None:
            conn.close()
        server.close()


if __name__ == "__main__":
    args = sys.argv[1:]
    if args[:1] == ["teach"]:
        sys.exit(teach(int(args[1]) if args[1:] and args[1].isdigit() else 1))
    if args:
        print("Usage: python gripper_test.py  |  python gripper_test.py teach [n]")
        sys.exit(2)
    sys.exit(main())
