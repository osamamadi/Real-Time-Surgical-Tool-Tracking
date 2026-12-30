"""make_v15.py - robot script v15 = v14, but a PICK in the tray counts from the tray's real floor (asked for by the user, 30 Dec 2026).

    .venv\\Scripts\\python -m robot.tools.make_v15              robot/versions/v14 -> robot/versions/v15 and docs/v14_to_v15.diff (refuses when they exist)
    .venv\\Scripts\\python -m robot.tools.make_v15 --out DIR    both into DIR instead (a trial)

TRAY_PICK_FLOOR = 4 mm: measured from the depth pictures, median 4.9 mm above the table, 3-4 mm in the middle, about 6 mm near two edges. The PC adds what the
cloth is higher around the tool (or_dashboard/tray_depth.py). TRAY_FLOOR = 8 mm stays for every put-down in the tray and for the empty test. The floor a held tool
was picked from (pick_floor) is then the real one, so that it goes down on the table at the right height. Not touched: the force guard, STOP, every limit and check.
Nothing is sent to the robot, and v15 is not the script this PC works with until robot/current.py says so.
"""
import argparse
import difflib
import hashlib
import os
import shutil
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VERSIONS = os.path.join(REPO, "robot", "versions")
V14 = os.path.join(VERSIONS, "v14", "setup.script")

CHANGES = [
    ("-homeB9758-fast1\"", "-homeB9758-fast1-pickfloor40\""),
    ("global TRAY_FLOOR = 0.008       # m above TABLE_Z\n",
     "global TRAY_FLOOR = 0.008       # m above TABLE_Z: every put-down in the tray and the empty test count from here\n"
     "global TRAY_PICK_FLOOR = 0.004  # v15: ... and a PICK in the tray from here (measured: 3-6 mm; at 0.008 every thin tool was missed)\n"),
    ("# a tray command: the wider XY rectangle, heights counted from the tray floor\ndef tray_begin():\n  cmd_begin(TABLE_Z + TRAY_FLOOR + DZ_PICK_MIN)\n",
     "# a tray command: the wider XY rectangle, heights counted from the tray floor tb_floor (TRAY_FLOOR, a PICK: TRAY_PICK_FLOOR)\ndef tray_begin(tb_floor):\n  cmd_begin(TABLE_Z + tb_floor + DZ_PICK_MIN)\n"),
    ("  fl[0] = TRAY_FLOOR\n", "  fl[0] = tb_floor\n"),
    ("  tray_begin()\n", "  tray_begin(TRAY_FLOOR)\n"),                                                    # TDIP
    ("    tray_begin()\n    opn[0] = pk_g\n", "    tray_begin(TRAY_PICK_FLOOR)\n    opn[0] = pk_g\n"),       # PICK
    ("    tray_begin()\n    opn[0] = pc_o\n", "    tray_begin(TRAY_FLOOR)\n    opn[0] = pc_o\n"),            # PLACEAT
]


def script(text):
    for old, new in CHANGES:
        old, new = (("\n" + k if old == "  tray_begin()\n" else k) for k in (old, new))                       # (that one at the start of a line)
        if text.count(old) != 1:
            raise ValueError("%d places for %r" % (text.count(old), old[:70]))
        text = text.replace(old, new)
    return text


def read(path):
    with open(path, encoding="utf-8", newline="") as f:
        return f.read().replace("\r\n", "\n")


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def make(out=None):
    """-> (the folder v15, the diff file)"""
    dst = os.path.join(out or VERSIONS, "v15")
    diff = os.path.join(out or os.path.join(REPO, "docs"), "v14_to_v15.diff")
    for p in (dst, diff):
        if os.path.exists(p):
            raise SystemExit("%s exists already: nothing written" % p)
    old = read(V14)
    new = script(old)
    shutil.copytree(os.path.dirname(V14), dst)
    for path, text in ((os.path.join(dst, "setup.script"), new.replace("\n", "\r\n")),
                       (diff, "".join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), "v14/setup.script", "v15/setup.script")))):
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(text)
    return dst, diff


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", help="write into this folder instead (a trial)")
    dst, diff = make(ap.parse_args(argv).out)
    path = os.path.join(dst, "setup.script")
    print("written: %s\n         %s" % (dst, diff))
    print("SHA-256\n  the diff file:                                  %s\n  setup.script, this file (Windows line ends):    %s\n  setup.script, on the robot (Linux line ends):   %s"
          % (sha(diff), sha(path), hashlib.sha256(read(path).encode("utf-8")).hexdigest()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
