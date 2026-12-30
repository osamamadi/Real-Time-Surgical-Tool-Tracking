"""Every test module in its own process, three at a time (about 10 minutes). Nothing here can reach the robot or the camera.

    .venv\\Scripts\\python -m or_dashboard.tests.run_all            all
    .venv\\Scripts\\python -m or_dashboard.tests.run_all auto home   only the modules with one of these words in their name

OLD: modules whose numbers belong to the old HOME. They run with script v12 and the calibration files made for it (TRACKER_SCRIPT=v12), so that the way
back to v12 stays tested too. BOTH: once in each world.
"""
import glob
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OLD = {"test_anypose", "test_arm_move", "test_heartbeat_load", "test_straight", "test_tray_button", "test_tray_moves", "test_tray_v12", "test_tray_view", "test_v10_integration",
       "test_v10_cycle", "test_view_test"}
BOTH = {"test_v12_integration", "test_tcp_offset_lab", "test_tweezers_ends", "test_home_match", "test_pick"}
AT_ONCE = 3


def modules(words=()):
    out = []
    for folder in ("or_dashboard/tests", "robot/tests"):
        for p in sorted(glob.glob(os.path.join(REPO, folder, "test_*.py"))):
            name = os.path.splitext(os.path.basename(p))[0]
            if words and not any(w in name for w in words):
                continue
            worlds = ["v12"] if name in OLD else ["", "v12"] if name in BOTH else [""]
            out += [(folder.replace("/", ".") + "." + name, w) for w in worlds]
    return out


def run(job):
    module, world = job
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    env.pop("TRACKER_SCRIPT", None)
    if world:
        env["TRACKER_SCRIPT"] = world
    t0 = time.time()
    r = subprocess.run([sys.executable, "-m", "unittest", module], cwd=REPO, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
    lines = (r.stderr + r.stdout).splitlines()
    ran = next((s for s in lines if s.startswith("Ran ")), "nothing ran")
    ok = r.returncode == 0 and ran != "nothing ran"
    print("%s %-52s %-4s %s (%.0f s)" % ("ok  " if ok else "FAIL", module, world or "new", ran.split(" in ")[0], time.time() - t0), flush=True)
    return ok, int(ran.split()[1]) if ok else 0, [] if ok else ["== %s (%s)" % (module, world or "new")] + [s for s in lines if s.startswith(("FAIL", "ERROR", "AssertionError")) or "Error: " in s][:12]


def main(argv):
    with ThreadPoolExecutor(AT_ONCE) as pool:
        got = list(pool.map(run, modules(argv)))
    for _ok, _n, why in got:
        for line in why:
            print(line[:300])
    bad = sum(not ok for ok, _n, _w in got)
    print("%d modules, %d tests passed, %d modules FAILED" % (len(got), sum(n for _o, n, _w in got), bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
