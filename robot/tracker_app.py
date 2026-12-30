"""
tracker_app.py - one double-click: start the dashboard (LIVE), wait for the robot, open the start menu.

    python tracker_app.py    (START.bat and "Surgical Tool Tracker.bat" on the desktop run this)

Turn the robot on whenever you like: this waits. With the tablet in Remote Control it also powers the arm on, releases
the brakes and presses Play (start_robot.py). In Local mode it asks you to press Play and waits.
After a problem it never tries again by itself: it waits for you to press Enter.
"""
import json
import os
import re
import socket
import subprocess
import sys
import time
import urllib.request
import webbrowser

import config
import current
import deploy
import start_robot

URL = "http://127.0.0.1:8080/"                    # the start menu; the API is below the same address
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NOT_READY = ("NO_CONTROLLER", "DISCONNECTED", "CONFIRM_SAFETY", "BOOTING", "UPDATING_FIRMWARE", "BACKDRIVE")


def page_state():
    """The dashboard's own state, or None while it is not answering."""
    try:
        with urllib.request.urlopen(URL + "api/control/state", timeout=3) as r:
            return json.load(r)
    except (OSError, ValueError):
        return None


def connected(state):
    """True when the robot program is connected to the dashboard."""
    return any(c.get("key") == "robot" and c.get("ok") is True for c in (state or {}).get("chips", []))


DASHBOARD = []                                   # the dashboard this app started (empty: one was already open)


def open_dashboard():
    """In THIS window, so closing the window closes the dashboard (its camera helper ends with it, and the ports are freed). LIVE: the
    page can move the arm (v10: STOP proven on the robot on 28 Dec 2026; the lost-heartbeat stop is not yet)."""
    DASHBOARD.append(subprocess.Popen([sys.executable, "-m", "or_dashboard", "--live"], cwd=REPO))


def connect_robot():
    """-> (ask, close) on the robot's status server. OSError while the robot is off."""
    s = socket.create_connection((config.load_env()["ROBOT_IP"], config.DASH_PORT), timeout=5)
    s.settimeout(20)
    f = s.makefile("rw", encoding="utf-8", newline="\n")
    f.readline()                                 # the greeting

    def ask(command):
        f.write(command + "\n")
        f.flush()
        reply = f.readline()
        if not reply:
            raise OSError("the robot closed the connection")
        return reply.strip()

    return ask, s.close


SCRIPTS_DIR = current.FOLDER


def version_of(text):
    m = re.search(r'^\s*global VERSION\s*=\s*"([^"]*)"', text, re.M)
    return m.group(1) if m else "unknown"


def looks_newer(robot_version, pc_version):
    """True when the robot's script names a feature this PC's script does not have (the names are -joined feature words)."""
    return bool(set(robot_version.split("-")) - set(pc_version.split("-")))


def home_tag(version):
    """The HOME a script was made for ("homeB9758"); "" = the old one."""
    m = re.search(r"-(homeB\d+)", version or "")
    return m.group(1) if m else ""


def our_folder(hashes, versions=None):
    """The folder of robot/versions these scripts ({file name: sha256}) are from, "vN"; "" when one of the files is not one of ours, byte for byte."""
    versions = versions or os.path.join(config.HERE, "versions")
    found, first = {}, ""
    for v in sorted(os.listdir(versions), key=lambda n: int(n[1:]) if n[1:].isdigit() else -1, reverse=True):
        for name in hashes:
            try:
                with open(os.path.join(versions, v, name), "rb") as f:
                    data = f.read().replace(b"\r\n", b"\n").replace(b"\r", b"\n")
            except OSError:
                continue
            if name not in found and deploy.sha256(data if data.endswith(b"\n") else data + b"\n") == hashes[name]:
                found[name] = v
    first = found.get("setup.script", "")
    return first if hashes and set(found) == set(hashes) else ""


def compare_scripts():
    """None when the robot has exactly these scripts, else (the robot's VERSION, this PC's VERSION, the folder in robot/versions the robot's scripts
    are from or ""). Reads only."""
    env = config.load_env()
    files, _notes = deploy.read_local_scripts(SCRIPTS_DIR)
    ssh = deploy.Ssh(env)
    try:
        theirs_sha = {}
        for name in files:
            code, out, _err = ssh.run("sha256sum " + deploy.q(config.REMOTE_DIR + "/" + name), check=False)
            theirs_sha[name] = out.decode().split()[0] if code == 0 and out.split() else ""
        if all(theirs_sha[name] == deploy.sha256(data) for name, data in files.items()):
            return None
        code, out, _err = ssh.run("cat " + deploy.q(config.REMOTE_DIR + "/setup.script"), check=False)
        theirs = version_of(out.decode(errors="replace")) if code == 0 else "unknown"
        return theirs, version_of(files["setup.script"].decode("utf-8", "replace")), our_folder(theirs_sha)
    finally:
        ssh.close()


def may_replace(theirs, ours):
    """Only for a script that is NOT one of ours (robot/versions): never replaced without a typed yes, it may be somebody's work."""
    print("\nThe robot's scripts are NOT the same as this PC's (versions/%s)." % current.VERSION)
    print("  on the robot: %s" % theirs)
    print("  on this PC  : %s" % ours)
    if looks_newer(theirs, ours):
        print("  WARNING: the robot's script looks NEWER than this PC's. Replacing it would remove features or fixes.")
    return input('Type "yes" to replace the robot\'s scripts with this PC\'s, or just press Enter to KEEP the robot\'s: ').strip().lower() == "yes"


def copy_scripts():
    """deploy.py does it: its checks, a backup, the upload and the verification. It never starts the program. Its steps are shown only when one fails."""
    r = subprocess.run([sys.executable, os.path.join(config.HERE, "deploy.py"), "--from", SCRIPTS_DIR], cwd=config.HERE, capture_output=True, text=True, errors="replace")
    if r.returncode != 0:
        print(r.stdout + r.stderr)
    return r.returncode == 0


def run():
    said = [None]

    def say(text):
        if text != said[0]:                      # once, not every few seconds
            print(text, flush=True)
            said[0] = text

    if not start_robot.pc_program_listening():
        say("Starting the dashboard ...")
        open_dashboard()
    else:
        print("A dashboard is already open. If the software was changed, close that window and start this again.")
    say("Turn on the tablet and the robot. Waiting ...")
    need = None                                  # None = not compared yet; False = nothing to copy; True = the person said yes
    while True:
        if need is False and connected(page_state()):
            break
        try:
            ask, close = connect_robot()
            try:
                mode = ask("robotmode").split(":")[-1].strip().upper()
                if mode in NOT_READY:
                    say(f"The robot is starting ({mode}). Waiting ...")
                elif need is not False:
                    if need is None:
                        differ = compare_scripts()
                        known = differ[2] if differ else ""
                        need = bool(differ and (known or may_replace(*differ[:2])))
                        if differ and not need:
                            print("Keeping the robot's scripts. Nothing was copied.")
                            if home_tag(differ[0]) != home_tag(differ[1]):
                                print("THE ARM STAYS BLOCKED: the robot's script has another HOME than this PC's files. Only STOP and open / close work.\n"
                                      "Start this again and type yes to use the arm.")
                    if need and ask("programState").upper().startswith("STOPPED"):
                        if not copy_scripts():
                            need = None
                            raise start_robot.Stop("the robot scripts were not copied (see the lines above)")
                        print("Copied script %s to the robot (it had %s): the old one is saved in robot\\backups, the copy is checked." % (current.VERSION, known or "another one"))
                        need = False
                    if need:
                        say("Press Stop on the tablet: script %s is then copied to the robot by itself." % current.VERSION)
                    else:
                        continue
                elif ask("is in remote control").lower() == "true":
                    start_robot.start(ask)
                    start_robot.wait_until(lambda: connected(page_state()), 60, "the robot to connect to the dashboard")
                    continue
                else:
                    say("On the tablet: switch the arm on, then press Play on test.urp. "
                        "If it is already playing, press Stop and then Play.")
            finally:
                close()
        except (start_robot.Stop, deploy.Stop) as e:
            input(f"NOT STARTED: {e}\nFix it, then press Enter to try again (or close this window). ")
            said[0] = None
        except OSError:
            say("No answer from the robot yet (is it on, and the network cable in?). Waiting ...")
        time.sleep(3)

    say("Connected.")
    if ((page_state() or {}).get("arm_move") or {}).get("dry_run"):
        say("NOTE: this dashboard is in dry run, the arm will not move. Close the dashboard window and start again.")
    webbrowser.open(URL)
    if DASHBOARD:
        print("\nKeep this window open while you work. CLOSING IT closes the dashboard. Do not close it while the arm moves.")
        DASHBOARD[0].wait()


def main():
    try:
        run()
    except KeyboardInterrupt:
        return 1
    except RuntimeError as e:                    # .env missing or incomplete
        print(f"NOT STARTED: {e}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
