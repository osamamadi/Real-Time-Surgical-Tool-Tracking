"""
tracker_app.py - one double-click: start the dashboard (LIVE), wait for the robot, open the page.

    python tracker_app.py    (START.bat and "Surgical Tool Tracker.bat" on the desktop run this)

Turn the robot on whenever you like: this waits. With the tablet in Remote Control it also powers the arm on, releases
the brakes and presses Play (start_robot.py). In Local mode it asks you to press Play and waits.
After a problem it never tries again by itself: it waits for you to press Enter.
"""
import json
import os
import socket
import subprocess
import sys
import time
import urllib.request
import webbrowser

import config
import deploy
import start_robot

URL = "http://127.0.0.1:8080/"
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


def open_dashboard():
    """In its own window, which stays open so its messages can be read. LIVE: the page can move the arm."""
    subprocess.Popen(["cmd", "/k", sys.executable, "-m", "or_dashboard", "--live"], cwd=REPO, creationflags=subprocess.CREATE_NEW_CONSOLE)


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


SCRIPTS_DIR = os.path.join(config.HERE, "versions", "v9")


def robot_needs_scripts():
    """True when the robot's copy of any script differs from the one on this PC."""
    env = config.load_env()
    files, _notes = deploy.read_local_scripts(SCRIPTS_DIR)
    ssh = deploy.Ssh(env)
    try:
        for name, data in files.items():
            code, out, _err = ssh.run("sha256sum " + deploy.q(config.REMOTE_DIR + "/" + name), check=False)
            if code != 0 or out.decode().split()[0] != deploy.sha256(data):
                return True
    finally:
        ssh.close()
    return False


def copy_scripts():
    """deploy.py does it: its checks, a backup, the upload and the verification. It never starts the program."""
    return subprocess.run([sys.executable, os.path.join(config.HERE, "deploy.py"), "--from", SCRIPTS_DIR], cwd=config.HERE).returncode == 0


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
    need = None                                  # None = not compared yet; False = the robot has these scripts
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
                        need = robot_needs_scripts()
                    if need and ask("programState").upper().startswith("STOPPED"):
                        say("Copying the new robot scripts to the robot ...")
                        if not copy_scripts():
                            need = None
                            raise start_robot.Stop("the robot scripts were not copied (see the lines above)")
                        need = False
                    if need:
                        say("There are new robot scripts. Press Stop on the tablet and I will copy them.")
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
