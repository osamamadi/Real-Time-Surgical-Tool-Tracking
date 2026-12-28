"""
start_robot.py - start the robot from this PC instead of the tablet: power on, brake release, load test.urp, Play.

    python start_robot.py

Needs the tablet switched to Remote Control (top right corner). The dashboard (python -m or_dashboard) must be
starting or running: this waits for it before pressing Play, because the robot connects to it at Play.
Releasing the brakes moves the joints very slightly and Play may activate the gripper (the fingers move).
It never clears a protective stop or an emergency stop: do that by hand, after looking at the robot.
"""
import socket
import sys
import time

import config

PC_PORT = 50007                  # the dashboard listens here for the robot


class Stop(Exception):
    pass


def pc_program_listening(port=PC_PORT):
    """True when something on this PC holds the port. Binding (not connecting): a connection would look like the robot."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            s.bind(("0.0.0.0", port))
        except OSError:
            return True
    return False


def wait_until(test, seconds, what):
    end = time.monotonic() + seconds
    while not test():
        if time.monotonic() > end:
            raise Stop(f"gave up waiting for {what}")
        time.sleep(0.5)


def start(ask, listening=pc_program_listening, wait=wait_until):
    """ask(command) -> the dashboard server's reply line."""
    def has(command, word):
        return word in ask(command).upper()

    if ask("is in remote control").strip().lower() != "true":
        raise Stop("the robot is in Local mode. On the tablet, top right corner: switch Local to Remote Control")
    safety = ask("safetystatus").split(":")[-1].strip().upper()
    if safety not in ("NORMAL", "REDUCED"):
        raise Stop(f"safety status is {safety}. Look at the robot and clear it on the tablet first")
    print("Waiting for the dashboard on this PC ...")
    wait(listening, 90, "the dashboard (python -m or_dashboard)")
    if ask("programState").upper().startswith("PLAYING"):
        print("Restarting the running program, so that it connects to this dashboard ...")
        ask("stop")                                      # it connects only at Play: a restarted dashboard would never see it
        wait(lambda: ask("programState").upper().startswith("STOPPED"), 20, "the program to stop")

    mode = ask("robotmode").split(":")[-1].strip().upper()
    if mode != "RUNNING":
        if mode != "IDLE":
            print("Powering on ...")
            ask("power on")
            wait(lambda: has("robotmode", "IDLE") or has("robotmode", "RUNNING"), 60, "power on")
        print("Releasing the brakes ...")
        ask("brake release")
        wait(lambda: has("robotmode", "RUNNING"), 60, "brake release")

    loaded = ask("get loaded program")
    if loaded.split(":", 1)[-1].strip() == config.PROGRAM and ask("isProgramSaved").lower().startswith("false"):
        raise Stop("test.urp has unsaved changes on the tablet. Save it there first")
    reply = ask(f"load {config.PROGRAM}")                # reads the file again, so changes made from this PC count
    if not reply.lower().startswith("loading program"):
        raise Stop(f"the robot did not load the program: {reply}")
    reply = ask("play")
    if not reply.lower().startswith("starting program"):
        raise Stop(f"the robot did not start the program: {reply}")
    wait(lambda: ask("programState").upper().startswith("PLAYING"), 20, "the program to play")
    print("The robot program is playing.")


def main():
    try:
        ip = config.load_env()["ROBOT_IP"]
        with socket.create_connection((ip, config.DASH_PORT), timeout=5) as s:
            s.settimeout(20)
            f = s.makefile("rw", encoding="utf-8", newline="\n")
            f.readline()                                 # the greeting

            def ask(command):
                f.write(command + "\n")
                f.flush()
                return f.readline().strip()

            start(ask)
    except (Stop, RuntimeError, OSError) as e:
        print(f"NOT STARTED: {e}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
