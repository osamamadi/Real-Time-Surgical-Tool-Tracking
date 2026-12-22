"""Camera keepalive helper. Runs as its OWN PROCESS, started by RealSenseSource (do not run it by hand, except to test):

    .venv\\Scripts\\python -m or_dashboard.camera.rs_keepalive --serial 243622062444

WHY: on this lab's weak USB-2 link the D415 delivers NO frames unless the control channel is kept busy (found 2026-12-10:
RealSense Viewer streams only with "Enable Firmware Logs" on). Measured here: one poll every 30 ms .. 1 s -> 0 frames;
continuous traffic (draining the firmware log, or asking the device time in a loop) -> frames flow.
WHY A SEPARATE PROCESS: those calls block ~30 ms each and pyrealsense2 does not release Python's GIL during them, so as a
thread in the agent they slowed the model ~7x (119 ms -> 814 ms per picture). In their own process they cost the agent nothing.
A second process may talk to the camera's control channel while the agent streams (measured: works).

Protocol (stdout, one line each):  "ready <method>" | "fail <reason>" | "stats <polls> <messages> <errors> <last error>" every ~1 s.
It exits by itself when its stdin closes (= the agent ended, even if it crashed).
"""
import argparse
import os
import sys
import threading
import time


def pick_poller(dev, method="log"):
    """-> (text, step).  step() does one control-channel call and returns True if a firmware log message was read.
    method "log": drain the firmware log (what RealSense Viewer's "Enable Firmware Logs" does); when nothing is queued
    it asks the device time instead, so the channel is never idle.  "time": only the device-time call.
    Raises RuntimeError if nothing works."""
    problems = []
    if method == "log":
        try:
            fl = dev.as_firmware_logger()
            msg = fl.create_message()
            fl.get_firmware_log(msg)                                  # does it work on this camera?

            def step():
                if fl.get_firmware_log(msg):
                    return True
                dev.get_device_time_ms()                              # queue empty: keep the channel busy anyway
                return False
            return "firmware log drain + device-time filler", step
        except Exception as e:                                        # noqa: BLE001 - any driver problem -> next method
            problems.append("firmware logger: %s" % (str(e).splitlines() or [type(e).__name__])[0][:80])
    try:
        dev.get_device_time_ms()
        return "device-time query only%s" % ((" (%s)" % problems[0]) if problems else ""), (lambda: dev.get_device_time_ms() and False)
    except Exception as e:                                            # noqa: BLE001
        problems.append("device time: %s" % (str(e).splitlines() or [type(e).__name__])[0][:80])
    raise RuntimeError("; ".join(problems))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", default=None)
    ap.add_argument("--method", choices=("log", "time"), default="log")
    a = ap.parse_args(argv)
    try:
        import pyrealsense2 as rs
        devs = rs.context().query_devices()
        dev = next((d for d in devs if not a.serial or d.get_info(rs.camera_info.serial_number) == a.serial), None)
        if dev is None:
            print("fail camera not found", flush=True)
            return 1
        text, step = pick_poller(dev, a.method)
    except Exception as e:                                            # noqa: BLE001
        print("fail %s" % (str(e).splitlines() or [type(e).__name__])[0][:120], flush=True)
        return 1
    print("ready " + text, flush=True)

    def watch_parent():
        try:
            sys.stdin.read()                                          # returns at EOF: the agent is gone
        finally:
            os._exit(0)
    threading.Thread(target=watch_parent, daemon=True).start()

    poll_loop(step, lambda line: print(line, flush=True))


def poll_loop(step, emit, stop=lambda: False, every=1.0, pause=0.2):
    """Call step() again and again; a failing call is counted and the loop goes on. emit("stats <polls> <messages> <errors>
    <last error>") about every `every` s. Returns (polls, messages, errors, last error) when stop() says so (tests only:
    the real helper runs until its stdin closes)."""
    polls = msgs = errors = 0
    last_error, t_print = "", time.time()
    while not stop():
        try:
            polls += 1
            if step():
                msgs += 1
        except Exception as e:                                        # noqa: BLE001 - keep going, report in the stats
            errors += 1
            last_error = (str(e).splitlines() or [type(e).__name__])[0][:80]
            time.sleep(pause)
        if time.time() - t_print >= every:
            t_print = time.time()
            emit("stats %d %d %d %s" % (polls, msgs, errors, last_error))
    return polls, msgs, errors, last_error


if __name__ == "__main__":
    sys.exit(main())
