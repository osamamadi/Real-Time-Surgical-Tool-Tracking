"""Is the RealSense camera there, which USB it is on, and does it stream?
    .venv\\Scripts\\python -m vision_agent.realsense_check

Prints name, serial, firmware, USB type and the colour / depth modes the camera supports; then starts it the same way
the agent does (RealSenseSource: picks the profiles for this USB type), reads frames for ~3 s and prints the real
frame rate and a depth reading. If the camera is busy it says which program probably holds it.
"""
import argparse
import subprocess
import sys
import time

import numpy as np

from .sources import add_realsense_args


def programs_that_may_hold_it():
    """Running programs that are known to open RealSense / webcams."""
    try:
        out = subprocess.run(["tasklist", "/fo", "csv", "/nh"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    names = {line.split('","')[0].strip('"') for line in out.splitlines() if line}
    watch = {"realsense-viewer.exe": "RealSense Viewer", "WindowsCamera.exe": "Windows Camera app",
             "Teams.exe": "Microsoft Teams", "ms-teams.exe": "Microsoft Teams", "Zoom.exe": "Zoom",
             "obs64.exe": "OBS"}
    return sorted({v for k, v in watch.items() if k in names})


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m vision_agent.realsense_check", description="Check the RealSense camera")
    add_realsense_args(ap)
    ap.add_argument("--seconds", type=float, default=3.0, help="how long to read frames (default 3)")
    args = ap.parse_args(argv)
    try:
        import pyrealsense2 as rs
    except ImportError:
        print("pyrealsense2 is not installed in this Python.  Run:  .venv\\Scripts\\python -m pip install pyrealsense2")
        return 2
    from .sources import RealSenseSource, SourceError, all_color_formats, list_profiles, mode_text
    print("pyrealsense2 %s (Python %d.%d)" % (getattr(rs, "__version__", "?"), *sys.version_info[:2]))
    devs = rs.context().query_devices()
    if devs.size() == 0:
        print("NO RealSense camera found.")
        print("  - Is the cable plugged in at both ends? Try another cable (some are charge-only) or another USB port.")
        print("  - Windows Device Manager should show 'Intel(R) RealSense(TM) Depth Camera 415' under Cameras / Imaging devices.")
        print("  - If it is not listed there at all, Windows does not see the camera: cable or port, not software.")
        return 1
    usb2 = False
    for d in devs:
        def info(i):
            return d.get_info(i) if d.supports(i) else "?"
        usb = info(rs.camera_info.usb_type_descriptor)
        usb2 = usb.startswith("2")
        print("Camera  : %s" % info(rs.camera_info.name))
        print("Serial  : %s" % info(rs.camera_info.serial_number))
        print("Firmware: %s   (recommended: %s)" % (info(rs.camera_info.firmware_version),
                                                    info(rs.camera_info.recommended_firmware_version)))
        print("USB     : %s" % usb)
        if usb2:
            print("  >>> USB 2.x: no 30 fps colour+depth here. The agent picks lower profiles by itself (e.g. 640x480@15).")
            print("      A USB 3 port with the original USB 3 cable would be better.")
        for fmt, modes in sorted(all_color_formats(rs, d).items()):
            print("Colour %-6s: %s" % (fmt, ", ".join(mode_text(m) for m in sorted(modes, reverse=True))))
        color, depth = list_profiles(rs, d)
        print("Depth  z16   : %s" % ", ".join(mode_text(m) for m in sorted(depth, reverse=True)))
        print("Usable colour formats for the model (any of bgr8/rgb8/bgra8/rgba8/yuyv, converted to BGR): %s"
              % (", ".join(sorted({f for fs in color.values() for f in fs})) or "NONE"))

    src = RealSenseSource(say=None, mode=args.rs_mode, fw_keepalive=args.fw_log_keepalive,
                          fps=args.rs_fps)
    try:
        src.open()
    except SourceError as e:
        print("Could not start streaming: %s" % e)
        holders = programs_that_may_hold_it()
        if holders:
            print("  Running now and possibly holding the camera: %s" % ", ".join(holders))
        return 1
    try:
        for line in src.info_lines:
            print(line)
        n, t0, depths, last = 0, None, [], None
        end = time.time() + args.seconds
        while time.time() < end:
            f = src.read()
            if f is None:
                continue
            n += 1
            t0 = t0 or time.time()
            last = f
            if f.depth_m is not None:
                h, w = f.depth_m.shape
                centre = f.depth_m[h // 2 - 20:h // 2 + 20, w // 2 - 20:w // 2 + 20]
                ok = centre[centre > 0]
                if ok.size:
                    depths.append(float(np.median(ok)))
        if last is None:
            print("The camera started but delivered no picture in %.0f s." % args.seconds)
            return 1
        cam = last.extra
        print("Streaming OK: picture %dx%d, camera %.1f fps (dropped %d while idle), we read %d frames in %.0f s"
              % (last.image.shape[1], last.image.shape[0], cam["camera_fps"], cam["dropped"], n, args.seconds))
        if not src.has_depth:
            print("Depth: not streamed in this mode (colour only)")
        elif depths:
            print("Depth at the picture centre: median %.0f mm (min %.0f, max %.0f, from %d frames) - hold a flat thing at a known "
                  "distance to check it" % (np.median(depths) * 1000, min(depths) * 1000, max(depths) * 1000, len(depths)))
        else:
            print("Depth at the centre: no reading (too close < ~300 mm, too far, or a shiny / black surface)")
    finally:
        src.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
