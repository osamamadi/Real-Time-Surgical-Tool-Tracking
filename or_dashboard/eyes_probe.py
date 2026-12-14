"""Read-only look at the Eyes image server: can it give the picture WITHOUT Eyes' drawing? (standard library only)

    python -m or_dashboard.eyes_probe

Runs ONLY when the robot program is STOPPED (asked read-only on the robot's status port 29999: robotmode,
programState). Then only GETs on the image server already used by the dashboard, http://192.168.1.1:4444/, with
variants of its query string. No other path, no other port (other Eyes URLs can ACT, see docs/START_HERE.md).
Nothing is sent to the robot or changed on the camera. Prints, per URL: HTTP status, server / content-type headers,
size, picture size, and whether it is Eyes' fixed "no image" placeholder.
Note (18 Nov): with the program stopped the server only has the placeholder; a real frame exists ~1 s after a
LOCATE. So this tells what the server accepts and returns, not yet whether a variant is drawing-free.
"""
import hashlib
import socket
import struct
import sys
import urllib.error
import urllib.request

from .camera import PLACEHOLDERS

EYES = "http://192.168.1.1:4444/"
ROBOT, DASH = "192.168.1.2", 29999
VARIANTS = ["?multipart=0&h=480", "?multipart=0", "?multipart=0&h=720", "?multipart=0&h=1080",
            "?multipart=0&h=480&overlay=0", "?multipart=0&h=480&raw=1", "?multipart=0&h=480&draw=0"]
NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def program_stopped():
    with socket.create_connection((ROBOT, DASH), timeout=3) as s:
        f = s.makefile("rw", encoding="utf-8", newline="\n")
        f.readline()
        st = {}
        for q in ("robotmode", "programState"):
            f.write(q + "\n")
            f.flush()
            st[q] = f.readline().strip()
    return "STOPPED" in st["programState"].upper(), st


def jpeg_size(data):
    i = 2
    while i < len(data) - 9:
        if data[i] != 0xFF:
            i += 1
            continue
        m = data[i + 1]
        if m in (0xC0, 0xC1, 0xC2):
            h, w = struct.unpack(">HH", data[i + 5:i + 9])
            return w, h
        i += 2 + struct.unpack(">H", data[i + 2:i + 4])[0]
    return None


def main():
    try:
        ok, st = program_stopped()
    except OSError as e:
        print("Robot status port not reachable (%s). Connect to the robot network first." % e)
        return 2
    print("robot: %s" % st)
    if not ok:
        print("The robot program is not STOPPED: nothing done. Press Stop on the tablet and run again.")
        return 1
    for v in VARIANTS:
        url = EYES + v
        try:
            with NO_PROXY.open(url, timeout=3) as r:
                data = r.read(4 * 1024 * 1024)
                hdr = {k: r.headers.get(k) for k in ("Server", "Content-Type")}
                code = r.status
        except urllib.error.HTTPError as e:
            print("%-48s HTTP %s" % (url, e.code))
            continue
        except (OSError, ValueError) as e:
            print("%-48s failed: %s" % (url, e))
            continue
        sha = hashlib.sha1(data).hexdigest()
        print("%-48s HTTP %s %s %d bytes, %s, %s" % (url, code, hdr, len(data),
              "%dx%d" % jpeg_size(data) if data[:2] == b"\xff\xd8" and jpeg_size(data) else "not a JPEG",
              "PLACEHOLDER" if sha in PLACEHOLDERS else "sha1 " + sha[:12]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
