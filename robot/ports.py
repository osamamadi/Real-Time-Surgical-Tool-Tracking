"""ports.py - listen on a port that only ONE program may hold (the robot link, 50007), with a clear message.

Windows: SO_EXCLUSIVEADDRUSE, so a second program cannot silently share the port. If the port is taken, the
bind fails with WinError 10048 (in use) or 10013 (held exclusively by another program). Both mean the same thing
for the person at the screen: another program holds it. netstat tells which one.
"""
import errno
import socket
import subprocess


class PortBusy(OSError):
    pass


def exclusive_bind(sock):
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    else:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)


def pid_on_port(port):
    """PID of the program listening on TCP `port` (netstat -ano), or None."""
    try:
        res = subprocess.run(["netstat", "-ano", "-p", "TCP"], capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.SubprocessError):
        return None
    for line in res.stdout.splitlines():
        p = line.split()
        if len(p) >= 5 and p[0].upper() == "TCP" and p[1].rsplit(":", 1)[-1] == str(port) \
                and p[3].upper() == "LISTENING" and p[4].isdigit():
            return int(p[4])
    return None


def process_name(pid):
    try:
        res = subprocess.run(["tasklist", "/FI", "PID eq %d" % pid, "/FO", "CSV", "/NH"],
                             capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.SubprocessError):
        return None
    line = res.stdout.strip().splitlines()[0] if res.stdout.strip() else ""
    return line.split('","')[0].strip('"') if line.startswith('"') else None


def busy_message(port):
    pid = pid_on_port(port)
    who = "PID %d%s" % (pid, (", " + process_name(pid)) if process_name(pid) else "") if pid else "PID unknown"
    return "Port %d busy - another program (%s) holds it. Close it." % (port, who)


def is_busy_error(e):
    return getattr(e, "winerror", None) in (10013, 10048) or e.errno in (errno.EADDRINUSE, errno.EACCES)


def listen(port, host="0.0.0.0", backlog=1):
    """A listening socket on `port`, or PortBusy with the message above."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    exclusive_bind(srv)
    try:
        srv.bind((host, port))
    except OSError as e:
        srv.close()
        if is_busy_error(e):
            raise PortBusy(busy_message(port)) from e
        raise
    srv.listen(backlog)
    return srv
