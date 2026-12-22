"""
deploy.py - put the current .script files on the robot so the next Play uses them.

    python deploy.py            upload and verify (the robot reads the files again at every Play)
    python deploy.py --check    only run the checks, change nothing on the robot
    python deploy.py --reload   also reload test.urp through the dashboard (needs Remote Control mode;
                                only useful to refresh what the tablet shows)
    python deploy.py --from versions/v9     take the four scripts from that folder instead of this one (a version
                                folder deploys and rolls back in ONE command: --from versions/v7)

It never starts the program: you press Play on the tablet yourself.
Uses only the Python standard library plus the ssh.exe that ships with Windows.
"""
import argparse
import datetime
import hashlib
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile

import config

SSH_TIMEOUT = 30
PC_IP_RE = re.compile(r'^\s*global\s+PC_IP\s*=\s*"([^"]*)"', re.M)
FILE_RE = re.compile(r"<file>([^<]*)</file>")


class Stop(Exception):
    """A step failed; the message says why and what to do."""


def step(n, text, status, detail=""):
    print(f"[{n}] {text:<34} {status}" + (f" - {detail}" if detail else ""), flush=True)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


# ---------------------------------------------------------------- dashboard (port 29999)
def dashboard(ip, *commands):
    """Send dashboard commands, return {command: reply}. Only status queries and 'load' are ever sent."""
    for c in commands:
        if c.split()[0].lower() in ("play", "brake", "power", "unlock", "restart", "shutdown", "close"):
            raise Stop(f"refusing to send dashboard command '{c}' - this tool never starts motion")
    out = {}
    try:
        with socket.create_connection((ip, config.DASH_PORT), timeout=5) as s:
            s.settimeout(20)
            f = s.makefile("rw", encoding="utf-8", newline="\n")
            f.readline()
            for c in commands:
                f.write(c + "\n")
                f.flush()
                out[c] = f.readline().strip()
    except OSError as e:
        raise Stop(f"cannot reach the robot dashboard at {ip}:{config.DASH_PORT} ({e}). "
                   "Is the robot on and the network cable in?")
    return out


# ---------------------------------------------------------------- ssh
class Ssh:
    """Runs commands on the robot through Windows' ssh.exe. The password is handed over through a
    helper that reads it from this process's environment, so it is never written to disk or shown."""

    def __init__(self, env):
        self.exe = shutil.which("ssh") or r"C:\Windows\System32\OpenSSH\ssh.exe"
        if not os.path.exists(self.exe):
            raise Stop("ssh.exe not found. Install 'OpenSSH Client' in Windows Settings > Optional features.")
        self.tmp = tempfile.mkdtemp(prefix="robot_deploy_")
        askpass = os.path.join(self.tmp, "askpass.cmd")
        with open(askpass, "w") as f:
            f.write("@echo off\necho %ROBOT_SSH_PASSWORD%\n")
        self.env = dict(os.environ, ROBOT_SSH_PASSWORD=env["ROBOT_SSH_PASSWORD"],
                        SSH_ASKPASS=askpass, SSH_ASKPASS_REQUIRE="force", DISPLAY="none")
        self.base = [
            self.exe, "-p", env["ROBOT_SSH_PORT"],
            "-o", "ConnectTimeout=8", "-o", "NumberOfPasswordPrompts=1",
            "-o", "PubkeyAuthentication=no", "-o", "PreferredAuthentications=password",
            "-o", "StrictHostKeyChecking=accept-new",
            # quoted because the Windows user folder may contain a space
            "-o", 'UserKnownHostsFile="' + os.path.join(config.HERE, "known_hosts").replace("\\", "/") + '"',
            "-o", "LogLevel=ERROR",
            f"{env['ROBOT_SSH_USER']}@{env['ROBOT_IP']}",
        ]

    def run(self, command, data=None, check=True):
        """Run one shell command on the robot. Returns (exit_code, stdout_bytes, stderr_text)."""
        feed = {"stdin": subprocess.DEVNULL} if data is None else {"input": data}
        try:
            p = subprocess.run(self.base + [command], env=self.env, timeout=SSH_TIMEOUT,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, **feed)
        except subprocess.TimeoutExpired:
            raise Stop(f"SSH did not answer within {SSH_TIMEOUT}s")
        err = p.stderr.decode(errors="replace").strip()
        if p.returncode == 255:
            if "Permission denied" in err:
                raise Stop("SSH login rejected - check ROBOT_SSH_USER / ROBOT_SSH_PASSWORD in .env")
            if "HOST IDENTIFICATION HAS CHANGED" in err or "Host key verification failed" in err:
                raise Stop("the robot's SSH identity changed since the first deploy (controller reinstalled or "
                           "a different device on this IP?). If that is expected, delete robot/known_hosts")
            raise Stop(f"SSH connection failed: {err or 'no details'}")
        if check and p.returncode != 0:
            raise Stop(f"robot command failed ({command}): {err or p.stdout.decode(errors='replace').strip()}")
        return p.returncode, p.stdout, err

    def close(self):
        shutil.rmtree(self.tmp, ignore_errors=True)


def q(path):
    return shlex.quote(path)


# ---------------------------------------------------------------- steps
def check_pc_ip(env, src=None):
    """setup.script, .env and this PC's real address must all agree, or the robot cannot call back."""
    with open(os.path.join(src or config.HERE, "setup.script"), encoding="utf-8") as f:
        m = PC_IP_RE.search(f.read())
    if not m:
        raise Stop('setup.script has no line like: global PC_IP = "x.x.x.x"')
    script_ip, env_ip = m.group(1), env["PC_IP"]
    # The address Windows would use to talk to the robot (no packet is sent by a UDP connect).
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect((env["ROBOT_IP"], 9))
            real_ip = s.getsockname()[0]
        except OSError as e:
            raise Stop(f"this PC has no network route to the robot ({e})")
    if script_ip != env_ip:
        raise Stop(f"setup.script says PC_IP={script_ip} but .env says PC_IP={env_ip}. Make them the same.")
    if real_ip != env_ip:
        raise Stop(f"this PC's address on the robot network is {real_ip}, but setup.script and .env say {env_ip}. "
                   "The robot would call the wrong address. Fix the PC's network setting or change PC_IP in both places.")
    return real_ip


def read_local_scripts(src=None):
    files = {}
    notes = []
    src = src or config.HERE
    for name in config.SCRIPTS:
        path = os.path.join(src, name)
        if not os.path.exists(path):
            raise Stop(f"{name} is missing from {src}")
        with open(path, "rb") as f:
            data = f.read()
        if b"\r" in data:                      # the robot is Linux; send Unix line endings
            data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
            notes.append(f"{name}: Windows line endings converted")
        if b"\t" in data:
            raise Stop(f"{name} contains a TAB character - URScript indentation must be spaces")
        if not data.endswith(b"\n"):
            data += b"\n"
        files[name] = data
    # URScript static check (balanced if/while/def ... end, colons, known functions): a syntax error stops Play
    # on the tablet, so it must stop the deploy here instead (18 Nov: two missing 'end's in setup.script v4).
    from urscript_check import check_text, defined_args, defined_names
    problems = []
    defs, thr, nargs = set(), set(), {}
    for data in files.values():                         # functions / threads of setup.script are called from the other files
        nargs.update(defined_args(data.decode("utf-8", "replace")))
        d, th = defined_names(data.decode("utf-8", "replace"))
        defs |= d
        thr |= th
    for name, data in files.items():
        problems += check_text(name, data.decode("utf-8", "replace"), defs, thr, nargs)
    if problems:
        raise Stop("URScript check failed:\n    " + "\n    ".join(problems))
    notes.append("URScript check OK")
    return files, notes


def check_robot_state(env):
    st = dashboard(env["ROBOT_IP"], "programState", "get loaded program", "isProgramSaved", "is in remote control")
    state = st["programState"]
    if not state.upper().startswith("STOPPED"):
        raise Stop(f"a program is running on the robot ({state}). Press Stop on the tablet, then deploy again.")
    return st


def backup(ssh, stamp):
    """Download the robot's current copies before touching anything."""
    folder = os.path.join(config.HERE, "backups", stamp)
    wanted = [config.PROGRAM]
    for name in config.SCRIPTS:
        wanted.append(f"{config.REMOTE_DIR}/{name}")
        wanted.append(f"/programs/usbdisk/{name}")      # where the program pointed before this tool existed
    saved = 0
    for remote in wanted:
        code, data, _ = ssh.run(f"cat {q(remote)}", check=False)
        if code != 0:
            continue                                     # not there (e.g. no USB stick) - nothing to back up
        _, out, _ = ssh.run(f"sha256sum {q(remote)}")
        if out.decode().split()[0] != sha256(data):
            raise Stop(f"backup of {remote} arrived damaged (checksum mismatch) - nothing was changed")
        local = os.path.join(folder, remote.strip("/").replace("/", "__"))
        os.makedirs(folder, exist_ok=True)
        with open(local, "wb") as f:
            f.write(data)
        saved += 1
    if saved == 0:
        raise Stop("could not download anything to back up, not even test.urp - nothing was changed")
    return folder, saved


def upload(ssh, files):
    ssh.run(f"mkdir -p {q(config.REMOTE_DIR)}")
    changed = 0
    for name, data in files.items():
        final = f"{config.REMOTE_DIR}/{name}"
        code, out, _ = ssh.run(f"sha256sum {q(final)}", check=False)
        if code == 0 and out.decode().split()[0] == sha256(data):
            continue                                     # robot already has exactly this file
        tmp = final + ".uploading"
        ssh.run(f"cat > {q(tmp)}", data=data)
        _, out, _ = ssh.run(f"sha256sum {q(tmp)}")
        if out.decode().split()[0] != sha256(data):
            ssh.run(f"rm -f {q(tmp)}", check=False)
            raise Stop(f"{name} arrived damaged (checksum mismatch); the old file on the robot was left in place")
        ssh.run(f"mv {q(tmp)} {q(final)}")              # swap in only after it is proven intact
        changed += 1
    return changed


def verify(ssh, files):
    paths = " ".join(q(f"{config.REMOTE_DIR}/{n}") for n in files)
    _, out, _ = ssh.run(f"sha256sum {paths}")
    remote = {os.path.basename(line.split(None, 1)[1].strip()): line.split()[0]
              for line in out.decode().splitlines() if line.strip()}
    bad = [n for n, data in files.items() if remote.get(n) != sha256(data)]
    if bad:
        raise Stop("checksum read back from the robot differs for: " + ", ".join(bad))


def program_paths(ssh):
    """Which files do the Script nodes in test.urp point at? (.urp is gzip-compressed XML)"""
    _, out, _ = ssh.run(f"gzip -dc {q(config.PROGRAM)}")
    return FILE_RE.findall(out.decode(errors="replace"))


ONE_TIME_HELP = f"""
    ONE-TIME SETUP ON THE TABLET (the program still points at the USB stick):
      1. Open test.urp, go to the Program tab.
      2. Tap each 'Script' node in the tree (setup, wait_cmd, collect, report).
         On the right: tap the file button (Edit / Open), browse to
         {config.REMOTE_DIR}/ and pick the file with the same name.
      3. Save the program (File > Save).
    Then run deploy.py again. After this the USB stick is not needed any more."""


def main():
    ap = argparse.ArgumentParser(description="Upload the .script files to the robot.")
    ap.add_argument("--check", action="store_true", help="run the checks only; change nothing on the robot")
    ap.add_argument("--from", dest="src", default=None, metavar="FOLDER",
                    help="folder with the four .script files (default: this folder), e.g. versions/v9 or versions/v7")
    ap.add_argument("--reload", action="store_true",
                    help="also reload test.urp through the dashboard (robot must be in Remote Control mode)")
    args = ap.parse_args()
    src = None
    if args.src:
        src = args.src if os.path.isabs(args.src) else (os.path.join(os.getcwd(), args.src) if os.path.isdir(os.path.join(os.getcwd(), args.src))
                                                         else os.path.join(config.HERE, args.src))
        src = os.path.abspath(src)
        if not os.path.isdir(src):
            print(f"--from: no such folder: {args.src}")
            return 1
        print(f"scripts taken from {src}")

    ssh = None
    n = 0
    label = "start"
    try:
        n, label = 1, "Read .env"
        try:
            env = config.load_env()
        except RuntimeError as e:
            raise Stop(str(e))
        step(n, label, "OK", f"robot {env['ROBOT_IP']}")

        n, label = 2, "PC address matches setup.script"
        step(n, label, "OK", check_pc_ip(env, src))

        n, label = 3, "Read local scripts"
        files, notes = read_local_scripts(src)
        step(n, label, "OK", "; ".join(notes) or f"{len(files)} files")

        n, label = 4, "Robot program is stopped"
        st = check_robot_state(env)
        step(n, label, "OK", st["programState"])

        n, label = 5, "SSH login"
        ssh = Ssh(env)
        ssh.run("true")
        step(n, label, "OK", f"{env['ROBOT_SSH_USER']}@{env['ROBOT_IP']}")

        if args.check:
            paths = program_paths(ssh)
            off = [p for p in paths if not p.startswith(config.REMOTE_DIR + "/")]
            step(6, "Program points at robot storage", "NO" if off else "OK", ", ".join(off))
            print("Checks only - nothing was changed on the robot.")
            return 0

        n, label = 6, "Backup robot's current files"
        folder, count = backup(ssh, datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
        step(n, label, "OK", f"{count} files -> {os.path.relpath(folder, config.HERE)}")

        n, label = 7, "Upload"
        changed = upload(ssh, files)
        step(n, label, "OK", f"{changed} changed, {len(files) - changed} already up to date")

        n, label = 8, "Verify checksums on robot"
        verify(ssh, files)
        step(n, label, "OK", f"{len(files)} files identical to this PC")

        n, label = 9, "Program points at robot storage"
        paths = program_paths(ssh)
        off = [p for p in paths if not p.startswith(config.REMOTE_DIR + "/")]
        if off:
            step(n, label, "ACTION NEEDED", ", ".join(off))
            print(ONE_TIME_HELP)
            return 2
        step(n, label, "OK", f"{len(paths)} Script nodes")

        if not args.reload:
            print("Done. Start the PC program (python -m or_dashboard), then press Play on the tablet.")
            return 0

        n, label = 10, "Reload test.urp"
        st = check_robot_state(env)                      # look again: someone may have pressed Play meanwhile
        if st["get loaded program"].split(":", 1)[-1].strip() == config.PROGRAM and \
                st["isProgramSaved"].lower().startswith("false"):
            raise Stop("test.urp has unsaved changes on the tablet; reloading would throw them away. "
                       "Save on the tablet, then deploy again (the upload itself is done).")
        reply = dashboard(env["ROBOT_IP"], f"load {config.PROGRAM}")[f"load {config.PROGRAM}"]
        if not reply.lower().startswith("loading program"):
            raise Stop(f"the robot refused to reload the program: '{reply}'. The files ARE uploaded and "
                       "the next Play will use them; --reload only works with the tablet in Remote Control mode.")
        step(n, label, "OK", reply)
        print("Done. Start the PC program (python -m or_dashboard), then press Play on the tablet.")
        return 0

    except Stop as e:
        step(n, label, "FAILED", str(e))
        return 1
    finally:
        if ssh:
            ssh.close()


if __name__ == "__main__":
    sys.exit(main())
