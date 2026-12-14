"""Shared settings for deploy.py (and or_dashboard, which reads ROBOT_IP). Secrets and IPs come from .env (never committed)."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ENV_PATH = os.path.join(HERE, ".env")

# Not secrets, so they live here rather than in .env
SCRIPTS = ("setup.script", "wait_cmd.script", "collect.script", "report.script")
REMOTE_DIR = "/programs/surgical_tracking"   # robot's internal storage (not the USB stick)
PROGRAM = "/programs/test.urp"
DASH_PORT = 29999
LISTEN_PORT = 50007

REQUIRED = ("ROBOT_IP", "ROBOT_SSH_USER", "ROBOT_SSH_PASSWORD", "ROBOT_SSH_PORT", "PC_IP")


def load_env(required=REQUIRED):
    """Read KEY=VALUE lines from .env. Raises RuntimeError with a plain message if something is missing."""
    if not os.path.exists(ENV_PATH):
        raise RuntimeError(f"{ENV_PATH} not found - copy .env.example to .env and fill it in")
    env = {}
    with open(ENV_PATH, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                key, value = line.split("=", 1)
                env[key.strip()] = value.strip()
    missing = [k for k in required if not env.get(k)]
    if missing:
        raise RuntimeError(".env is missing a value for: " + ", ".join(missing))
    return env
