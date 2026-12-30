"""The robot script version this PC works with: ONE place (or_dashboard/tray.py, finger_fit.py, arm_move.py, tracker_app.py read it).
TRACKER_SCRIPT=v12 in the environment runs the older tests, whose numbers belong to the old HOME."""
import os

VERSION = os.environ.get("TRACKER_SCRIPT") or "v15"
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "versions", VERSION)
SETUP = os.path.join(FOLDER, "setup.script")
