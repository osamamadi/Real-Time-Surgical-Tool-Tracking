"""Operating-room dashboard: shows the tray brain's count to the OR team.

    python -m or_dashboard --source sim

One process owns the robot link (port 50007), runs the brain, serves the web page and writes SQLite.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TRAY_BRAIN = os.path.join(REPO, "tray_brain")
DATA = os.path.join(HERE, "data")

if TRAY_BRAIN not in sys.path:          # the brain is used as it is, straight from its folder
    sys.path.insert(0, TRAY_BRAIN)
