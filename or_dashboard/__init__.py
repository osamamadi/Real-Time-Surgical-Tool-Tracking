"""The app: the main page (/), /collect and the /usb camera check, on the RealSense D415 of this PC.

    .venv\\Scripts\\python -m or_dashboard            (see README.md)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
from .paths import APP_DATA as DATA                       # noqa: E402  (run-time files: logs, thresholds)
