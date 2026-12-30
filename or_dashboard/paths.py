"""Every folder and file the app reads or writes outside its code, in ONE place.

    MODELS_DIR       models/<version>/*.pt (the page's model menu lists them as "v2/surgical_v2_best.pt")
    DEFAULT_WEIGHTS  the model at start: v3 (v2 stays in the menu as the fallback)
    RAW_USB          the USB-camera dataset /collect writes and the replay / tools read (colour + depth + intrinsics per shot)
    CROP_JSON        the tray area drawn on /collect (inside RAW_USB)
    COLLECT_OVERLAP  /collect "Overlap" mode: <day>/scene_<nnn>_shot_<k>/ (colour, depth, JSON, model pre-labels)
    PROFILES         step-0 tool profiles of /collect
    OLD_EYES         the old Eyes-camera pictures (read by nothing; only for the README)
    APP_DATA         run-time files of the app: logs, thresholds.json, the camera -> robot calibration
    REPORTS          output of the tools (batch_detect, analyze_batch, pose_study)
"""
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

MODELS_DIR = os.path.join(REPO, "models")
DEFAULT_WEIGHTS = "v3/surgical_v3_overlap_winner.pt"

DATA_DIR = os.path.join(REPO, "data")             # git-ignored (data/README.md says what is where)
RAW_USB = os.path.join(DATA_DIR, "raw_usb")
CROP_JSON = os.path.join(RAW_USB, "crop.json")
COLLECT_OVERLAP = os.path.join(DATA_DIR, "collect_overlap")
COLLECT_TRAY = os.path.join(DATA_DIR, "collect_tray")         # /collect "Tray" mode: the same files, seen from TRAY
PROFILES = os.path.join(DATA_DIR, "tool_profiles_usb.json")
OLD_EYES = os.path.join(DATA_DIR, "old_eyes")
APP_DATA = os.path.join(DATA_DIR, "app")
CALIB_DIR = os.path.join(DATA_DIR, "calib")       # camera -> robot calibration files
if os.environ.get("TRACKER_SCRIPT") == "v12":                  # the older tests: script v12 and the calibration files that belong to it
    CALIB_DIR = os.path.join(CALIB_DIR, "backup_old_home")
CAPTURE_POSE = os.path.join(CALIB_DIR, "capture_pose.json")   # joints of the wrist camera's capture pose
REPORTS = os.path.join(DATA_DIR, "reports")
