"""Shared settings and helpers for the vision scripts (local and Colab use the same file).

The token lives in config.py (git-ignored). Everything here is safe to commit.
"""
import json
import os
import platform

from config import HF_TOKEN, HF_USER, SAM3_REPO  # noqa: F401  (re-exported for the other scripts)

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(HERE, "models", "sam3")
DATASET_DIR = os.path.join(HERE, "dataset")
RAW_DIR = os.path.join(DATASET_DIR, "raw")
EXEMPLAR_DIR = os.path.join(HERE, "exemplars")

# Class ids follow the Eyes camera types in tools.json (type 1 = stick, 2 = scissors, 3 = round box, 4 = scissors_large,
# 5 = scissors_small, 6 = tweezers, 7 = gauze_ball, 8 = dressing_pack, 9 = sterile_wrap_blue), YOLO class = type - 1.
# Tools 4-9 (added Dec 2026): the prompts and min scores are FIRST GUESSES, not yet probed on real pictures: tune them with
# sam_test.py on the step-0 pictures (every tool alone, clean) before trusting auto-accept. The three ring tools are one SAM
# "family": SAM sees them all as "scissors"; which one it is comes from the CARD (each card has at most one of each) and
# the size measured in step 0 (family.py). scissors_large is really a sponge forceps with rings. Prompts and minimum scores from a probe on real Eyes pictures (23 Nov, bf16, 672):
# "metal stick" 0.30 on the stick; "scissors" 0.95 on the scissors, 0.68 on its rings when the box hides
# the rest, but 0.53-0.56 on a stick (so >= 0.6);
# "circle" 0.90 on the round box ("round box", "box", "lid" found nothing).
TOOLS = {
    "stick":     {"type": 1, "yolo": 0, "prompts": ["metal stick"], "min_score": 0.2, "kind": "straight"},
    "scissors":  {"type": 2, "yolo": 1, "prompts": ["scissors"], "min_score": 0.6, "kind": "ring_handle"},
    "round box": {"type": 3, "yolo": 2, "prompts": ["circle"], "min_score": 0.5, "kind": "round"},
    "scissors_large":    {"type": 4, "yolo": 3, "prompts": [], "min_score": 0.6, "kind": "ring_handle", "family": "scissors"},
    "scissors_small":    {"type": 5, "yolo": 4, "prompts": [], "min_score": 0.6, "kind": "ring_handle", "family": "scissors"},
    "tweezers":          {"type": 6, "yolo": 5, "prompts": ["tweezers"], "min_score": 0.4, "kind": "straight"},
    "gauze_ball":        {"type": 7, "yolo": 6, "prompts": ["gauze ball"], "min_score": 0.4, "kind": "round"},
    "dressing_pack":     {"type": 8, "yolo": 7, "prompts": ["gauze pack"], "min_score": 0.4, "kind": "straight"},
    "sterile_wrap_blue": {"type": 9, "yolo": 8, "prompts": ["blue cloth"], "min_score": 0.4, "kind": "straight"},
}
# the ring tools: SAM finds them with the prompt of "scissors"; family.py gives each its own class from the card
FAMILY = {"scissors": [k for k, v in TOOLS.items() if k == "scissors" or v.get("family") == "scissors"]}
TYPE_TO_TOOL = {v["type"]: k for k, v in TOOLS.items()}
YOLO_NAMES = [k for k, _ in sorted(TOOLS.items(), key=lambda kv: kv[1]["yolo"])]

SCENES = {"a": "apart", "t": "touching", "o": "overlap"}

# OnRobot Eyes picture: real frame only ~1 s right after a LOCATE (see or_dashboard/camera.py). Never during one.
EYES_URL = "http://192.168.1.1:4444/?multipart=0&h=480"

# SAM 3 in F32 is ~3.5 GB of weights; with activations at 1008 px plan for ~6 GB free RAM.
SAM3_MIN_FREE_GB = 6.0


def free_ram_gb():
    """Free physical RAM in GB (Windows / Linux), or None if unknown. Standard library only."""
    try:
        if platform.system() == "Windows":
            import ctypes

            class MS(ctypes.Structure):
                _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong),
                            ("ullTotalPhys", ctypes.c_ulonglong), ("ullAvailPhys", ctypes.c_ulonglong),
                            ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                            ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong),
                            ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]
            m = MS()
            m.dwLength = ctypes.sizeof(MS)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
            return m.ullAvailPhys / 1024 ** 3
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024 ** 2
    except Exception:
        return None
    return None


def process_ram_gb():
    """(current, peak) memory of THIS process in GB (Windows working set / Linux RSS), or (None, None)."""
    try:
        if platform.system() == "Windows":
            import ctypes
            from ctypes import wintypes

            class PMC(ctypes.Structure):
                _fields_ = [("cb", wintypes.DWORD), ("PageFaultCount", wintypes.DWORD),
                            ("PeakWorkingSetSize", ctypes.c_size_t), ("WorkingSetSize", ctypes.c_size_t),
                            ("QuotaPeakPagedPoolUsage", ctypes.c_size_t), ("QuotaPagedPoolUsage", ctypes.c_size_t),
                            ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t), ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                            ("PagefileUsage", ctypes.c_size_t), ("PeakPagefileUsage", ctypes.c_size_t)]
            c = PMC()
            c.cb = ctypes.sizeof(PMC)
            k32 = ctypes.WinDLL("kernel32")
            k32.GetCurrentProcess.restype = wintypes.HANDLE              # a 64-bit pseudo handle: no int truncation
            k32.K32GetProcessMemoryInfo.argtypes = [wintypes.HANDLE, ctypes.POINTER(PMC), wintypes.DWORD]
            if not k32.K32GetProcessMemoryInfo(k32.GetCurrentProcess(), ctypes.byref(c), c.cb):
                return None, None
            return c.WorkingSetSize / 1024 ** 3, c.PeakWorkingSetSize / 1024 ** 3
        import resource
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024 ** 2
        with open("/proc/self/statm") as f:
            cur = int(f.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1024 ** 3
        return cur, peak
    except Exception:
        return None, None


def load_json(path, default=None):
    if not os.path.exists(path):
        return default
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def save_json(path, data):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    os.replace(tmp, path)


def list_images(folder):
    """All pictures under folder (recursive), sorted. Overlays (sam_test) and masks (eyes_clean --debug) are skipped;
    *_clean.jpg copies (TRUE clean: robot SNAP / clean URL) are kept, sam_test labels them once for the pair;
    *_inpaint.jpg previews are never used."""
    out = []
    for root, _, files in os.walk(folder):
        for n in files:
            if n.lower().endswith((".jpg", ".jpeg", ".png")) and \
                    not n.endswith(("_overlay.jpg", "_mask.png", "_inpaint.jpg")):     # inpaint: preview only
                out.append(os.path.join(root, n))
    return sorted(out)
