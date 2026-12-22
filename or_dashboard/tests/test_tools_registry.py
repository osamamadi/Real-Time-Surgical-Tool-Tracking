"""One list of tools everywhere: the brain's tools.json, the /collect card plan and the detector's class names agree
(name, type number, YOLO class id, order). Kept from tray_brain/vision/tests/test_six_tools.py (2026-12-19 cleanup)."""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from or_dashboard import detector as D                       # noqa: E402
from or_dashboard.collect import plan as P                   # noqa: E402

BRAIN_TOOLS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "brain", "tools.json")


class ToolsRegistry(unittest.TestCase):
    def test_brain_collect_and_detector_agree(self):
        with open(BRAIN_TOOLS, encoding="utf-8") as f:
            tj = json.load(f)["tools"]
        self.assertEqual(list(P.ORDER), list(D.CLASSES))
        self.assertEqual({i: c for i, c in enumerate(D.CLASSES)}, D.EXPECTED_NAMES)
        for t in P.ORDER:
            self.assertEqual(tj[str(P.TYPES[t])]["name"], t, t)              # brain type number -> the same name
            self.assertEqual(P.TOOLS[t]["yolo"], P.TYPES[t] - 1, t)         # YOLO class id = type - 1
            self.assertEqual(D.EXPECTED_NAMES[P.TOOLS[t]["yolo"]], t, t)     # ... = the detector's class id


if __name__ == "__main__":
    unittest.main()
