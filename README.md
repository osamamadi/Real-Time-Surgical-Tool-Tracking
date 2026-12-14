# Real-Time Surgical Tool Tracking

A UR3e robot arm with an OnRobot Eyes camera looks at an instrument tray, counts the tools and warns if one is
missing. A web dashboard shows the count to the OR team. It helps the manual count; it does not replace it.

**New here? Read [`docs/START_HERE.md`](docs/START_HERE.md) first.**

| Folder | What is in it |
|---|---|
| `or_dashboard/` | The web program (main screen, kit page, engineer page). Start: `python -m or_dashboard --source sim` |
| `vision_agent/` | Live vision agent: frames (images / webcam / video / RealSense D415) -> YOLO model -> annotated video + counts + log shown on the dashboard page `/vision`. Start: see `vision_agent/README.md` |
| `tray_brain/` | The "brain" (tracking, removal plan, learning), the tray simulator, and `vision/` (labelling + YOLO/SAM training tools) |
| `robot/` | Robot scripts (deployed = v4), `deploy.py`, SSH config. `versions/` = all script versions, `program_backup/` = the robot program `test.urp` |
| `model_test/` | Streamlit app to try the trained YOLO weights on pictures (`FirstWeightsTest/` holds the weights) |
| `data/tray_photos/` | 69 photos of the tray with tools |
| `docs/` | Hand-off notes (`START_HERE.md`, `HANDOFF.md`) |
| `archive/` | Old data kept after a reset (git-ignored) |
| `PHASE A/`, `PHASE B/` | Project reports and papers (git-ignored; PHASE A is its own repository) |

Run commands from this folder. Tests: `python -m unittest discover -s or_dashboard/tests -t .` and
`python -m unittest discover -s tray_brain/tests -t .`
