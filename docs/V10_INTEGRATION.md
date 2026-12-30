# v10 integration (feat/v10-integration)

One version of: any-pose camera + fixed-pose workflow (`0da35ec`), orientation (`feat/orientation` 115dd6c), scissors grasp
(`feat/scissors` fe44d56). Nothing was deployed; no real robot was contacted; calibration files were not changed by this work.

**Defaults:** dry run (`--live` to move), fixed capture pose (`--any-pose` is experimental), `ROTATE_OK = False`, no `orientation.json`,
`TCP_ERR_X/Y = 0`, jaw axis not verified.

## Pipeline

```
 D415 (wrist) ──frames──┐                 robot ──RTDE (read only)── joints, speeds, TCP, TCP offset
                        ▼                                    │
                 StillGate: still 300 ms AND at HOME (fixed mode) ◄┘      frame.flange, frame.q
                        ▼
        detector (training crop) ──masks──► click on a tool
                        ▼                    T = flange @ T_flange_cam   (the ONE transform)
   grasp point: ring tools grasp_point.py │ others grasp.py  ◄── tool axis on the table (grasp_orientation.py)
                        ▼
   turn (only if orientation.json rotate AND jaw axis verified) + destination (destinations.json) + final angle
                        ▼
   checks BEFORE anything moves: mask not cut off · work box · reach map · wrist path from live joints (pick AND put-down)
                        ▼  countdown (STOP cancels)
   cycle.py:  PICK → HOME → tool gone from the table? → PLACEAT → HOME → tool at the destination?
                        ▼  robot_link (only allowed commands)          STOP channel + heartbeat
                  URScript v9: its own checks, force guard, ROTATE_OK
```

## Turning it on

`data/calib/grasp.json` `{"jaw_axis": "x", "jaw_axis_verified": true}` (only after checking the real fingers), `data/calib/orientation.json`
`{"rotate": true}`, and `ROTATE_OK = True` in `setup.script` + deploy. All three are needed.
`data/calib/destinations.json` (without it: pick, go HOME, then click where to put it):

```json
{"tweezers": [{"x_mm": -230, "y_mm": 215, "axis_deg": 90}], "scissors_small": [{"x_mm": -340, "y_mm": 90, "axis_deg": 90}]}
```
`x, y` = where the grasp point goes; `axis_deg` = how the tool should lie (base frame; ring tools: ring end → tip). The numbers above
are examples from the fake lab, not measured spots.

## Lab steps (hand on the e-stop, speed slider 10–25 %, one step at a time)

1. Stop any dashboard. From `robot/`: `..\.venv\Scripts\python deploy.py --from versions/v9` (script version ends `-put-rot-dz1`).
2. Start the dashboard **without** `--live`. Press Play. At HOME click each tool: check the point, jaw line, fingertips.
3. Jaw axis: at HOME, compare the drawn jaw line with the real fingers. Write `grasp.json`.
4. Accuracy: restart with `--live`; click an empty spot (the arm moves above it) and check the fingertips are over it. Home.
5. **Watch wrist 3 and the camera cable at the first HOME**: it now always returns to the capture turn and may rotate a full circle.
6. Force guard: pick a foam block, grasp height 10 → it must stop on contact.
7. One tool, no destination: pick → HOME → click a spot. Then add one destination and run one full cycle.
8. Before any rotation: measure the TCP error (docs/ORIENTATION.md B), turn wrist 3 by hand between 0° and 350° and watch the cable,
   then set `ROTATE_OK`, verify the jaw axis, and try one turn at low speed (note how fast the turn on the spot really is).

## Review findings

| Finding | Status |
|---|---|
| 1 one live transform (R1) | Fixed |
| 2 live joints, stale pose refused (R2) | Fixed |
| 3 URScript argument counts | Fixed (checker now enforces it at deploy) |
| 4 PLACEAT after a turned pick | Fixed (keeps or sets the angle; path checked on PC and robot) |
| 5 no turn without a verified jaw axis (R11) | Fixed |
| 6 cut-off masks refused (R6) | Fixed (picture and training-crop edge, all classes) |
| 7 one long axis (R3) | Fixed (refused if the two measurements differ by > 5°) |
| 8 rotation path sampling / speed units | Partly: legs ≤ 90°; manual confirms `interpolate_pose` is geodetic; `movel` speed for a pure turn is **measure in lab** |
| 9 HOME wrist-3 | Fixed |
| 10 version check for turned commands | Fixed |
| R4 one overlay · R5 final line checked · R7 rings · R8 stable point · R12 mm clearance · tilt limit from the script | Fixed |
| R9 table-height assumption | Fixed in code (scissors 4 mm, more hole clearance); real tool heights **measure** |
| R10 generic `scissors` in the ring rule | Deferred: needs your decision; behaviour unchanged |
| R13 pad geometry in pixels | Deferred: tilt is limited to 2.9° |
| R15 only detected neighbours | Deferred (stated limitation) |
| pad 22 mm, opening 85 mm, tool lengths 129 / 164 mm, TCP error | **Physical measurement** |

## Limits

- The fake lab proves the logic, not the physics: grasp success, contact force, TCP error and cable travel are untested.
- "Grasp confirmed" means the detector no longer sees the tool there and the gripper is not closed empty. A missed detection would fool it.
- A destination counts as free if no shown detection is near it; the force guard is the backstop.
- Ring tools without rotation are accepted only when lying within 10° of across the jaw line.
- The end-to-end tests depend on timing; a very busy PC could make one fail.
- Autonomous sorting: the old `cycle.AutoSorter` was replaced by the Auto page (`or_dashboard/auto_mode.py`, `docs/AUTO_CONTRACT.md`).
- Reviewer tests are in `review/`; the fake lab is `python -m or_dashboard.tests.fake_stack` (127.0.0.1 only).

## Saved real pictures (144 scissors detections, jaw axis x, rotation assumed)

| | small (67) old → new | large (77) old → new |
|---|---|---|
| point in a ring hole / the gap | 10 → 0 | 27 → 0 |
| both pads flat on metal, neighbours respected | 15 → 50 | 0 → 52 |

Before / after: `v10/overlay_*.jpg`. Screenshots (fake lab): `v10/dashboard_countdown.jpg`, `v10/dashboard_sorted.jpg`.

## Changed since v9 (`1ca43c0`, on the robot)

HOME ends within 0.02° and on the capture wrist turn · camera-to-flange transform and RTDE pose · any-pose mode (experimental) ·
clean page, one status line · `PLACEAT` replaces `PLACE` · orientation-aware `PICK#x#y#dz#a#` (off) · ring-tool grasp points ·
fixed-pose sort cycle with grasp and placement checks, destinations · dry run by default · URScript argument check.
