# v11 (branch `feat/v10-ui-grasp`, from `feat/v10-integration` c8b9f9e)

Four requirements. Nothing was deployed, no robot or camera was contacted, no calibration file was changed, the robot script is unchanged
(`ROTATE_OK = False`, tilt limit, `DZ_PICK_MIN` all as before). Fixed HOME capture stays the default.
The screenshot, gripper photograph and video named in the request were **not available in this session** (nothing was attached that I could
open); the analysis below is from the code, the saved real pictures (`data/raw_usb`, colour + aligned depth) and the pose study.

## Task 1 - the orange MOVING overlay

**Cause.** `control.html` used `class="moving"` for the badge. `live.css` (also loaded by the control page) already has a rule `.moving` for the
old full-width banner: `position:absolute; inset-inline:0; inset-block-end:0; font-size: clamp(26px, 2.6vw, 52px)` and, at the end of the file,
`.moving { inset-block-start:auto; inset-block-end:0 }`. `control.css` styled the badge with `.live .moving { right:10px; top:8px; ... }` but never
reset `left` and `bottom`. All four offsets applied at once (measured in the browser: `top 8px, bottom 0px, left 0px, right 10px`), so the "badge"
was stretched over the whole picture, orange (`--orange`) with `border-radius: 999px`.
**Fix.** The badge has its own class `movebadge` (no overlap with `live.css`), explicit `left/bottom/width/height: auto`, `pointer-events:none`, 13 px text,
and the picture only gets a thin orange frame (`.live.is-moving`, an outline). The picture is never hidden. While the arm moves: Open / Home and the
grasp-height field are disabled (they already were, except the field); clicks on the picture stay paused (`A.moving` / `view.moving` interlocks
untouched); STOP button and Space work (tested: Space -> "Stopped").
Before: `docs/v11/task1_before_moving_overlay.jpg`. After (real fake-robot move): `docs/v11/task1_after_real_move_badge_full.jpg`.

## Task 2 - orientation-aware grasping: why nothing turns

The closing-axis rule is correct and tested: closing = tool axis + 90 deg, modulo 180 (0 -> 90, 30 -> 120, 45 -> 135, 90 -> 0; for every angle and
any jaw reference, `test_v11.ClosingAxis`). The chain (all in `grasp_orientation.py`, unchanged): mask -> table plane through `T_base_cam` (base frame) ->
`tool_axis` -> turn theta = closing - jaw line at REF -> reach of the turned pose along the whole path (IK, wrist 3 limit) -> `PICK#x#y#dz#a#` -> robot
`ROTATE_OK`, REF checks, `mv_follow`.

**Rotation is absent because three switches are off on purpose (not an implementation bug):**

| gate | where | default | why it is off |
|---|---|---|---|
| `{"rotate": true}` | `data/calib/orientation.json` (absent) | off | the PC only *shows* the turn until the lab checks are done |
| `jaw_axis_verified: true` | `data/calib/grasp.json` | false | nobody has compared the drawn jaw line with the real fingers; `jaw_axis` is the unchecked default |
| `ROTATE_OK = True` | `robot/versions/v9/setup.script` | False | the active TCP x/y error `TCP_ERR_X/Y` was never measured (a turn about the TCP moves the real jaw centre by `(I-Rz)b`) |

If all three were on and a turn still did not happen, the cause would be a **problem** (shown separately by the page): no reliable axis (mask cut off, < 25 mm,
round tool), the turned pose unreachable / wrist 3 beyond 350 deg, or the robot answering `ERR PICK rotation_disabled`. I found no bug in the chain:
angle maths, the camera-to-base transform (one transform, `T = flange @ T_flange_cam`), the command generator and the script's refusal are covered by the
existing tests (`test_grasp_orientation`, `test_rotate_v9`, the fake-lab integration tests).
TCP compensation: only the 2-D (x, y) error exists, and it is 0 (unmeasured); it is enough for turns about z only (see Task 4).

**Dashboard (new "Orientation" panel + overlay, `rotation_gate.py`):** tool axis, desired closing axis, planned turn, the angle the jaws will really close along,
`ENABLED` / `BLOCKED` / `no turn needed`, the first closed gate with its exact reason and whether it is an intentional default, and the list of all gates.
Overlay: solid pads = where the robot will really place them; dashed magenta pads = where they would be with the turn. No gate is bypassed.
The PC cannot read the deployed `ROTATE_OK`; it shows the source copy and says so.

**Tweezers (`tweezers.py`).** From the mask on the table plane: the end where the arms are apart (>= 6 consecutive slices with a gap) is the tips, the other end
the joined end; candidates between 12 % and 70 % of the length from the joined end are scored on balance (distance to the area centre), pad contact (both
22 mm pad strips fully on solid, flat arms), and distance from where the arms start to part. Windows that touch the split are refused. With rotation on, the
grasp point moves to that spot; with rotation off it is advice only (a warning + markers: square = joined end, triangle = tips, ring = grasp). Closed tweezers or a
too-short joined part: no advice, the usual point stays. Geometry only: real pad shape, force and tip flex are unmeasured.

## Task 3 - grasp height (updated 22 Dec: live minimum 1 mm)

**What it is.** `dz` = height in whole mm of the **TCP point** above the calibrated table plane `TABLE_Z` (-14.14 mm in the base frame; the script comments it
as "the fingertip's base Z when it touches the table") at the bottom of the guarded descent. **Why 3 mm was the floor:** commit 1ca43c0 (one-click PICK) chose it as a
precaution; it is not a measurement. **Now:** lab measurement 22 Dec 2026: 1, 2, 3 mm ok, **0 mm not ok** -> whole mm **1 ... 60, default 3**, in live and dry run alike.
One Python source (`robot/motion_constants.py`: `PICK_DZ_MIN_MM/MAX/DEFAULT`); `setup.script` `DZ_PICK_MIN = 0.001` is checked against it by a test.

| layer | behaviour now |
|---|---|
| HTML | `min=1 max=60 value=3`; the limits are overwritten from the server |
| JavaScript | same rule as the server; a bad value sends nothing and shows why |
| `grasp_height.resolve` / `ArmMove._dz` | accepts 1 ... 60 (empty = 3); everything else is **refused with the reason**, never clamped or rounded |
| `ArmMove.go` | refuses a plan whose height is outside 1 ... 60; below 3 mm needs a robot script whose version ends `-dz1` (older scripts clamp up to 3) |
| `robot_guard.py` | PICK dz only `1 ... 60` |
| URScript | `DZ_PICK_MIN = 0.001`; anything outside 1 ... 60 is **refused** (`ERR PICK dz_out_of_range`) before anything moves - the old clamp (`dz_clamped_from`) is gone; `cmd_begin(Z_PICK_MIN)` (lowest commandable z) follows the constant |
| force guard, STOP, interlocks | untouched |

Tested values -1, 0, 1, 2, 3, 10, 60, 61 (`test_v11`, `test_pick`, `test_pick_v9`). No other 3 mm is left in the execution path (`test_no_hidden_3_mm_minimum_is_left`).

**Remaining ambiguity below about 3 mm (every such plan carries this warning):** `TABLE_Z` is the *mean* base Z of the 9 calibration touch points (corrected 22 Dec: the saved data shows
**no raised-block points** - all z lie within 2.45 mm, std 0.78, plane tilt 0.11 deg; the "raised block included" note in `hand_eye.json` is stale boilerplate and the file was left unchanged).
The local table can differ from `TABLE_Z` by about +-1.2 mm (scatter of the touch points): clearance at 1 mm is about -0.3 ... +2.2 mm, at 2 mm +0.7 ... +3.2, at 3 mm +1.7 ... +4.2.
To be measured in the lab (local table height, pad edge vs TCP). Where the pad's lowest edge is relative to the TCP point ('pen' TCP, taught) is not measured. The only protection against a too-low `TABLE_Z` is the
force guard (|Fz| > 15 N twice: stop, 20 mm up). Validate on the lab checklist (item 6) before real tools.

## Task 4 - adaptive tilt (roll / pitch / yaw): feasibility and offline prototype

Isolated: `tilt_planner.py`, `tilt_view.py`, `tools/tilt_study.py` (nothing in the arm, cycle, link or server imports them - tested). Every candidate is
`executable: False`; any lean is beyond the robot's tilt limit (ORIENT_TOL 0.05 rad, about 2.9 deg), which is unchanged.

1. **3D points**: mask eroded 2 px, aligned depth, lifted to the base frame with `T_base_cam`; height above the calibrated table. Reported: share of the mask with depth,
   points below the table (glare), noise as the scatter around the best plane (a tilted tool is not noise), the depth just around the tool vs the calibrated plane.
2. **Local 3D axis**: height vs position along the picture-derived (base-frame) axis within 70 mm of the grasp point -> elevation with a bootstrap sigma.
   A tool merely rotated in the picture has elevation 0 whatever its angle (tested at 0 ... 150 deg).
3. **Is a lean worth it?** Only if depth is reliable **and** elevation >= 8 deg and > 2 sigma. Real saved pictures (12 tools with a reliable axis, 1 without, `docs/v11/tilt/tilt_study.csv`): all within +-3.6 deg
   -> vertical. The pose study (1354 tools) agrees: median height 1.4-2.3 mm, pitch about 1 deg, roll 1-4 deg. Synthetic raised ends: 17, 35, 47 deg are measured correctly; a lean
   must beat vertical by 0.12 with a clean check, and in this model it never does (the closing line is already across the tool, so only the pad-strip alignment improves), so
   vertical stays. The best lean is still drawn (orange) for comparison.
4. **Candidates**: vertical + pitch (about the closing axis: the gripper leans along the tool, +/- the measured elevation, half of it, 10/20/30 deg) and roll (about the tool axis, +/-10),
   each with yaw = across the tool. Score = pad-strip / tool alignment + closing perpendicularity, x1 or x0.35 if the check fails, minus 0.004 per degree of lean.
5. **Same grasp centre**: rotation about the grasp centre C; flange = C - R b. `centre_shift_mm` shows why the existing 2-D compensation is not enough:
   a TCP *length* error (the 200 mm pen) does nothing in a yaw turn but moves the jaw centre by `err * sin(tilt)` in a lean (3 mm at 20 deg: 1 mm).
6. **Collision checks** (sampled along the 80 mm approach and the 50 mm lift): both pads (below the table plane), body and camera mount (table margin), neighbours (their masks, dilated, for
   points lower than 15 mm). Sizes marked ASSUMED are printed with each plan.
7. **Unreliable depth rejects every lean** (< 60 % of the mask with depth, > 15 % of points below the table, scatter > 2.5 mm): shown for glare cases.
8. **Pictures**: `docs/v11/tilt/*.png` - the saved colour picture with approach arrows (green vertical, orange best lean), contact points, closing line; side view with depth points, pads, body, camera;
   roll/pitch/yaw, scores, reasons.
9. **Vertical stays the default** in every case.

### Physical measurements still needed (before any tilted motion)
- Table plane: z of the plane under the work area, flatness (several points), and how far the fingertip's lowest edge is below the TCP point (decides how low `dz` may go).
- TCP: full 3-D error of the real jaw centre vs the TCP (x, y: docs/ORIENTATION.md B; **z / pen length**), and the same at +-10 / 20 deg leans.
- Finger geometry: pad width, thickness, height, shape (flat? chamfered?), maximum opening, real closing axis (`jaw_axis_verified`).
- Gripper body and camera-mount dimensions and the camera's mounting angle (to replace the ASSUMED boxes).
- Depth on shiny metal: repeat the pose study on a mirror-like tool; thickness of each tool (so `dz` can be set per tool).
- The robot's wrist limits and cable travel under a lean; what the robot does at a lean at low speed (the script has no lean path at all today).

### Why the planner always chooses vertical (investigation, 22 Dec; scoring NOT changed)
`score = (0.6*along + 0.4*across) * (1 if the sampled check is clean else 0.35) - 0.004 * tilt_deg`, a lean must beat vertical by `LEAN_MARGIN = 0.12`.
- `across` = 1 - |y_g . axis3|: every candidate leans about y_g (pitch) or about the tool axis (roll), so y_g stays horizontal and perpendicular to the tool: **across = 1 for all candidates** (no information).
- `along` = |x_g . axis3| = the angle between the pad strip and the tool's 3-D axis: vertical gives cos(e) (e = elevation), a pitch lean of e gives 1. **The whole possible gain is 0.6 (1 - cos e)**:
  e = 17 deg: 0.026, 35 deg: 0.108, 47 deg: 0.19. The cost 0.004 per degree of lean is 0.068 / 0.14 / 0.19, so the net gain is negative or zero (measured: 17 deg vertical 0.974 vs best lean 0.959; 35 deg 0.89 vs 0.905; 47 deg 0.81 vs 0.856).
  With a 0.12 margin the lean would have to be better by more than any elevation below about 70 deg can give: **the threshold is unreachable by construction, so vertical is favoured, and the 0.004 cost is an unmeasured guess that cancels the only benefit.**
- Candidate geometry is crude: no lift stability (a tool inclined 47 deg lifted by a vertical grip slips along its pads; not modelled), no pad shape / chamfer, no tool thickness or cross-section orientation (depth sees only the top surface), no gripper-on-tool collision (the pads are allowed to touch the grasped tool), synthetic scenes have no neighbours so collision checks never discriminate.
- Depth: sufficient for the elevation of a matte tool (sigma 0.05 deg synthetic, 0.1-0.3 deg real flat tools, 0.8 mm plane noise), **not** for thickness, cross-section, or shiny metal (holes, readings below the table; rejected by the reliability gate).
Conclusion: "always vertical" is a statement about the model, not evidence that tilting is useless. Before any change: measure real pad contact on a tilted tool (slip / lift test) and fit the cost from that.

## Tests
`or_dashboard/tests/test_v11.py` (badge CSS, closing axis, gates, height layers, planner, tweezers, tilt, isolation). Regression: the full suite (see the commit message / final report).
