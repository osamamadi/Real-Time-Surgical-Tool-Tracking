# Preliminary review: scissors grasp + orientation + any-pose camera

Reviewed read-only: v9-click-to-move 0da35ec, feat/orientation 115dd6c, feat/scissors fe44d56 (together as my merge 0381500, which does NOT contain
the 0da35ec any-pose camera). Nothing merged, nothing deployed, no calibration file written, no robot connection. Physical sizes provisional
(pad 22 mm, opening 85 mm). Pictures = the saved Dec-14 dataset, judged with the capture-pose calibration as if taken there.
Scripts: eval_abc.py, eval_views.py, summarize.py (any `--repo <worktree>`); results in out_0381500/ (rows_x.csv, rows_y.csv, summary.md, views_x.csv,
depth_fallback.csv, pics/*.jpg = A | B | C triptychs).

## Evaluation A / B / C (144 detections, v2 weights, score >= 0.5)
A = original centroid rule, fixed jaws. B = new rule, fixed jaws. C = new rule with the orientation-aware jaws, the orientation module's own plan
(whole-degree turn, wrist-path IK from the capture joints). "Valid" = both pads flat on solid metal, no hole near, no neighbour in the pad path.

| jaw_axis | class | set | n | A valid / in air | B accepted | C accepted | C rejected by neighbour | median pivot dist A / B / C (mm) | quality median B / C |
|---|---|---|---|---|---|---|---|---|---|
| x | small | all | 67 | 3 / 11 | 10 | 53 | 11 | 10.1 / 14.0 / 2.1 | 0.66 / 0.93 |
| x | small | alone, apart | 20 | 1 / 5 | 3 | 20 | 0 | 11.1 / 1.5 / 0.6 | 0.96 / 0.94 |
| x | large | all | 77 | 0 / 28 | 10 | 62 | 4 | 20.0 / 28.1 / 28.4 | 0.49 / 0.47 |
| x | large | alone, apart | 20 | 0 / 11 | 5 | 20 | 0 | 23.0 / 29.2 / 28.8 | 0.49 / 0.48 |
| y | small | all | 67 | 9 / 11 | 13 | 53 | 11 | 11.4 / 1.0 / 1.4 | 0.91 / 0.91 |
| y | large | all | 77 | 0 / 32 | 16 | 62 | 4 | 20.0 / 34.5 / 28.0 | 0.46 / 0.47 |

C does not depend on the axis in this test because plan and "real" jaw axis are the same; if the real axis differs from the configured one, rotation turns
the fingers 90 deg off (closing ALONG the tool) - not run separately, follows from the geometry.

## Simulated poses (real pictures re-rendered for a virtual camera; 20 tools, 13 views each; detector run on the re-rendered picture)
Detection 100 % in all views, no accepted point in a ring hole in any view (checked against the real picture). Pixel-to-mm length error median
0.2-0.8 % from 300 to 600 mm, 4 % (max 6 %) at 15 deg tilt. Pad width in base mm 21.0-23.3 (15 deg tilt), pad edge vs closing line within 2.9 deg.
Selected point moves 2.5-6 mm (median), 9-16 mm (p90) for large scissors between views. 3 of 10 large masks touch the picture border at 300 mm and are accepted.

## Findings
(severity: C critical, H high, M medium, L low; lines are in the 0381500 tree unless "v9" = 0da35ec)

| # | sev | where | finding | proposed fix |
|---|---|---|---|---|
| R1 | C | arm_move.py:366, 375, 391, 406, 409, 432, 446 (all `lim["T"]`); v9 arm_move.py:344, 441, 456 | both branches use the CAPTURE T_base_cam; v9 uses the per-picture `T = f.flange @ lim["T_fc"]`. Any leftover `lim["T"]` gives wrong px/mm, jaw angle and x, y whenever the arm is not at the capture pose | after the merge use ONE `T` (the picture's) for `O.tool_axis`, `O.plan`, `jaw_in_picture`, `long_axis`, `jaw_line_px`, the mask-depth base point; add a test with a non-capture flange |
| R2 | H | arm_move.py:443 (`_orientation`) vs v9 still_gate.py:46 (`frame.q`) | the wrist-path / joint-limit check starts from the capture joints; at any other pose the real start joints differ (wrist 3 limit, reach) | pass `f.q` of the picture into `O.plan` |
| R3 | M | grasp_orientation.py:112-124 vs grasp_point.py:136-178 | two independent long axes (raw mask, base-frame PCA vs largest blob, picture PCA): differ > 3 deg in 10 of 144, up to 89.5 deg (scene_084). The scissors rule only refuses beyond 10 deg (MAX_TILT_DEG), 3-10 deg pass silently | one source: compute the axis once from `GP.largest_blob(mask)` and give it to both; refuse if they differ by more than 5 deg |
| R4 | M | arm_move.py:432 (`jaw_px`) | the fixed REF jaw line is still drawn when rotation is on; with the orientation layer (close_px, fingers at the open positions) and the scissors layer (closing_line, pads at the contacts) there are three closing lines and two finger drawings | draw only the final planned jaw (`jaw_px` from the final line, hide the REF one when `orient.applied`); one finger drawing |
| R5 | M | grasp_orientation.py:92-110 (`turn_for`, `target_jaw`, 5 deg dead zone, whole degrees) | the scissors rule gets the first-choice line; verified equal to the final one in all 144 (max 0.0 deg) but nothing enforces it (a different `choose()` result would not be seen) | after `O.plan`, re-judge the chosen point with the FINAL line (`check_point`) and refuse on mismatch > 0.5 deg |
| R6 | H | grasp_point.py:288-332, 369 | a cut-off mask is accepted: 20 of 144 detections touch the training-crop edge and 20 are accepted by C; at 300 mm 3 / 10 large masks touch the image border and are accepted. Length, ring end and the pivot (40 % of a truncated length, :180-192) are then wrong | reject (or quality x 0.5) when the mask is within 2 px of the image border or of the training crop (capture view); reject when `length_mm` is more than 15 % off the class length (2 accepted at 135 / 138 mm for 164) |
| R7 | M | grasp_point.py:152-172 | accepted with ring holes != 2: 9 of 53 small, 14 of 62 large (0, 1 or 3 rings) - ring end then comes from the width ratio; pivot offsets up to 80 mm (scene_110) | require at least one ring hole; quality x 0.6 for one; reject 0 |
| R8 | M | grasp_point.py:393 (`best = max(...)`) | flat quality plateau: the chosen point jumps 9-16 mm (p90) between views of the same tool | among candidates within 0.03 of the best take the one nearest the pivot; keep the previous choice while it stays valid |
| R9 | M | v9 arm_move.py:54, 496 (`TOOL_TOP_MM = 8`) | table fallback assumes the tool top is 8 mm high; measured scissors tops 0.4-5.4 mm (median 3.7). Error up to 2.9 mm at the picture corners (4.5 mm x tan 33 deg), half of the 6 mm hole clearance; fallback is used when there is no depth (< 300 mm: viewpose.py:13) | class value (scissors 4 mm) and add the bias to `HOLE_CLEAR_MM`, or refuse ring-tool picks when `depth.from == "table"` |
| R10 | M | grasp_point.py:37 | generic `scissors` class (60 detections) has the same filled-mask problem: old point in a hole 6, old point valid 17 / 60; new rule would accept 52 / 60 | add `"scissors"` to `HANDLES` (needs your decision: you scoped small / large) |
| R11 | H | arm_move.py (rotation branch), grasp.py:17 | `jaw_axis` is still the unverified default y; with rotation ON a wrong axis turns the gripper 90 deg off and the fingers close ALONG the tool, and the scissors rule cannot see it (it trusts the line it is given) | keep `ROTATE_OK False` / no orientation.json until grasp.json exists; refuse `rotate: true` while grasp.json is missing |
| R12 | L | grasp_point.py:66 (`grow_px=3`), :332 | neighbour margin in pixels (1.5 mm at 300 mm, 3 mm at 600 mm); finger thickness unknown (+8 mm used) | `grow_px = round(2 mm x ppm)` |
| R13 | L | grasp_point.py:205-262 | pad geometry in picture pixels (one scalar px/mm): fine for the supported tilt (tool within 3 deg of REF), 4-6 % length error and 2.9 deg pad skew at 15 deg | if tilts above 8 deg become supported, do the geometry on a table-plane grid (warp the mask to mm) |
| R14 | L | grasp_point.py:242-262 | borderline choices flip when the chosen point is re-judged (1 / 53, 2 / 62) | same as R8 |
| R15 | L | grasp_point.py:66-81 | neighbours = detections of this picture only (an undetected or out-of-view tool is invisible); 0 of the accepted grasp volumes overlapped another detected mask | note only |

Not a finding: non-scissors classes keep the old point (test in fe44d56, `test_other_classes_keep_todays_behaviour_exactly`); the camera's table-plane
fallback is fine at the capture view (scissors depth valid in 94-100 % of the mask pixels).
Caveats: virtual views are interpolated from the 443 mm pictures (no real close-range sharpness or glare); the dataset camera is the Dec-14 view, not the wrist.
