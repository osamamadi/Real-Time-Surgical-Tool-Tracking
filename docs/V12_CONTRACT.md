# v12 contract (fixed before the work was split; change it only through the lead)

Units: whole mm, base frame; whole degrees `a` = gripper turn from REF, counter-clockwise from above. `g` = gripper position to open to,
`m` = the lowest gripper position accepted after closing (0 = no check): a smaller reading means "caught more than one".

## 1. Commands (PC -> robot)
| Command | Where | Starts from |
|---|---|---|
| `PICK#x#y#dz#a#g#m#` (6 numbers; 5 = m 0) | TRAY, dz above the tray floor | every joint within 1 deg of VIEW_Q3 |
| `PLACEAT#x#y#a#g#` (4) | TRAY | the same |
| `TDIP#x#y#a#` (3) | TRAY, empty test | the same |
| `PICKG#x#y#dz#a#g#m#` (always 6) | TABLE | HOME, as PICK today |
| `PLACEATG#x#y#a#g#` (always 4) | TABLE | as PLACEAT today |
`PICK` with 3 / 4 numbers, `PLACEAT` with 2 / 3, HOME, VIEW, STOP: unchanged. Guard: exact regexes, x y `-?\d{1,4}`, dz 1..60, a `-?\d{1,3}`, g m `\d{1,3}`.

## 2. Replies: always the BASE word, also for PICKG / PLACEATG (`OK PICK`, `ERR PICK`, `MISS`, `OK PLACEAT`, `ERR PLACEAT`)
- Fields as v11 (`pos= z= dz= rot= held= hb_max=`). TRAY commands add ` q=j1,..,j6` (deg): the arm is back AT the TRAY joints (JOINT_TOL, corrected as VIEW does).
- `ERR PICK caught_more pos=N held=0 ...`: opened to g, went up; TRAY: back at the TRAY pose; TABLE: turned back to REF above the spot, exactly as MISS.
- MISS in the tray: back at the TRAY pose too (no HOME).
- New refusals BEFORE anything moves or opens: `not_at_tray`, `joint_path_too_low`, `joint_limit`, `wrist_turn_too_big`, `unreachable`, `tray_wall`, `bad_opening`.
  After a move: `not_back_at_tray` (held= tells the truth). Never a silent HOME.
- VERSION contains `-tray2` (tray from TRAY) and `-open1` (PICKG / PLACEATG, m).

## 3. The tray joint move (robot and PC compute the same)
Target joints: IK of the pose above the spot (TABLE_Z + 100 mm, 5 mm lower each try, never below TRAY_UP) NEAREST the current joints; wrist 3 by whole turns to the
value inside J_LIM nearest the current one; |change of wrist 3| <= W3_MAX. Sample >= 21 points, linear in the joints. At each: every |joint| <= J_LIM and
`tcp_z - hang - R * sin(tilt) >= TABLE_Z + TRAY_RIM + JP_CLEAR`; tilt = angle of the tool axis from straight down; empty: hang 0, R = JP_R_OPEN; holding: hang = the
grasp height it was picked at, R = JP_R_HELD. Checked for the way out AND the way back (a PICK comes back holding) before anything moves. Then vertical
down / up (lift to the height it came from) with the force guard, unchanged.

Amendment 1 (agent A, measured): "nearest IK" alone puts the arm on its OTHER SHOULDER SIDE for 32 of 56 flipped spots. So: IK seed = the current joints with
joint 6 PLUS rotvec(inv(R_now) * R_target)[2], brought inside +-J_LIM by whole turns. Then joints 1-5 to the whole turn nearest the current joints, wrist 3 as above.
Refuse `unreachable (other arm side)` unless out(q) * out(current) > 0, out = 0.24355 * cos(q2) + 0.2132 * cos(q2 + q3), and q3 and q5 keep their signs.

## 4. Gripper opening: one mapping everywhere
`mm(g) = TRAY_STROKE * (RQ_SHUT - g) / (RQ_SHUT - RQ_WIDE)`, clipped to 0..85. (v11 used 255 as shut: the fingers were really 5-8 mm narrower than drawn.)

## 5. `or_dashboard/finger_fit.py` (agent C) - what arm_move calls
```python
def open_mm(g) -> float                         # section 4
def g_for(mm) -> int                            # position that opens AT LEAST mm (0 when mm >= 85)

def fit_pick(name, mask, others, T, intr, z_mm, jaw_deg, start, color=None, walls=None, keepout=None, class_info=None) -> dict
def fit_release(xy_mm, width_mm, held_pos, others, T, intr, z_mm, jaw_deg, walls=None, keepout=None) -> dict
```
- `mask` bool H x W of the clicked tool; `others` = detections (`.mask`, `.class_name`) without it; `T` = T_base_cam, `intr` dict; `z_mm` = floor plane.
- `jaw_deg` = the closing line in the base frame AFTER the turn (grasp_orientation.jaw_angle_deg): finger_fit never changes the angle.
- `start` = {"u", "v", "width_mm"} the point the existing class rules chose; `class_info` = {"tweezers": TW.analyze result or None, "axis_px": as given to grasp_point.select or None, "cut": bool}.
- `walls` = tray.area() dict in the TRAY, else None; `keepout` = the tray's 4 outer corners (np 4x2 mm; TABLE: the fingers stay tray.EDGE_ROOM_MM off them; TRAY: the rim), or None.
- Both return: `{"ok", "u", "v", "width_mm", "g", "m", "opening_mm", "clearance_mm", "moved_along_mm", "shift_mm", "pads_mm": [poly, poly] (4 [x, y] each), "pads_px", "reason" (technical), "sentence" (page), "neighbour" (class or None)}`.
  When not ok: `u, v` = start, pads drawn at the smallest opening tried. `fit_release` keeps xy; u, v, m, width may be None; needs `g < held_pos`.
- Sentences: `"Too close - no room for the fingers"`; walls: `"The fingers would hit the tray wall"`; keepout: `"Too close to the tray for the fingers"`.

## 6. Files (nobody edits another one's)
- A: `robot/**` (all of it: versions/v12, robot_guard, motion_constants, tracker_app -> v12, tests, urscript_fake). NOT versions/v2..v11.
- B: `or_dashboard/arm_move.py cycle.py robot_link.py plain.py tray.py grasp_orientation.py static/** `, a new `or_dashboard/tray_path.py`, and the or_dashboard tests except C's and fake_stack.py.
- C: `or_dashboard/finger_fit.py`, `or_dashboard/tests/test_finger_fit.py`, `or_dashboard/tools/finger_fit_report.py`.
- Lead: this file, CLAUDE.md, `or_dashboard/tests/fake_stack.py`, `test_v12_integration.py`, the merge.
B codes against section 5 with a small stub inside its own tests (import finger_fit lazily; missing module = full opening as v11) until the merge.

## 7. Amendment 2 (asked for by the user): NO USELESS TURNING
"Travel" = the real change of wrist 3 in degrees, from where the wrist is NOW, summed over every move. Never compare the turns `a` themselves.
**Robot (A)**
- One constant `global W3_BACK`: ON since the user checked the cable by hand (28 Dec 2026). True: wrist 3 of ALL stored poses (CAP_Q, VIEW_Q1..3) is one full turn less (HOME -74.58, TRAY -120.75 deg).
  Applied in ONE place, right after those lists and outside the generated HAND_EYE block. J_LIM stays. Only the user switches it, after checking the cable by hand.
- PICKG lifts straight up to its own above height (not 50 mm), so that it can leave from there. 3 / 4-number PICK unchanged.
- `VIEW#3#` may also start where a PICKG that HOLDS something ended (a flag set by that pick, cleared by any other move, STOP or release, AND the arm still at that
  pose): ONE joint move to VIEW_Q3 with ALL checks of section 3 (hang, R held, rim + 20 mm along the whole path, J_LIM, W3_MAX, same arm side), else refused, never
  via HOME. The old starts and checks of VIEW stay.
- PICK, PICKG, PLACEAT and PLACEATG replies add ` w3=a,b,c`: wrist 3 (deg, 1 decimal) at the start, at the spot, at the end. VERSION gets `-short1` at the end.
**Page (B)**
- Round box: `a` = the finger direction the arm has NOW (HOME: 0; TRAY: the turn at TRAY, about +89), for pick and place, however it was picked. Only when finger_fit or
  the walls refuse it: the smallest turn from there that fits (5 deg steps, both ways, up to 90).
- Other tools, pick: candidates a and a + 180 (each also -+360 where the command and J_LIM allow). Choose pick and put-down TOGETHER: least total travel of
  now -> pick -> TRAY -> straight put-down with the handles at the bottom (spot = tray centre, not known yet) -> TRAY. Only candidates that pass every check.
  Put-down: exactly the straight direction, by the shortest wrist way.
- After a table pick that goes to the tray, script with `-short1`: steps pick -> check by finger width -> VIEW#3#. No HOME. Finger width: the `pos` in the OK PICK reply is
  neither empty nor under `m`. The picture check of the TABLE is kept as pending and done the next time the arm stands at HOME (a wrong result is a clear
  warning then). MISS / caught_more / older scripts: HOME as before.
- Log for every pick and place: planned travel, and the measured one from `w3=`.
- `or_dashboard/tools/wrist_travel.py`: table for tools lying at 0, 20, 45, 70, 90, 110, 135, 160 deg on the table (table middle -> tray centre, handles at the bottom), old
  (v11 rules and its HOME detours) and new, W3_BACK OFF and ON; pick, carry, place, back and total travel, "refused" where a limit forbids it. Kinematics only.
