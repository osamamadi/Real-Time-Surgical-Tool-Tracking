# Scissors grasp point (branch `feat/scissors`)

Dry-run only. Saved pictures and unit tests; nothing was sent to the robot, the dashboard was never started, the calibration is unchanged.
Code: `or_dashboard/grasp_point.py` (new), study tool `or_dashboard/tools/scissors_grasp_report.py`, tests `or_dashboard/tests/test_grasp_point.py`,
pictures and tables in `docs/scissors_grasp/`.

## 1. Why the old rule chose a point in the ring area

The old rule is `grasp.grasp_point` (class-blind). It takes every mask pixel that is 3 ... 70 mm wide along the fixed jaw line and picks the one **closest to the
mask centroid**, then centres it between the two mask edges along the jaw line. Three facts make that wrong for a ring tool:

1. **The jaw axis the code assumed was wrong.** With no `data/calib/grasp.json` the code uses `jaw_axis` = `y`. You checked the real fingers (21 Dec):
   they close **left-right** in the camera picture = tool **x**. So in the lab the dashboard drew and used a jaw line 90 deg off the real one. Its warning
   "lies ALONG the jaw line (9 deg)" was about the wrong line: the fingers really closed across the scissors, which is why the orientation looked right.
   **`jaw_axis` must be `x`** (`{"jaw_axis": "x"}`; the file did not exist in `data/calib/` when I looked, I never write to the shared data).
2. **With that wrong line the old rule has to pick a ring.** It takes every mask pixel that is 3 ... 70 mm wide along the jaw line, then the one **closest to the
   mask centroid**. With the tool lying along the (wrong) jaw line the whole tool is 128 mm (small) / 164 mm (large) long, so no shank pixel passes the
   `span <= 70 mm` test; only the rings (about 26 mm across) do. The lab log fits: `scissors_small`, `axis_deg 9` / `7`, `width_mm 25.7` / `27.9`, pixel
   (294, 272) / (298, 272). The shank is 9 mm wide; 25.7 mm is the **outer diameter of a ring**. Re-created from a clean saved picture (tool 9 deg from the
   assumed jaw line, at pixel 294, 272): old point inside a ring hole, `width_mm` 27.6, `span` 69.0 mm (`1_lab_case_logged_jaw_y.jpg`). The real fingers
   closed along tool x, i.e. across the shank at the height of the rings: one finger on a ring, as you saw.
   The same picture with the **real** axis x: the old rule picks the centroid on the shank (`width_mm` 10.9, 11 mm past the ring neck); the pad
   strip just touches the flare of the rings (`not_flat`), the new rule moves it about 9 mm toward the blade, onto the pivot (`2_lab_case_real_jaw_x.jpg`).
3. **The detector's mask is a filled blob** (22 of 25 detections checked have 0 holes). The ring holes and the V-gap of the open `scissors_large` count as metal,
   so the centroid of a `scissors_large` can be in air: with jaw x, 28 of 77 old points are in a hole / the gap (e.g. scene 017).
4. Nothing looks at what the two finger pads actually touch. A pad is 22 mm wide; near the rings one pad lands on a ring wall, the other on the neck: the tool
   twists and slides.

## 2. What the new rule does (`grasp_point.select`)

Only `scissors_small` and `scissors_large`. **Every other class keeps `grasp.grasp_point` exactly** (a test compares the planned pixel of tweezers, stick,
round box and the generic `scissors` with the old rule).

1. **Holes from the colour picture.** Mask pixels that have the table's colour (CIE-Lab, seed dE < 9, grown over the dark rim to dE < 24) are holes. Ring
   holes (round, roundness 0.77-0.99) are told from the V-gap (0.29-0.39). No picture -> the tool is refused (never grasped blind).
2. **Ring end / blade end** from the ring holes (width ratio as a cross-check; disagreement -> refused). Largest blob of the mask only (a detection sometimes
   carries stray pieces of a neighbour).
3. **Pivot:** apex of the V-gap if there is one, else 40 % of the length from the ring end (measured on both classes; the screw itself is not visible in the mask).
4. **Every position along the axis is tried.** The two pads (22 mm wide) are swept in along the closing direction over the pad width; for each of the pad's
   lines the first thing hit from each side must be the tool's own solid metal. Rejected: pad strip leaves the tool / another tool in the way (`blocked`);
   contact surfaces not flat over the pad width, 3 mm (`not_flat`); air between the contacts (`hollow`); a ring hole or the gap closer than 6 mm to the strip
   (`hole_near`, covers calibration 2.3 mm + mask 1.5 mm); thinner than 4 mm / wider than the 75 mm usable room.
5. **Best survivor** = nearest the pivot, flattest, most solid, most hole-free (quality 0..1: 0.45 geometry, 0.40 pivot, 0.15 centre of mass).
6. Closing direction must be within 10 deg of the **perpendicular to the long axis** (otherwise: refused, "the gripper has to be turned"). The orientation is
   not decided here: `select(..., closing_px)` takes the direction the fingers move along (the dashboard passes the fixed jaw line it already computes;
   `None` = perpendicular, what a turned gripper gives).

Output per tool (`select()` / the report): pixel `u, v`, quality, reject reason, plus the debug layer. Base x, y are computed the way `arm_move.plan` does it
(mask depth); the report writes both.

## 3. Results on the saved pictures (`docs/scissors_grasp/report.md`, 144 detections, v2 weights, `jaw_axis` x)

Closing direction = perpendicular to the axis for old and new, so only the point differs. Pad 22 mm / opening 85 mm are the **provisional** catalogue values.

| | scissors_small (67) | scissors_large (77) |
|---|---|---|
| old point lies in air (hole / gap) | 11 | 28 |
| old point passes the pad model, tool alone | 27 / 67 | 0 / 77 |
| new point passes, tool alone | 63 / 67 | 65 / 77 |
| new point passes, other tools of the picture respected | 52 / 67 | 62 / 77 |
| new point, `alone` / `apart` / `step0` pictures | 20 / 20 | 20 / 20 |
| median distance from the pivot | old 10.1 mm, new 1.7 mm | old 20.0, new 28.5 |
| quality, median (min) | 0.93 (0.31) | 0.48 (0.30) |

The remaining refusals are pictures where tools overlap (touching / on top / through / clutter): merged or half-hidden masks, no long axis, ring end
ambiguous. They are refused with the reason. With the **fixed jaw line** (jaw x, no turned gripper) the new rule accepts only tools lying within 10 deg of
perpendicular to it (10 / 67 small, 10 / 77 large) and refuses the rest, instead of grasping along the tool.

Large scissors: the quality is lower because the solid, flat contact starts about 26-30 mm past the pivot (the V-gap apex), on the jaw shank: the 22 mm pad
needs 6 mm of clearance from the gap. Not "around the pivot", but solid.

Pictures (left BEFORE with the old point and today's jaw line, right AFTER): `docs/scissors_grasp/*.jpg`. Debug layer on the page and in the PNGs:
red ring = old point, green cross = new point, magenta diamond = pivot, orange = ring end, cyan = blade end, grey line = long axis, white = closing
direction, green boxes = fingertips, yellow dots = expected contact points.

## 4. XY offset (reported, nothing compensated)

* **TCP: no error at REF.** The calibration was made by touching each sticker with the **closed fingertips**, with the active TCP (25, 0, 200) mm and the
  REF orientation (your statement; `hand_eye.json` says `tcp_offset_mm` = (25, 0, 200), residual mean 1.6 mm in xy, max 2.3 mm). The fit therefore absorbs
  the TCP: at REF, `PICK` puts the **fingertip centre** on the target (in the lab `LOWER` landed right over the sticker). I earlier called the TCP "the pen" and
  suspected a 25 mm error along the scissors' axis: **that hypothesis is withdrawn**, it is not the cause of the ring result.
* **Wrist rotation only.** The 25 mm offset is in the tool frame, so it matters when the wrist turns: a rotation about the tool z moves the TCP around the
  flange axis (25 mm radius). The TCP stays on the target, because the robot moves the TCP, but the calibration was made at REF only: for another Rz the
  fingertip-centre error is not covered by the fit and has to be checked on a sticker. REF is also tilted 3.1 deg from vertical (tool z = -0.035, -0.042,
  -0.998): a rotation about the base z and one about the tool z differ by 200 mm x sin(3.1 deg) = 11 mm. Not touched here.
* **Calibration.** 9 points, mean 1.9 mm, max 2.5 mm; `table_z_mm` -14.14 is the mean of all 9 points (all on the tabletop: the saved z values span only 2.45 mm; no raised-block point was used); PICK uses the
  tool's own mask depth, so this does not move the grasp point.
* **Jaw axis:** see section 1. The fingers close along tool x (left-right in the picture).

## 5. Assumptions (provisional, NOT measured)

Robotiq 2F-85 **catalogue** values: pad width **22 mm**, opening **85 mm** (position "open 3" taken as fully open), 5 mm kept free on each side (75 mm
usable). Nobody has measured the fingertips on this robot yet (to be done in the lab); they stay provisional assumptions and the constants at the top of
`grasp_point.py` were **not changed**. The finger *thickness* is unknown and unused (the green boxes are drawn 8 mm deep, only for the picture).

## 6. Files touched outside the new module

* `or_dashboard/arm_move.py` (+12 / -4): import, `dets = self.tools()...`, and one block in `plan()` after `G.grasp_point`: for the two ring classes call
  `GP.select(...)` (frame attribute `.color`), put `grasp_rule`, `grasp_quality`, `grasp_debug` in the plan, use its point or its reject reason; the plan
  log line gets `quality`. Orientation / angle code, the ALONG warning and the robot script are untouched.
* `or_dashboard/static/control.js` (+19), `control.css` (+10): draws `plan.grasp_debug`.
* Merge note: the orientation branch will also edit `plan()`; its turned jaw direction should be the `jpx` passed into `GP.select`.
* `or_dashboard/tools/scissors_grasp_report.py`: new option `--jaw-axis x|y` (overrides `data/calib/grasp.json`, which is read-only here); the numbers above
  were made with `--jaw-axis x`. `--lab-repro` keeps the logged case on y and adds the same picture with the real axis.
