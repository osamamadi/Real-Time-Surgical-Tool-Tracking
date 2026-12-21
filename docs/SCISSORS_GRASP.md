# Scissors grasp point (branch `feat/scissors`)

Dry-run only. Saved pictures and unit tests; nothing was sent to the robot, the dashboard was never started, the calibration is unchanged.
Code: `or_dashboard/grasp_point.py` (new), study tool `or_dashboard/tools/scissors_grasp_report.py`, tests `or_dashboard/tests/test_grasp_point.py`,
pictures and tables in `docs/scissors_grasp/`.

## 1. Why the old rule chose a point in the ring area

The old rule is `grasp.grasp_point` (class-blind). It takes every mask pixel that is 3 ... 70 mm wide along the fixed jaw line and picks the one **closest to the
mask centroid**, then centres it between the two mask edges along the jaw line. Three facts make that wrong for a ring tool:

1. **The detector's mask is a filled blob.** I checked 25 detections: 0 holes in 22 of them. The two finger-ring holes (and the V-shaped gap between the
   shanks of the open `scissors_large`) are *inside* the mask, so the rule sees them as solid metal. The centroid of such a blob can be in air (32 of the 77
   `scissors_large` detections end up with the old point in a hole / the gap, e.g. scene 017), and the point "closest to it" is then a ring wall or the gap.
2. **The `span <= 70 mm` test pushes the point into the rings when the tool lies along the jaw line.** Along the jaw line the whole tool is 128 mm
   (small) / 164 mm (large) long, so no shank pixel passes; only the rings (about 26 mm across) do. The 21 Dec lab log is exactly that case:
   `scissors_small`, `axis_deg 9` / `7` ("lies ALONG the jaw line" warning), `width_mm 25.7` / `27.9`, pixel (294, 272) / (298, 272). The shank is 9 mm
   wide; 25.7 mm is the **outer diameter of a ring**. I re-created that condition from a clean saved picture (tool turned to 9 deg from the jaw line, moved to
   pixel 294, 272): old point = inside a ring hole, `width_mm` 27.6, `span` 69.0 mm (`docs/scissors_grasp/1_lab_case_small_axis9deg.jpg`).
3. Nothing looks at what the two finger pads actually touch. A pad is 22 mm wide; near the rings one pad lands on a ring wall, the other on the neck: the tool
   twists and slides.

If the scissors were already across the jaws (orientation "looked right"), the old rule puts the point on the shank near the centroid (42.8 mm from the ring
end, pivot -8.6 mm in the re-creation) - a decent point. Then the ring-area result needs another explanation: see section 4 (TCP).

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

## 3. Results on the saved pictures (`docs/scissors_grasp/report.md`, 144 detections, v2 weights)

Closing direction = perpendicular to the axis for old and new, so only the point differs.

| | scissors_small (67) | scissors_large (77) |
|---|---|---|
| old point lies in air (hole / gap) | 11 | 32 |
| old point passes the pad model, tool alone | 23 / 67 | 0 / 77 |
| new point passes, tool alone | 63 / 67 | 65 / 77 |
| new point passes, other tools of the picture respected | 53 / 67 | 62 / 77 |
| new point, `alone` / `apart` / `step0` pictures | 20 / 20 | 20 / 20 |
| median distance from the pivot | old 11.4 mm, new 1.7 mm | old 20.0, new 28.5 |
| quality, median (min) | 0.94 (0.31) | 0.48 (0.30) |

The remaining refusals are pictures where tools overlap (touching / on top / through / clutter): merged or half-hidden masks, no long axis, ring end
ambiguous. They are refused with the reason. With **today's fixed jaw line** (no turned gripper) the new rule accepts only tools lying within 10 deg of
perpendicular (13 / 67 small, 16 / 77 large) and refuses the rest, instead of grasping along the tool.

Large scissors: the quality is lower because the solid, flat contact starts about 26-30 mm past the pivot (the V-gap apex), on the jaw shank: the 22 mm pad
needs 6 mm of clearance from the gap. Not "around the pivot", but solid.

Pictures (left BEFORE with the old point and today's jaw line, right AFTER): `docs/scissors_grasp/*.jpg`. Debug layer on the page and in the PNGs:
red ring = old point, green cross = new point, magenta diamond = pivot, orange = ring end, cyan = blade end, grey line = long axis, white = closing
direction, green boxes = fingertips, yellow dots = expected contact points.

## 4. XY offset (reported, nothing compensated)

* **TCP.** `hand_eye.json` / `setup.script TCP_OFF` = (25, 0, 200) mm: the active TCP is `grip_cam_pen`, a pen, not the gripper (memory 20 Dec; the script says
  "the real TCP is not measured yet"). `PICK` drives **that TCP** to (x, y). The calibration points were touched with it, so the *pen tip* lands within
  1.6 mm (mean xy residual; max 2.3 mm). Where the **finger centre** is relative to the pen tip has never been measured. At the REF orientation tool x = base +y
  and tool y = base +x, so the 25 mm lies along base y, i.e. along the pad width and **along the scissors' axis when the scissors lie across the jaws**. A 25 mm
  error along the axis, toward the rings (the sign is not known), moves a point that is 43 mm from the ring end to 18 mm: into the rings (they end at about 28 mm). This fits "orientation looked right, target in the ring
  area" - but it is only a hypothesis until the offset is measured.
* **Wrist rotation.** The orientation work turns the tool about its z. A TCP offset rotates with it: the pen tip stays on the target, the finger centre swings
  on a circle of the radius between them (up to 25 mm radius, 35 mm for a 90 deg turn). Any Rz change has to come with the measured finger-centre offset.
  REF is also tilted 3.1 deg from vertical (tool z = -0.035, -0.042, -0.998): a 200 mm lever = 11 mm horizontal (already inside the calibration, because the touches were made at REF).
* **Calibration.** 9 points, mean 1.9 mm, max 2.5 mm; `table_z_mm` -14.14 is the mean of all points including a raised block (a few mm too high); PICK uses the
  tool's own mask depth, so this does not move the grasp point.
* **Jaw axis.** `jaw_axis` is the default `y` (no `grasp.json`), never verified. The lab log said "ALONG (9 deg)" while the fingers looked across the tool: if
  the fingers really close along tool **x**, put `{"jaw_axis": "x"}` in `data/calib/grasp.json` - then the old rule's jaw line was 90 deg wrong in the lab.

To measure (needs the robot, not done here): move the pen tip onto a sticker, with the gripper open read the horizontal (dx, dy) and vertical distance of
the middle between the fingertips from the pen tip, and which direction the fingers close.

## 5. Assumptions and open questions (ask before relying on them)

Assumed Robotiq 2F-85 **catalogue** values, not measured: pad width **22 mm**, opening **85 mm** (position "open 3" taken as fully open), 5 mm kept free on each
side (75 mm usable). The finger *thickness* is unknown and unused (the green boxes are drawn 8 mm deep, only for the picture). Constants at the top of
`grasp_point.py`. Please measure: the pad width, the finger thickness and the real opening at "open 3".

## 6. Files touched outside the new module

* `or_dashboard/arm_move.py` (+12 / -4): import, `dets = self.tools()...`, and one block in `plan()` after `G.grasp_point`: for the two ring classes call
  `GP.select(...)` (frame attribute `.color`), put `grasp_rule`, `grasp_quality`, `grasp_debug` in the plan, use its point or its reject reason; the plan
  log line gets `quality`. Orientation / angle code, the ALONG warning and the robot script are untouched.
* `or_dashboard/static/control.js` (+19), `control.css` (+10): draws `plan.grasp_debug`.
* Merge note: the orientation branch will also edit `plan()`; its turned jaw direction should be the `jpx` passed into `GP.select`.
