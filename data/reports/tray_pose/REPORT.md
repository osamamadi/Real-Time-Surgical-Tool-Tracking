# TRAY view pose - investigation, 28 Dec 2026

Nothing moved by the PC, nothing deployed, no script / limit / calibration / page change. The dashboard was closed (user's OK) to use the camera.

## Measured at U (joints match U within 0.02 deg)

Files: `U/color_00..09.png`, `U/depth_00..09.png`, `U/meta.json`, `U/tray_outline.png`, `U/detect_full.png`, `U/detect_train_crop.png`.

- Camera 385 mm above table_z, tilt 7.3 deg.
- Tray (outline read by eye, about +-3 mm): about 310 x 258 mm, centre base (-316, -136), long side 4 deg from base x. Rim top 58 mm above table_z, floor 8 mm.
- Cut off at U: top-left corner (about 30 px), top-right barely. The whole top rim leaves the picture.
- Corners (base mm): (-476, -18), (-171, 3), (-151, -258), (-466, -273).
- No depth left of about column 110 (about 95 px at HOME height).
- Table around the tray reads 2.4 mm above table_z (calibration holds at this pose).

## Model v2 at U (10 pictures)

All 6 found in 10/10, one name each, no duplicates, all above the page thresholds.

| tool | full picture | training crop |
|---|---|---|
| scissors_large | 0.92 | 0.89 |
| tweezers | 0.73 | 0.55 |
| stick | 0.84 | 0.83 |
| round box | 0.93 | 0.96 |
| scissors_small | 0.90 | 0.90 |
| scissors | 0.82 | 0.77 |

The tray crop is the whole picture at U. Mask stability 0.91-0.99; a few small stray fragments. Names not confirmed by a person.

## Claims checked

- Arm model against the real arm: 0.8 mm / 0.35 deg at U, 0.6 mm / 0.37 deg at HOME.
- HOME 444 mm, 4.0 deg: confirmed. U 385 mm, 7.3 deg, wrist 3 -192 deg: confirmed.
- B: height and tilt right, but the picture is turned 90 deg from U, so the tray does NOT fit (sticks out 3 mm top, 14 mm bottom; 20 mm margin needed).
- U's picture direction at HOME height and tilt: no arm solution (11 fitting camera positions, 60 seeds each). Confirmed.
- Only the direction turned 180 deg from U fits and is reachable.

## Candidates (predicted, not measured)

| | U (now) | B | A (recommended) | B2 | C |
|---|---|---|---|---|---|
| joints | 9.8, -66.8, 25.0, -48.7, -81.4, 93.8 | -8.6, -103.2, 51.6, -40.2, -87.1, 345.4 | -29.5, -76.8, 20.0, -32.8, -87.3, 238.8 | -28.2, -74.5, 20.0, -34.1, -87.5, 239.6 | -29.8, -84.1, 30.0, -37.4, -87.5, 239.3 |
| camera above table mm | 385 | 444 | 452 | 444 | 452 |
| tilt deg | 7.3 | 4.0 | 4.0 | 4.0 | 4.0 |
| whole tray, 20 mm margin | no | no | yes (24 mm or more) | yes (22) | yes (22) |
| spare beside no-depth strip mm | cut | 12 | 14 | 9 | 14 |
| wrist 3 from HOME deg | -192 | +60 | -47 | -46 | -46 |
| largest joint move from HOME | 192 | 64 | 47 | 46 | 46 |

A is "HOME height above the tray floor" (444 + 8): tools are as far from the camera as at HOME.

## Clearance and path (rough model: generous spheres / capsules)

- A: gripper + camera to forearm 59 mm, upper arm 74, base 214; HOME to A path keeps these; gripper stays 203 mm above rim height.
- Way back U to HOME in one move: forearm -1 mm in this model. Wrist 3 alone first, then HOME: 9 mm or more.
- Not checked: the real D415 mount shape (the CAD folder holds the old Eyes camera), the cable, installation joint limits, the object left of the tray (no depth there).

## Coordinates

- If the 25 mm TCP estimate is real, an uncorrected view shifts 34 mm at U, 2 mm at B, 35 mm at A (A is turned 90 deg from HOME). The app already corrects this from TCP_ERR; if the estimate is wrong the correction itself is wrong by 35 mm.
- Encouraging, not a measurement: a turned pick (128 deg) caught the stick today.
- T_flange_cam: no full recalibration expected.

3-point touch check (at the chosen pose): three small dots on the tray floor near base (-370, -90), (-250, -90), (-310, -190). The PC computes each from the picture. The user freedrives the closed fingertips onto each dot (tool straight down, turned as at HOME); the PC reads the TCP (read only). Pass: each within 5 mm.

## Placing in the tray (report only)

- Gripper straight down: all 25 test points of the inner floor reachable, at floor height and at table+100.
- Today's box (y >= -81) holds only 5 of them. Needed: y down to about -235. That area is outside the calibrated points.
- The tray floor is 8 mm above the table: today's 3 mm put-down would press 5 mm into it. The tray needs its own floor height (table + 8).
- Travel at table+100 is 42 mm above the rim. Keep tool centres 50 mm or more from the outer edge.
- The tray need not move.

## For the plan after the choice

At the TRAY pose the training crop would cut the tray: use the full picture there.
