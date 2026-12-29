# View poses A / B2 / C, one visit each, 28 Dec 2026 (10 colour + depth pictures per pose, plus HOME)

Pictures: `HOME_1/ A_1/ B2_1/ C_1/`, side by side `A_v2_v3.png B2_v2_v3.png C_v2_v3.png`, `tips.png`, `A_tray_then_and_now.png`.
All 7 moves arrived within 0.002 deg. No repeat visits (one per pose).

| | A | B2 | C |
|---|---|---|---|
| camera above table mm / tilt deg | 452 / 3.7 | 444 / 3.7 | 451 / 3.7 |
| no-depth strip, px | 95 | 97 | 97 |
| room around the tray now, mm L / R / T / B | 109 / 0 / 0 / 37 | 100 / 0 / 0 / 30 | 115 / 0 / 0 / 41 |
| with the tray centred: meets 20 mm everywhere | short 1.5 mm top/bottom | no (15 mm) | yes (20 mm) |

All three: tray runs into the right and top edges as it lies now (it was moved since U).

## v2 and v3 at 0.35, full picture

Both find all 6 tools in 10 of 10 at every pose; exactly 6 objects inside the tray in every picture. 1-4 extra boxes per picture are objects
OUTSIDE the tray (black box, blue items): at the tray pose only what is inside the tray must count.

| mean confidence A / B2 / C | v2 | v3 |
|---|---|---|
| scissors_large | 0.91 0.91 0.90 | 0.90 0.89 0.88 |
| scissors | 0.88 0.89 0.90 | 0.71 0.58 0.61 |
| scissors_small | 0.90 0.88 0.91 | 0.85 0.87 0.90 |
| stick | 0.77 0.78 0.79 | 0.77 0.80 0.81 |
| tweezers | 0.69 0.61 0.70 | 0.57 0.59 0.59 |
| round box | 0.94 0.94 0.94 | 0.94 0.95 0.91 |

Tweezers mask: v2 continuous, v3 broken into pieces. Both stop a few pixels (about 2-6 mm) short of the tweezers and stick tips.

## The 25 mm gripper offset: confirmed by these pictures

Five objects seen from HOME (the calibration view) and from A, unmoved: A reads 39 mm off (dx -25, dy -31) before correction. The estimate
(TCP_ERR 0.9, -25 mm) predicts 35 mm (dx -24, dy -26). After the app's correction 5 mm remain (2-12 mm over object heights 0-25 mm).
This is a picture check, not the finger / ruler check.
