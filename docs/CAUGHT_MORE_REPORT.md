# Why "caught more than one" when only one tool was there (30 Dec 2026)

Data: `data/app/arm_commands.jsonl` up to 30 Dec 08:19, the four view pictures of 28 Dec, the saved table pictures, the real script text on the fake arm.
Opening in mm = 85 x (230 - pos) / 227. "Too wide" = closed opening minus the width the picture promised.

## 1. Short answer
1. **Your guess (TCP_ERR a few mm off) is not the cause.** TCP_ERR may be about 1.5 mm off, but that cannot make these widths.
2. All failures happen at one place of **wrist 3: +39 to +78 deg**. There 10 of 10 closings stopped 8-26 mm too wide, with all four kinds of tools.
   Everywhere else with the same script 10 of 10 closed within 1 mm of the expected width or narrower.
3. In that zone **the fingers were stopped by something that is not the tool**. The three "OK" picks there (scissors, -117 / -118 deg) came home empty too.
4. What stops them is **not proven**: the table (fingertips rubbing at 1-2 mm height) or something on the hand (a cable pulled tight). Section 4 decides it in 5 minutes.
5. The limit `m` did its job: loosening it would have reported empty grabs as good ones. `finger_fit.py` is unchanged and there is no new TCP_ERR yet.

## 2. The picks with script v12 (29 / 30 Dec, grip force 60, without the round box)
| Wrist 3 at the spot | Turn | Tool | Height mm | Closed at pos | Too wide by mm | Result |
|---|---|---|---|---|---|---|
| 39 ... 45 | -87, -99, -102, -102 | small scissors | 1 | 169, 179, 182, 178 | 13, 10, 9, 10 | caught more |
| 64 | -98 | tweezers | 2 | 168 | 19 | caught more |
| 72 ... 74 | -117, -118, -118 | scissors | 1 | 167, 168, 170 | 8, 9, 8 | "OK", but empty at HOME |
| 74, 78 | -130, -130 | large scissors | 1 | 151, 148 | 25, 26 | caught more |
| -92 ... -1 | 52, 17, -22, -7, -19, 0, 0, -55 | stick, scissors, small scissors | 1-3 | 190-221 | -2 ... +1 | right width (3 of them slipped out later) |
| -225, -213 | 180, 180 | tweezers | 2 | 221, 220 | -3, -6 | held |

Two more picks (stick, 30 Dec 08:15) ended with a contact and have no width.

**Do not compare with all of 28 Dec.** Until 15:54 that day the grip force was 0; the lab note in the script says it "stopped early at 1 mm height (fingertips dragging on the
table)". The wide closings at turn 0 (small scissors 185 / 190, large scissors 154, at height 1; 208 and 210 at height 3) are from that time. TCP_ERR was 0 until 15:46.
After 15:54 (force 60, scripts v9-v11) 14 closings: 12 fine, 2 too wide: scissors at turn 0, height 1 (15 mm, came home empty) and scissors at +81 (9 mm, held).
Turns of -87 ... -130 were never used before v12: v12 prefers the way with the least wrist turning.

## 3. The explanations, one by one
**(a) TCP_ERR wrong - rejected as the cause.** An error e moves the fingers by -(I - R(turn)) e. How far along the tool must they be moved to close that wide? (Median shapes, 27-33 pictures per tool.)

| Tool | Needed move along the tool |
|---|---|
| small scissors | 13-14 mm towards the rings |
| scissors | 1-3 mm towards the rings |
| large scissors | 55 and 75 mm towards the rings |
| tweezers | impossible: nowhere wider than about 14 mm closed (18 mm in the mask), but closed at 23 mm |

- These turns are nearly the same, so one e would move all four about equally. The best e of a full search (+-25 mm) is about (0, 13) mm and still misses 6 of 22 picks by more than 4 mm. It moves the scissors into the rings.
- The pictures measure it separately. Table marks seen from HOME and from poses A, B2 and C (wrist turned about 90 deg; 10-12 matches each) give (1.5 ... 2.0, -26.0 ... -26.3) mm instead of (0.9, -25).
  The difference is **about (0.9, -1.2) mm, 1.5 mm**; scatter 0.3 mm. It is one visit and one turn, so a common error of about 1 mm is possible. At 180 deg that is 3 mm at the fingertips.

**(b) Grasp point - not the cause.** Five of the seven failures used the normal point (moved 0 mm). The two large-scissors picks were moved 34 and 14 mm to a thin part (5 mm), and still closed at 30 mm.

**(c) Expected width, `m`, height - the expected width is right.** In the good zone the closed width is never more than 1 mm over it. A higher or lower grip of the same tool cannot give 23 mm on tweezers.

**(d) Wrong command for negative turns - rejected.** The real script text on the fake arm at 16 turns (-130 ... +180), two places: the finger middle ends within 0.001 mm of the target, the real turn is exact, and
the script's shift is exactly minus the PC's picture correction (example: -99 deg: (25.73, -28.02) and (-25.73, 28.02)).

**(e) Something stops the fingers - likely.** For it: any tool, always 18-31 mm, nothing held afterwards. Two candidates:
- **The table.** By the public 2F-85 shape the fingertips sink about 14 mm while closing and are lowest when 10-30 mm open; the hand is also tilted 3 deg, so one finger is lower. That is just where they stopped.
  At (-400, 92) nearly closed fingers touched something twice at height 1 and not at height 3 (30 Dec, 08:15 / 08:16). The table's touch points differ by 2.4 mm in height.
  Against it: it does not explain why only this wrist zone fails; small scissors at almost the same place closed well at +88 deg.
- **A cable or the camera on the hand.** This is the most the wrist winds in the plus direction, and nobody closed the gripper there before 29 Dec. Against it: there is no direct sign of it in the log.

| Proven (by the log or the script) | Likely | Only possible |
|---|---|---|
| tied to wrist 3 at +39 ... +78 deg; not the script's formula; not the expected width; one TCP_ERR cannot explain it | something other than the tool stops the fingers; TCP_ERR is good to about 1.5 mm | table friction or a cable; a real second tool for the tweezers and large scissors (a neighbour was 4 mm from the fingers; not for the two fully open small-scissors failures) |

## 4. The lab test that decides it (Manual, about 5 minutes)
Only the small scissors on the table, turned until the page says a turn of about -99. STOP within reach. Look at the cables when the hand has turned.
1. **Grasp height 20**, click it. The fingers close in the air above it. Expected: "Missed". If it says "Caught more than one": something **on the hand** stops them. Look at the cable; do not go on.
2. **Grasp height 3**, click it. If it is held now, the **table** was the cause: use 3 mm.
3. **Grasp height 1** (empty field), click it: the old failure should come back.

Until then: after "caught more" take the other way round (Auto's `avoid` does that). The turns +33 ... +88 worked. Since today tweezers are not turned 180 deg for their end any more, so
some of the -98 / 180 deg turns in this log will not come back.

## 5. Measuring TCP_ERR: `or_dashboard/tools/tcp_offset_lab.py`
It clicks on the running page like a person: pick the round box, put it down turned 180 / 90 / 270 / 0 deg, look from HOME where it landed. 2 x 4 rounds.

The algebra, in the calibration's frame. e = real tip error - TCP_ERR; d = what the fingers miss at turn 0. At HOME the wrist is not turned, so the PC adds no correction.
- Fingers sent to X with turn a stand at X + d - (I - R(a)) e.
- Closing pushes the box to the middle along the closing line n and leaves it where it is across it. For a pick at X1 (turn a, box at B) and a put-down at X2 (turn b):
  landed = X2 + d - (I - R(b)) e + R(b - a) (I - n n') (B - X1 - d + (I - R(a)) e)
- The box is always picked at one turn, so only **f = e - d** is known in both directions. That is the part that changes with the turn, and also what the PC's correction of turned pictures needs.
  New TCP_ERR = old + f. The rest is a fixed offset, the same at every turn; its part along n is printed too.
- One turn alone hides a part of f, so 180 and 90 or 270 are both needed. The 0 deg rounds are a control.

On the fake lab: put in (3.0, -2.0), found (2.96, -2.03); put in (-1.5, 3.5) plus 1.2 mm at turn 0, found (-1.52, 3.48) and 1.21; put in 0, found 0.0. A passing fake robot is not proof.
It asks for a new script only if the correction is at least 1.5 mm and bigger than its uncertainty.

**Steps**
1. Desktop icon, Manual, direction "Tray -> Table", Home, gripper empty. Only the round box on the table, near the middle of the picture, 12 cm free around it.
2. `.venv\Scripts\python -m or_dashboard.tools.tcp_offset_lab`, read what it says, press Enter. Hands off. Ctrl+C or the page's STOP ends it. After any refusal or error it stops by itself and does not try again.
3. It prints old value, measured value, uncertainty and whether a change is worth it, and saves `data/calib/tcp_err_measured_<date>.json`.
4. Only if it says so: `... tcp_offset_lab --write-tcp-err <that json> --into robot\versions\v13`. It changes only the two numbers, turns them to that script's REF (new HOME: -25 deg), refuses v12 and older, never deploys.

## 6. What must change together with new numbers
- `robot/motion_constants.tcp_error_m()` reads **versions/v9** by default and `arm_move.py` calls it without a path. Today v9 and v12 have the same numbers; with v13 the PC would keep the old ones. It must read the script the robot runs.
- Pointing at v12 today: `tray.SCRIPT`, `finger_fit.SCRIPT`, `robot/tracker_app.SCRIPTS_DIR`, `robot/tools/tray_path_check.SETUP`; the tests' `kin_rig.TCP_ERR`.
- `data/calib/tray_position.json` and the script's tray area were made with the old correction (24.1, 25.5). A change D of TCP_ERR moves them by (R(89) - I) D; for (0.9, -1.2) that is about 2 mm. Save the tray's place again.
- v13 needs its own VERSION text, or the PC cannot tell which numbers the robot has. The tool compares VERSION and REF of robot, script and calibration and refuses when they do not match.
