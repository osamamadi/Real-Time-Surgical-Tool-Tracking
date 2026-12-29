# Step 2: which 3D measurements per tool are reliable? (2026-12-19)

**Data:** every saved RealSense frame in `tray_brain/vision/dataset/raw_usb/20261214`: 468 frames, 156 scenes × 3 shots.
Colour, depth aligned to colour in mm, and the colour intrinsics (no lens distortion: coefficients 0).
**Setup:** model `surgical_v2_best.pt` at conf 0.35, the training crop (39,31)–(604,387). 1354 tools detected.
The dataset was only read; nothing in it was written.
**Code:** `or_dashboard/pose3d.py` (the maths, reusable for step 3) and `or_dashboard/pose_study.py` (this study).
**All tables:** `numbers.md`. **Raw data:** `tools.csv` (one row per tool), `pairs.csv` (pairs of touching tools), `frames.csv` (the plane fit per frame).
**Pictures:** `examples/1..6_*.jpg`.

## Read this first: two limits of the data

1. **The 3 shots of a scene are almost the same picture.** They were taken about 0.6 s apart. Shot 1 and shot 3 differ by
   1.2/255 in colour and 0.27 mm in depth on average. So "repeatability" (the std over the 3 shots) measures **sensor noise
   with the tools not moved**. It is a lower bound. It says nothing about a tool that is picked up and put down again, or about
   a change in light or glare. The better estimate of real accuracy is the **size check across different placements**
   (section e): the same tool measured in ~80 different scenes.
2. **Nothing here is checked against a ruler or the robot.** Every "true size" below was measured by this same method in the
   scenes with one tool. That shows consistency, not absolute scale. One 5-minute lab check would fix this: measure the round
   box's diameter and the stick's length with a ruler. They should be 54 and 157 mm.

## Camera vs. table (plane fit)

| | this study (468 frames) | /usb page (one replay frame) |
|---|---|---|
| camera height above the table | **442.5 mm** (442.2–442.6, std 0.07) | 441.9 mm |
| camera tilt from the table normal | **3.66°** (3.58–3.72, std 0.02) | 3.58° |
| plane residual (= depth noise on the mat) | 0.85 mm std | – |
| inliers within 2 mm | 95 % | – |

The camera did not move all day. Over all frames the plane varies by **0.07 mm / 0.02°**, so it can be fitted **once every
few seconds** in real time, not on every frame (45 ms saved).

**Table frame used here.** The origin is the crop's top-left pixel cast onto the table, and Z points up from the table.
- **X** runs along the crop's left edge, towards the bottom of the picture.
- **Y** runs along the top edge, towards the right.
- It is right-handed, and every point in the crop has X, Y ≥ 0. Rz is measured from +X towards +Y.

**Your call:** the more natural "X to the right" would force Y to point up the picture (negative values in the crop) or Z to
point down. Say if you want that instead; it is one line. For the robot this frame is replaced by the calibration anyway.

## Results per measurement

"Shot std" = median over scenes of the std over the 3 shots (p90 = the bad scenes). Units are mm unless marked.

| # | measurement | how | typical value | shot std (median / p90) | across placements | verdict |
|---|---|---|---|---|---|---|
| a | **2D centre pixel** | mean of the mask pixels | – | 0.01–0.13 px / ≤ 0.54 px | – | **reliable** |
| a | **3D centre, camera frame** | deproject mask pixels that have depth, median | Z ≈ 440 | X,Y ≤ 0.18 / ≤ 0.41; Z rounds to whole mm | – | **reliable** (Z is the table distance minus 2–6 mm) |
| b | **X, Y in the table frame** | mask pixels cast onto the plane at the tool's mid-height, mean | 0–400 × 0–560 | 0.03–0.10 / ≤ 0.39 | not measurable (no ground truth) | **reliable** (noise); absolute accuracy unproven until the calibration |
| b | **Z = median height above the table** | median height of the tool's depth pixels | flat tools 1.4–2.3, round box 6.2 | 0.04–0.14 / ≤ 0.33 | – | **weak**: below the 0.85 mm depth noise plus the filters' blur; flat tools all look "2 mm" |
| b | **top height (p90)** | 90th percentile of height | flat 3.5–4.2; round box 20.5; on the box ~28 | 0.04–0.12 / ≤ 0.31 | – | **useful only to say "lying on something"** (> ~8 mm); not a thickness |
| c | **Rz (main axis)** | PCA of the plane-cast mask | – | ≤ 0.05° / ≤ 0.17° | – | **reliable** while the mask is whole |
| c | **Rz direction (which end)** | ring tools: the ring end is wider (ratio 5–9×). Stick and tweezers: the wider end, called only if ≥ 1.3× | ring tools 99 % called (15 weak); tweezers 99 %; **stick 85 %** (32 of 218 ambiguous, ratio 1.42) | direction flipped between shots: 2 of 304 scenes | – | **reliable for ring tools and tweezers**; **stick: usable, 15 % ambiguous** |
| d | **Rx / Ry (tilt of the tool)** | plane fit through the tool's own 3D points, in the table frame | flat tools: \|pitch\| 0.8° (p90 2.0), \|roll\| 1.6° (p90 5.0) | pitch 0.03–0.06° / ≤ 0.16°; roll up to 0.9° | lying on a tool: pitch p90 4.7°; on two: 7.0° | **weak**: a flat tool is ~0° and the noise is about the same size. In the CAMERA frame the tilt reads 3.6–5.4°, and that is the table's 3.66° tilt, not the tool. Round box 9–10° is meaningless (it is a bowl) |
| e | **length, width** | plane-cast mask, 0.5–99.5 % extent along / across the axis | see the size table | length 0.04–0.13 / ≤ 0.51 | **length error p90 2.3–3.0 mm**; width p90 ≤ 1.6, except sc_L 2.9 and **sc_S 9.0** | **reliable** for whole, visible tools; the best "is the mask right?" check |
| f | **grasp point** | ring tools: box joint from the width profile. Stick and tweezers: middle. Round box: centre | – | 0.04–0.09 / **up to 6.4 (sc_L), 1.9 (scissors), 1.4 (sc_S)** | – | **weak for ring tools**: the box-joint rule sometimes jumps to the next bin. Fine for the stick, tweezers and round box |
| f | **jaw angle** | perpendicular to the axis | = Rz + 90° | as Rz | – | **reliable** (follows Rz) |
| f | **opening needed** | mask width across the axis at the grasp point (± 3 mm) | stick 8, tweezers 12, scissors 10–14, round box 55 | 0.02–0.33 / ≤ 2.7 | – | **reliable** for the stick, tweezers and round box; **weak for ring tools** (follows the grasp point) |
| f | **free space on both jaw sides** | walk along the jaw line from the tool's edge to the next mask (dilated 2 px) or the crop edge, max 80 | median of the smaller side 29–58 | 0 / ≤ 3.3 | – | **reliable** (it is a mask computation) |
| g | **on top / under** | of two touching masks, the higher one at the meeting band (6 px), if the difference is > 2 mm | see below | – | – | **reliable only with the round box**; metal on metal mostly undecided |
| h | **visibility %** | area on the plane / median area of that tool alone | free tools 100 % (p10 93); tools the card says are UNDER: 82 % (p10 58, p90 103) | area 2–4 mm² | – | **useful hint**, not proof: the ranges overlap |
| i | **depth valid %** | share of mask pixels with a depth reading | 94–100 % median for every tool and scene type; round box lowest (86 % in "through"), single frames down to 28 % (`3_scene_020`) | 0–0.3 / ≤ 0.7 | – | **reliable**; on this mat with these filters glare is **rare**, but it does hit single frames. That is why it belongs in the confidence mark |

### e) Size reference per tool (single-tool step-0 scenes + "alone" scenes, 21 frames each, median)

| tool | length mm | width mm | area mm² |
|---|---|---|---|
| stick | 156.6 | 8.6 | 1139 |
| scissors | 139.5 | 63.0 | 2670 |
| round box | 54.1 (Ø) | 52.7 | 2436 |
| scissors_large | 160.1 | 72.6 | 2847 |
| scissors_small | 124.6 | 44.6 | 2059 |
| tweezers | 126.1 | 16.6 | 805 |

Across ~80 different placements per tool, the length is within **±3 mm (p90)** of these. The width of scissors_small varies more
(p90 9 mm): it is sometimes slightly open, or merged with a neighbour.

### g) On top / under, checked against the card (274 touching pairs with a card relation)

| | pairs | right | wrong | undecided |
|---|---|---|---|---|
| "a ON b", **with the round box** | 75 | **62** | **0** | 13 |
| "a ON b", **metal on metal** | 112 | 7 | 0 | **105** |
| "a THROUGH b's ring" | 45 | 3 | 3 | 39 |
| side by side (no relation): wrong "on top" calls | 165 | – | 35 false calls | – |

Why: a tool lying on another metal tool is only 2–3 mm higher. That is about the depth noise, and the spatial filter blurs the
edge. Median top-minus-under height for "on" pairs: 1.3 mm. With the round box the step is ~20 mm and it works.
- **Lowering the threshold doesn't help:** at 1.5 mm it is 76 right, 3 wrong and 47 false calls; at 3 mm it is 62 right, 0 wrong and 17 false calls.
- **Fix needed:** depth cannot decide metal-on-metal at this camera distance. It needs a picture cue (which outline runs
  through the crossing, or the lower tool's visibility drop), or a small on-top model trained on the card truth we already have.

### Mask quality decides everything

The shape numbers come from the mask, so a bad mask gives a confident wrong pose. Both cases are visible in the examples:
- `4_scene_011_on_top.jpg`: the model missed the tweezers lying on the large scissors, and the scissors' mask is split in two,
  so its axis runs off the tool.
- `6_scene_034_clutter.jpg`: a second "scissors_small" (really the regular scissors) has a mask across the round box, so its
  arrow and grasp point are nonsense.

Also: **12 % of tools touch the crop edge** (160 of 1354). Their length, direction and grasp point are not trusted; they are
flagged `at_crop_edge`.

## What I would show (step 3)

**Green (show):**
- 2D centre; X, Y (table frame); camera-frame X, Y, Z
- Rz with its direction for the ring tools and tweezers; for the stick, only when it isn't ambiguous (otherwise show "±180")
- length and width (with a ✓ when within ±5 mm of the tool's reference)
- jaw angle
- opening for the stick, tweezers and round box
- free space on both sides
- depth valid %
- "on top" for pairs with the round box

**Orange (show, marked as an estimate):**
- grasp point and opening for ring tools (heuristic; needs your eye check on the pictures)
- visibility %
- top height, as "lying on something" only (> 8 mm)

**Don't show yet:**
- median Z as tool height
- Rx / Ry (≈ 0 for flat tools and as big as the noise)
- metal-on-metal "on top"
- anything for a tool at the crop edge or with a failed size check

**Confidence mark per tool (proposal):**
- **green:** depth valid ≥ 80 %, length within ±5 mm of its reference, not at the crop edge, detected in the last N frames
  with a stable Rz
- **orange:** one of these fails
- **grey:** no depth, or the tool is at the crop edge

The 3-shot std is too small to grade anything on. In real time, the std over the last ~10 live frames would be the
honest noise number.

## What else we can measure (ideas)

1. **Mask-quality gate:** length, width and area vs. the tool's reference, and whether the mask is one piece. This catches split
   masks, merged masks and misnamed tools before they reach the pose (both examples above would be caught).
2. **Box-joint keypoint:** label the box joint and the tips once and train a pose (keypoint) head. That would replace the
   width-profile guess for the ring tools' grasp point, and also give "scissors open / closed" (the ring gap).
3. **On-top from the picture:** we already have truth for 274 pairs (the cards' "a on b" relations). A tiny classifier on the
   crossing region would beat depth for metal on metal.
4. **Live jitter:** the std of X, Y and Rz over the last 10 live frames, shown as ± per value: the real noise, not the
   3-shot one.
5. **Tool-to-tool spacing / "pickable first":** free space, on top, and visibility combined into one order of which tool to
   take first (no motion, just a list).
6. **Table check:** camera height and tilt every few seconds. If they change by > 2 mm / 0.3°, the camera was bumped, so warn
   before trusting X, Y.

## Speed (for real time, CPU)

- **Per frame with 5 tools:** plane fit 45 ms, all measurements 27 ms, on-top 23 ms, on top of the model's ~120 ms.
- **Fitting the plane once every few seconds** brings the extra cost to about 50 ms per frame.

## The 6 example pictures (`examples/`)

Each tool shows its outline, a white or coloured axis arrow (ring → tip, or wide → narrow end; double-headed = ambiguous), a
yellow grasp point, a red jaw line as long as the opening + 10 mm, and its Rz, top height, opening, free space and depth valid %.
The table axes X and Y are drawn at the origin.

| file | what to look at |
|---|---|
| `1_scene_015_alone.jpg` | a single scissors_small: axis and direction are right, but the grasp point sits at the edge of the rings, **too far back** (the joint is a bit further towards the tip) |
| `2_scene_100_apart.jpg` | 5 tools apart: arrows, grasp points, free space; the round box has no axis |
| `3_scene_020_touching.jpg` | touching tools: free space drops on the touching side (stick 14 mm, scissors 27 mm). The scissors have only **28 % depth** in this frame: glare does happen on single frames |
| `4_scene_011_on_top.jpg` | **failure:** missed tweezers and a split mask on the large scissors (axis off the tool) |
| `5_scene_012_stacked.jpg` | scissors lying on the round box: top 29 mm (works). The large scissors at the top edge are flagged `at_crop_edge` (their rings are outside) |
| `6_scene_034_clutter.jpg` | **failure:** a misnamed tool (scissors as a 2nd scissors_small) with a mask across the box, and the stick missed |

**Please check by eye** whether the yellow grasp point sits on the box joint of the ring tools.
