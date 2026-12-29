# Batch analysis: batch_surgical_v2_best_test+val_480_20261219_191651

135 frames with a card (45 scenes). Only shot_2 of each scene was labelled; shots 1 and 3 look almost the same. "Exact" = all 6 counts equal the card. Counts only: they do not check where a tool was found.

## a) Exact-count rate per group

| group | scenes | all shots | shot_2 only | shots 1 + 3 |
|---|---|---|---|---|
| TEST | 15 | 36 / 45 (80%) | 12 / 15 (80%) | 24 / 30 (80%) |
| VAL | 30 | 61 / 90 (68%) | 20 / 30 (67%) | 41 / 60 (68%) |
| TRAIN | 0 | - | - | - |

## b) TEST group, per tool

found = min(detected, card) per frame; missed = card - detected when short; extra = detected - card when over.

| tool | true (card) | found | missed | extra | found % |
|---|---|---|---|---|---|
| stick | 24 | 15 | 9 | 0 | 62% |
| scissors | 24 | 21 | 3 | 0 | 88% |
| round box | 18 | 18 | 0 | 0 | 100% |
| scissors_large | 24 | 24 | 0 | 0 | 100% |
| scissors_small | 21 | 21 | 0 | 0 | 100% |
| tweezers | 15 | 15 | 0 | 0 | 100% |
| **all** | 126 | 114 | 12 | 0 | 90% |

## c) Exact-count rate per scene type

| scene type | TEST | all frames |
|---|---|---|
| alone | 9 / 9 (100%) | 27 / 27 (100%) |
| apart | - | 15 / 18 (83%) |
| clutter | 3 / 6 (50%) | 6 / 18 (33%) |
| empty | 3 / 3 (100%) | 3 / 3 (100%) |
| on_top | 6 / 6 (100%) | 18 / 24 (75%) |
| stacked | 0 / 6 (0%) | 0 / 12 (0%) |
| step0 | - | 3 / 3 (100%) |
| through | 3 / 3 (100%) | 4 / 9 (44%) |
| touching | 12 / 12 (100%) | 21 / 21 (100%) |

## d) Contact sheets (check by eye: is a "missed" tool fully hidden under another?)

- `wrong_test.jpg`: every wrong TEST frame (9)
- `wrong_clutter_stacked.jpg`: 20 wrong clutter / stacked frames, any group, biggest count error first

Wrong TEST frames:

- 20261214/scene_034_clutter/shot_1 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 1 twz 1 - missed 1 stick, missed 1 sciss
- 20261214/scene_034_clutter/shot_2 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 1 twz 1 - missed 1 stick, missed 1 sciss
- 20261214/scene_034_clutter/shot_3 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 1 twz 1 - missed 1 stick, missed 1 sciss
- 20261214/scene_052_stacked/shot_1 (TEST): card stick 1 box 1 sc_L 1 sc_S 1 / found box 1 sc_L 1 sc_S 1 - missed 1 stick
- 20261214/scene_052_stacked/shot_2 (TEST): card stick 1 box 1 sc_L 1 sc_S 1 / found box 1 sc_L 1 sc_S 1 - missed 1 stick
- 20261214/scene_052_stacked/shot_3 (TEST): card stick 1 box 1 sc_L 1 sc_S 1 / found box 1 sc_L 1 sc_S 1 - missed 1 stick
- 20261214/scene_066_stacked/shot_1 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
- 20261214/scene_066_stacked/shot_2 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
- 20261214/scene_066_stacked/shot_3 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
