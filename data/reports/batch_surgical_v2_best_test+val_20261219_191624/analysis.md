# Batch analysis: batch_surgical_v2_best_test+val_20261219_191624

135 frames with a card (45 scenes). Only shot_2 of each scene was labelled; shots 1 and 3 look almost the same. "Exact" = all 6 counts equal the card. Counts only: they do not check where a tool was found.

## a) Exact-count rate per group

| group | scenes | all shots | shot_2 only | shots 1 + 3 |
|---|---|---|---|---|
| TEST | 15 | 39 / 45 (87%) | 13 / 15 (87%) | 26 / 30 (87%) |
| VAL | 30 | 67 / 90 (74%) | 23 / 30 (77%) | 44 / 60 (73%) |
| TRAIN | 0 | - | - | - |

## b) TEST group, per tool

found = min(detected, card) per frame; missed = card - detected when short; extra = detected - card when over.

| tool | true (card) | found | missed | extra | found % |
|---|---|---|---|---|---|
| stick | 24 | 18 | 6 | 0 | 75% |
| scissors | 24 | 21 | 3 | 0 | 88% |
| round box | 18 | 18 | 0 | 0 | 100% |
| scissors_large | 24 | 24 | 0 | 0 | 100% |
| scissors_small | 21 | 21 | 0 | 3 | 100% |
| tweezers | 15 | 15 | 0 | 0 | 100% |
| **all** | 126 | 117 | 9 | 3 | 93% |

## c) Exact-count rate per scene type

| scene type | TEST | all frames |
|---|---|---|
| alone | 9 / 9 (100%) | 27 / 27 (100%) |
| apart | - | 15 / 18 (83%) |
| clutter | 3 / 6 (50%) | 7 / 18 (39%) |
| empty | 3 / 3 (100%) | 3 / 3 (100%) |
| on_top | 6 / 6 (100%) | 15 / 24 (62%) |
| stacked | 3 / 6 (50%) | 6 / 12 (50%) |
| step0 | - | 3 / 3 (100%) |
| through | 3 / 3 (100%) | 9 / 9 (100%) |
| touching | 12 / 12 (100%) | 21 / 21 (100%) |

## d) Contact sheets (check by eye: is a "missed" tool fully hidden under another?)

- `wrong_test.jpg`: every wrong TEST frame (6)
- `wrong_clutter_stacked.jpg`: 17 wrong clutter / stacked frames, any group, biggest count error first

Wrong TEST frames:

- 20261214/scene_034_clutter/shot_1 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 2 twz 1 - missed 1 stick, missed 1 sciss, extra 1 sc_S
- 20261214/scene_034_clutter/shot_2 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 2 twz 1 - missed 1 stick, missed 1 sciss, extra 1 sc_S
- 20261214/scene_034_clutter/shot_3 (TEST): card stick 1 sciss 1 box 1 sc_L 1 sc_S 1 twz 1 / found box 1 sc_L 1 sc_S 2 twz 1 - missed 1 stick, missed 1 sciss, extra 1 sc_S
- 20261214/scene_066_stacked/shot_1 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
- 20261214/scene_066_stacked/shot_2 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
- 20261214/scene_066_stacked/shot_3 (TEST): card stick 1 sciss 1 box 1 sc_S 1 / found sciss 1 box 1 sc_S 1 - missed 1 stick
