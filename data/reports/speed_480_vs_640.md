# imgsz 640 vs 480 - surgical_v2_best.pt, TEST + VAL scenes (45 scenes, 135 frames), 2026-12-19

On mains power (Win32_Battery BatteryStatus 2 = AC, 100 %), nothing else running, conf 0.35, same crop 39,31,604,387.
Runs: `batch_surgical_v2_best_test+val_20261219_191624` (640), `batch_surgical_v2_best_test+val_480_20261219_191651` (480), each with
its analysis.md and contact sheets.

## Time per frame (CPU)

| | 640 | 480 |
|---|---|---|
| 20-frame test on one saved picture | 116 ms | 83 ms |
| batch, 135 frames (crop + model + outlines), mean / median | 124 / 122 ms | 83 / 81 ms |

## Exact-count rate (all 6 counts equal the card)

| group | 640 | 480 |
|---|---|---|
| TEST (15 scenes, never trained) | 39 / 45 (87%) | 36 / 45 (80%) |
| VAL (30 scenes) | 67 / 90 (74%) | 61 / 90 (68%) |
| TEST + VAL | 106 / 135 (79%) | 97 / 135 (72%) |

## Per tool, found % (missed / extra), TEST + VAL

| tool | true | 640 | 480 |
|---|---|---|---|
| stick | 75 | 88% (m9 e8) | 84% (m12 e9) |
| scissors | 75 | 96% (m3 e6) | 89% (m8 e6) |
| round box | 69 | 100% (m0 e0) | 100% (m0 e0) |
| scissors_large | 69 | 91% (m6 e0) | 91% (m6 e0) |
| scissors_small | 63 | 95% (m3 e9) | 90% (m6 e6) |
| tweezers | 63 | 86% (m9 e0) | 90% (m6 e0) |
| **all** | 414 | **93%** (m30 e23) | **91%** (m38 e21) |

TEST only: 640 finds 117/126 (93%), 480 finds 114/126 (90%); stick 75% vs 62%.

## Per scene type, TEST + VAL

| type | 640 | 480 |
|---|---|---|
| alone | 27/27 | 27/27 |
| touching | 21/21 | 21/21 |
| apart | 15/18 | 15/18 |
| on_top | 15/24 | 18/24 |
| through | 9/9 | **4/9** |
| clutter | 7/18 | 6/18 |
| stacked | 6/12 | **0/12** |
| empty, step0 | 6/6 | 6/6 |

Reading: 480 is about 33% faster (124 -> 83 ms) and loses about 7 points of exact counts. The loss is in the hard scenes
(stacked 6 -> 0 of 12, through 9 -> 4 of 9): thin tools on top of others get missed at the lower resolution. Simple scenes are the same.
Small sample (45 scenes): a difference of 1-2 scenes is noise, the stacked / through drop is not.
