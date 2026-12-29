# Eval: v2/surgical_v2_best.pt, v3/surgical_v3_overlap_winner.pt, v3/surgical_v3_overlap_last.pt

conf 0.35, page detector (crop + de-dup), full frames. exact = all 6 counts equal the truth.

## (b) Old held-out set: the 15 TEST scenes x 3 shots of data/raw_usb (truth = the card)

clutter / on_top / stacked first.

| group | model | frames | exact count | found % (count) | extra |
|---|---|---|---|---|---|
| ALL | v2/surgical_v2_best.pt | 45 | 87% | 93% | 3 |
| ALL | v3/surgical_v3_overlap_winner.pt | 45 | 93% | 98% | 0 |
| ALL | v3/surgical_v3_overlap_last.pt | 45 | 93% | 98% | 0 |
| clutter | v2/surgical_v2_best.pt | 6 | 50% | 83% | 3 |
| clutter | v3/surgical_v3_overlap_winner.pt | 6 | 100% | 100% | 0 |
| clutter | v3/surgical_v3_overlap_last.pt | 6 | 100% | 100% | 0 |
| on_top | v2/surgical_v2_best.pt | 6 | 100% | 100% | 0 |
| on_top | v3/surgical_v3_overlap_winner.pt | 6 | 100% | 100% | 0 |
| on_top | v3/surgical_v3_overlap_last.pt | 6 | 100% | 100% | 0 |
| stacked | v2/surgical_v2_best.pt | 6 | 50% | 88% | 0 |
| stacked | v3/surgical_v3_overlap_winner.pt | 6 | 50% | 88% | 0 |
| stacked | v3/surgical_v3_overlap_last.pt | 6 | 50% | 88% | 0 |
| alone | v2/surgical_v2_best.pt | 9 | 100% | 100% | 0 |
| alone | v3/surgical_v3_overlap_winner.pt | 9 | 100% | 100% | 0 |
| alone | v3/surgical_v3_overlap_last.pt | 9 | 100% | 100% | 0 |
| empty | v2/surgical_v2_best.pt | 3 | 100% | - | 0 |
| empty | v3/surgical_v3_overlap_winner.pt | 3 | 100% | - | 0 |
| empty | v3/surgical_v3_overlap_last.pt | 3 | 100% | - | 0 |
| through | v2/surgical_v2_best.pt | 3 | 100% | 100% | 0 |
| through | v3/surgical_v3_overlap_winner.pt | 3 | 100% | 100% | 0 |
| through | v3/surgical_v3_overlap_last.pt | 3 | 100% | 100% | 0 |
| touching | v2/surgical_v2_best.pt | 12 | 100% | 100% | 0 |
| touching | v3/surgical_v3_overlap_winner.pt | 12 | 100% | 100% | 0 |
| touching | v3/surgical_v3_overlap_last.pt | 12 | 100% | 100% | 0 |

