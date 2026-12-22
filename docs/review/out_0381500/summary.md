# jaw_axis = x (provisional offline assumption)

## scissors_small

**all pictures** (67 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 67 (no check) | 10 | 53 |
| **valid finger contacts** (pad model, neighbours respected) | 3 | 10 | 53 |
| valid finger contacts, tool alone | 9 | n/a | n/a |
| point inside a hole / gap (= in air) | 11 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 57 | 14 |
| of these: rejected because a neighbour is in the pad path | - | 2 | 11 |
| original point judged invalid because a neighbour is in the way | 28 | - | - |
| distance from pivot, mm (median / p90) | 10.1 / 36.6 | 14.0 / 45.2 | 2.1 / 45.7 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.42 / 0.46 / 0.66 / 0.92 / 0.96 | 0.45 / 0.62 / 0.93 / 0.94 / 0.96 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 5  0.6-0.8: 0  0.8-1.0: 5 | 0.0-0.2: 0  0.2-0.4: 3  0.4-0.6: 9  0.6-0.8: 7  0.8-1.0: 34 |

A: why the original point is not a valid contact: blocked x28; not_flat x27; no_contact x5; hole_near x1; ring end ambiguous: the holes say one end, the widths the other x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no long axis (elongation 1.5) x1
B rejection reasons: jaws not across the tool (tilt) x52; axis / ring end not recognised x3; neighbour in the pad path x2
C rejection reasons: neighbour in the pad path x11; axis / ring end not recognised x3

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 53 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 6.7 deg, 1 > 3 deg; rechecked at the chosen point 1 of 53 fail (borderline choices); orientation refused 0.

**alone / apart / step0 (no overlapping tools)** (20 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 20 (no check) | 3 | 20 |
| **valid finger contacts** (pad model, neighbours respected) | 1 | 3 | 20 |
| valid finger contacts, tool alone | 2 | n/a | n/a |
| point inside a hole / gap (= in air) | 5 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 17 | 0 |
| of these: rejected because a neighbour is in the pad path | - | 0 | 0 |
| original point judged invalid because a neighbour is in the way | 3 | - | - |
| distance from pivot, mm (median / p90) | 11.1 / 37.1 | 1.5 / 2.4 | 0.6 / 9.5 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.88 / 0.91 / 0.96 / 0.96 / 0.96 | 0.70 / 0.93 / 0.94 / 0.96 / 0.96 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 0  0.6-0.8: 0  0.8-1.0: 3 | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 1  0.6-0.8: 2  0.8-1.0: 17 |

A: why the original point is not a valid contact: not_flat x13; blocked x3; no_contact x2; hole_near x1
B rejection reasons: jaws not across the tool (tilt) x17
C rejection reasons: none

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 20 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 0.3 deg, 0 > 3 deg; rechecked at the chosen point 0 of 20 fail (borderline choices); orientation refused 0.

**overlapping: touching / on top / stacked / through / clutter** (47 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 47 (no check) | 7 | 33 |
| **valid finger contacts** (pad model, neighbours respected) | 2 | 7 | 33 |
| valid finger contacts, tool alone | 7 | n/a | n/a |
| point inside a hole / gap (= in air) | 6 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 40 | 14 |
| of these: rejected because a neighbour is in the pad path | - | 2 | 11 |
| original point judged invalid because a neighbour is in the way | 25 | - | - |
| distance from pivot, mm (median / p90) | 9.9 / 36.2 | 34.4 / 48.2 | 6.3 / 52.8 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.42 / 0.44 / 0.47 / 0.68 / 0.90 | 0.41 / 0.47 / 0.87 / 0.94 / 0.94 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 5  0.6-0.8: 0  0.8-1.0: 2 | 0.0-0.2: 0  0.2-0.4: 3  0.4-0.6: 8  0.6-0.8: 5  0.8-1.0: 17 |

A: why the original point is not a valid contact: blocked x25; not_flat x14; no_contact x3; ring end ambiguous: the holes say one end, the widths the other x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no long axis (elongation 1.5) x1
B rejection reasons: jaws not across the tool (tilt) x35; axis / ring end not recognised x3; neighbour in the pad path x2
C rejection reasons: neighbour in the pad path x11; axis / ring end not recognised x3

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 33 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 6.7 deg, 1 > 3 deg; rechecked at the chosen point 1 of 33 fail (borderline choices); orientation refused 0.

## scissors_large

**all pictures** (77 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 77 (no check) | 10 | 62 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 10 | 62 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 28 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 67 | 15 |
| of these: rejected because a neighbour is in the pad path | - | 2 | 4 |
| original point judged invalid because a neighbour is in the way | 25 | - | - |
| distance from pivot, mm (median / p90) | 20.0 / 41.6 | 28.1 / 31.0 | 28.4 / 57.3 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.45 / 0.47 / 0.49 / 0.61 / 0.76 | 0.41 / 0.43 / 0.47 / 0.49 / 0.54 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 7  0.6-0.8: 3  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 5  0.4-0.6: 52  0.6-0.8: 5  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x41; blocked x25; hollow x4; ring end not recognised (no ring holes found, both ends equally wide) x2; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.2) x1; no long axis (elongation 1.4) x1; hole_near x1
B rejection reasons: jaws not across the tool (tilt) x59; axis / ring end not recognised x6; neighbour in the pad path x2
C rejection reasons: axis / ring end not recognised x6; jaws not across the tool (tilt) x5; neighbour in the pad path x4

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 62 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.2 deg, max 89.5 deg, 9 > 3 deg; rechecked at the chosen point 2 of 62 fail (borderline choices); orientation refused 0.

**alone / apart / step0 (no overlapping tools)** (20 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 20 (no check) | 5 | 20 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 5 | 20 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 11 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 15 | 0 |
| of these: rejected because a neighbour is in the pad path | - | 0 | 0 |
| original point judged invalid because a neighbour is in the way | 2 | - | - |
| distance from pivot, mm (median / p90) | 23.0 / 42.0 | 29.2 / 37.4 | 28.8 / 43.4 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.43 / 0.46 / 0.49 / 0.49 / 0.51 | 0.42 / 0.46 / 0.48 / 0.49 / 0.49 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 5  0.6-0.8: 0  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 20  0.6-0.8: 0  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x15; hollow x3; blocked x2
B rejection reasons: jaws not across the tool (tilt) x15
C rejection reasons: none

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 20 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.1 deg, max 4.8 deg, 1 > 3 deg; rechecked at the chosen point 0 of 20 fail (borderline choices); orientation refused 0.

**overlapping: touching / on top / stacked / through / clutter** (57 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 57 (no check) | 5 | 42 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 5 | 42 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 17 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 52 | 15 |
| of these: rejected because a neighbour is in the pad path | - | 2 | 4 |
| original point judged invalid because a neighbour is in the way | 23 | - | - |
| distance from pivot, mm (median / p90) | 17.9 / 41.5 | 19.8 / 27.9 | 28.1 / 58.1 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.47 / 0.47 / 0.64 / 0.75 / 0.78 | 0.39 / 0.42 / 0.46 / 0.49 / 0.64 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 2  0.6-0.8: 3  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 5  0.4-0.6: 32  0.6-0.8: 5  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x26; blocked x23; ring end not recognised (no ring holes found, both ends equally wide) x2; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.2) x1; hollow x1; no long axis (elongation 1.4) x1; hole_near x1
B rejection reasons: jaws not across the tool (tilt) x44; axis / ring end not recognised x6; neighbour in the pad path x2
C rejection reasons: axis / ring end not recognised x6; jaws not across the tool (tilt) x5; neighbour in the pad path x4

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 42 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.2 deg, max 89.5 deg, 8 > 3 deg; rechecked at the chosen point 2 of 42 fail (borderline choices); orientation refused 0.

# jaw_axis = y (comparison)

## scissors_small

**all pictures** (67 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 67 (no check) | 13 | 53 |
| **valid finger contacts** (pad model, neighbours respected) | 9 | 13 | 53 |
| valid finger contacts, tool alone | 11 | n/a | n/a |
| point inside a hole / gap (= in air) | 11 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 54 | 14 |
| of these: rejected because a neighbour is in the pad path | - | 1 | 11 |
| original point judged invalid because a neighbour is in the way | 26 | - | - |
| distance from pivot, mm (median / p90) | 11.4 / 37.3 | 1.0 / 41.0 | 1.4 / 44.7 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.45 / 0.85 / 0.91 / 0.94 / 0.96 | 0.45 / 0.61 / 0.91 / 0.94 / 0.96 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 2  0.4-0.6: 0  0.6-0.8: 1  0.8-1.0: 10 | 0.0-0.2: 0  0.2-0.4: 4  0.4-0.6: 9  0.6-0.8: 6  0.8-1.0: 34 |

A: why the original point is not a valid contact: not_flat x27; blocked x26; no_contact x2; ring end ambiguous: the holes say one end, the widths the other x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no long axis (elongation 1.5) x1
B rejection reasons: jaws not across the tool (tilt) x50; axis / ring end not recognised x3; neighbour in the pad path x1
C rejection reasons: neighbour in the pad path x11; axis / ring end not recognised x3

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 53 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 6.7 deg, 1 > 3 deg; rechecked at the chosen point 2 of 53 fail (borderline choices); orientation refused 0.

**alone / apart / step0 (no overlapping tools)** (20 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 20 (no check) | 6 | 20 |
| **valid finger contacts** (pad model, neighbours respected) | 4 | 6 | 20 |
| valid finger contacts, tool alone | 4 | n/a | n/a |
| point inside a hole / gap (= in air) | 3 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 14 | 0 |
| of these: rejected because a neighbour is in the pad path | - | 0 | 0 |
| original point judged invalid because a neighbour is in the way | 4 | - | - |
| distance from pivot, mm (median / p90) | 9.7 / 36.1 | 1.2 / 7.4 | 0.6 / 9.4 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.81 / 0.88 / 0.92 / 0.95 / 0.98 | 0.75 / 0.90 / 0.94 / 0.95 / 0.96 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 0  0.6-0.8: 1  0.8-1.0: 5 | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 1  0.6-0.8: 2  0.8-1.0: 17 |

A: why the original point is not a valid contact: not_flat x11; blocked x4; no_contact x1
B rejection reasons: jaws not across the tool (tilt) x14
C rejection reasons: none

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 20 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 0.3 deg, 0 > 3 deg; rechecked at the chosen point 0 of 20 fail (borderline choices); orientation refused 0.

**overlapping: touching / on top / stacked / through / clutter** (47 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 47 (no check) | 7 | 33 |
| **valid finger contacts** (pad model, neighbours respected) | 5 | 7 | 33 |
| valid finger contacts, tool alone | 7 | n/a | n/a |
| point inside a hole / gap (= in air) | 8 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 40 | 14 |
| of these: rejected because a neighbour is in the pad path | - | 1 | 11 |
| original point judged invalid because a neighbour is in the way | 22 | - | - |
| distance from pivot, mm (median / p90) | 11.9 / 37.4 | 0.6 / 52.1 | 7.2 / 52.5 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.32 / 0.61 / 0.89 / 0.93 / 0.95 | 0.40 / 0.47 / 0.85 / 0.94 / 0.94 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 2  0.4-0.6: 0  0.6-0.8: 0  0.8-1.0: 5 | 0.0-0.2: 0  0.2-0.4: 4  0.4-0.6: 8  0.6-0.8: 4  0.8-1.0: 17 |

A: why the original point is not a valid contact: blocked x22; not_flat x16; no_contact x1; ring end ambiguous: the holes say one end, the widths the other x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no long axis (elongation 1.5) x1
B rejection reasons: jaws not across the tool (tilt) x36; axis / ring end not recognised x3; neighbour in the pad path x1
C rejection reasons: neighbour in the pad path x11; axis / ring end not recognised x3

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 33 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.0 deg, max 6.7 deg, 1 > 3 deg; rechecked at the chosen point 2 of 33 fail (borderline choices); orientation refused 0.

## scissors_large

**all pictures** (77 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 77 (no check) | 16 | 62 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 16 | 62 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 32 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 61 | 15 |
| of these: rejected because a neighbour is in the pad path | - | 1 | 4 |
| original point judged invalid because a neighbour is in the way | 22 | - | - |
| distance from pivot, mm (median / p90) | 20.0 / 41.1 | 34.5 / 51.8 | 28.0 / 54.0 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.38 / 0.41 / 0.46 / 0.48 / 0.53 | 0.41 / 0.44 / 0.47 / 0.49 / 0.54 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 4  0.4-0.6: 12  0.6-0.8: 0  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 5  0.4-0.6: 52  0.6-0.8: 5  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x49; blocked x22; ring end not recognised (no ring holes found, both ends equally wide) x2; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.2) x1; no long axis (elongation 1.4) x1
B rejection reasons: jaws not across the tool (tilt) x53; axis / ring end not recognised x6; neighbour in the pad path x1; contact not flat x1
C rejection reasons: axis / ring end not recognised x6; jaws not across the tool (tilt) x5; neighbour in the pad path x4

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 62 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.2 deg, max 89.5 deg, 9 > 3 deg; rechecked at the chosen point 5 of 62 fail (borderline choices); orientation refused 0.

**alone / apart / step0 (no overlapping tools)** (20 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 20 (no check) | 6 | 20 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 6 | 20 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 11 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 14 | 0 |
| of these: rejected because a neighbour is in the pad path | - | 0 | 0 |
| original point judged invalid because a neighbour is in the way | 1 | - | - |
| distance from pivot, mm (median / p90) | 19.3 / 40.9 | 38.0 / 63.2 | 28.4 / 40.2 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.36 / 0.38 / 0.42 / 0.45 / 0.46 | 0.42 / 0.45 / 0.48 / 0.48 / 0.50 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 2  0.4-0.6: 4  0.6-0.8: 0  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 0  0.4-0.6: 20  0.6-0.8: 0  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x19; blocked x1
B rejection reasons: jaws not across the tool (tilt) x14
C rejection reasons: none

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 20 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.1 deg, max 4.8 deg, 1 > 3 deg; rechecked at the chosen point 1 of 20 fail (borderline choices); orientation refused 0.

**overlapping: touching / on top / stacked / through / clutter** (57 detections)

| | A original centroid, fixed jaws | B new rule, fixed jaws | C new rule, orientation-aware jaws |
|---|---|---|---|
| a point is produced / accepted | 57 (no check) | 10 | 42 |
| **valid finger contacts** (pad model, neighbours respected) | 0 | 10 | 42 |
| valid finger contacts, tool alone | 0 | n/a | n/a |
| point inside a hole / gap (= in air) | 21 | 0 by construction | 0 by construction |
| rejected | 0 (no point) | 47 | 15 |
| of these: rejected because a neighbour is in the pad path | - | 1 | 4 |
| original point judged invalid because a neighbour is in the way | 21 | - | - |
| distance from pivot, mm (median / p90) | 20.9 / 42.0 | 34.2 / 47.8 | 27.4 / 57.7 |
| quality p10 / p25 / p50 / p75 / p90 | n/a | 0.39 / 0.45 / 0.48 / 0.49 / 0.56 | 0.39 / 0.43 / 0.47 / 0.50 / 0.64 |
| quality histogram | n/a | 0.0-0.2: 0  0.2-0.4: 2  0.4-0.6: 8  0.6-0.8: 0  0.8-1.0: 0 | 0.0-0.2: 0  0.2-0.4: 5  0.4-0.6: 32  0.6-0.8: 5  0.8-1.0: 0 |

A: why the original point is not a valid contact: not_flat x30; blocked x21; ring end not recognised (no ring holes found, both ends equally wide) x2; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.2) x1; no long axis (elongation 1.4) x1
B rejection reasons: jaws not across the tool (tilt) x39; axis / ring end not recognised x6; neighbour in the pad path x1; contact not flat x1
C rejection reasons: axis / ring end not recognised x6; jaws not across the tool (tilt) x5; neighbour in the pad path x4

C: final jaw line vs the line the selection used: max 0.0 deg (0 of 42 differ by more than 0.5 deg); long axis of the orientation module vs the scissors rule: median 0.2 deg, max 89.5 deg, 8 > 3 deg; rechecked at the chosen point 4 of 42 fail (borderline choices); orientation refused 0.

