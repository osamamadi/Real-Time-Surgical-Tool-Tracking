# v2 vs v3 on the overlap test pictures

live thresholds: {'stick': 0.65, 'scissors': 0.3, 'round box': 0.85, 'scissors_large': 0.75, 'scissors_small': 0.7, 'tweezers': 0.45} (model conf 0.25)

### overlap CLEAN, live thresholds (15 pictures; 'exact' on ALL = pictures with all 6 counts right)

| class | model | tools | found | missed | wrong class | duplicate | extra | mean IoU | exact |
|---|---|---|---|---|---|---|---|---|---|
| ALL | v2 | 48 | 33 | 15 | 0 | 1 | 3 | 0.839 | 7/15 |
| ALL | v3win | 48 | 38 | 10 | 0 | 0 | 0 | 0.862 | 9/15 |
| ALL | v3last | 48 | 35 | 13 | 0 | 0 | 1 | 0.869 | 7/15 |
| stick | v2 | 12 | 7 | 5 | 0 | 0 | 0 | 0.790 | 10/15 |
| stick | v3win | 12 | 11 | 1 | 0 | 0 | 0 | 0.810 | 14/15 |
| stick | v3last | 12 | 9 | 3 | 0 | 0 | 0 | 0.775 | 12/15 |
| scissors | v2 | 6 | 6 | 0 | 0 | 1 | 1 | 0.741 | 13/15 |
| scissors | v3win | 6 | 6 | 0 | 0 | 0 | 0 | 0.846 | 15/15 |
| scissors | v3last | 6 | 6 | 0 | 0 | 0 | 0 | 0.835 | 15/15 |
| round box | v2 | 12 | 11 | 1 | 0 | 0 | 0 | 0.975 | 14/15 |
| round box | v3win | 12 | 11 | 1 | 0 | 0 | 0 | 0.972 | 14/15 |
| round box | v3last | 12 | 12 | 0 | 0 | 0 | 0 | 0.974 | 15/15 |
| scissors_large | v2 | 9 | 5 | 4 | 0 | 0 | 0 | 0.783 | 11/15 |
| scissors_large | v3win | 9 | 5 | 4 | 0 | 0 | 0 | 0.861 | 11/15 |
| scissors_large | v3last | 9 | 4 | 5 | 0 | 0 | 0 | 0.862 | 10/15 |
| scissors_small | v2 | 6 | 4 | 2 | 0 | 0 | 1 | 0.769 | 14/15 |
| scissors_small | v3win | 6 | 3 | 3 | 0 | 0 | 0 | 0.864 | 12/15 |
| scissors_small | v3last | 6 | 3 | 3 | 0 | 0 | 0 | 0.882 | 12/15 |
| tweezers | v2 | 3 | 0 | 3 | 0 | 0 | 1 | - | 13/15 |
| tweezers | v3win | 3 | 2 | 1 | 0 | 0 | 0 | 0.595 | 14/15 |
| tweezers | v3last | 3 | 1 | 2 | 0 | 0 | 1 | 0.640 | 14/15 |

### overlap ALL 21, live thresholds (21 pictures; 'exact' on ALL = pictures with all 6 counts right)

| class | model | tools | found | missed | wrong class | duplicate | extra | mean IoU | exact |
|---|---|---|---|---|---|---|---|---|---|
| ALL | v2 | 81 | 44 | 36 | 1 | 1 | 6 | 0.836 | 7/21 |
| ALL | v3win | 81 | 56 | 24 | 1 | 0 | 0 | 0.835 | 9/21 |
| ALL | v3last | 81 | 48 | 33 | 0 | 0 | 2 | 0.860 | 7/21 |
| stick | v2 | 18 | 9 | 8 | 1 | 0 | 0 | 0.782 | 12/21 |
| stick | v3win | 18 | 16 | 2 | 0 | 0 | 0 | 0.798 | 19/21 |
| stick | v3last | 18 | 10 | 8 | 0 | 0 | 0 | 0.766 | 13/21 |
| scissors | v2 | 9 | 6 | 3 | 0 | 1 | 4 | 0.741 | 17/21 |
| scissors | v3win | 9 | 8 | 1 | 0 | 0 | 0 | 0.781 | 21/21 |
| scissors | v3last | 9 | 8 | 1 | 0 | 0 | 0 | 0.770 | 20/21 |
| round box | v2 | 18 | 17 | 1 | 0 | 0 | 0 | 0.973 | 20/21 |
| round box | v3win | 18 | 16 | 2 | 0 | 0 | 0 | 0.973 | 19/21 |
| round box | v3last | 18 | 18 | 0 | 0 | 0 | 0 | 0.974 | 21/21 |
| scissors_large | v2 | 15 | 5 | 10 | 0 | 0 | 0 | 0.783 | 11/21 |
| scissors_large | v3win | 15 | 7 | 7 | 1 | 0 | 0 | 0.828 | 13/21 |
| scissors_large | v3last | 15 | 6 | 9 | 0 | 0 | 0 | 0.845 | 12/21 |
| scissors_small | v2 | 12 | 4 | 8 | 0 | 0 | 1 | 0.769 | 14/21 |
| scissors_small | v3win | 12 | 4 | 8 | 0 | 0 | 0 | 0.867 | 13/21 |
| scissors_small | v3last | 12 | 4 | 8 | 0 | 0 | 0 | 0.878 | 13/21 |
| tweezers | v2 | 9 | 3 | 6 | 0 | 0 | 1 | 0.585 | 15/21 |
| tweezers | v3win | 9 | 5 | 4 | 0 | 0 | 0 | 0.583 | 17/21 |
| tweezers | v3last | 9 | 2 | 7 | 0 | 0 | 2 | 0.674 | 16/21 |

### overlap CLEAN, flat 0.35 (15 pictures; 'exact' on ALL = pictures with all 6 counts right)

| class | model | tools | found | missed | wrong class | duplicate | extra | mean IoU | exact |
|---|---|---|---|---|---|---|---|---|---|
| ALL | v2 | 48 | 39 | 9 | 0 | 2 | 4 | 0.825 | 10/15 |
| ALL | v3win | 48 | 46 | 2 | 0 | 0 | 0 | 0.839 | 13/15 |
| ALL | v3last | 48 | 45 | 3 | 0 | 1 | 1 | 0.846 | 13/15 |
| stick | v2 | 12 | 10 | 2 | 0 | 0 | 0 | 0.756 | 13/15 |
| stick | v3win | 12 | 12 | 0 | 0 | 0 | 0 | 0.797 | 15/15 |
| stick | v3last | 12 | 12 | 0 | 0 | 1 | 0 | 0.793 | 14/15 |
| scissors | v2 | 6 | 6 | 0 | 0 | 0 | 1 | 0.741 | 14/15 |
| scissors | v3win | 6 | 6 | 0 | 0 | 0 | 0 | 0.846 | 15/15 |
| scissors | v3last | 6 | 6 | 0 | 0 | 0 | 0 | 0.835 | 15/15 |
| round box | v2 | 12 | 12 | 0 | 0 | 0 | 0 | 0.974 | 15/15 |
| round box | v3win | 12 | 12 | 0 | 0 | 0 | 0 | 0.972 | 15/15 |
| round box | v3last | 12 | 12 | 0 | 0 | 0 | 0 | 0.974 | 15/15 |
| scissors_large | v2 | 9 | 7 | 2 | 0 | 1 | 1 | 0.772 | 13/15 |
| scissors_large | v3win | 9 | 9 | 0 | 0 | 0 | 0 | 0.778 | 15/15 |
| scissors_large | v3last | 9 | 9 | 0 | 0 | 0 | 0 | 0.781 | 15/15 |
| scissors_small | v2 | 6 | 4 | 2 | 0 | 0 | 1 | 0.769 | 14/15 |
| scissors_small | v3win | 6 | 5 | 1 | 0 | 0 | 0 | 0.823 | 14/15 |
| scissors_small | v3last | 6 | 5 | 1 | 0 | 0 | 0 | 0.836 | 14/15 |
| tweezers | v2 | 3 | 0 | 3 | 0 | 1 | 1 | - | 12/15 |
| tweezers | v3win | 3 | 2 | 1 | 0 | 0 | 0 | 0.595 | 14/15 |
| tweezers | v3last | 3 | 1 | 2 | 0 | 0 | 1 | 0.640 | 14/15 |

### overlap ALL 21, flat 0.35 (21 pictures; 'exact' on ALL = pictures with all 6 counts right)

| class | model | tools | found | missed | wrong class | duplicate | extra | mean IoU | exact |
|---|---|---|---|---|---|---|---|---|---|
| ALL | v2 | 81 | 56 | 24 | 1 | 4 | 10 | 0.805 | 10/21 |
| ALL | v3win | 81 | 70 | 11 | 0 | 2 | 2 | 0.812 | 14/21 |
| ALL | v3last | 81 | 67 | 14 | 0 | 1 | 4 | 0.828 | 15/21 |
| stick | v2 | 18 | 13 | 4 | 1 | 1 | 1 | 0.759 | 16/21 |
| stick | v3win | 18 | 18 | 0 | 0 | 1 | 1 | 0.786 | 19/21 |
| stick | v3last | 18 | 18 | 0 | 0 | 1 | 1 | 0.785 | 19/21 |
| scissors | v2 | 9 | 6 | 3 | 0 | 1 | 2 | 0.741 | 17/21 |
| scissors | v3win | 9 | 8 | 1 | 0 | 1 | 0 | 0.781 | 21/21 |
| scissors | v3last | 9 | 8 | 1 | 0 | 0 | 0 | 0.770 | 20/21 |
| round box | v2 | 18 | 18 | 0 | 0 | 0 | 0 | 0.973 | 21/21 |
| round box | v3win | 18 | 18 | 0 | 0 | 0 | 0 | 0.973 | 21/21 |
| round box | v3last | 18 | 18 | 0 | 0 | 0 | 0 | 0.974 | 21/21 |
| scissors_large | v2 | 15 | 10 | 5 | 0 | 1 | 3 | 0.731 | 18/21 |
| scissors_large | v3win | 15 | 14 | 1 | 0 | 0 | 0 | 0.743 | 20/21 |
| scissors_large | v3last | 15 | 13 | 2 | 0 | 0 | 1 | 0.762 | 20/21 |
| scissors_small | v2 | 12 | 6 | 6 | 0 | 0 | 3 | 0.696 | 16/21 |
| scissors_small | v3win | 12 | 7 | 5 | 0 | 0 | 0 | 0.806 | 16/21 |
| scissors_small | v3last | 12 | 8 | 4 | 0 | 0 | 0 | 0.804 | 17/21 |
| tweezers | v2 | 9 | 3 | 6 | 0 | 1 | 1 | 0.585 | 14/21 |
| tweezers | v3win | 9 | 5 | 4 | 0 | 0 | 1 | 0.583 | 18/21 |
| tweezers | v3last | 9 | 2 | 7 | 0 | 0 | 2 | 0.674 | 16/21 |

## Flat threshold sweep (same threshold for every class)

| set | threshold | model | found / tools | wrong | dup | extra | exact |
|---|---|---|---|---|---|---|---|
| clean | 0.05 | v2 | 42/48 | 0 | 17 | 80 | 0/15 |
| clean | 0.05 | v3win | 46/48 | 0 | 10 | 1 | 9/15 |
| clean | 0.05 | v3last | 46/48 | 0 | 7 | 9 | 5/15 |
| clean | 0.10 | v2 | 42/48 | 0 | 14 | 59 | 0/15 |
| clean | 0.10 | v3win | 46/48 | 0 | 8 | 1 | 9/15 |
| clean | 0.10 | v3last | 46/48 | 0 | 5 | 1 | 11/15 |
| clean | 0.15 | v2 | 42/48 | 0 | 10 | 45 | 0/15 |
| clean | 0.15 | v3win | 46/48 | 0 | 6 | 1 | 11/15 |
| clean | 0.15 | v3last | 46/48 | 0 | 4 | 1 | 12/15 |
| clean | 0.25 | v2 | 40/48 | 1 | 4 | 20 | 4/15 |
| clean | 0.25 | v3win | 46/48 | 0 | 3 | 0 | 12/15 |
| clean | 0.25 | v3last | 46/48 | 0 | 3 | 1 | 12/15 |
| clean | 0.35 | v2 | 39/48 | 0 | 2 | 4 | 10/15 |
| clean | 0.35 | v3win | 46/48 | 0 | 0 | 0 | 13/15 |
| clean | 0.35 | v3last | 45/48 | 0 | 1 | 1 | 13/15 |
| clean | 0.50 | v2 | 37/48 | 0 | 0 | 5 | 10/15 |
| clean | 0.50 | v3win | 44/48 | 0 | 0 | 0 | 12/15 |
| clean | 0.50 | v3last | 45/48 | 0 | 0 | 1 | 13/15 |
| all21 | 0.05 | v2 | 63/81 | 0 | 29 | 123 | 0/21 |
| all21 | 0.05 | v3win | 71/81 | 2 | 21 | 10 | 10/21 |
| all21 | 0.05 | v3last | 69/81 | 0 | 16 | 25 | 5/21 |
| all21 | 0.10 | v2 | 62/81 | 1 | 20 | 94 | 0/21 |
| all21 | 0.10 | v3win | 71/81 | 2 | 15 | 8 | 10/21 |
| all21 | 0.10 | v3last | 69/81 | 0 | 11 | 14 | 11/21 |
| all21 | 0.15 | v2 | 62/81 | 1 | 16 | 71 | 0/21 |
| all21 | 0.15 | v3win | 71/81 | 1 | 11 | 7 | 13/21 |
| all21 | 0.15 | v3last | 69/81 | 0 | 8 | 12 | 12/21 |
| all21 | 0.25 | v2 | 57/81 | 3 | 6 | 34 | 4/21 |
| all21 | 0.25 | v3win | 71/81 | 0 | 6 | 4 | 14/21 |
| all21 | 0.25 | v3last | 69/81 | 0 | 5 | 10 | 12/21 |
| all21 | 0.35 | v2 | 56/81 | 1 | 4 | 10 | 10/21 |
| all21 | 0.35 | v3win | 70/81 | 0 | 2 | 2 | 14/21 |
| all21 | 0.35 | v3last | 67/81 | 0 | 1 | 4 | 15/21 |
| all21 | 0.50 | v2 | 51/81 | 0 | 0 | 7 | 10/21 |
| all21 | 0.50 | v3win | 64/81 | 1 | 0 | 0 | 12/21 |
| all21 | 0.50 | v3last | 64/81 | 0 | 0 | 2 | 13/21 |

## Every tool not found at the live thresholds (all 21): best same-class mask at any score

| model | picture | tool | live threshold | best score with IoU>=0.5 | best IoU at any score | what was shown instead |
|---|---|---|---|---|---|---|
| v2 | scene_020_shot_1 | stick | 0.65 | 0.52 | 0.81 | nothing (or poor mask) |
| v2 | scene_020_shot_1 | scissors | 0.30 | none | 0.38 | nothing (or poor mask) |
| v2 | scene_020_shot_1 | scissors_large | 0.75 | 0.62 | 0.53 | nothing (or poor mask) |
| v2 | scene_020_shot_1 | scissors_small | 0.70 | 0.02 | 0.69 | nothing (or poor mask) |
| v2 | scene_020_shot_1 | tweezers | 0.45 | none | 0.12 | nothing (or poor mask) |
| v2 | scene_020_shot_2 | stick | 0.65 | 0.06 | 0.67 | nothing (or poor mask) |
| v2 | scene_020_shot_2 | scissors | 0.30 | 0.22 | 0.50 | nothing (or poor mask) |
| v2 | scene_020_shot_2 | scissors_large | 0.75 | 0.20 | 0.54 | nothing (or poor mask) |
| v2 | scene_020_shot_2 | scissors_small | 0.70 | none | 0.36 | nothing (or poor mask) |
| v2 | scene_020_shot_3 | scissors | 0.30 | none | 0.44 | nothing (or poor mask) |
| v2 | scene_020_shot_3 | scissors_large | 0.75 | none | 0.36 | nothing (or poor mask) |
| v2 | scene_020_shot_3 | scissors_small | 0.70 | none | 0.39 | nothing (or poor mask) |
| v2 | scene_020_shot_3 | tweezers | 0.45 | none | 0.39 | nothing (or poor mask) |
| v2 | scene_034_shot_1 | stick | 0.65 | 0.21 | 0.79 | nothing (or poor mask) |
| v2 | scene_034_shot_3 | stick | 0.65 | 0.54 | 0.66 | nothing (or poor mask) |
| v2 | scene_036_shot_1 | scissors_large | 0.75 | 0.71 | 0.71 | nothing (or poor mask) |
| v2 | scene_036_shot_1 | scissors_small | 0.70 | 0.42 | 0.51 | nothing (or poor mask) |
| v2 | scene_036_shot_1 | tweezers | 0.45 | none | 0.43 | nothing (or poor mask) |
| v2 | scene_036_shot_2 | stick | 0.65 | none | 0.47 | nothing (or poor mask) |
| v2 | scene_036_shot_2 | scissors_large | 0.75 | none | 0.47 | nothing (or poor mask) |
| v2 | scene_036_shot_2 | scissors_small | 0.70 | none | 0.46 | nothing (or poor mask) |
| v2 | scene_036_shot_3 | stick | 0.65 | 0.17 | 0.59 | tweezers 0.48 |
| v2 | scene_036_shot_3 | scissors_large | 0.75 | 0.72 | 0.66 | nothing (or poor mask) |
| v2 | scene_036_shot_3 | scissors_small | 0.70 | 0.42 | 0.59 | nothing (or poor mask) |
| v2 | scene_042_shot_1 | scissors_small | 0.70 | none | 0.49 | nothing (or poor mask) |
| v2 | scene_042_shot_3 | round box | 0.85 | 0.74 | 0.97 | nothing (or poor mask) |
| v2 | scene_045_shot_1 | scissors_large | 0.75 | none | 0.42 | nothing (or poor mask) |
| v2 | scene_045_shot_1 | tweezers | 0.45 | none | 0.35 | nothing (or poor mask) |
| v2 | scene_045_shot_2 | stick | 0.65 | 0.34 | 0.64 | nothing (or poor mask) |
| v2 | scene_045_shot_2 | scissors_large | 0.75 | 0.21 | 0.51 | nothing (or poor mask) |
| v2 | scene_045_shot_2 | tweezers | 0.45 | none | 0.41 | nothing (or poor mask) |
| v2 | scene_045_shot_3 | scissors_large | 0.75 | 0.71 | 0.76 | nothing (or poor mask) |
| v2 | scene_045_shot_3 | tweezers | 0.45 | none | 0.48 | nothing (or poor mask) |
| v2 | scene_055_shot_1 | stick | 0.65 | 0.45 | 0.73 | nothing (or poor mask) |
| v2 | scene_055_shot_2 | stick | 0.65 | 0.64 | 0.65 | nothing (or poor mask) |
| v2 | scene_055_shot_2 | scissors_large | 0.75 | 0.36 | 0.73 | nothing (or poor mask) |
| v2 | scene_055_shot_2 | scissors_small | 0.70 | none | 0.37 | nothing (or poor mask) |
| v3win | scene_020_shot_1 | scissors | 0.30 | none | 0.11 | nothing (or poor mask) |
| v3win | scene_020_shot_1 | scissors_large | 0.75 | 0.48 | 0.67 | scissors 0.53 |
| v3win | scene_020_shot_1 | scissors_small | 0.70 | none | 0.00 | nothing (or poor mask) |
| v3win | scene_020_shot_1 | tweezers | 0.45 | none | 0.32 | nothing (or poor mask) |
| v3win | scene_020_shot_2 | scissors_large | 0.75 | none | 0.49 | nothing (or poor mask) |
| v3win | scene_020_shot_2 | scissors_small | 0.70 | none | 0.00 | nothing (or poor mask) |
| v3win | scene_020_shot_3 | round box | 0.85 | 0.84 | 0.97 | nothing (or poor mask) |
| v3win | scene_020_shot_3 | scissors_large | 0.75 | 0.43 | 0.57 | nothing (or poor mask) |
| v3win | scene_020_shot_3 | scissors_small | 0.70 | none | 0.41 | nothing (or poor mask) |
| v3win | scene_020_shot_3 | tweezers | 0.45 | none | 0.47 | nothing (or poor mask) |
| v3win | scene_036_shot_1 | tweezers | 0.45 | none | 0.42 | nothing (or poor mask) |
| v3win | scene_036_shot_2 | stick | 0.65 | 0.63 | 0.73 | nothing (or poor mask) |
| v3win | scene_036_shot_2 | scissors_large | 0.75 | 0.48 | 0.68 | nothing (or poor mask) |
| v3win | scene_036_shot_2 | scissors_small | 0.70 | 0.52 | 0.65 | nothing (or poor mask) |
| v3win | scene_036_shot_3 | scissors_small | 0.70 | 0.35 | 0.79 | nothing (or poor mask) |
| v3win | scene_042_shot_1 | scissors_small | 0.70 | 0.67 | 0.72 | nothing (or poor mask) |
| v3win | scene_042_shot_3 | stick | 0.65 | 0.65 | 0.64 | nothing (or poor mask) |
| v3win | scene_042_shot_3 | round box | 0.85 | 0.83 | 0.97 | nothing (or poor mask) |
| v3win | scene_045_shot_1 | scissors_large | 0.75 | 0.57 | 0.58 | nothing (or poor mask) |
| v3win | scene_045_shot_2 | scissors_large | 0.75 | 0.50 | 0.53 | nothing (or poor mask) |
| v3win | scene_045_shot_2 | tweezers | 0.45 | none | 0.38 | nothing (or poor mask) |
| v3win | scene_055_shot_1 | scissors_large | 0.75 | 0.72 | 0.77 | nothing (or poor mask) |
| v3win | scene_055_shot_1 | scissors_small | 0.70 | none | 0.18 | nothing (or poor mask) |
| v3win | scene_055_shot_2 | scissors_large | 0.75 | 0.62 | 0.81 | nothing (or poor mask) |
| v3win | scene_055_shot_2 | scissors_small | 0.70 | 0.50 | 0.80 | nothing (or poor mask) |
| v3last | scene_020_shot_1 | stick | 0.65 | 0.64 | 0.88 | nothing (or poor mask) |
| v3last | scene_020_shot_1 | scissors | 0.30 | none | 0.38 | nothing (or poor mask) |
| v3last | scene_020_shot_1 | scissors_large | 0.75 | 0.65 | 0.54 | nothing (or poor mask) |
| v3last | scene_020_shot_1 | scissors_small | 0.70 | 0.05 | 0.51 | nothing (or poor mask) |
| v3last | scene_020_shot_1 | tweezers | 0.45 | none | 0.20 | nothing (or poor mask) |
| v3last | scene_020_shot_2 | stick | 0.65 | 0.65 | 0.71 | nothing (or poor mask) |
| v3last | scene_020_shot_2 | scissors_large | 0.75 | none | 0.46 | nothing (or poor mask) |
| v3last | scene_020_shot_2 | scissors_small | 0.70 | none | 0.00 | nothing (or poor mask) |
| v3last | scene_020_shot_2 | tweezers | 0.45 | 0.32 | 0.54 | nothing (or poor mask) |
| v3last | scene_020_shot_3 | stick | 0.65 | 0.63 | 0.83 | nothing (or poor mask) |
| v3last | scene_020_shot_3 | scissors_large | 0.75 | none | 0.46 | nothing (or poor mask) |
| v3last | scene_020_shot_3 | scissors_small | 0.70 | none | 0.26 | nothing (or poor mask) |
| v3last | scene_020_shot_3 | tweezers | 0.45 | none | 0.47 | nothing (or poor mask) |
| v3last | scene_034_shot_2 | stick | 0.65 | 0.55 | 0.88 | nothing (or poor mask) |
| v3last | scene_036_shot_1 | stick | 0.65 | 0.64 | 0.78 | nothing (or poor mask) |
| v3last | scene_036_shot_1 | tweezers | 0.45 | none | 0.44 | nothing (or poor mask) |
| v3last | scene_036_shot_2 | stick | 0.65 | 0.57 | 0.74 | nothing (or poor mask) |
| v3last | scene_036_shot_2 | scissors_large | 0.75 | 0.38 | 0.72 | nothing (or poor mask) |
| v3last | scene_036_shot_2 | scissors_small | 0.70 | 0.36 | 0.61 | nothing (or poor mask) |
| v3last | scene_036_shot_3 | scissors_small | 0.70 | 0.46 | 0.78 | nothing (or poor mask) |
| v3last | scene_036_shot_3 | tweezers | 0.45 | none | 0.48 | nothing (or poor mask) |
| v3last | scene_042_shot_1 | scissors_small | 0.70 | 0.66 | 0.68 | nothing (or poor mask) |
| v3last | scene_042_shot_2 | stick | 0.65 | 0.56 | 0.86 | nothing (or poor mask) |
| v3last | scene_045_shot_1 | stick | 0.65 | 0.63 | 0.80 | nothing (or poor mask) |
| v3last | scene_045_shot_1 | scissors_large | 0.75 | 0.62 | 0.55 | nothing (or poor mask) |
| v3last | scene_045_shot_1 | tweezers | 0.45 | none | 0.48 | nothing (or poor mask) |
| v3last | scene_045_shot_2 | scissors_large | 0.75 | 0.57 | 0.57 | nothing (or poor mask) |
| v3last | scene_045_shot_2 | tweezers | 0.45 | none | 0.46 | nothing (or poor mask) |
| v3last | scene_045_shot_3 | scissors_large | 0.75 | 0.69 | 0.81 | nothing (or poor mask) |
| v3last | scene_055_shot_1 | scissors_large | 0.75 | 0.73 | 0.79 | nothing (or poor mask) |
| v3last | scene_055_shot_1 | scissors_small | 0.70 | 0.26 | 0.74 | nothing (or poor mask) |
| v3last | scene_055_shot_2 | scissors_large | 0.75 | 0.67 | 0.86 | nothing (or poor mask) |
| v3last | scene_055_shot_2 | scissors_small | 0.70 | 0.50 | 0.85 | nothing (or poor mask) |

## Tweezers masks (every test picture with tweezers; live thresholds)

coverage = share of the real tweezers the mask covers (low = cut); size = mask area / real area (>1 = fat); pieces = separate blobs of the mask.

| model | picture | score | IoU | coverage | size | pieces |
|---|---|---|---|---|---|---|
| v2 | scene_020_shot_1 | - | MISSING | - | - | - |
| v3win | scene_020_shot_1 | - | MISSING | - | - | - |
| v3last | scene_020_shot_1 | - | MISSING | - | - | - |
| v2 | scene_020_shot_2 | 0.49 | 0.57 | 73% | 1.03 | 2 |
| v3win | scene_020_shot_2 | 0.54 | 0.55 | 65% | 0.84 | 4 |
| v3last | scene_020_shot_2 | - | MISSING | - | - | - |
| v2 | scene_020_shot_3 | - | MISSING | - | - | - |
| v3win | scene_020_shot_3 | - | MISSING | - | - | - |
| v3last | scene_020_shot_3 | - | MISSING | - | - | - |
| v2 | scene_034_clutter__shot_2 | 0.79 | 0.83 | 95% | 1.09 | 1 |
| v3win | scene_034_clutter__shot_2 | 0.81 | 0.84 | 92% | 1.02 | 1 |
| v3last | scene_034_clutter__shot_2 | 0.80 | 0.84 | 92% | 1.02 | 1 |
| v2 | scene_036_shot_1 | - | MISSING | - | - | - |
| v3win | scene_036_shot_1 | - | MISSING | - | - | - |
| v3last | scene_036_shot_1 | - | MISSING | - | - | - |
| v2 | scene_036_shot_2 | 0.63 | 0.64 | 68% | 0.72 | 3 |
| v3win | scene_036_shot_2 | 0.63 | 0.67 | 74% | 0.83 | 3 |
| v3last | scene_036_shot_2 | 0.53 | 0.71 | 76% | 0.84 | 3 |
| v2 | scene_036_shot_3 | 0.72 | 0.54 | 80% | 1.27 | 1 |
| v3win | scene_036_shot_3 | 0.69 | 0.51 | 79% | 1.34 | 1 |
| v3last | scene_036_shot_3 | 0.59 | 0.48 | 71% | 1.18 | 3 |
| v2 | scene_045_shot_1 | - | MISSING | - | - | - |
| v3win | scene_045_shot_1 | 0.66 | 0.52 | 62% | 0.84 | 4 |
| v3last | scene_045_shot_1 | 0.68 | 0.48 | 56% | 0.72 | 5 |
| v2 | scene_045_shot_2 | - | MISSING | - | - | - |
| v3win | scene_045_shot_2 | - | MISSING | - | - | - |
| v3last | scene_045_shot_2 | - | MISSING | - | - | - |
| v2 | scene_045_shot_3 | 0.51 | 0.48 | 64% | 0.96 | 4 |
| v3win | scene_045_shot_3 | 0.66 | 0.67 | 90% | 1.24 | 2 |
| v3last | scene_045_shot_3 | 0.69 | 0.64 | 89% | 1.29 | 2 |
| v2 | scene_062_touching__shot_2 | 0.78 | 0.75 | 89% | 1.07 | 1 |
| v3win | scene_062_touching__shot_2 | 0.80 | 0.73 | 88% | 1.08 | 1 |
| v3last | scene_062_touching__shot_2 | 0.82 | 0.74 | 89% | 1.10 | 1 |
| v2 | scene_065_clutter__shot_2 | 0.71 | 0.73 | 80% | 0.90 | 1 |
| v3win | scene_065_clutter__shot_2 | 0.71 | 0.57 | 59% | 0.64 | 2 |
| v3last | scene_065_clutter__shot_2 | - | MISSING | - | - | - |
| v2 | scene_143_on_top__shot_2 | 0.67 | 0.61 | 89% | 1.36 | 2 |
| v3win | scene_143_on_top__shot_2 | 0.72 | 0.70 | 87% | 1.12 | 2 |
| v3last | scene_143_on_top__shot_2 | 0.70 | 0.70 | 89% | 1.17 | 3 |
| v2 | scene_147_touching__shot_2 | 0.77 | 0.68 | 82% | 1.03 | 1 |
| v3win | scene_147_touching__shot_2 | 0.76 | 0.75 | 88% | 1.05 | 1 |
| v3last | scene_147_touching__shot_2 | 0.77 | 0.74 | 86% | 1.02 | 1 |

| model | tweezers | missing | median IoU | median coverage | median size | masks in >1 piece |
|---|---|---|---|---|---|---|
| v2 | 14 | 5 | 0.64 | 80% | 1.03 | 4 |
| v3win | 14 | 4 | 0.67 | 83% | 1.04 | 6 |
| v3last | 14 | 6 | 0.70 | 88% | 1.06 | 5 |

## Old held-out set (45 frames) with the LIVE thresholds (truth = counts on the card)

| model | exact | found (count) | extra | frames not exact |
|---|---|---|---|---|
| v2 | 36/45 | 111/126 | 0 | scene_034_clutter/shot_1 (stick 0/1, sc 0/1, scS 0/1); scene_034_clutter/shot_2 (stick 0/1, sc 0/1, scS 0/1); scene_034_clutter/shot_3 (stick 0/1, sc 0/1, scS 0/1); scene_052_stacked/shot_1 (stick 0/1); scene_052_stacked/shot_2 (stick 0/1); scene_052_stacked/shot_3 (stick 0/1); scene_066_stacked/shot_1 (stick 0/1); scene_066_stacked/shot_2 (stick 0/1); scene_066_stacked/shot_3 (stick 0/1) |
| v3win | 36/45 | 114/126 | 0 | scene_034_clutter/shot_1 (stick 0/1, scS 0/1); scene_034_clutter/shot_2 (stick 0/1, scS 0/1); scene_034_clutter/shot_3 (stick 0/1, scS 0/1); scene_052_stacked/shot_1 (stick 0/1); scene_052_stacked/shot_2 (stick 0/1); scene_052_stacked/shot_3 (stick 0/1); scene_066_stacked/shot_1 (stick 0/1); scene_066_stacked/shot_2 (stick 0/1); scene_066_stacked/shot_3 (stick 0/1) |
| v3last | 36/45 | 114/126 | 0 | scene_034_clutter/shot_1 (stick 0/1, scS 0/1); scene_034_clutter/shot_2 (stick 0/1, scS 0/1); scene_034_clutter/shot_3 (stick 0/1, scS 0/1); scene_052_stacked/shot_1 (stick 0/1); scene_052_stacked/shot_2 (stick 0/1); scene_052_stacked/shot_3 (stick 0/1); scene_066_stacked/shot_1 (stick 0/1); scene_066_stacked/shot_2 (stick 0/1); scene_066_stacked/shot_3 (stick 0/1) |

## Test pictures where a v3 file is worse than v2 (live thresholds)

scene_034_shot_2, scene_042_shot_1, scene_042_shot_2, scene_042_shot_3, scene_045_shot_1, scene_065_clutter__shot_2

## Speed (CPU, predict_clean on the 565x356 crop, 42 runs each; other work was running)

| model | median ms | 10th-90th percentile |
|---|---|---|
| v2 | 135 | 123 - 178 |
| v3win | 131 | 122 - 182 |
| v3last | 135 | 122 - 186 |
