# Scissors grasp: old rule vs new rule

Saved pictures only, nothing moved. Pad model: ASSUMED Robotiq 2F-85 catalogue values (pad 22 mm, opening 85 mm).  Closing direction = perpendicular to the scissors' long axis (what a correctly turned gripper gives).

## scissors_small (67 detections, 60 with other tools in the picture)

| | old rule | new rule |
|---|---|---|
| a point exists | 67 / 67 | 52 / 67 |
| point is in a hole = in AIR (the mask is filled) | 11 | 0 (by construction) |
| **tool alone**: both pads flat on solid metal, no hole near | 27 / 67 | 63 / 67 |
| **with the other tools of the picture** (pads may not touch them) | 15 / 67 | 52 / 67 |
| median distance from the pivot (mm) | 10.1 | 1.7 |
| with TODAY's fixed jaw line, no turned gripper (tool within 10 deg of perpendicular) | 3 / 67 | 10 / 67 |

Old point (tool alone) rejected by the pad model because: not_flat x32, hole_near x4, ring end ambiguous: the holes say one end, the widths the other x2, ring end not recognised (no ring holes found, both ends equally wide) x1, no long axis (elongation 1.5) x1

New rule refused: no safe grasp on the scissors_small: all 104 positions along it fail - blocked (76), hollow (17), no x1; no safe grasp on the scissors_small: all 103 positions along it fail - blocked (103). Main cause: an x1; no safe grasp on the scissors_small: all 103 positions along it fail - blocked (84), hollow (12), no x1; no safe grasp on the scissors_small: all 69 positions along it fail - blocked (69). Main cause: anot x1; no safe grasp on the scissors_small: all 106 positions along it fail - blocked (98), not_flat (8). M x1; no safe grasp on the scissors_small: all 95 positions along it fail - blocked (85), not_flat (10). M x1; ring end ambiguous: the holes say one end, the widths the other x1; no safe grasp on the scissors_small: all 99 positions along it fail - blocked (99). Main cause: anot x1; no safe grasp on the scissors_small: all 107 positions along it fail - blocked (107). Main cause: an x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no safe grasp on the scissors_small: all 89 positions along it fail - blocked (82), not_flat (7). Ma x1; no safe grasp on the scissors_small: all 111 positions along it fail - blocked (99), not_flat (12).  x1; no long axis (elongation 1.5) x1; no safe grasp on the scissors_small: all 107 positions along it fail - blocked (80), not_flat (27).  x1; no safe grasp on the scissors_small: all 100 positions along it fail - blocked (89), not_flat (11).  x1

## scissors_large (77 detections, 69 with other tools in the picture)

| | old rule | new rule |
|---|---|---|
| a point exists | 77 / 77 | 62 / 77 |
| point is in a hole = in AIR (the mask is filled) | 28 | 0 (by construction) |
| **tool alone**: both pads flat on solid metal, no hole near | 0 / 77 | 65 / 77 |
| **with the other tools of the picture** (pads may not touch them) | 0 / 77 | 62 / 77 |
| median distance from the pivot (mm) | 20.0 | 28.5 |
| with TODAY's fixed jaw line, no turned gripper (tool within 10 deg of perpendicular) | 0 / 77 | 10 / 77 |

Old point (tool alone) rejected by the pad model because: not_flat x58, hollow x8, no_contact x3, ring end not recognised (no ring holes found, both ends equally wide) x2, hole_near x2, ring end ambiguous: the holes say one end, the widths the other x2, no long axis (elongation 1.2) x1, no long axis (elongation 1.4) x1

New rule refused: no safe grasp on the scissors_large: all 141 positions along it fail - not_flat (141). Main cause: t x1; no long axis (elongation 1.2) x1; no safe grasp on the scissors_large: all 18 positions along it fail - blocked (18). Main cause: anot x1; ring end not recognised (no ring holes found, both ends equally wide) x2; no safe grasp on the scissors_large: all 137 positions along it fail - blocked (105), not_flat (32). x1; no safe grasp on the scissors_large: all 136 positions along it fail - blocked (136). Main cause: an x1; no safe grasp on the scissors_large: all 51 positions along it fail - blocked (51). Main cause: anot x1; no safe grasp on the scissors_large: all 139 positions along it fail - blocked (79), not_flat (40),  x1; no safe grasp on the scissors_large: all 142 positions along it fail - not_flat (95), blocked (47).  x1; no safe grasp on the scissors_large: all 26 positions along it fail - not_flat (19), blocked (7). Ma x1; no safe grasp on the scissors_large: all 138 positions along it fail - blocked (126), not_flat (12). x1; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.4) x1

## Per detection

| picture | class | old px | old base x,y | old verdict | new px | new base x,y | quality | reject |
|---|---|---|---|---|---|---|---|---|
| scene_005_step0 | scissors_large | (383.0, 304.1) | -284, 173 | not_flat | (280.6, 279.9) | -298, 99 | 0.481 | - |
| scene_006_step0 | scissors_small | (366.5, 259.1) | -315, 160 | on hole; not_flat | (316.2, 279.5) | -299, 124 | 0.982 | - |
| scene_010_touching | scissors_small | (356.5, 235.0) | -333, 152 | blocked | (334.3, 220.3) | -342, 135 | 0.845 | - |
| scene_011_on_top | scissors_large | (194.0, 177.0) | -371, 31 | on hole; not_flat | - | - | - | no safe grasp on the scissors_large: all 141 positions along it fail - not_flat  |
| scene_012_stacked | scissors_large | (149.5, 94.0) | -431, -5 | not_flat | (149.1, 114.1) | -416, -5 | 0.799 | - |
| scene_013_clutter | scissors_large | (214.0, 136.0) | -402, 44 | blocked | (141.7, 115.2) | -416, -10 | 0.467 | - |
| scene_013_clutter | scissors_small | (177.0, 238.1) | -325, 21 | not_flat | (138.1, 247.0) | -318, -7 | 0.943 | - |
| scene_014_through | scissors_large | (219.0, 183.0) | -367, 50 | blocked | (163.1, 130.8) | -403, 8 | 0.415 | - |
| scene_015_alone | scissors_small | (435.0, 208.1) | -354, 208 | not_flat | (394.1, 219.0) | -345, 178 | 0.963 | - |
| scene_016_apart | scissors_large | (139.0, 184.0) | -364, -9 | on hole; hollow | (139.8, 237.8) | -324, -7 | 0.494 | - |
| scene_017_alone | scissors_large | (322.0, 194.0) | -362, 126 | not_flat | (244.3, 216.6) | -343, 70 | 0.478 | - |
| scene_018_on_top | scissors_small | (234.0, 180.0) | -369, 61 | blocked | - | - | - | no safe grasp on the scissors_small: all 104 positions along it fail - blocked ( |
| scene_019_apart | scissors_small | (423.0, 280.0) | -302, 201 | hole_near | (423.2, 286.8) | -297, 201 | 0.847 | - |
| scene_020_touching | scissors_large | (393.0, 229.0) | -338, 178 | on hole; not_flat | (354.5, 289.9) | -293, 152 | 0.427 | - |
| scene_021_clutter | scissors_small | (205.5, 253.0) | -315, 43 | blocked | - | - | - | no safe grasp on the scissors_small: all 103 positions along it fail - blocked ( |
| scene_021_clutter | scissors_large | (204.0, 202.0) | -353, 39 | no long axis (elongation 1.2) | - | - | - | no long axis (elongation 1.2) |
| scene_021_clutter | scissors_large | (201.0, 267.0) | -305, 40 | blocked | - | - | - | no safe grasp on the scissors_large: all 18 positions along it fail - blocked (1 |
| scene_022_alone | scissors_small | (366.5, 243.0) | -327, 159 | ok | (373.5, 253.5) | -320, 165 | 0.946 | - |
| scene_023_stacked | scissors_large | (264.5, 109.0) | -423, 81 | blocked | (252.0, 120.1) | -414, 72 | 0.759 | - |
| scene_024_alone | scissors_large | (287.5, 220.9) | -341, 101 | not_flat | (366.8, 273.2) | -305, 161 | 0.499 | - |
| scene_026_apart | scissors_small | (425.0, 284.0) | -299, 202 | hole_near | (409.1, 296.6) | -290, 191 | 0.886 | - |
| scene_027_touching | scissors_small | (424.5, 307.2) | -283, 202 | on hole; not_flat | (311.2, 332.1) | -262, 122 | 0.311 | - |
| scene_029_on_top | scissors_large | (395.0, 240.0) | -330, 180 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_029_on_top | scissors_small | (418.0, 256.0) | -319, 196 | blocked | - | - | - | no safe grasp on the scissors_small: all 103 positions along it fail - blocked ( |
| scene_030_through | scissors_small | (409.0, 229.0) | -338, 189 | ok | (414.0, 240.9) | -330, 193 | 0.962 | - |
| scene_031_clutter | scissors_small | (267.0, 235.0) | -328, 90 | blocked | (324.8, 316.0) | -274, 132 | 0.39 | - |
| scene_032_stacked | scissors_large | (399.5, 239.0) | -331, 183 | not_flat | (394.6, 243.8) | -327, 179 | 0.744 | - |
| scene_034_clutter | scissors_large | (258.5, 304.1) | -280, 83 | not_flat | (176.7, 327.5) | -260, 24 | 0.432 | - |
| scene_035_touching | scissors_small | (400.5, 216.0) | -348, 183 | blocked | (403.0, 228.7) | -338, 185 | 0.945 | - |
| scene_035_touching | scissors_large | (126.0, 217.0) | -339, -18 | on hole; blocked | (96.0, 277.0) | -294, -38 | 0.464 | - |
| scene_036_apart | scissors_small | (397.5, 252.0) | -321, 182 | ok | (395.6, 263.2) | -313, 181 | 0.946 | - |
| scene_036_apart | scissors_large | (158.5, 252.0) | -315, 8 | on hole; not_flat | (206.8, 311.4) | -273, 45 | 0.421 | - |
| scene_037_on_top | scissors_large | (454.0, 224.0) | -343, 220 | blocked | (417.8, 285.7) | -298, 196 | 0.456 | - |
| scene_038_alone | scissors_small | (423.0, 286.1) | -298, 201 | on hole; not_flat | (374.0, 304.3) | -283, 166 | 0.954 | - |
| scene_039_stacked | scissors_large | (460.5, 245.0) | -328, 227 | on hole; not_flat | (484.6, 289.2) | -297, 246 | 0.5 | - |
| scene_039_stacked | scissors_small | (191.5, 244.9) | -321, 32 | on hole; blocked | - | - | - | no safe grasp on the scissors_small: all 69 positions along it fail - blocked (6 |
| scene_041_touching | scissors_large | (248.5, 228.0) | -335, 73 | on hole; not_flat | (245.0, 283.5) | -294, 72 | 0.501 | - |
| scene_042_apart | scissors_small | (403.5, 269.0) | -309, 186 | ok | (398.4, 281.8) | -300, 183 | 0.964 | - |
| scene_042_apart | scissors_large | (314.5, 216.0) | -345, 121 | on hole; not_flat | (293.3, 270.5) | -305, 107 | 0.46 | - |
| scene_043_clutter | scissors_small | (158.5, 230.0) | -331, 7 | blocked | - | - | - | no safe grasp on the scissors_small: all 106 positions along it fail - blocked ( |
| scene_043_clutter | scissors_large | (448.5, 255.0) | -321, 218 | blocked | (449.2, 290.6) | -295, 220 | 0.644 | - |
| scene_046_alone | scissors_small | (327.5, 342.1) | -254, 134 | on hole; not_flat | (282.2, 325.1) | -265, 101 | 0.963 | - |
| scene_048_through | scissors_small | (378.5, 262.0) | -314, 168 | ok | (378.0, 273.2) | -306, 168 | 0.945 | - |
| scene_048_through | scissors_large | (148.0, 244.0) | -320, 0 | not_flat | (124.1, 291.4) | -285, -16 | 0.408 | - |
| scene_049_touching | scissors_small | (446.0, 249.0) | -325, 217 | blocked | (459.7, 321.2) | -274, 229 | 0.448 | - |
| scene_050_apart | scissors_small | (478.0, 272.0) | -310, 240 | ok | (477.7, 284.4) | -301, 240 | 0.961 | - |
| scene_051_clutter | scissors_large | (464.0, 306.0) | -285, 231 | blocked | - | - | - | no safe grasp on the scissors_large: all 137 positions along it fail - blocked ( |
| scene_051_clutter | scissors_small | (123.5, 260.0) | -307, -8 | blocked | - | - | - | no safe grasp on the scissors_small: all 95 positions along it fail - blocked (8 |
| scene_052_stacked | scissors_small | (127.0, 212.0) | -343, -17 | ok | (120.4, 221.9) | -335, -22 | 0.942 | - |
| scene_052_stacked | scissors_large | (468.0, 308.1) | -283, 234 | not_flat | (383.2, 282.2) | -299, 172 | 0.498 | - |
| scene_054_on_top | scissors_small | (187.5, 162.0) | -382, 26 | ok | (183.4, 159.8) | -383, 23 | 0.745 | - |
| scene_055_touching | scissors_large | (388.0, 233.0) | -335, 174 | on hole; blocked | (342.6, 321.4) | -270, 144 | 0.417 | - |
| scene_056_apart | scissors_small | (233.0, 360.2) | -238, 66 | not_flat | (168.0, 339.2) | -252, 19 | 0.757 | - |
| scene_056_apart | scissors_large | (395.0, 127.9) | -412, 177 | not_flat | (317.7, 171.1) | -378, 122 | 0.483 | - |
| scene_057_alone | scissors_large | (384.0, 206.0) | -354, 171 | on hole; hollow | (380.0, 260.2) | -315, 170 | 0.488 | - |
| scene_058_stacked | scissors_large | (371.0, 209.0) | -352, 162 | on hole; not_flat | (396.9, 258.7) | -317, 182 | 0.489 | - |
| scene_059_alone | scissors_small | (380.5, 255.1) | -319, 170 | on hole; not_flat | (330.3, 234.9) | -332, 133 | 0.945 | - |
| scene_061_clutter | scissors_large | (229.0, 322.0) | -268, 66 | blocked | - | - | - | no safe grasp on the scissors_large: all 136 positions along it fail - blocked ( |
| scene_061_clutter | scissors_small | (444.5, 294.0) | -293, 217 | blocked | (398.5, 276.6) | -304, 183 | 0.945 | - |
| scene_062_touching | scissors_large | (262.5, 165.0) | -382, 81 | not_flat | (195.2, 189.4) | -362, 32 | 0.488 | - |
| scene_063_apart | scissors_large | (321.5, 329.1) | -264, 129 | not_flat | (174.7, 299.9) | -280, 23 | 0.405 | - |
| scene_063_apart | scissors_small | (180.5, 137.0) | -400, 19 | ok | (185.1, 147.3) | -393, 23 | 0.943 | - |
| scene_065_clutter | scissors_small | (307.0, 293.0) | -289, 118 | blocked | (301.9, 304.2) | -281, 115 | 0.907 | - |
| scene_065_clutter | scissors_large | (356.0, 186.0) | -369, 150 | blocked | (234.9, 142.8) | -396, 61 | 0.403 | - |
| scene_066_stacked | scissors_small | (324.5, 275.0) | -303, 130 | not_flat | (320.0, 328.6) | -264, 128 | 0.471 | - |
| scene_067_through | scissors_large | (283.5, 239.0) | -328, 99 | blocked | (353.4, 230.8) | -336, 150 | 0.575 | - |
| scene_067_through | scissors_small | (315.0, 291.0) | -291, 124 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_070_touching | scissors_large | (455.5, 293.0) | -294, 225 | not_flat | (374.3, 316.2) | -275, 167 | 0.436 | - |
| scene_071_apart | scissors_small | (205.5, 288.0) | -290, 43 | ok | (213.1, 299.6) | -281, 49 | 0.926 | - |
| scene_071_apart | scissors_large | (464.0, 192.0) | -367, 228 | not_flat | (391.5, 233.9) | -335, 177 | 0.496 | - |
| scene_073_on_top | scissors_small | (377.0, 251.0) | -321, 167 | blocked | - | - | - | no safe grasp on the scissors_small: all 99 positions along it fail - blocked (9 |
| scene_074_clutter | scissors_large | (266.0, 126.0) | -411, 82 | not_flat | (359.8, 149.7) | -396, 152 | 0.468 | - |
| scene_074_clutter | scissors_small | (433.0, 280.0) | -302, 207 | blocked | - | - | - | no safe grasp on the scissors_small: all 107 positions along it fail - blocked ( |
| scene_075_alone | scissors_large | (334.0, 255.9) | -317, 136 | on hole; not_flat | (390.2, 296.5) | -289, 178 | 0.494 | - |
| scene_076_stacked | scissors_small | (236.5, 352.1) | -244, 68 | not_flat | (183.6, 332.0) | -257, 30 | 0.931 | - |
| scene_076_stacked | scissors_large | (413.5, 309.2) | -281, 195 | blocked | (345.0, 284.5) | -297, 145 | 0.413 | - |
| scene_078_touching | scissors_small | (263.0, 218.0) | -343, 83 | blocked | (255.2, 288.2) | -291, 80 | 0.447 | - |
| scene_079_apart | scissors_small | (138.0, 258.0) | -309, -7 | ok | (134.2, 270.3) | -300, -9 | 0.94 | - |
| scene_079_apart | scissors_large | (401.0, 239.0) | -331, 184 | on hole; hollow | (403.1, 291.7) | -293, 187 | 0.501 | - |
| scene_081_clutter | scissors_large | (127.5, 218.0) | -339, -17 | on hole; blocked | (65.4, 301.3) | -275, -60 | 0.408 | - |
| scene_081_clutter | scissors_small | (340.5, 276.0) | -303, 142 | ok | (337.9, 289.3) | -293, 140 | 0.941 | - |
| scene_082_alone | scissors_large | (210.0, 203.0) | -352, 44 | on hole; hollow | (208.7, 252.9) | -315, 44 | 0.49 | - |
| scene_083_through | scissors_small | (208.5, 319.0) | -267, 48 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_084_stacked | scissors_small | (198.5, 281.0) | -295, 38 | ok | (192.2, 291.0) | -287, 34 | 0.945 | - |
| scene_084_stacked | scissors_large | (264.5, 173.0) | -376, 83 | blocked | - | - | - | no safe grasp on the scissors_large: all 51 positions along it fail - blocked (5 |
| scene_085_apart | scissors_small | (327.0, 233.0) | -333, 131 | blocked | (327.1, 242.7) | -326, 131 | 0.927 | - |
| scene_085_apart | scissors_large | (449.5, 210.0) | -353, 218 | on hole; hollow | (461.9, 259.3) | -318, 229 | 0.496 | - |
| scene_086_alone | scissors_small | (229.5, 221.9) | -339, 59 | not_flat | (276.3, 236.7) | -329, 93 | 0.948 | - |
| scene_088_touching | scissors_large | (334.5, 175.0) | -376, 134 | on hole; not_flat | - | - | - | no safe grasp on the scissors_large: all 139 positions along it fail - blocked ( |
| scene_088_touching | scissors_small | (389.0, 269.0) | -309, 176 | not_flat | (373.1, 280.7) | -300, 165 | 0.951 | - |
| scene_090_clutter | scissors_small | (180.0, 204.0) | -350, 22 | ok | (178.8, 214.2) | -343, 21 | 0.944 | - |
| scene_090_clutter | scissors_large | (349.5, 187.0) | -367, 145 | blocked | (394.0, 150.6) | -395, 177 | 0.8 | - |
| scene_091_on_top | scissors_large | (100.5, 171.0) | -373, -39 | on hole; not_flat | (77.0, 217.2) | -338, -55 | 0.464 | - |
| scene_092_apart | scissors_small | (482.0, 284.0) | -301, 243 | blocked | (458.4, 338.6) | -261, 228 | 0.479 | - |
| scene_092_apart | scissors_large | (400.5, 255.0) | -320, 184 | not_flat | (286.4, 227.1) | -336, 101 | 0.427 | - |
| scene_093_touching | scissors_small | (263.0, 374.2) | -229, 89 | not_flat | (210.8, 353.5) | -243, 50 | 0.942 | - |
| scene_095_on_top | scissors_large | (487.0, 294.1) | -294, 247 | on hole; not_flat | (388.6, 317.5) | -274, 177 | 0.488 | - |
| scene_097_touching | scissors_small | (262.0, 103.0) | -428, 79 | on hole; blocked | (134.0, 124.9) | -407, -15 | 0.413 | - |
| scene_097_touching | scissors_large | (452.0, 278.1) | -304, 222 | not_flat | (375.9, 311.5) | -278, 168 | 0.452 | - |
| scene_098_stacked | scissors_small | (203.5, 176.0) | -372, 38 | blocked | (146.6, 158.4) | -383, -4 | 0.621 | - |
| scene_100_apart | scissors_large | (448.5, 336.1) | -263, 221 | not_flat | (353.2, 311.3) | -278, 152 | 0.498 | - |
| scene_100_apart | scissors_small | (214.0, 301.1) | -280, 50 | on hole; not_flat | (163.4, 320.2) | -265, 14 | 0.963 | - |
| scene_101_clutter | scissors_small | (75.5, 208.0) | -344, -55 | blocked | - | - | - | no safe grasp on the scissors_small: all 89 positions along it fail - blocked (8 |
| scene_101_clutter | scissors_large | (284.5, 225.0) | -338, 99 | on hole; not_flat | - | - | - | no safe grasp on the scissors_large: all 142 positions along it fail - not_flat  |
| scene_103_on_top | scissors_small | (138.5, 264.0) | -305, 1 | blocked | (142.0, 338.2) | -254, 6 | 0.458 | - |
| scene_103_on_top | scissors_large | (403.0, 282.1) | -300, 187 | on hole; not_flat | (283.5, 256.2) | -315, 100 | 0.457 | - |
| scene_105_stacked | scissors_large | (288.5, 206.0) | -352, 102 | on hole; not_flat | (263.6, 255.8) | -315, 85 | 0.48 | - |
| scene_107_clutter | scissors_large | (151.0, 222.0) | -336, 1 | blocked | - | - | - | no safe grasp on the scissors_large: all 26 positions along it fail - not_flat ( |
| scene_107_clutter | scissors_small | (260.5, 144.0) | -396, 79 | on hole; blocked | - | - | - | no safe grasp on the scissors_small: all 111 positions along it fail - blocked ( |
| scene_108_apart | scissors_small | (303.5, 112.0) | -422, 109 | not_flat | (306.0, 113.4) | -421, 111 | 0.649 | - |
| scene_108_apart | scissors_large | (169.5, 237.0) | -326, 15 | on hole; blocked | (174.3, 287.8) | -289, 20 | 0.463 | - |
| scene_109_touching | scissors_small | (410.5, 127.9) | -413, 188 | on hole; not_flat | (361.0, 107.5) | -426, 152 | 0.945 | - |
| scene_110_clutter | scissors_small | (449.5, 210.0) | -353, 218 | blocked | (398.7, 195.7) | -362, 181 | 0.854 | - |
| scene_110_clutter | scissors_large | (283.0, 243.0) | -325, 99 | blocked | (360.6, 344.9) | -253, 158 | 0.305 | - |
| scene_111_on_top | scissors_large | (425.0, 237.0) | -333, 201 | on hole; hollow | (442.7, 283.4) | -300, 215 | 0.504 | - |
| scene_111_on_top | scissors_small | (322.0, 249.1) | -321, 127 | on hole; not_flat | (272.2, 266.0) | -308, 92 | 0.871 | - |
| scene_112_alone | scissors_large | (361.0, 317.1) | -274, 157 | not_flat | (267.4, 292.3) | -289, 89 | 0.484 | - |
| scene_113_stacked | scissors_large | (449.0, 324.1) | -271, 221 | blocked | (319.4, 297.5) | -286, 127 | 0.422 | - |
| scene_115_touching | scissors_small | (291.5, 225.0) | -338, 104 | ok | (293.0, 228.2) | -336, 106 | 0.781 | - |
| scene_116_apart | scissors_large | (350.5, 187.0) | -368, 146 | on hole; not_flat | (379.1, 234.0) | -334, 168 | 0.492 | - |
| scene_117_clutter | scissors_large | (310.0, 227.0) | -337, 118 | on hole; hollow | (307.7, 283.7) | -296, 118 | 0.496 | - |
| scene_117_clutter | scissors_small | (169.0, 210.0) | -345, 15 | blocked | (62.3, 243.4) | -318, -62 | 0.368 | - |
| scene_118_on_top | scissors_large | (239.0, 302.0) | -281, 69 | blocked | (217.0, 251.3) | -317, 52 | 0.531 | - |
| scene_120_stacked | scissors_small | (189.0, 284.0) | -292, 32 | blocked | (210.5, 233.3) | -330, 46 | 0.497 | - |
| scene_122_through | scissors_large | (253.5, 251.0) | -318, 77 | blocked | (177.3, 271.4) | -301, 22 | 0.553 | - |
| scene_125_clutter | scissors_large | (196.5, 180.0) | -369, 33 | blocked | - | - | - | no safe grasp on the scissors_large: all 138 positions along it fail - blocked ( |
| scene_125_clutter | scissors_small | (142.0, 308.0) | -273, -1 | no long axis (elongation 1.5) | - | - | - | no long axis (elongation 1.5) |
| scene_128_on_top | scissors_large | (351.5, 289.0) | -293, 150 | blocked | (241.8, 298.5) | -283, 71 | 0.577 | - |
| scene_129_clutter | scissors_large | (76.0, 207.0) | -345, -56 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_130_apart | scissors_large | (268.5, 222.0) | -340, 88 | on hole; not_flat | (241.4, 266.4) | -306, 69 | 0.481 | - |
| scene_131_touching | scissors_small | (248.5, 229.0) | -334, 73 | blocked | (224.6, 263.9) | -308, 57 | 0.603 | - |
| scene_134_stacked | scissors_large | (244.0, 172.0) | -376, 67 | blocked | (93.1, 198.0) | -352, -43 | 0.346 | - |
| scene_138_touching | scissors_large | (262.0, 312.1) | -274, 86 | not_flat | (195.0, 282.3) | -294, 36 | 0.461 | - |
| scene_140_clutter | scissors_small | (280.5, 329.0) | -263, 100 | blocked | - | - | - | no safe grasp on the scissors_small: all 107 positions along it fail - blocked ( |
| scene_140_clutter | scissors_large | (360.5, 223.0) | -341, 154 | no long axis (elongation 1.4) | - | - | - | no long axis (elongation 1.4) |
| scene_142_through | scissors_large | (323.0, 306.0) | -280, 130 | on hole; blocked | (278.1, 198.2) | -356, 95 | 0.402 | - |
| scene_143_on_top | scissors_large | (230.0, 220.0) | -340, 59 | not_flat | (339.6, 245.9) | -325, 140 | 0.444 | - |
| scene_145_clutter | scissors_small | (178.5, 178.0) | -369, 21 | blocked | - | - | - | no safe grasp on the scissors_small: all 100 positions along it fail - blocked ( |
| scene_148_on_top | scissors_small | (342.0, 303.0) | -283, 143 | blocked | (337.9, 256.1) | -317, 139 | 0.517 | - |
| scene_150_stacked | scissors_large | (310.0, 281.0) | -298, 120 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_152_touching | scissors_large | (272.0, 251.0) | -319, 91 | blocked | (220.9, 290.0) | -289, 55 | 0.463 | - |
| scene_154_clutter | scissors_small | (400.5, 281.1) | -301, 185 | not_flat | (374.5, 283.7) | -298, 166 | 0.693 | - |
| scene_154_clutter | scissors_large | (86.0, 251.0) | -313, -46 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_155_on_top | scissors_large | (244.5, 212.0) | -346, 70 | hole_near | (244.3, 246.9) | -321, 70 | 0.752 | - |
