# Scissors grasp: old rule vs new rule

Saved pictures only, nothing moved. Pad model: ASSUMED Robotiq 2F-85 catalogue values (pad 22 mm, opening 85 mm).  Closing direction = perpendicular to the scissors' long axis (what a correctly turned gripper gives).

## scissors_small (67 detections, 60 with other tools in the picture)

| | old rule | new rule |
|---|---|---|
| a point exists | 67 / 67 | 53 / 67 |
| point is in a hole = in AIR (the mask is filled) | 11 | 0 (by construction) |
| **tool alone**: both pads flat on solid metal, no hole near | 23 / 67 | 63 / 67 |
| **with the other tools of the picture** (pads may not touch them) | 20 / 67 | 53 / 67 |
| median distance from the pivot (mm) | 11.4 | 1.7 |
| with TODAY's fixed jaw line, no turned gripper (tool within 10 deg of perpendicular) | 9 / 67 | 13 / 67 |

Old point (tool alone) rejected by the pad model because: not_flat x37, hole_near x3, ring end ambiguous: the holes say one end, the widths the other x2, ring end not recognised (no ring holes found, both ends equally wide) x1, no long axis (elongation 1.5) x1

New rule refused: no safe grasp on the scissors_small: all 105 positions along it fail - blocked (75), not_flat (19),  x1; no safe grasp on the scissors_small: all 103 positions along it fail - blocked (103). Main cause: an x1; no safe grasp on the scissors_small: all 104 positions along it fail - blocked (84), hollow (12), no x1; no safe grasp on the scissors_small: all 68 positions along it fail - blocked (68). Main cause: anot x1; no safe grasp on the scissors_small: all 105 positions along it fail - blocked (100), not_flat (5).  x1; no safe grasp on the scissors_small: all 94 positions along it fail - blocked (84), not_flat (10). M x1; ring end ambiguous: the holes say one end, the widths the other x1; no safe grasp on the scissors_small: all 108 positions along it fail - blocked (108). Main cause: an x1; ring end not recognised (no ring holes found, both ends equally wide) x1; no safe grasp on the scissors_small: all 88 positions along it fail - blocked (81), not_flat (7). Ma x1; no safe grasp on the scissors_small: all 112 positions along it fail - blocked (100), not_flat (12). x1; no long axis (elongation 1.5) x1; no safe grasp on the scissors_small: all 106 positions along it fail - blocked (81), not_flat (25).  x1; no safe grasp on the scissors_small: all 100 positions along it fail - blocked (89), not_flat (11).  x1

## scissors_large (77 detections, 69 with other tools in the picture)

| | old rule | new rule |
|---|---|---|
| a point exists | 77 / 77 | 62 / 77 |
| point is in a hole = in AIR (the mask is filled) | 32 | 0 (by construction) |
| **tool alone**: both pads flat on solid metal, no hole near | 0 / 77 | 65 / 77 |
| **with the other tools of the picture** (pads may not touch them) | 0 / 77 | 62 / 77 |
| median distance from the pivot (mm) | 20.0 | 28.5 |
| with TODAY's fixed jaw line, no turned gripper (tool within 10 deg of perpendicular) | 0 / 77 | 16 / 77 |

Old point (tool alone) rejected by the pad model because: not_flat x61, hollow x6, no_contact x4, ring end not recognised (no ring holes found, both ends equally wide) x2, ring end ambiguous: the holes say one end, the widths the other x2, no long axis (elongation 1.2) x1, no long axis (elongation 1.4) x1

New rule refused: no safe grasp on the scissors_large: all 141 positions along it fail - not_flat (141). Main cause: t x1; no long axis (elongation 1.2) x1; no safe grasp on the scissors_large: all 17 positions along it fail - blocked (17). Main cause: anot x1; ring end not recognised (no ring holes found, both ends equally wide) x2; no safe grasp on the scissors_large: all 138 positions along it fail - blocked (104), not_flat (34). x1; no safe grasp on the scissors_large: all 134 positions along it fail - blocked (134). Main cause: an x1; no safe grasp on the scissors_large: all 51 positions along it fail - blocked (51). Main cause: anot x1; no safe grasp on the scissors_large: all 141 positions along it fail - blocked (80), not_flat (44),  x1; no safe grasp on the scissors_large: all 142 positions along it fail - not_flat (95), blocked (47).  x1; no safe grasp on the scissors_large: all 25 positions along it fail - not_flat (19), blocked (6). Ma x1; no safe grasp on the scissors_large: all 138 positions along it fail - blocked (126), not_flat (12). x1; ring end ambiguous: the holes say one end, the widths the other x2; no long axis (elongation 1.4) x1

## Per detection

| picture | class | old px | old base x,y | old verdict | new px | new base x,y | quality | reject |
|---|---|---|---|---|---|---|---|---|
| scene_005_step0 | scissors_large | (346.0, 283.0) | -298, 146 | on hole; not_flat | (280.6, 279.9) | -298, 99 | 0.481 | - |
| scene_006_step0 | scissors_small | (327.0, 279.5) | -300, 132 | ok | (316.1, 279.5) | -299, 124 | 0.982 | - |
| scene_010_touching | scissors_small | (357.0, 235.0) | -333, 152 | blocked | (334.6, 220.6) | -342, 136 | 0.868 | - |
| scene_011_on_top | scissors_large | (188.3, 161.5) | -382, 26 | on hole; not_flat | - | - | - | no safe grasp on the scissors_large: all 141 positions along it fail - not_flat  |
| scene_012_stacked | scissors_large | (132.1, 35.5) | -474, -20 | no_contact | (149.0, 113.5) | -417, -5 | 0.805 | - |
| scene_013_clutter | scissors_large | (199.0, 122.5) | -412, 32 | on hole; not_flat | (133.3, 114.2) | -416, -17 | 0.467 | - |
| scene_013_clutter | scissors_small | (152.0, 240.0) | -323, 3 | ok | (137.7, 247.1) | -317, -8 | 0.944 | - |
| scene_014_through | scissors_large | (236.8, 203.5) | -352, 64 | blocked | (158.7, 126.3) | -406, 4 | 0.428 | - |
| scene_015_alone | scissors_small | (407.0, 213.5) | -350, 188 | ok | (393.4, 219.2) | -345, 178 | 0.943 | - |
| scene_016_apart | scissors_large | (118.3, 141.5) | -395, -26 | not_flat | (139.8, 243.4) | -320, -7 | 0.488 | - |
| scene_017_alone | scissors_large | (303.0, 209.5) | -350, 112 | on hole; not_flat | (240.8, 217.0) | -343, 67 | 0.458 | - |
| scene_018_on_top | scissors_small | (234.0, 180.0) | -369, 61 | blocked | - | - | - | no safe grasp on the scissors_small: all 105 positions along it fail - blocked ( |
| scene_019_apart | scissors_small | (445.0, 244.0) | -329, 215 | on hole; not_flat | (423.2, 286.5) | -297, 201 | 0.844 | - |
| scene_020_touching | scissors_large | (404.0, 218.0) | -346, 186 | on hole; not_flat | (355.8, 287.8) | -294, 153 | 0.432 | - |
| scene_021_clutter | scissors_small | (204.1, 247.5) | -319, 42 | blocked | - | - | - | no safe grasp on the scissors_small: all 103 positions along it fail - blocked ( |
| scene_021_clutter | scissors_large | (199.3, 185.0) | -365, 35 | no long axis (elongation 1.2) | - | - | - | no long axis (elongation 1.2) |
| scene_021_clutter | scissors_large | (201.6, 289.0) | -289, 41 | blocked | - | - | - | no safe grasp on the scissors_large: all 17 positions along it fail - blocked (1 |
| scene_022_alone | scissors_small | (366.0, 242.5) | -327, 159 | ok | (372.6, 252.1) | -321, 164 | 0.929 | - |
| scene_023_stacked | scissors_large | (277.1, 92.5) | -435, 90 | blocked | (252.0, 120.0) | -414, 72 | 0.756 | - |
| scene_024_alone | scissors_large | (319.0, 224.5) | -339, 124 | on hole; not_flat | (369.4, 275.6) | -304, 163 | 0.498 | - |
| scene_026_apart | scissors_small | (423.0, 285.5) | -298, 201 | hole_near | (407.2, 298.1) | -289, 190 | 0.892 | - |
| scene_027_touching | scissors_small | (387.0, 324.5) | -269, 176 | blocked | (309.6, 332.2) | -261, 121 | 0.309 | - |
| scene_029_on_top | scissors_large | (405.0, 241.0) | -330, 187 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_029_on_top | scissors_small | (398.0, 297.0) | -289, 183 | blocked | - | - | - | no safe grasp on the scissors_small: all 104 positions along it fail - blocked ( |
| scene_030_through | scissors_small | (402.0, 199.0) | -360, 184 | not_flat | (413.5, 239.0) | -331, 193 | 0.963 | - |
| scene_031_clutter | scissors_small | (268.0, 236.5) | -327, 91 | blocked | (326.9, 319.4) | -272, 133 | 0.388 | - |
| scene_032_stacked | scissors_large | (400.0, 236.0) | -333, 183 | not_flat | (394.9, 243.4) | -328, 180 | 0.744 | - |
| scene_034_clutter | scissors_large | (220.0, 326.0) | -263, 56 | on hole; not_flat | (176.9, 327.4) | -260, 24 | 0.435 | - |
| scene_035_touching | scissors_small | (386.0, 181.0) | -372, 171 | on hole; blocked | (402.7, 228.1) | -339, 185 | 0.945 | - |
| scene_035_touching | scissors_large | (139.3, 204.0) | -349, -8 | on hole; blocked | (105.1, 258.2) | -308, -32 | 0.467 | - |
| scene_036_apart | scissors_small | (412.0, 215.5) | -348, 191 | not_flat | (395.6, 262.8) | -314, 181 | 0.945 | - |
| scene_036_apart | scissors_large | (156.7, 222.5) | -336, 5 | not_flat | (200.9, 303.3) | -278, 40 | 0.432 | - |
| scene_037_on_top | scissors_large | (445.0, 240.0) | -331, 214 | blocked | (417.9, 285.6) | -298, 196 | 0.472 | - |
| scene_038_alone | scissors_small | (384.0, 303.5) | -284, 173 | ok | (374.0, 304.3) | -283, 166 | 0.954 | - |
| scene_039_stacked | scissors_large | (445.9, 230.5) | -338, 216 | not_flat | (484.7, 289.4) | -297, 246 | 0.496 | - |
| scene_039_stacked | scissors_small | (220.1, 261.5) | -309, 54 | blocked | - | - | - | no safe grasp on the scissors_small: all 68 positions along it fail - blocked (6 |
| scene_041_touching | scissors_large | (269.2, 189.5) | -364, 87 | blocked | (245.0, 283.4) | -294, 72 | 0.501 | - |
| scene_042_apart | scissors_small | (411.0, 238.0) | -332, 191 | blocked | (398.5, 281.5) | -300, 183 | 0.946 | - |
| scene_042_apart | scissors_large | (325.1, 206.0) | -353, 128 | blocked | (293.1, 271.2) | -305, 107 | 0.458 | - |
| scene_043_clutter | scissors_small | (141.4, 191.0) | -359, -6 | on hole; not_flat | - | - | - | no safe grasp on the scissors_small: all 105 positions along it fail - blocked ( |
| scene_043_clutter | scissors_large | (429.0, 191.0) | -366, 203 | blocked | (449.2, 289.7) | -296, 220 | 0.652 | - |
| scene_046_alone | scissors_small | (293.0, 326.5) | -265, 109 | ok | (283.2, 325.2) | -265, 102 | 0.962 | - |
| scene_048_through | scissors_small | (400.0, 220.5) | -344, 183 | on hole; not_flat | (378.0, 270.1) | -308, 168 | 0.936 | - |
| scene_048_through | scissors_large | (157.4, 226.5) | -333, 6 | on hole; not_flat | (124.3, 290.9) | -285, -16 | 0.411 | - |
| scene_049_touching | scissors_small | (429.9, 212.0) | -351, 204 | on hole; blocked | (459.7, 321.4) | -273, 229 | 0.446 | - |
| scene_050_apart | scissors_small | (498.9, 232.5) | -339, 254 | on hole; not_flat | (477.8, 283.9) | -301, 240 | 0.962 | - |
| scene_051_clutter | scissors_large | (439.0, 289.0) | -296, 213 | on hole; blocked | - | - | - | no safe grasp on the scissors_large: all 138 positions along it fail - blocked ( |
| scene_051_clutter | scissors_small | (142.9, 284.5) | -291, 6 | blocked | - | - | - | no safe grasp on the scissors_small: all 94 positions along it fail - blocked (8 |
| scene_052_stacked | scissors_small | (127.0, 212.0) | -343, -17 | ok | (120.9, 221.1) | -336, -21 | 0.942 | - |
| scene_052_stacked | scissors_large | (441.0, 290.0) | -296, 214 | on hole; hollow | (382.4, 282.1) | -299, 172 | 0.481 | - |
| scene_054_on_top | scissors_small | (188.0, 162.5) | -381, 26 | ok | (183.6, 159.9) | -383, 23 | 0.745 | - |
| scene_055_touching | scissors_large | (400.0, 222.0) | -343, 183 | blocked | (340.1, 326.5) | -266, 143 | 0.411 | - |
| scene_056_apart | scissors_small | (196.0, 339.5) | -252, 39 | blocked | (165.5, 339.1) | -252, 17 | 0.721 | - |
| scene_056_apart | scissors_large | (363.0, 132.0) | -408, 154 | on hole; not_flat | (317.0, 171.7) | -378, 121 | 0.493 | - |
| scene_057_alone | scissors_large | (404.0, 167.5) | -383, 184 | not_flat | (379.9, 261.8) | -314, 170 | 0.476 | - |
| scene_058_stacked | scissors_large | (358.0, 195.5) | -361, 152 | not_flat | (396.4, 257.8) | -317, 182 | 0.493 | - |
| scene_059_alone | scissors_small | (342.0, 234.5) | -332, 141 | ok | (329.2, 235.0) | -332, 132 | 0.963 | - |
| scene_061_clutter | scissors_large | (245.7, 350.0) | -249, 78 | blocked | - | - | - | no safe grasp on the scissors_large: all 134 positions along it fail - blocked ( |
| scene_061_clutter | scissors_small | (399.0, 276.5) | -304, 183 | ok | (397.4, 276.5) | -304, 182 | 0.961 | - |
| scene_062_touching | scissors_large | (251.0, 175.0) | -374, 73 | on hole; not_flat | (201.1, 187.9) | -363, 37 | 0.5 | - |
| scene_063_apart | scissors_large | (286.0, 309.0) | -277, 103 | on hole; hollow | (175.2, 299.9) | -280, 23 | 0.405 | - |
| scene_063_apart | scissors_small | (177.5, 112.5) | -418, 16 | not_flat | (186.1, 149.3) | -391, 24 | 0.942 | - |
| scene_065_clutter | scissors_small | (312.1, 279.0) | -299, 121 | blocked | (301.9, 304.4) | -281, 115 | 0.906 | - |
| scene_065_clutter | scissors_large | (345.0, 176.0) | -376, 142 | on hole; blocked | (227.6, 140.6) | -398, 55 | 0.418 | - |
| scene_066_stacked | scissors_small | (341.1, 249.5) | -322, 141 | not_flat | (320.0, 328.6) | -264, 128 | 0.471 | - |
| scene_067_through | scissors_large | (303.0, 222.5) | -340, 113 | blocked | (354.4, 230.9) | -336, 150 | 0.561 | - |
| scene_067_through | scissors_small | (299.1, 247.0) | -322, 111 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_070_touching | scissors_large | (449.0, 301.0) | -288, 220 | on hole; not_flat | (374.9, 316.1) | -275, 167 | 0.437 | - |
| scene_071_apart | scissors_small | (206.0, 289.0) | -289, 44 | ok | (212.6, 298.9) | -282, 49 | 0.961 | - |
| scene_071_apart | scissors_large | (431.0, 197.0) | -362, 205 | on hole; not_flat | (391.6, 233.9) | -335, 177 | 0.493 | - |
| scene_073_on_top | scissors_small | (377.0, 234.5) | -333, 166 | blocked | (306.6, 316.7) | -272, 118 | 0.333 | - |
| scene_074_clutter | scissors_large | (302.0, 147.0) | -396, 109 | on hole; blocked | (359.8, 149.6) | -396, 152 | 0.465 | - |
| scene_074_clutter | scissors_small | (436.9, 258.0) | -318, 210 | blocked | - | - | - | no safe grasp on the scissors_small: all 108 positions along it fail - blocked ( |
| scene_075_alone | scissors_large | (347.0, 264.0) | -311, 146 | on hole; not_flat | (390.0, 296.4) | -289, 178 | 0.493 | - |
| scene_076_stacked | scissors_small | (199.0, 331.5) | -258, 41 | ok | (186.9, 331.7) | -257, 32 | 0.943 | - |
| scene_076_stacked | scissors_large | (387.0, 303.5) | -284, 175 | not_flat | (321.1, 273.5) | -304, 128 | 0.413 | - |
| scene_078_touching | scissors_small | (281.2, 179.0) | -372, 95 | on hole; blocked | (255.4, 286.5) | -292, 80 | 0.45 | - |
| scene_079_apart | scissors_small | (149.5, 227.0) | -333, 0 | not_flat | (133.6, 272.2) | -299, -10 | 0.943 | - |
| scene_079_apart | scissors_large | (379.0, 199.0) | -359, 167 | not_flat | (403.4, 301.8) | -286, 188 | 0.498 | - |
| scene_081_clutter | scissors_large | (137.3, 207.0) | -347, -10 | on hole; not_flat | (65.0, 302.1) | -275, -60 | 0.408 | - |
| scene_081_clutter | scissors_small | (356.1, 242.5) | -327, 152 | on hole; blocked | (337.8, 289.2) | -293, 140 | 0.941 | - |
| scene_082_alone | scissors_large | (232.3, 160.5) | -384, 59 | not_flat | (208.6, 252.8) | -316, 44 | 0.49 | - |
| scene_083_through | scissors_small | (214.1, 312.5) | -272, 51 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_084_stacked | scissors_small | (199.0, 280.5) | -295, 39 | ok | (191.9, 291.5) | -287, 34 | 0.945 | - |
| scene_084_stacked | scissors_large | (290.0, 168.5) | -380, 102 | blocked | - | - | - | no safe grasp on the scissors_large: all 51 positions along it fail - blocked (5 |
| scene_085_apart | scissors_small | (307.1, 191.0) | -363, 115 | on hole; blocked | (327.2, 245.2) | -324, 131 | 0.938 | - |
| scene_085_apart | scissors_large | (438.9, 196.5) | -363, 210 | not_flat | (461.2, 256.5) | -320, 228 | 0.484 | - |
| scene_086_alone | scissors_small | (260.0, 231.5) | -333, 81 | ok | (272.3, 235.4) | -330, 91 | 0.963 | - |
| scene_088_touching | scissors_large | (344.1, 166.0) | -383, 141 | on hole; not_flat | - | - | - | no safe grasp on the scissors_large: all 141 positions along it fail - blocked ( |
| scene_088_touching | scissors_small | (386.0, 272.0) | -307, 174 | ok | (376.7, 278.1) | -302, 168 | 0.945 | - |
| scene_090_clutter | scissors_small | (198.3, 165.5) | -379, 34 | on hole; blocked | (178.9, 214.3) | -343, 21 | 0.944 | - |
| scene_090_clutter | scissors_large | (355.0, 178.0) | -374, 149 | blocked | (394.6, 150.2) | -395, 177 | 0.802 | - |
| scene_091_on_top | scissors_large | (111.2, 163.0) | -379, -31 | not_flat | (75.7, 219.9) | -336, -56 | 0.469 | - |
| scene_092_apart | scissors_small | (487.8, 257.0) | -321, 246 | blocked | (459.2, 336.5) | -263, 228 | 0.466 | - |
| scene_092_apart | scissors_large | (376.0, 237.5) | -331, 166 | on hole; blocked | (291.5, 227.7) | -336, 105 | 0.433 | - |
| scene_093_touching | scissors_small | (222.0, 353.0) | -243, 58 | ok | (211.3, 353.3) | -243, 51 | 0.961 | - |
| scene_095_on_top | scissors_large | (448.0, 316.5) | -277, 220 | on hole; not_flat | (380.6, 317.8) | -274, 171 | 0.473 | - |
| scene_097_touching | scissors_small | (223.0, 121.5) | -413, 51 | blocked | (134.0, 124.9) | -407, -15 | 0.412 | - |
| scene_097_touching | scissors_large | (442.0, 288.5) | -297, 215 | on hole; blocked | (375.2, 311.8) | -278, 167 | 0.449 | - |
| scene_098_stacked | scissors_small | (181.0, 175.5) | -371, 22 | blocked | (146.7, 158.5) | -383, -4 | 0.622 | - |
| scene_100_apart | scissors_large | (412.0, 314.5) | -277, 194 | on hole; not_flat | (353.3, 311.3) | -278, 152 | 0.498 | - |
| scene_100_apart | scissors_small | (176.0, 319.5) | -266, 23 | ok | (164.0, 320.2) | -265, 15 | 0.963 | - |
| scene_101_clutter | scissors_small | (77.5, 191.0) | -357, -54 | blocked | - | - | - | no safe grasp on the scissors_small: all 88 positions along it fail - blocked (8 |
| scene_101_clutter | scissors_large | (278.3, 200.5) | -356, 94 | on hole; blocked | - | - | - | no safe grasp on the scissors_large: all 142 positions along it fail - not_flat  |
| scene_103_on_top | scissors_small | (120.5, 225.5) | -331, -12 | on hole; not_flat | (141.9, 338.0) | -254, 6 | 0.46 | - |
| scene_103_on_top | scissors_large | (365.0, 260.0) | -315, 159 | on hole; not_flat | (304.6, 257.3) | -315, 115 | 0.451 | - |
| scene_105_stacked | scissors_large | (301.1, 194.5) | -361, 110 | not_flat | (264.4, 254.1) | -316, 86 | 0.49 | - |
| scene_107_clutter | scissors_large | (137.3, 186.0) | -362, -10 | blocked | - | - | - | no safe grasp on the scissors_large: all 25 positions along it fail - not_flat ( |
| scene_107_clutter | scissors_small | (284.0, 140.0) | -400, 96 | blocked | - | - | - | no safe grasp on the scissors_small: all 112 positions along it fail - blocked ( |
| scene_108_apart | scissors_small | (304.0, 112.5) | -422, 110 | not_flat | (305.3, 113.0) | -422, 111 | 0.627 | - |
| scene_108_apart | scissors_large | (152.2, 207.5) | -347, 2 | not_flat | (174.2, 287.1) | -289, 20 | 0.463 | - |
| scene_109_touching | scissors_small | (374.0, 108.0) | -426, 161 | ok | (360.9, 107.5) | -426, 151 | 0.944 | - |
| scene_110_clutter | scissors_small | (422.0, 206.0) | -356, 198 | blocked | (398.3, 195.6) | -362, 181 | 0.845 | - |
| scene_110_clutter | scissors_large | (270.2, 226.5) | -336, 89 | blocked | (361.3, 345.9) | -252, 159 | 0.305 | - |
| scene_111_on_top | scissors_large | (411.0, 220.0) | -345, 191 | not_flat | (442.9, 283.7) | -300, 215 | 0.504 | - |
| scene_111_on_top | scissors_small | (285.0, 265.0) | -309, 101 | not_flat | (272.1, 266.0) | -308, 92 | 0.871 | - |
| scene_112_alone | scissors_large | (329.0, 297.5) | -287, 134 | on hole; not_flat | (267.2, 292.3) | -289, 89 | 0.483 | - |
| scene_113_stacked | scissors_large | (414.0, 304.0) | -285, 195 | on hole; blocked | (322.5, 297.7) | -286, 129 | 0.425 | - |
| scene_115_touching | scissors_small | (290.0, 223.5) | -339, 103 | ok | (292.8, 228.1) | -336, 105 | 0.8 | - |
| scene_116_apart | scissors_large | (337.0, 175.0) | -376, 136 | not_flat | (379.1, 234.2) | -334, 169 | 0.487 | - |
| scene_117_clutter | scissors_large | (332.1, 187.5) | -367, 133 | not_flat | (307.7, 283.3) | -296, 118 | 0.498 | - |
| scene_117_clutter | scissors_small | (164.1, 220.0) | -338, 11 | blocked | (63.0, 243.2) | -318, -62 | 0.35 | - |
| scene_118_on_top | scissors_large | (240.9, 307.5) | -277, 71 | blocked | (216.7, 250.5) | -317, 52 | 0.541 | - |
| scene_120_stacked | scissors_small | (182.5, 311.5) | -272, 28 | blocked | (210.3, 233.7) | -329, 46 | 0.502 | - |
| scene_122_through | scissors_large | (200.0, 270.5) | -302, 39 | hollow | (171.2, 271.9) | -300, 18 | 0.547 | - |
| scene_125_clutter | scissors_large | (179.8, 133.5) | -403, 19 | not_flat | - | - | - | no safe grasp on the scissors_large: all 138 positions along it fail - blocked ( |
| scene_125_clutter | scissors_small | (152.6, 338.5) | -251, 7 | no long axis (elongation 1.5) | - | - | - | no long axis (elongation 1.5) |
| scene_128_on_top | scissors_large | (304.9, 301.0) | -283, 117 | blocked | (241.5, 298.5) | -283, 71 | 0.594 | - |
| scene_129_clutter | scissors_large | (86.1, 204.5) | -347, -48 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_130_apart | scissors_large | (279.1, 212.5) | -347, 95 | on hole; not_flat | (243.7, 262.8) | -309, 71 | 0.481 | - |
| scene_131_touching | scissors_small | (248.0, 230.5) | -333, 73 | blocked | (224.6, 263.9) | -308, 57 | 0.603 | - |
| scene_134_stacked | scissors_large | (205.0, 184.5) | -366, 39 | blocked | (94.8, 197.8) | -353, -42 | 0.346 | - |
| scene_138_touching | scissors_large | (249.0, 299.5) | -283, 76 | on hole; not_flat | (194.3, 282.0) | -294, 36 | 0.459 | - |
| scene_140_clutter | scissors_small | (292.8, 368.0) | -235, 110 | not_flat | - | - | - | no safe grasp on the scissors_small: all 106 positions along it fail - blocked ( |
| scene_140_clutter | scissors_large | (354.0, 213.0) | -348, 149 | no long axis (elongation 1.4) | - | - | - | no long axis (elongation 1.4) |
| scene_142_through | scissors_large | (333.0, 311.5) | -277, 137 | not_flat | (278.5, 199.0) | -356, 95 | 0.385 | - |
| scene_143_on_top | scissors_large | (254.0, 236.0) | -329, 77 | blocked | (339.7, 245.9) | -325, 140 | 0.444 | - |
| scene_145_clutter | scissors_small | (177.0, 179.5) | -368, 19 | blocked | - | - | - | no safe grasp on the scissors_small: all 100 positions along it fail - blocked ( |
| scene_148_on_top | scissors_small | (358.9, 341.5) | -256, 157 | blocked | (337.9, 255.9) | -317, 139 | 0.517 | - |
| scene_150_stacked | scissors_large | (308.9, 286.5) | -294, 119 | ring end not recognised (no ring holes found, both ends equally wide) | - | - | - | ring end not recognised (no ring holes found, both ends equally wide) |
| scene_152_touching | scissors_large | (262.0, 262.0) | -310, 84 | on hole; blocked | (220.7, 290.1) | -289, 55 | 0.464 | - |
| scene_154_clutter | scissors_small | (376.0, 283.0) | -299, 167 | ok | (374.5, 283.6) | -298, 166 | 0.711 | - |
| scene_154_clutter | scissors_large | (117.0, 269.0) | -301, -22 | ring end ambiguous: the holes say one end, the widths the other | - | - | - | ring end ambiguous: the holes say one end, the widths the other |
| scene_155_on_top | scissors_large | (265.2, 170.0) | -378, 83 | not_flat | (244.2, 248.1) | -320, 70 | 0.738 | - |
