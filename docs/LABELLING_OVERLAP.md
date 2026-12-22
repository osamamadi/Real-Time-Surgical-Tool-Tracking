# Labelling the Overlap pictures (CVAT)

For Osama and Qasem. 56 scenes x 3 shots = 168 pictures: each of us has 28 scenes (84 pictures). All 3 shots of one scene are in the
SAME person's pack. The pictures show 2 to 6 tools lying on top of / across / inside each other.

## Start
1. CVAT: **Tasks -> + -> Create new task**, name `overlap_<your name>`. **Constructor -> Raw**: paste `cvat_labels.json`. Done.
2. **Select files -> My computer:** all pictures in `images/` (do not rename them). **Submit & Open**.
3. **Actions -> Upload annotations -> COCO 1.0**, pick `prelabels_coco.zip`. The model's guesses appear as polygons.
4. Label (rules below). Save with Ctrl+S, often.
5. When all is done: **Actions -> Export task dataset -> COCO 1.0**, untick "Save images", send the zip back.

## Rules
1. **Label what you can SEE.** Draw only the visible part of a tool. Not its shadow, not glare.
2. **Every tool gets a polygon with its own class.** The 6 classes: `stick`, `scissors`, `round box`, `scissors_large`,
   `scissors_small`, `tweezers`. There is one physical tool of each class, so a class appears at most once per picture (as one tool).
   The scene card is NOT the truth: label what is really in the picture.
3. **Tool on top:** its whole outline.
4. **Tool underneath:** only the part you can see.
5. **A tool cut in two** (another tool lies across the middle): draw each visible piece as its **own polygon, same class, same
   Group id** (CVAT: select the polygons, press `G`, or use the Group button; one Group id per tool). The importer joins the pieces
   into ONE instance. If you forget the Group, pieces of the same class in one picture are joined anyway.
6. **Holes: same as v2.** Scissors / large scissors / small scissors / tweezers: outline the tool as a filled shape. Do NOT cut out the
   ring holes and do not cut the gap between the blades or the open tweezers arms. (v1 and v2 labels, and what v2 learned, are filled shapes.)
7. **Very small visible pieces** (less than about 1 cm, about 15 px): skip them, and write the picture name + what was skipped in `notes.txt`.
8. **The pre-labels are guesses.** They are often wrong where tools overlap: fix the outline, change the class, delete a wrong one, add
   every missing tool. Never accept a picture without looking at it.
9. Outlines tight, no big gaps between the line and the tool. Zoom in.

## Cross-check (each of us reviews 5 pictures of the other)
After labelling, each person opens 5 pictures from the other one's export (or CVAT task) and checks them against these rules. Write
what is wrong in `notes.txt`. The 5 pictures cover 2, 3, 4, 5 and 6 tools:

| Osama checks (Qasem's) | Qasem checks (Osama's) |
|---|---|
| `scene_037_shot_2` (2 tools) | `scene_044_shot_2` (2 tools) |
| `scene_015_shot_2` (3 tools) | `scene_043_shot_2` (3 tools) |
| `scene_002_shot_2` (4 tools) | `scene_056_shot_2` (4 tools) |
| `scene_045_shot_2` (5 tools) | `scene_023_shot_2` (5 tools) |
| `scene_012_shot_2` (6 tools) | `scene_046_shot_2` (6 tools) |

## What happens next
`labelling/overlap_to_yolo.py` turns both exports into YOLO-seg labels (pieces of one tool joined into one instance), splits by
scene (about 85 % train, 15 % test), and `models/v3/` has the Colab notebook that fine-tunes v2 on the old data + these pictures.
