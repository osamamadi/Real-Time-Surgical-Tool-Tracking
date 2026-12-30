# Where the stick is held (30 Dec 2026)

![points](shots/stick_grip.png)

**New rule:** the stick is held 60 mm from its thick end, on its widest stretch. Table and tray alike, whichever end is up. `or_dashboard/stick_grip.py`.

## The five table tries of 30 Dec

Script v14, force 120 and m = 184-188 in all five; 2 mm high (12:30:02: 1 mm); jaws within 1 degree of straight across the detected axis.

| time | from the thick end | from half the length | opening | gripper | what happened |
|---|---|---|---|---|---|
| 12:09:03 | 61 mm | 19 mm to the thick end | 73 mm | 209 | held, put into the tray |
| 12:29:50 | 72 mm | 9 mm to the thick end | 19 mm | 211 | empty right after lifting |
| 12:30:02 | 72 mm | 9 mm to the thick end | 22 mm | 210 | held after lifting, empty on arrival at TRAY |
| 12:32:03 | 84 mm | 4 mm to the thin end | 85 mm | 212 | empty right after lifting |
| 12:32:16 | 71 mm | 10 mm to the thick end | 85 mm | 211 | empty right after lifting |

No picture of these tries was saved. The points come from the logs: the stick's middle and angle (`auto_memory.jsonl`) against the commanded point, good to
about 3 mm. One is confirmed by a picture: at 12:10:31 the stick lies in the tray, and the point where the fingers let go is 57 mm from its thick end.
The "12 mm" is the log's `moved_along_mm` at 12:09: the PC moved the point because of a neighbour, 12 mm from the usual point (the middle of the area, 72 mm).

## Why

The stick is a scalpel handle. It is widest 50-70 mm from the thick end and narrows to both sides. At 60 mm the sides are parallel under the 22 mm pads; at
72 mm they begin to run together, at 84 mm more. The gripper readings fit: the further from 61 mm, the further it closed (209, 210-211, 212).

- **Proven:** where the fingers were (within about 3 mm), the shape of the stick, when it was lost.
- **Likely, not proven:** that the narrowing lets it slip. One held try against four is too few, and three other things differed too: the place on the table
  (x -386 against about -200), the turn (116 against -33, -32, -42, 141) and the opening.
- **Against it:** on 28 and 29 Dec the stick was held 8 times at the usual point (gripper 209-210, scripts before v13, force 60). So the usual point is not
  hopeless, only less safe. How far along the stick those tries really were cannot be checked.
- **Not the cause:** the height (it slipped at 1 mm too), the carry to the tray (three were lost before it), the force (the same).

## How the ends are told apart

The template of 45 pictures is laid over the mask both ways round. On 48 saved pictures with the whole stick in view it was sure in 43 and never took the wrong
end. With 10-30 mm of one end covered: right 243, wrong 5, not sure 40. Not sure = the old point, as before.
