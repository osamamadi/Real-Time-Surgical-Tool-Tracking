# Clear tools are not refused any more (agent E, 30 Dec 2026)

PC side only: saved pictures, drawn pictures and the fake robot. Nothing was tried on the arm.

## 1. Your case: small scissors straight at (-282, 145), "0 finger-ring holes seen"

**Most likely cause: the PLACE, not the direction.** The old test compared the inside of the rings with ONE table colour (the median all around the tool).
With the handles at the bottom, the rings lie in the darker strip at the bottom of the HOME picture. There the table is 6 to 7 steps darker than around the
blade, and the old limit was 9 steps. The table inside a ring is always about 4 % darker as well. Together that is over the limit: 0 holes.
Turned by 90 deg at (-330, 101) the whole tool lies on evenly lit table.

Your picture of this morning was not saved, so I rebuilt the case: 6 real cut-outs of the small scissors laid on the empty table of 14 Dec, every 15 deg.
Refused, out of 144 each:

| | your place, before | accepted place, before | evenly lit, before | all three, after |
|---|---|---|---|---|
| as cut out | 7 | 0 | 0 | 0 |
| rings 4 % darker | **36**, nearly all with the rings right / down | **0** | 0 | 0 |
| rings 10 % darker | 71 | 116 | 120 | 0 |
| shiny metal | 76 | 75 | 62 | 0 |
| light -40 % | 20 | 31 | 45 | 0 |
| all together | 75 | 73 | 94 | 0 |

- On evenly lit table all 24 headings behave the same: the direction alone does not matter. It only decides where the rings lie.
- Glare and dim light also cause refusals, but at every place. They do not explain why the other place worked at once.
- The mask was not cut off there (the log has no "not fully in the picture" note).

## 2. What changed

1. **Shape first** (`ring_templates.py`): the clearly wider end, and the outline must fit the tool's template one way round and not the other. Ring holes confirm.
   Holes and shape disagree: "not known", never a guess. A single ring alone proves nothing (it was wrong in 1 of 8 such pictures).
2. **Holes** are compared with the table close by, brightness evened out. Metal is never a hole: holes count only in the ring zone and the V.
3. **Templates** of all 6 tools: `data/calib/tool_templates.json`. Rings not seen: the fingers keep the same 6 mm from the template's ring zone.
4. **End not known**: a point near the middle that is safe for both ends, `end_known` False. The large scissors have almost no such point (long V): mostly refused.
5. **`which_end()`** for the tool in the fingers, **`refused_pictures.py`** (picture + json, own thread, newest 500).

## 3. Before / after on all saved pictures

660 pictures, 747 small / large scissors, 277 of them clear (whole, in one piece, nothing within 3 mm). Wrong refusals = clear tools refused.

| light | wrong refusals before | after | wrong ends before | after |
|---|---|---|---|---|
| as it is | 4 | 0 | 0 | 0 |
| -40 % / -20 % | 19 / 11 | 0 / 0 | 1 / 0 | 0 / 0 |
| +20 % / +40 % | 2 / 5 | 0 / 0 | 0 / 0 | 0 / 0 |
| warmer / cooler | 5 / 8 | 0 / 0 | 0 / 0 | 0 / 0 |
| shadow across the picture | 21 | 0 | 0 | 0 |
| the same shadow and -40 % | 34 | 0 | 1 | 0 |
| **all 2493 tries** | **109** | **0** | **2** (of all 6723) | **0** |

Of ALL 747, also the covered ones, 235 were refused before and 188 now (picture as it is). 8 are picked with `end_known` False.


- **True ends**: every detection was turned with its heavier end to the left on contact sheets (`data/reports/ring_end/sheets`), and I looked at all 505 cases.
  4 were turned round, 11 cannot be told and are left out. This uses none of the code under test.
- **Masks**: the v3 model on the untouched pictures. The light was changed afterwards, so this does not show what the MODEL does in dim light.
- The templates come from the raw_usb pictures of single tools. The overlap and tray pictures were not used for them.
- The refusals left are tools that are covered, cut off or merged with another one.

`which_end()` (also "scissors"): clear tools 798 of 798 right (each in normal and in dim, shadowed light). Not clear ones: 909 right, 517 "not known", 0 wrong.
With 20 to 60 % of the tool hidden it nearly always says "not known" (16 right, 0 wrong). So for a held tool that is partly out of the picture it will often not know.

## 4. The other refusals

All 6 classes, free tools, table view, grasp point + finger_fit: 697 tools, 20 refused. 19 of them because another tool is nearer than
a finger needs (16 round boxes, 3 tweezers: the neighbour check, it stays; arm_move also turns the fingers for the box, which this test does not).
1 because the mask of a large scissors was 192 mm long: a bad mask, rightly refused.
No other tool-side sentence hits a clear, free tool, so I loosened nothing else. In the log since 28 Dec: 8 x ring end (fixed), the rest are walls, neighbours,
the tray, or clicks that make no sense at that moment (hand full, wrong direction).

## 5. Proposals

**finger_fit.py, `_along()`, `elif name == "scissors"` (and the same rule in arm_move.py, `if name == "scissors"`)** - makes it SAFER.
Today only ring holes that are SEEN keep the fingers away; when none is seen (dim light) nothing does. Use the new function:
```python
pts = GP.ring_points(name, mask, color, ppm)          # seen holes, or the template's ring zone
if pts is None:
    return                                            # arm_move: return None
holes = [np.array([frame.from_px(u, v) for u, v in pts[::7]])]
```
In arm_move: refuse when `np.abs(G.table_points(pts[:, 0], pts[:, 1], T, intr, z)[:, :2] @ d - at).min() < FF.FINGER_W / 2 + GP.HOLE_CLEAR_MM`.

**arm_move.py, sentence "No grasp point - turn the tool across the jaw line"**: the gripper turns by itself now, so this advice is out of date.
Better: `"No place to grab the %s - move it" % P.tool(name)`. (Not seen since 21 Dec.)

**Not proposed**: anything about walls, neighbours, reach, force or STOP.

## 6. Limits

- Not proven on the arm, and not on your picture of this morning. The next refusal is saved in `data/reports/refused/`.
- Finger distance in changed light: at least 8.0 mm to the ring holes in every light but one. In one cluttered picture with shadow and -40 % it was 5.6 mm instead of 6
  (the old rule went down to 5.0 mm at +40 %). The yardstick is the ring hole as the old finder sees it in the untouched picture.

Again: `python -m or_dashboard.tools.ring_end_report study --rule new --part 0/3` (also 1/3, 2/3; `--rule old`), then `summary`. `case`, `ends`, `chain` and
`templates` work the same way.
