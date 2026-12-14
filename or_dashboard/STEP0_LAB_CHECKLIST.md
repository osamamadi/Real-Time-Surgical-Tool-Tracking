# Lab checklist - step 0 of the 9-tool collection (about 20 minutes, once)

Step 0 = the camera looks at an EMPTY tray, then at every tool ALONE. The program measures each tool (outline, size inside
the crop, contrast). Nothing is saved as "scenes" yet; the real cards start right after step 0.
Tested only on the fake robot: the real camera (glare, moire, the real contrast) is what this checklist finds out.

## Before (5 min)
- [ ] Robot + Eye Box on, ping OK, Eyes task = **no_detection** (the picture shows no drawing, only the yellow frame + 1-4).
- [ ] Dashboard started with the robot source; open `http://localhost:8080/collect`. Main screen is STOPPED.
- [ ] Light as it will be for the whole collection (do not change lamps / blinds during step 0 - the empty-tray picture is the reference).
- [ ] Tray clean and flat. Have ready: all 9 tools, and the **dark matte sheet** (big enough to cover the whole yellow frame; no shine).
- [ ] Press **Start** -> "Hands out" -> the arm goes to the camera pose. The first picture must show the yellow frame (page does not say "Picture not clean").

## The cards of step 0 (the page says "Step 0 · k of N")
Always: only that ONE tool on the tray, **flat, in the middle**, not near the yellow frame, hands out when the countdown runs.
1. **EMPTY TRAY** - nothing on it.
2. stick - 3. scissors - 4. round box - 5. forceps (large scissors, the sponge forceps with rings) - 6. small scissors -
   7. tweezers - 8. gauze ball (wedge it so it cannot roll, or wait until it stops) - 9. wrapped dressing **face A up** -
   10. wrapped dressing **face B up** - 11. blue sterile wrap (spread out, not crumpled into the corners).
After each tool the page shows the picture with a **green line** around what it found, the size and the contrast.
- [ ] Green line follows the tool (whole tool, not a part, not the shadow, not a glare spot) -> **Looks right**.
- [ ] Line wrong / tool touches the frame / glare patch -> **Retake** (move the tool, change nothing else).
- [ ] "Not found ... contrast far too low" (the white ball / wrapper on the light tray can do this): press **Looks right**
  anyway. It is kept as "very low contrast, default size" and the dark sheet is planned for it.
Then, only if some tool was low contrast:
12. **EMPTY DARK SHEET** - cover the whole frame with the dark matte sheet, nothing else.
13. each low-contrast tool again, **on the dark sheet** (page says "STEP 0: BALL ON DARK" ...).

## After step 0 - read the page (the orange warnings under "Coverage")
- [ ] "... low contrast on the normal tray (dE ..): N % of its scenes will use the dark matte sheet" - OK, as planned. If the
  dark measurement did not beat the light one the page says the sheet does not help: tell me.
- [ ] Any "NO card fits" / "at most N tools fit" for a category (the cards must fit in the crop with the real sizes):
  write down which. Likely: **Cluttered** (5-6 tools) is limited when forceps + dressing + wrap are all big. I can raise the
  work area (`work_area` in `dataset/tool_profiles.json`) or lower the clutter size - do not collect clutter blindly.
- [ ] "Still to do: about N scenes, ~M min, K sessions" - note it (plan was about 200 scenes, 3 sessions).
- [ ] Glare: a "shiny" remark on the dressing means the wrapper reflects the lamp - tilt the lamp or accept the dark sheet for it.

## First 10 real cards (still part of the check)
- [ ] The sketch shows each tool with its OWN outline, same direction as the camera; numbers on the tools = layer (1 = bottom).
- [ ] Dressing cards show **face A / B UP**: lay it exactly like that; the same face letter is saved in the truth.
- [ ] Gauze ball cards: if it rolls a little the scene is still saved (message "moved a little"); if it rolls far, press Undo and retry.
- [ ] A card shows a tool twice? It should never happen (refused) - tell me if you ever see it.
- [ ] Open one saved folder: `shot_k_crop.jpg` clean, `scene.json` has `relations`, `layers`, `dressing_face`, `background`.

## When done for the day
- [ ] STOP, copy the backup command from the summary (zip of today's folder). Next day: Start again - it continues from the counters of ALL days.
- [ ] **Switch the Eyes task back to "osama"** if the main screen is needed.
- Files made by step 0: `tray_brain/vision/dataset/tool_profiles.json` (keep it; "Redo step 0" on the page backs it up and measures again -
  do this if the camera, the pose or the light changed).

## Not verified yet (needs the lab)
Real contrast / glare of the white tools, whether the real silhouettes cut out cleanly, the SAM prompts of tools 4-9 (guesses;
tune with `sam_test.py` on the step-0 pictures before auto-accept), and the real time per card (the estimate adapts after 8 scenes).
