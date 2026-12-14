# Lab checklist - first start with the USB camera and step 0 (about 15 minutes, once)

Step 0 = the camera looks at an EMPTY tray, then at every tool ALONE; the program measures each tool (outline, size inside the
tray area, contrast). The real cards start right after it. Tested on the fake camera and on the real D415 (empty tray only).

## Before
- [ ] D415 plugged in (a USB 3 cable / port is better than the USB 2.1 link of today). Nothing else uses it (RealSense Viewer, Teams).
- [ ] Start: `tray_brain\vision\.venv\Scripts\python -m or_dashboard --source usb --host 127.0.0.1`
- [ ] Open `http://localhost:8080/usb`: colour and depth both live, fps 20+, "Tilt from straight down" small (under 2-3 degrees is good),
  the depth picture has no big black holes on the tray. Fix the mounting now, not after collecting.
- [ ] Light as it will be for the whole collection (the empty-tray picture is the reference for step 0 and for the camera-moved warning).

## First start on `/collect`
- [ ] Press **Start** -> 3 s "Hands out" -> the live picture appears: **drag a rectangle around the tray** (the work area), press
  **Save tray area**. It is saved and reused; the tools you use must all fit inside it.
- [ ] Step 0 cards, one tool alone, **flat, in the middle**, not near the edge of the rectangle, hands out:
  1. **EMPTY TRAY** - 2. stick - 3. scissors - 4. round box - 5. forceps (large scissors, the sponge forceps) - 6. small scissors - 7. tweezers.
- [ ] After each tool: the **green line** on the picture follows the whole tool (not a shadow, not a glare patch) -> **Looks right**; otherwise **Retake**.
- [ ] If a tool is "not found / contrast far too low": press Looks right anyway (kept with the default size) and tell me which tool; if some
  tool is low contrast the page will ask for an EMPTY DARK SHEET card and that tool on the dark sheet (cover the whole rectangle).

## After step 0 - read the orange warnings under "Coverage"
- [ ] Any "NO card fits" / "at most N tools fit" (the cards must fit in the rectangle with the real sizes): note which category. Likely
  **Cluttered** (5-6 tools). Draw the rectangle bigger ("Draw the tray area again") or tell me.
- [ ] "Still to do: about N scenes, ~M min, K sessions" (plan: about 150 scenes, 2 sessions).
- [ ] Do 10 cards: the sketch uses each tool's own outline; the numbers on the tools = layer (1 = bottom); Undo works.

## Every later session
- [ ] A warning "The camera moved since the saved empty-tray picture" = something was bumped: put it back, or Redo crop + Redo step 0.
- [ ] STOP, copy the backup command from the summary (zip of today's folder under `tray_brain/vision/dataset/raw_usb/`).

## Not verified yet (needs the lab)
Real contrast of every tool, whether the real outlines cut out cleanly, the SAM prompts of tools 4-6 (guesses), the real time per card.
