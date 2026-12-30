# Auto mode contract (fixed before the work was split; only the lead changes it)

Units: mm in the robot base, whole degrees. "Table" = seen from HOME, "tray" = seen from TRAY. Robot script v12 stays frozen.
Plain English sentences on every page; technical detail only in the log.

## 1. Pages and files
| URL | File | |
|---|---|---|
| `/`, `/index.html` | `menu.html` | 4 big buttons: Manual, Auto, Collect, Calibration |
| `/manual` | `control.html` | today's main page, unchanged except the "Menu" link |
| `/auto` | `auto.html` | new |
| `/collect`, `/calib`, `/usb` | as today | plus the "Menu" link (`<a class="menu-link" href="/">Menu</a>`) |

New static files, all served by server.py `FILES`: `menu.js menu.css auto.js auto.css view.js`.
`view.js` = the drawing and live-picture code MOVED out of control.js (not copied): `window.View`, loaded before control.js and auto.js.
Both control.html and auto.html load it with `<script src="/static/view.js"></script>`.

## 2. Who may move the arm: `ControlApp.mode_block(mode) -> "" or a plain sentence` (lead, control.py)
`mode` = "manual" | "auto" | "calib" | "collect". The arm has one owner (`arm.owner`, "manual" or "auto"): the mode that moved it last.
While Auto runs, the arm moves, or the owner holds a tool, every other mode is refused. STOP is never refused, from any page.
- `/api/arm/*` (except stop, cancel, state, reach) -> refused with `{"ok": false, "error": why, "status": {"text": why, "kind": "warn"}}`.
- `/api/calib/gripper` and `/api/collect/start` are refused the same way (`{"ok": false, "error": why}`).
- Auto stopped while holding a tool: Auto keeps the arm until the person presses "Continue by hand" on /auto (`handover`). Then Manual owns it.

`GET /api/menu/state` ->
```json
{"modes": [{"key": "manual", "title": "Manual", "href": "/manual", "ok": true, "why": ""}, ...], "busy": "Auto is running" , "robot": "link up"}
```
All 4 keys, this order: manual, auto, collect, calib. `ok` false = the page still opens, but it cannot move the arm (or take pictures) now, and `why` says so.
`busy` = "" when nothing happens.

## 3. `/api/auto/*` (lead routes them in control.py to `app.auto`; server.py passes `/api/auto/` and `/api/menu/` to control)
POST `start`, `pause`, `stop`, `handover`, `save_layout`, `direction` `{"direction": "table_to_tray" | "tray_to_table"}`.
Answer: `{"ok": bool, "error": "plain sentence or empty", "message": "plain sentence or empty"}`. POST only from this PC. `stop` never waits for a lock.
GET `state` ->
```json
{"available": true, "why_not": "",
 "state": "idle | countdown | running | pausing | paused | stopped | done",
 "direction": "table_to_tray", "countdown_s": 3, "remaining_s": 2.1,
 "step": "looking | choosing | picking | carrying | placing | checking | going_home | null",
 "now": "Picking the tweezers", "why": "Lies free, nothing on top of it",
 "message": {"text": "Tweezers and stick are too close - separate them and press Start", "kind": "ok | busy | warn | bad"},
 "progress": {"done": 4, "total": 6, "where": "Tray"},
 "tool": {"class": "tweezers", "name": "tweezers", "try": 1, "seconds": 12.4},
 "done": [{"class": "stick", "name": "stick", "seconds": 31.0, "note": "own slot | nearest free spot (its slot was taken)"}],
 "skipped": [{"class": "scissors", "name": "scissors", "reason": "Caught more than one, twice", "tries": 2}],
 "missing": ["scissors"], "seconds": 187.0,
 "can": {"start": true, "pause": false, "save_layout": false, "handover": false, "switch": true},
 "save_layout_why": "Press Tray in Manual first",
 "slots": [{"class": "stick", "name": "stick", "outline_px": [[x, y]], "at_px": [x, y]}]}
```
`tool`, `step` may be null. `slots` only while the arm stands at TRAY, else `[]`. Any error or STOP -> `stopped` with `message.kind` "bad" / "warn".
"paused" = nothing held, arm at HOME (or TRAY): Start goes on after a new countdown. `done` / `skipped` survive a pause, a new run after `done` starts empty.
The picture, detections, chips and the current target (`arm_move.plan` with `draw` and `remaining_s`) come from `/api/control/state` as on Manual.

## 4. Hooks in the arm code (lead; land on `feat/auto`, the agents merge them)
```python
arm.owner                                   # "manual" | "auto"
arm.forced_direction = None | AM.TO_TRAY | AM.TO_TABLE   # set while Auto runs; out() follows it. The person's own switch and its file stay untouched
arm.plan(u, v, source="auto", avoid=None, shift_mm=0, put_turn=None)
    # avoid: pick turns (deg) not to use again (the other way round is taken); shift_mm: look for the grasp point this far along the tool (+ to the tip)
    # put_turn (round box only, for D's lab tool): put down turned exactly this much more than it was picked. All checks stay.
arm.go(token), arm.home(), arm.stop()       # as Manual. home() may answer {"warning": ...} (a full wrist turn): Auto then stops and says "Press Home in Manual"
arm.slot_pixel(xy_mm) -> (u, v) | None      # holding, at TRAY: the pixel to click so that the MIDDLE of the held tool ends at xy_mm, straight
arm.slot_ok(cls, xy_mm) -> (bool, sentence) # can the arm put a straight tool of that class there (path, limits, walls)? no tool needed
arm.outline_of(det) -> {"class", "xy_mm", "outline_mm", "heading_deg"} | None      # a detection in the CURRENT view, middle and outline
arm.cycle.result = {"ok", "text", "name", "code"}
    # code: ok | stopped | miss | caught_more | unclear_hold | not_seen | no_picture | table_check | contact | robot_error.
    # contact (a pick only, nothing held): the arm stands 20 mm above the spot: arm.home(), look, try again. arm_move itself plans that next try
    # 2 mm higher, once (leave dz empty). After miss / caught_more the
    # robot has let go and stands at HOME (table) or TRAY (tray); anything that went wrong on that way is robot_error.
```
`or_dashboard/auto_mode.py` (B): `class AutoMode(arm, tools, slots_path, log=print, clock=time.time, on_event=None, block=lambda: "")`
with `.start() .pause() .stop(why="button") .handover() .save_layout() .set_direction(d) .state() .running() .close()`; the first six return the POST answer.
`tools()` = the shown detections of the current view (with masks); `block()` = `mode_block("auto")`. `running()` = countdown, running or pausing.
Every motion goes through plan / go / home of ArmMove: no second way to move the arm.

## 5. `data/calib/tray_slots.json` (B)
```json
{"saved": "2026-12-30T...", "source": "C_v2_v3 adjusted | saved on the page", "order": ["..."],
 "slots": {"stick": {"x_mm": 0, "y_mm": 0, "outline_mm": [[x, y], ...]}, "...": {}}}
```
Each slot also has hold_mm, opening_mm (made by tools/tray_layout.py) and either_end.
x, y = the MIDDLE of the tool's outline (centre of its bounding box along and across the tray). All six classes, straight, handles at the bottom of the
TRAY picture. Open fingers over any slot touch no other slot's tool and no wall, so that no order can block a slot; `order` is the preferred one.

## 6. Files (nobody edits another one's)
- **Lead**: this file, `CLAUDE.md`, `control.py`, `arm_move.py`, `cycle.py` (class Cycle), `__main__.py`, `calib.py`, `tests/fake_stack.py`, the merge, `tests/test_auto_integration.py`.
- **A menu**: `server.py`, `static/menu.*`, the "Menu" links and script tags in `static/control.html collect.html calib.html usb.html` (+ their css for the link),
  `robot/tracker_app.py` (opens the menu), README / START text, tests that fetch "/" (now "/manual"), new `tests/test_menu.py`.
- **B brain**: `auto_mode.py`, `tests/test_auto_mode.py`, `data/calib/tray_slots.json`, removing `order_jobs` / `AutoSorter` from cycle.py and their tests in
  `tests/test_v10_cycle.py`, the line about it in `docs/V10_INTEGRATION.md`, `pick_order.py` if needed.
- **C Auto page**: `static/auto.html auto.js auto.css view.js control.js` (control.js: only the move into view.js; Manual looks and behaves the same).
- **D grasp offset**: `docs/CAUGHT_MORE_REPORT.md`, new `tools/tcp_offset_lab.py` and its test, `robot/versions/v13` only if new numbers are justified. A fix in
  `finger_fit.py` only when the data proves the EXPECTED WIDTH is wrong (never just a looser limit).

## 7. Rules for everybody
- The user's LIVE dashboard is running on this PC (ports 8080, 50007, 50008). Never stop it, never use those ports, never open the camera, never contact
  192.168.1.2, never start `python -m or_dashboard` without fakes. Never write in `Desktop\Real-Time-Surgical-Tool-Tracking` (reading is fine).
- Python: that folder's `.venv\Scripts\python`, started from your own worktree. Run only the tests of what you touched, never the full suites.
- Slow commands: split them into parts that do not depend on each other and run those at the same time in one tool call (at most 3 at once: 8 cores, the live
  app needs some). Skip no check because it is slow. Scripts that measure something: about a minute, longer only when the result needs it.
- Delete nothing you did not create. Commit on your own branch only; no push, no merge into another branch (merging `feat/auto` INTO yours is fine).
- No questions: take the simplest safe option and say so in the report.

## 8. Addition (asked for by the user, 30 Dec 2026)
**Auto keeps going until everything is done** (replaces "at most 2 tries per tool"). An uncertain picture is never a reason to stop. For each tool, in
this order: several fresh frames -> another grasp point (`shift_mm`) -> the other way round (`avoid`) -> other tools first, then come back. At most 2
tries per VISIT; after each successful pick every remaining tool gets a new chance. Pause only when a full round over all remaining tools brings nothing,
and then name the tools and why. Stop at once, no retry: STOP, robot error / protective stop, lost link, unclear hold.
"skipped" in the state = the tools that are waiting for a new chance or were given up, with the reason; `tries` counts all visits.

**E clear tools** owns: `grasp_point.py`, `plain.py`, `grasp.py`, `tweezers.py`, new `ring_templates.py` + `data/calib/tool_templates.json`, new
`refused_pictures.py`, their tests, a report `docs/REFUSALS_REPORT.md`. Changes E wants in `arm_move.py` (lead) or `finger_fit.py` (D) go into its report as
exact proposals. Interfaces the lead uses:
```python
GP.select(...)            # as today, plus "end_known": bool. End unknown but shape clear: ok, a point near the pivot, end_known False
GP.which_end(name, mask, color=None, axis_px=None, ppm=None) -> {"known": bool, "ring_px": [u, v] | None, "tip_px": [u, v] | None, "by": "shape" | "holes" | "both" | ""}
refused_pictures.save(color, dets, clicked, pixel, reason, sentence, extra=None, folder=None) -> path | None
    # never raises, never blocks the plan (own thread), keeps the newest 500; default folder data/reports/refused/
```
Lead: arm_move calls `save` for every refused pick or put-down, and with `end_known` False looks again after the pick, before the straight put-down is planned.
Never loosened: walls, neighbours, reach, force, STOP.

## 9. Addition (30 Dec 2026): slips, memory, no extra clicks
- cycle code `slipped`: the fingers closed all the way (>= CLOSED_EMPTY, read NOW, not the 2 s old probe) after a pick, on arrival, or right before a
  put-down. The cycle opens them and goes back to where the next tool comes from. Auto treats it as a failed try. A gripper that is not empty but
  unclear stays `unclear_hold` = stop.
- `data/app/auto_memory.jsonl` (`auto_memory.py`): one line per try. The way that worked most often for a type is tried first; the same try is never made
  twice since Start. A bad file means "nothing remembered".
- Manual, Table -> Tray: after the put-down the arm goes HOME by itself. Auto (`forced_direction` set) decides that itself.

## 10. Addition (30 Dec 2026): the tray is picked by the rules of the table
- One path for both places, in Manual and Auto: height per tool (`grasp_height.py`), grasp point, opening, force, careful try, check of the finger width after the pick.
  Different in the tray, because of the walls and the TRAY pose only: the heights (script: `TRAY_PICK_FLOOR` for picks from v15 on, `TRAY_FLOOR` for put-downs; `tray_depth.py` adds 0-3 mm for the cloth; camera plane 5 mm), the walls and the rim, the
  joint move from TRAY and back (`tray_path.py`), and which gripper turns are possible there.
- After a miss or a slip `cycle.py` makes the next automatic height 1 mm lower (never under 1 mm, there it stays); after "caught more" or a contact higher, once.
- cycle code `place_contact` (Auto only): a put-down touched something, the tool is STILL held and the arm went back by itself to HOME (tray: over HOME to TRAY).
  Auto makes one more try at another free spot, then stops. By hand the arm stays 20 mm above the spot and the page says what to press.
