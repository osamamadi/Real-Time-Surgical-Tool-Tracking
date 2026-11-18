# Lab checklist: what only the real robot and camera can tell

Everything in `or_dashboard/` was built and tested without the robot (simulator, recorded logs, a fake robot
over a real socket). These steps check it on the real hardware. Do them **in this order**. Each step says
what to look for and what to do if it is wrong. Write down what you see; the look logs in
`or_dashboard/data/looks_robot_*.txt` and the engineer page (`/engineer`) hold the numbers.

Safety for every step: **the dashboard has no stop button.** Since 17 Nov evening it **never looks by itself**:
the arm moves to its camera pose only after **Look** / **Removed** (or **Look now** on `/engineer`) and a 3 s
"Hands out of the tray" countdown (Cancel stops it). Only PING / LOCATE / QUIT are ever sent. To stop the arm,
press **Stop** or the red **E-stop** on the teach pendant (tablet). The gripper is never used.
(Steps below that say "wait for a look" now mean: hands out, press **Look**.)

Only one program can talk to the robot at a time (port 50007): close `pc_controller.py` and `advisor.py`
before starting the dashboard, and the other way round. (Since 17 Nov a second dashboard refuses to start with
"port already in use" instead of silently sharing the port.)

**Session 17 Nov 2026 results** (marked [x] below): steps 1, 2 (numbers), 5 and the basic part of 7 done on the
real robot. Real numbers: **scissors = 2, stick = 1, round box = 3**. Camera picture: yes, see step 5.
Not done yet: steps 3 (beyond Stopped/Live), 4, 6, the unsure cases of 7, 8, 9, 10.

---

## 0. Before going to the lab

- [ ] `python -m unittest discover -s or_dashboard/tests -t .` (from the repository folder): all OK.
- [ ] `python -m unittest discover -s tests` inside `tray_brain/`: all OK.
- [ ] `python -m or_dashboard --source sim` runs a full simulated run in the browser.

## 1. The robot connects and LOCATE items show up

1. Cable plugged in; this PC has `192.168.1.142` (see `robot_connection/README.md`). Tablet: `test.urp` loaded, not playing.
2. `python -m or_dashboard --source robot`, open http://localhost:8080 and http://localhost:8080/engineer.
3. Press **Play** on the tablet.

Look for:
- [x] Robot log (engineer page): `<- HELLO test.urp ready` and `robot connected from 192.168.1.2`.
- [x] OR screen: robot **Live**. With the tray empty the arm starts looking by itself every ~4 seconds.
- [x] Put the 3 tools on the tray. Within a look or two a run starts by itself. Robot log: `-> LOCATE`, then `RAW ... ITEM type=... pose=p[...]` lines, then `END OK LOCATE ...`.
- [x] "Raw detections" table: one row per tool per shot, x/y/z in millimetres in a plausible place
  (17 Nov: x = -380 to -300 mm; z: scissors ~5 mm, stick ~9 mm, round box 24-30 mm).
  LOCATE takes ~1 s with tools on the tray, but **~5 s on an empty tray** (camera searches before `ERR no_object`).

If not: "Not connected" with nothing in the log means the robot never reached port 50007. Check the
firewall rule for TCP 50007 and that `pc_controller.py` works the same way. "refused a connection from ..."
means the robot's address differs from `ROBOT_IP` in `robot_connection/.env`.

## 2. Which camera number is scissors, stick and round box

1. Tray empty except **one** tool. Wait for a look. Read `type` in "Raw detections". Write it down.
2. Repeat for the other two tools.
3. Open `/kit` (only while waiting: take the tool off, then confirm or abandon the run on `/engineer`) and
   enter the three numbers. Save.

Look for:
- [x] Each tool always gets the same number, in several looks and at a few places on the tray.
  17 Nov: **scissors = 2, stick = 1, round box = 3** (also the #labels on the camera picture). Saved in `/kit`.
- [x] No two tools share a number. If two do, the Eyes task cannot tell them apart; that must be fixed
  in the Eyes task first.

No teaching or measuring: `tray_brain/tools.json` holds estimated sizes for the three tools.

## 3. The robot state word (port 29999)

With the dashboard running in robot mode, change the robot's state and watch the robot word on the OR screen (the engineer page
shows the three raw answers: robotmode | safetystatus | programState):

- [ ] Program playing, connected: **Live**
- [ ] Press **Pause** on the tablet: **Stopped**
- [ ] Press **Stop** on the tablet: **Stopped**
- [ ] Press the **E-stop**: **Safety stop**. Release and reset it: back to **Stopped** (not Live).
- [ ] A protective stop (if one can be caused safely, e.g. by a light push in a slow test): **Safety stop**
- [ ] Unplug the network cable: **No robot** within a few seconds, and after 10 s the screen dims and shows
  "updated <time>". Plug back in.
- [ ] Press Play again after a Stop: the robot log says "connected" (or "connected again") and looking starts
  again by itself; the screen is no longer dimmed.
- [ ] In any state other than Live, nothing is sent: no new `-> LOCATE` in the robot log (also not with
  **Look now** on `/engineer`).

Write down the exact words the robot answered if a state shows the wrong word; the mapping is in
`robot_word()` in `sources.py` and is easy to adjust.

## 4. Where the tray is, so the drawing matches what people see

1. Put a tool in each corner of the tray (or the round box, moved corner to corner). Wait for a look each time.
2. From "Raw detections", note x and y. Centre = middle of the four, width / height = distance between them
   plus a margin.
3. Engineer page, "Save tray outline". Use "view turn deg" (0 / 90 / 180 / 270) until the drawing is turned
   the way the OR screen will be seen from where people stand.

Look for:
- [ ] A tool in the top left of the real tray is drawn in the top left.
- [ ] "Please check" sentences say "near the top left of the tray" for the right corner.

## 5. Can the Eyes camera give an image over HTTP? (read-only)

**Careful: an open Eyes web page has frozen the robot program before.** Do this with the robot program
**stopped** on the tablet and the dashboard closed. Only look; change no setting; press no button on the
Eyes page other than what is needed to see the live preview.

1. On this PC open Chrome or Edge, press F12 (developer tools), tab **Network**, then open http://192.168.1.1
2. Wait for the live preview. In the Network list, look for the request that carries the picture: type
   `jpeg` / `png`, a request that keeps loading (`multipart/x-mixed-replace` = MJPEG stream), or a
   `websocket`. Click it and note its **URL**, **Type** and **Size**.
3. If it is a plain image or MJPEG URL: open that URL alone in a new tab. Does it show a picture?
4. **Close every tab that shows 192.168.1.1**, close developer tools. Then press Play on the tablet and
   check that looks still work (step 1).

Write down:
- [x] Is there an image URL? Its exact form (e.g. `http://192.168.1.1/...jpg`), the type, the picture size in pixels.
- [x] Does it need a login? (If it does, do not type passwords into anything; stop and tell me.)
- [x] Does the picture show the tray from the camera pose, or only when the Eyes page is open?
- [x] Did the robot program keep working afterwards?

**Found 17 Nov (no browser needed):** `http://192.168.1.1:4444/?multipart=0&h=480` gives one JPEG per GET
(853 x 480, ~46 KB, ~20 ms), no login. It is the address the tablet's own Eyes camera card reads (OnRobot URCap).
The picture is the camera's latest processed frame with its own outlines and model numbers drawn on it. The dashboard
reads it every 0.25 s in robot mode (`camera.py`) and serves it at `/camera.jpg`; the OR screen refreshes ~4 times a
second. A full run with it on: LOCATE times unchanged (~1 s), the program kept working. If the robot ever behaves
oddly, start with `--camera-url none` to rule it out. Do not open the Eyes web page (port 80) while the program runs.

If there is **no** image: plan B is a USB webcam fixed above the tray, looking straight down. The OR screen
already works without any image (it draws the tools from their coordinates), so nothing breaks meanwhile.

## 6. Millimetres to pixels (only if step 5 found an image)

The camera sits on the wrist, so the picture matches the tray only when the arm is at its camera pose (where
every LOCATE takes it). The calibration is for that pose.

1. With the arm at the camera pose, put the round box at 4 places far apart on the tray (near the corners).
2. At each place: wait for a look (robot x, y from "Raw detections") and save the picture (pixel x, y of the
   box's centre, e.g. read in Paint).
3. Send me the 4 pairs (robot x, y in mm -> pixel x, y). From these 4 pairs a 3x3 matrix (a "homography")
   maps any tray point to the picture; the OR screen then draws the boxes on the real image
   (`state.image` in `engine.py`, `drawTray()` in `static/draw.js` are the places it plugs in).
4. Check with a 5th place: the box drawn on the picture should land on the real box within a few millimetres.

## 7. A full run with the 3 real tools

1. Kit list set (step 2), tray outline set (step 4). Program playing, tray empty: the screen is waiting.
2. Put the three tools on the tray, some touching. The run starts by itself (the arm looks every 4 seconds;
   `--look-every` changes that).
3. Take the tool shown under **Next** by hand, step back, wait for a look. Repeat until the tray is empty.

Look for:
- [x] Start count: the count turns green with 3 / 0 / 3 (On tray / Out / Kit) before anything is moved.
- [ ] Engineer page: each tool is drawn in the right place with "#number name".
- [x] After each tool is taken: Out goes up by one (it rolls to the new number), Next names another tool.
- [x] End screen: "3 / 3", each tool counted by the robot. Type initials, **Confirm**: "Saved", then waiting.
- [x] Engineer page, "Recent runs": the run shows `confirmed`.
- [ ] Put the tools back: a new run starts by itself.
- Note 17 Nov: the end screen came ~46 s after the last tool left (each empty-tray LOCATE takes ~5 s, 3 shots per
  look, two empty looks needed). Correct, but slow.

Then provoke the unsure cases on purpose, one per run:
- [ ] Cover the round box with a hand or a cloth for two looks: does "Please check: round box, Still on the tray?" appear?
  Answer **Still there**, uncover it, wait for a look: the check goes away and nothing was counted.
- [ ] Take two touching tools out at once: both counted? Any "may have left together" check?
- [ ] Start with the stick missing: the count is red and the stick's chip says Missing (the engineer page's
  events say "Start count: 2 of 3 found. Missing: stick"); at the end Confirm asks a second time
  ("Confirm with problems").
- [ ] Put a fourth, unknown tool on the tray: the count is red and an extra kit line shows Check.

## 8. The real camera's habits (sets how often "Please check" appears)

- [ ] Over a few runs, how often is each tool missed in a shot? ("seen 2/3" in "Tracked tools" on the
  engineer page.) The simulator assumed the round box is seen in only 40% of shots; if the real camera is
  much better, "Please check" will appear rarely, which is what we want.
- [ ] Does the camera ever report something that is not there? ("seen once and never again" checks.)
- [ ] Keep the look logs (`or_dashboard/data/looks_robot_*.txt`) of these runs; they can be replayed with
  `python -m or_dashboard --source replay <file>` and turned into tests.

## 9. Open the page from a second screen

1. Second computer or tablet on the same network (cable or the lab's switch / Wi-Fi if it is on that network).
2. Open **http://192.168.1.142:8080**.

Look for:
- [ ] The page loads (if not: firewall rule for TCP 8080, see README "Open it from another screen").
- [ ] Both screens show the same numbers and update about once per second.
- [ ] Answer a "Please check" on one: it disappears on the other within a second.
- [ ] Text is readable from where the nurse stands; buttons are easy to hit on the tablet.

## 10. Stopping the robot really stops the looks

- [ ] During a run press **Stop** (or Pause) on the tablet. Robot log: no new `-> LOCATE`; the screen shows
  **Stopped** and dims after 10 s. **Play** again: looks start again by themselves, the run goes on.
- [ ] Engineer page shows the warning that the only stop is on the tablet. (There is deliberately no stop
  button on the dashboard.)
