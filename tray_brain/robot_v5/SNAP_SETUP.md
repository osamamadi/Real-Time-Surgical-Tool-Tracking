# v5 "SNAP": a clean camera picture (no Eyes drawing) - tablet steps

NOT deployed. `robot_v5/` = `robot_v4/` + the exact command `SNAP` (diff: `git diff --no-index tray_brain/robot_v4 tray_brain/robot_v5`).
Eyes draws outlines / #n / axes for every tool its task finds. A second task that can never find anything on the
tray gives the same camera frame with no tool drawing (only its own tiny search area in a corner).

## 0. FIRST: the clean-URL probe (no robot change at all)
Maybe the camera server can already give the picture without drawing. Only if this fails, do steps 1-4.
1. Close the Eyes web page. Start the dashboard with the probe:
   `python -m or_dashboard --source robot --probe-clean-url`, press Play, main screen **Start**, let it take ~10 looks
   (put a tool on the tray so Eyes draws something), STOP.
   After each real picture it GETs the same image server (`:4444/`, same path) with other query strings - read-only -
   and saves them in `or_dashboard/data/url_probe/`.
2. `cd tray_brain\vision` then `.venv\Scripts\python url_probe_report.py`.
   `CLEAN URL: <query>` -> tell me, the dashboard will save that picture as the true clean one (no tablet change).
   `CLEAN URL: none` -> continue with step 1 below.

Training uses only the original + a TRUE clean picture (this URL or SNAP). The inpaint clean-up
(`vision/eyes_clean.py`, `*_inpaint.jpg`) is a preview only: it erases thin tools under the drawing.

## 1. Second Eyes task "clean" (Eyes setup on the tablet, robot program stopped)
1. Installation tab -> OnRobot -> Eyes -> Tasks -> **New task**, name **`clean`**.
2. Method **Location By Outline** (same as "osama").
3. Model: teach an object that is **never on the tray** (e.g. a bottle cap or a coin, held under the camera only for
   the teaching, then taken away).
4. Search area: drag the yellow rectangle to the **smallest size possible, in a corner where nothing ever lies**
   (e.g. the top-left corner, outside the tray).
5. Keep the light / exposure the same as "osama" (copy the values) - the picture must look like the normal one.
6. Save. Do not change task "osama".

## 2. Program tree of test.urp (Program tab)
Before (v4):
```
Robot Program
  Script(File) wait_cmd.script
  Eyes Locate (task "osama")
    Loop while more ... (unchanged)
  Script(File) report.script
```
After (v5):
```
Robot Program
  Script(File) wait_cmd.script
  If  look_cmd == "SNAP"
    Eyes Locate (task "clean")        <- a COPY of the existing Eyes Locate node, task changed to "clean"
  Else
    Eyes Locate (task "osama")        <- the existing node, moved here unchanged (with its loop inside)
      Loop while more ... (unchanged)
  Script(File) report.script
```
Steps:
1. Select the existing **Eyes Locate** node -> **Copy** (the copy keeps the SAME capture pose - this matters: a SNAP
   must not move the arm). Do not re-teach the capture pose of the copy.
2. Insert -> Advanced -> **If** right after `wait_cmd.script`; expression: `look_cmd == "SNAP"`.
   **Check expression continuously = OFF.** Add **Else** to it.
3. **Paste** the copied Eyes Locate node inside the If. Open it: change only the task to **`clean`**. Delete the
   loop / Get Workpiece that came with the copy (the clean task finds nothing; no Get Workpiece needed).
4. **Cut** the original Eyes Locate node (with its loop) and paste it inside the **Else**. Nothing inside it changes.
5. `report.script` stays the last node, at the same level as the If.
6. Save test.urp (keep the v4 backup: File -> Save As `test_v4_backup.urp` first).

## 3. Deploy the v5 scripts (only when you decide)
`robot_connection/` holds the deployed copy: copy the 4 files from `tray_brain/robot_v5/` into `robot_connection/`,
then `python robot_connection/deploy.py` (it checks the program is stopped, backs up the robot's copies, runs the
URScript check, uploads, verifies). The dashboard sees `HELLO test.urp ready v5-snap` and uses SNAP by itself.

## 4. First test (hand on the E-stop, speed slider 10 %)
1. Play. Main screen: Start (LOCATE -> camera pose). Then in a PC terminal: nothing to type - use /collect:
   READY -> each shot is WATCH + SNAP. Watch the arm: **it must not move during SNAP**.
2. If it moves: STOP / E-stop. The copied node has another capture pose: delete the copy, copy again (step 2.1).
3. The picture after SNAP must show the tools with **no white outlines / #n / red-green axes**, only a tiny yellow
   rectangle in the corner. `ERR SNAP not_at_camera_pose` = the arm was not at the camera pose: press Start again.

Safety: SNAP is refused by the robot unless the arm is already at the camera pose (same check as WATCH), never
changes the tool list (look_id / n_items / scene_fresh), so HOVER can never use a SNAP. The PC only sends it
through robot_guard in watch mode (`allow_watch`), exactly like WATCH.
