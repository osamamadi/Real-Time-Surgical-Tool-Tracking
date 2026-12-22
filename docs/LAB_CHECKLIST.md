# Lab checklist (hand on the e-stop, speed slider 10-25 %, one step at a time)

Nothing here is deployed yet. Project folder: `C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking`. Commands from that folder, PowerShell.

## 1. Run the project (dry run is the default: nothing is sent to the arm)
```powershell
.venv\Scripts\python -m or_dashboard            # http://localhost:8080, dry run, fixed HOME capture pose
.venv\Scripts\python -m or_dashboard --live     # ONLY after the robot checks below: a click moves the arm after a 2 s countdown
.venv\Scripts\python -m unittest discover -s . -t . -q     # the whole test suite (about 5 min)
```

## 2. Jaw axis (before ANY ring-tool pick or rotation)
Dry run, click a tool: the cyan line is where the fingers are *assumed* to close. Look at the real gripper from above: do the pads move along that line?
If they move across it use the other axis. Write `data/calib/grasp.json`: `{"jaw_axis": "x", "jaw_axis_verified": true}` (only after looking). Until then live ring-tool picks
(scissors_small / scissors_large) are refused, and rotation is refused.

## 3. TCP offset (docs/ORIENTATION.md part B has the full steps)
Cross on the table, jaw centre on it at Z1; go up 40 mm; type the +180 deg orientation (RX -2.2218 RY 2.1431 RZ 0.0063); go down; jog X/Y back to the cross: (X2-X1)/2, (Y2-Y1)/2 = `TCP_ERR_X/Y`.
Active TCP must be `grip_cam_pen` 25/0/200. Repeat with +-90 deg: the jaw centre must stay within 1 mm. Also measure where the lowest pad edge is relative to the TCP point.

## 4. Wrist 3
Installation > Safety > Joint limits: still +-360 deg? Turn wrist 3 by hand from 0 to 350 deg both ways and watch the camera cable. The script keeps `J_LIM` = 350 deg. Note the first HOME: wrist 3 may turn a full circle.

## 5. Camera and cable clearance
At HOME and at +-90 deg of turn: the D415, its cable and the gripper body clear the table and the other tools. Write down the closest gap.

## 6. Grasp heights 1 mm and 2 mm
Dry run first: grasp height 1, 2, 3 plan fine; 0 is refused. Then live with a flat piece of paper / thin foil (not a real tool), slider 10 %:
1. height 3: the fingertips stop just above the table; 2. height 2; 3. height 1. Each time look from the side: do the pads touch the table? If the force guard stops the
descent ("Touched something") at 1-2 mm the real table is higher than `TABLE_Z` - note it. The calibration's z error is up to 2.4 mm, so 1-2 mm is inside it. 4. a foam block, height 10: must stop on contact.
Needs the new robot script (version ends `-dz1`); with the old one the PC refuses heights below 3.

## 7. Rotation, before a rotated pick (all three together; each alone leaves it off)
1. `TCP_ERR_X/Y` measured and put into `robot/versions/v9/setup.script`; 2. `grasp.json` verified (step 2); 3. `data/calib/orientation.json` = `{"rotate": true}`; 4. `ROTATE_OK = True` in `setup.script`, then deploy.
First tries in DRY RUN: the Orientation panel on the page must say ENABLED (or the exact reason). Live: one tool, slider 10 %, tool angle about 45 deg: the arm goes above, turns on the spot, goes down, closes, lifts.
Check the fingers end up perpendicular to the tool, then press Home. Wrist 3 must not wind up.

## 8. Improved tweezers grasp point
Rotation on, dry run: click the tweezers. Green square = joined end, red triangle = tips, green ring = the grasp point: it must be on the solid joined part, both pads fully on it, not near
where the arms part. The warning line says "tweezers: grasp N mm from the joined end". With rotation off the page only advises. Then one live pick: the tweezers must lift level.

## 9. Deploy the robot script (when 2-8 are done)
Tablet: Stop the program. From `robot`: `..\.venv\Scripts\python deploy.py --check`, then `..\.venv\Scripts\python deploy.py --from versions/v9` (version ends `-dz1`). Press Play on the tablet.
The dashboard's Robot chip must show the new version; `ROTATE_OK` stays False until step 7 is complete.

## 10. Back to the previous working version
Tablet: Stop. The version deployed on 21-22 Dec (no 1 mm floor) is kept in Git (branch `feat/v10-integration`):
```powershell
git archive feat/v10-integration robot/versions/v9 | tar -x -C $env:TEMP
cd robot; ..\.venv\Scripts\python deploy.py --from $env:TEMP\robot\versions\v9
```
(`deploy.py` also keeps a copy of what was on the robot in `robot\backups\`.) The PC side: `git switch feat/v10-integration` and restart the dashboard.

## Note on the table height (`TABLE_Z` -14.14 mm)
It is the plain mean of the 9 calibration touch points, all on the tabletop (z -15.35 ... -12.90 mm). The "raised block included" note stored in `data/calib/hand_eye.json`
is stale boilerplate (that file is deliberately unchanged). In step 6, also touch the fingertip to the table at 3-4 spots of the work area and write down each z: that is the local table height.
