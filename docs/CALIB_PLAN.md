# Camera -> robot base calibration: plan for both cases

Written 2026-12-20. Analysis only: nothing here has been built, deployed or moved. The TCP (as it is on the tablet) and the
payload (1.51 kg) were not touched.

## 0. What is verified (software only)

| Question | Finding | Verified how |
|---|---|---|
| Which camera does the app use? | **Intel RealSense D415**, serial 243622062444, firmware 5.14.0, **USB 2.1**, colour 640x480@30 + depth aligned to colour (depth in mm, uint16) | `or_dashboard/camera/usb_camera.py`, `/api/usb/state`, `pyrealsense2` |
| Which camera was v2 trained on? | The same D415: `data/raw_usb/` (Dec 14, 156 scenes x 3 shots, intrinsics of this D415 in every shot, `CAMERA.json` says "NOT the OnRobot Eyes ... another camera, another view") | `models/v2/README.md`, `data/raw_usb/CAMERA.json` |
| Does the pipeline use depth? | The detector uses only colour (crop 39,31,604,387). Depth is aligned to colour and carried with every frame (`UsbFrame.depth_mm`, `intr`); nothing uses it for a 3D position yet | `detector.py`, `usb_camera.py` |
| Does the Eye Box (192.168.1.1) answer? | Yes. Ping 0-1 ms. Open ports: 22, 80 (web UI), 502, **41414 (XML-RPC, 443 methods)**. Closed: 443, 8080, 9000, 11000 | connect-only scan, HTTP GET /, `system.listMethods` |
| Is the Eyes camera connected? | **No**: `eye_is_connected` -> False, `eye_get_mount_type` -> -1 (not set), `eye_get_cameraview_pose` -> all zeros, `eye_get_available_processes` -> [] | read-only getters on the Eye Box |
| What does the Eyes offer? | By method names (all 443 scanned): processes, `eye_run_process`, `eye_calibrate`, workpiece count/type, camera-view pose, landmark. **No method returns an image, a frame or a depth map** (the `*_get_depth` methods belong to grippers). So the Eyes data only comes out as detection results. Eyes is a 2D camera (the Dec 2 dataset is 2D, `CAMERA.json`) | method list |
| Eyes data inside the robot files | `test.urp` has an "Eyes Locate" node (`eye-process-uid` 3, `eye-program-calib` 0) and an "Eyes Get Workpiece" node writing `EyesWorkpPose` / `EyesWorkpCount` / `EyesWorkpiece`. These variables start at `p[0,0,0,0,0,0]` / -1: they are OUTPUTS of a detection, not a calibration. The installation has no Eyes calibration entry; its `calibration_set_in_data_model` belongs to the Robotiq gripper | `test.urp`, `default.installation` (decompressed, read over SSH) |
| `SAM_detection` | The name appears **nowhere** on the robot (test.urp, installation, variables, other programs). The pose you gave is therefore only a number I compare with. The script's own `scan_q` is set at run time by `get_actual_joint_positions()` after a successful Eyes Locate | grep of /programs |

### Joints now vs the saved capture pose (deg)

| | now | saved | diff |
|---|---|---|---|
| J1 | -72.73 | -72.58 | -0.15 |
| J2 | -92.20 | -92.67 | +0.47 |
| J3 | 41.73 | 41.60 | +0.13 |
| J4 | -37.45 | -37.26 | -0.19 |
| J5 | -83.52 | -87.01 | **+3.49** |
| J6 | 284.11 | 285.42 | **-1.31** |

The arm is NOT at the capture pose (max 3.49 deg; the script's own "at the camera pose" limit is 0.57 deg).

### Is the D415 on the wrist or fixed? Evidence (not conclusive)

* For "on the wrist": today's table plane seen by the D415 is **448 mm, tilt 6.83 deg**; the Dec-14 reference says **442 mm, 3.85 deg**.
  The tilt moved by about 3 deg (tilt_y 3.14 -> 6.15), the same size as J5's 3.5 deg distance from its saved pose. The picture is
  shifted by about 41 px vertically against the Dec-14 reference (f = 609 px: 3 deg = 32 px). The height 448 mm also matches the
  flange height above the base plane (TCP z 264.7 mm + 200 mm TCP offset = 465 mm, tool pointing down), if the table is at the base plane.
* Against: that phase-correlation result is weak (response 0.14: the surroundings are mostly plain table), and a fixed camera that was
  bumped would also show a tilt change. `data/raw_usb/camera_reference` + the "camera moved" check were written for a fixed camera, and
  earlier notes (14 Dec) say "a USB RealSense is mounted above the tray".
* The Eyes (the other candidate for "the camera next to the gripper") is **not connected to its box**, so it cannot be the camera that
  produces anything today.
* Decisive checks you can do in 1 minute: (1) look at the wrist: is a D415 bolted to it, with a USB cable running along the arm?
  (2) Leave the dashboard open at `/usb` and, with E-stop in reach, push the arm by hand in freedrive 5 cm: if the camera is on the wrist,
  the plane height / the picture changes, if it is fixed, nothing changes.

### The active TCP is not 174 mm

The tablet's active TCP is `grip_cam_pen` = x 25, y 0, **z 200 mm** (read over RTDE, exact). The `TCP` entry with z 174 mm exists but
is not active. Both are unverified against the real Robotiq fingertips (see C1). For calibration the only rule is: **the same TCP, active
all the time**, and the tool pointing the same way (section 3). The 25 mm in x matters as soon as the tool turns about Z.

## 1. The method (both cases): sticker points, rigid fit

* 6-8 small high-contrast stickers on the table, inside the crop, spread out (corners + middle), plus **2-3 on a raised block
  (30-60 mm)** so the points are not all in one plane (a flat set of points fits the rotation, but pins down height badly).
* Camera side: click each sticker on the live picture; 3D point = median depth of a small patch (e.g. 5x5) deprojected with the
  intrinsics of that frame (`fx, fy, ppx, ppy`, aligned depth). Optionally refine the click to the sticker's centroid (OpenCV, sub-pixel).
* Robot side: freedrive the closed fingertip onto each sticker, press Record, read the TCP position over 30013 / RTDE (read only).
* Fit: Kabsch (SVD) rigid transform camera -> base on the 3D-3D pairs; report per-point error and mean / max; refuse to save if max > 5 mm.
* File: `data/calib/hand_eye.json` (was camera_to_robot_usb.json) with date, camera serial, intrinsics, the points, per-point error, mean / max, the TCP
  offset that was active, and (case A) the capture pose in joints.

## 2. Case A: eye-in-hand (D415 on the wrist), fixed capture pose

The picture is only valid when the arm stands at the capture pose, so the pose becomes part of the calibration.

**Steps**
1. Choose and save ONE capture pose (joints `capture_q`), looking down at the tray. Today there is none that the scripts can use: `HOME` /
   `scan_q` are only set by a successful Eyes Locate, which cannot run (Eyes not connected). So a taught pose is needed
   (like v8's TAUGHT block): by hand or `gripper_test.py teach`-style, then a `MOVECAPTURE`-type command at 10 % (a later deploy, with your OK).
2. Arm at `capture_q`, stickers on the table, E-stop in reach. The PC reads the joints (30013) and **refuses a frame unless every joint is
   within 0.1 deg of `capture_q`** (0.1 deg at ~450 mm is 0.8 mm at the table; the existing script limit of 0.57 deg would be 4.5 mm).
3. Capture ALL camera points first: click the stickers on that one frame (or the median of a few frames), depth from the aligned depth.
4. Then, for each sticker: you freedrive the closed fingertip onto it with the **tool vertical and the SAME rotation every time**
   (same Rz; you can lock it by looking at the tablet's pose: rx, ry, rz must stay the same within ~1 deg), press Record. Nothing is sent
   to the robot: the PC only reads.
5. Fit, show the errors, save only if max <= 5 mm.
6. At use time: the arm must be at `capture_q` (check 0.1 deg), then one frame -> detections -> camera 3D -> base. After any move the arm
   returns to `capture_q` before the next picture.

**What you do by hand:** place stickers, freedrive 6-8 touches (about 15 min), keep the tool vertical with one fixed rotation.

**Why a wrong TCP z cancels, and when it stops cancelling.** The recorded point is `flange_pose * T_tcp`. If the TCP in the
robot is wrong by an error vector `e` (in the tool frame), the recorded point is the true fingertip plus `R_tool * e`. With the tool always
vertical and the same rotation, `R_tool` is constant, so `R_tool * e` is one constant vector: it is absorbed in the translation `t` of the
fit and disappears. When you later move to a target with the same (wrong) TCP and the same orientation, the error is the same constant
again and cancels the other way: the fingertip lands where it touched. It stops cancelling when `R_tool` changes:
* **tool tilts** (rx / ry change): an error in z (and x / y) swings sideways with the tilt, about `e * sin(tilt)`;
* **Rz turns** (what a jaw angle of "tool Rz + 90 deg" needs): an error in **z** still cancels (a vector along the turn axis does not
  move), but an error in **x / y** does not: it turns with Rz, so the fingertip moves by up to `2 * |e_xy|` (a 5 mm error in x -> up to 10 mm at 180 deg).
  The 25 mm x offset of `grip_cam_pen` is exactly this risk: if it is not the real offset of the fingertips, turning the tool will
  miss by that much.
So: calibrate with one rotation, and **before using Rz turns, the TCP x / y must be right to about 1 mm** (measure them, C1). Heights
(table + 5 mm, lift 50 mm) are safe: they are differences along the vertical.

**Expected accuracy (estimate, not measured):** D415 depth noise at 450 mm is about 1 mm, click / centroid about 0.5-1.5 mm,
hand touch about 1-2 mm, so a fit residual of roughly 2-3 mm and an error at a pick point of about 3-5 mm. 5 mm is also the save limit.

**Risks:** the arm drifts off the 0.1 deg window (a taught pose is not exactly repeatable if reached by hand; reach it with the same
joint move each time); a loose camera mount (then every calibration is void: check the shift against a reference picture at the capture
pose on each start, 2 px limit); the gripper or cable in the picture at the capture pose; depth holes on shiny steel (patch median, ignore zeros);
freedrive touches pressing the table (touch lightly, the TCP is read at contact, not pressed in).

**Can the existing Eyes calibration / `EyesWorkPose` be reused for the D415? No.**
(1) The Eye Box holds nothing to reuse: no camera connected, mount type -1, camera-view pose zeros, no processes, and the
installation has no Eyes calibration entry. (2) `EyesWorkpPose` is the output pose of a detected workpiece, not a calibration.
(3) Even a real Eyes calibration maps the pixels of the **Eyes** camera (2D, its own lens and mounting position) on a work plane to the
robot frame. The D415 has other intrinsics, another position and orientation on the arm and gives 3D. A new camera on a new mount needs
its own transform; the old one can at best be a rough starting guess, and only if the D415 sat exactly where the Eyes sat (it does not).

## 3. Case B: fixed external camera

Same sticker method (section 1), without the capture pose:
1. Camera rigidly mounted (tighten it; today's picture is about 3 deg off the Dec-14 reference, so it has moved or the arm has).
2. Click all stickers on a frame; touch each with the closed fingertip (here the tool orientation need not be identical for the fit to
   work, but keep it vertical and the same rotation anyway so TCP errors cancel exactly, section 2).
3. Fit, check errors, save with the **reference picture and plane fit of the calibration moment** (height, tilt, reference image).
4. At each start and before every motion: compare the live picture with that reference (`camera_shift`, limit 2 px) and the plane
   height / tilt (limit about 0.3 deg / 3 mm); if it differs, refuse and ask for a new calibration.

**What you do by hand:** place stickers, 6-8 freedrive touches, fix the mount. No capture pose, so any arm pose is fine at use time
(the arm only has to stay out of the camera's view while a picture is taken).
**Expected accuracy:** the same, 3-5 mm. Depth is better than case A if the camera is closer, worse if it is farther.
**Risks:** the camera gets bumped (the check above); the arm or gripper occludes the tools; USB 2.1 bandwidth (already 17-19 fps).

## 4. After you tell me which case is true

* **A:** I add the capture-pose step (taught pose, `MOVECAPTURE` with the 0.1 deg check) before the `/calib` page, because the
  frames are only valid there.
* **B:** I start directly with the `/calib` page (click -> record -> fit -> save) and the "camera moved" guard.
* Either way, before touching stickers: the TCP (C1) must be the one that stays active, and nothing in this plan moves the arm by
  itself: all touching is by hand in freedrive, the PC only reads.
