# Clean collection, session 2026-12-02 (notes written before the first Start)

Setup (done by Osama on the tablet):
- Eyes camera view "SAM_detection", task #3 "no_detection" (finds nothing -> clean picture), selected in the Eyes Locate node.
- Robot scripts unchanged: v4 (v4-monitor). Active TCP: grip_cam_pen.
- Every look answers ERR LOCATE/WATCH no_object (0 items): NORMAL here, the picture is still saved.
- Old camera_calib.json is INVALID (camera moved): kept as or_dashboard/data/camera_calib_OLD_before_camera_move_20261202.json. New calibration later.
- Old drawn dataset: archive/2026-11-23_eyes_drawing/ (not deleted).

Camera pose
- Tool (TCP grip_cam_pen): X -199.47 mm, Y 171.34 mm, Z -134.24 mm, RX 2.177, RY 2.257, RZ -0.086 rad
- Joints (deg): Base -72.58, Shoulder -92.67, Elbow 41.60, Wrist1 -37.26, Wrist2 -87.01, Wrist3 285.42

Checks in /collect: clean guard on every picture (no white outline / #n / red-green axis / yellow frame);
"same scene" warning from the picture difference (Eyes gives no items).
AFTER THIS SESSION: switch the Eyes task back to "osama" for counting.

## Search frame (detected 2026-12-02T09:49:07 from the first picture)
- corners TL, TR, BR, BL (px): [[60.0, 47.5], [750.0, 43.0], [750.0, 388.5], [59.5, 384.0]]
- picture size: [853, 480]
- crop just inside the frame (margin 12 px): x0 72, y0 59, x1 738, y1 372  (666 x 313 px)
- every shot is saved as shot_k.jpg (original) + shot_k_crop.jpg (training picture)
