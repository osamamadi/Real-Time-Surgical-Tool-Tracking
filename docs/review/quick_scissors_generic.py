import glob, json, os, sys, types
import cv2, numpy as np
sys.path.insert(0, r"C:\Users\Osama Madi\Desktop\RTSTT-review")
from or_dashboard import grasp as G, grasp_point as GP
GP.HANDLES = GP.HANDLES + ("scissors",)
D = r"C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking\data"
he = json.load(open(D + r"\calib\hand_eye.json")); T = np.array(he["T_base_cam"]); tz = he["table_z_mm"]
jaw = G.jaw_direction(he["reference_orientation"]["rotvec"], "x")
n = air = ok = alone_ok = 0; reasons = {}
for p in sorted(glob.glob("cache/scene_*.npz")):
    z = np.load(p); names = json.loads(str(z["names"]))
    if "scissors" not in names: continue
    scene = os.path.basename(p)[:-4]
    img = cv2.imread(D + r"\raw_usb\20261214\%s\shot_1\color.png" % scene)
    intr = json.load(open(D + r"\raw_usb\20261214\%s\shot_1\intrinsics.json" % scene))
    for i, (nm, sc) in enumerate(zip(names, z["scores"])):
        if nm != "scissors" or sc < 0.5: continue
        m = z["masks"][i]; ys, xs = m.nonzero(); cu, cv = xs.mean(), ys.mean()
        jpx, ppm = G.jaw_in_picture(cu, cv, T, intr, tz, jaw)
        g = G.grasp_point(m, jpx, ppm)
        n += 1
        if g is None: continue
        c = GP.check_point("scissors", m, img, None, ppm, (g["u"], g["v"]), None)   # perpendicular closing
        air += bool(c.get("on_hole")); alone_ok += bool(c["ok"])
        s = GP.select("scissors", m, img, None, ppm, None)
        ok += s["ok"]
        if not s["ok"]: reasons[s["reject"][:40]] = reasons.get(s["reject"][:40], 0) + 1
print("generic 'scissors' class: detections", n, "| old point in a hole", air, "| old point valid (tool alone, perpendicular)", alone_ok, "| new rule would accept", ok, reasons)
