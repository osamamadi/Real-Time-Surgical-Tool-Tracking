"""tray_view.py - "position the tray": the live TRAY picture with where the tray must be, where it is, and which way to move it.

Colour and depth only, no model. The page is served on this PC only; view_test refuses every arm move while it is open.
Directions are told as on the table: "toward the base" is the robot's +x, "toward the stickers" its +y.
"""
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

PORT = 8096                     # 127.0.0.1 only
MARGIN_MM = 10.0                # free room wanted on every side (20 could never be met: the tray is too wide for that, 28 Dec)
STRIP_PX = 97                   # no depth left of this column at the TRAY pose (measured 28 Dec 2026)
RIM_ABOVE_TABLE_MM = 58.0       # measured; used when the rim gives no depth
GREEN, RED, YELLOW, WHITE = (0, 220, 0), (40, 40, 255), (0, 230, 255), (255, 255, 255)


def tray_outline(color):
    """The outline of the biggest teal thing (rim and cloth), or None."""
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    teal = ((hsv[..., 0] > 68) & (hsv[..., 0] < 96) & (hsv[..., 1] > 45)).astype(np.uint8)
    teal = cv2.morphologyEx(teal, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    found = cv2.findContours(teal, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    best = max(found, key=cv2.contourArea, default=None)
    return best if best is not None and cv2.contourArea(best) > 20000 else None


def _tilt_in_picture(contour):
    """How far the tray's sides are turned from the picture's, degrees: positive = its right end lower (turned clockwise)."""
    box = cv2.boxPoints(cv2.minAreaRect(contour))
    angles = []
    for i in range(4):
        dx, dy = box[(i + 1) % 4] - box[i]
        a = math.degrees(math.atan2(dy, dx))
        angles.append((a + 45.0) % 90.0 - 45.0)
    return float(np.median(angles))


def analyze(color, depth_mm, T, intr, table_z):
    """-> {"found", "ok", "margins" (mm, left = beyond the no-depth strip), "cut", "tilt_deg", "move" {"base_mm", "stickers_mm"}, ...}"""
    H, W = color.shape[:2]
    contour = tray_outline(color)
    if contour is None:
        return {"found": False, "ok": False}
    x, y, w, h = cv2.boundingRect(contour)
    height = float(T[2, 3] - table_z)
    rim = RIM_ABOVE_TABLE_MM
    if depth_mm is not None:
        inside = np.zeros((H, W), np.uint8)
        cv2.drawContours(inside, [contour], -1, 1, -1)
        v, u = np.nonzero(inside & (depth_mm > 0))
        if len(u) > 500:
            z = depth_mm[v, u].astype(float)
            base_z = T[2, 0] * (u - intr["ppx"]) / intr["fx"] * z + T[2, 1] * (v - intr["ppy"]) / intr["fy"] * z + T[2, 2] * z + T[2, 3]
            got = float(np.percentile(base_z - table_z, 97))          # the rim is the highest part
            if 20.0 < got < 100.0:
                rim = got
    mm_px = (height - rim) / intr["fx"]                                  # one pixel, at the height of the rim
    room = MARGIN_MM / mm_px
    frame = (int(round(STRIP_PX + room)), int(round(room)), int(round(W - room)), int(round(H - room)))      # x0, y0, x1, y1
    px = {"left": x - STRIP_PX, "right": W - (x + w), "top": y, "bottom": H - (y + h)}
    margins = {k: int(math.floor(v * mm_px)) for k, v in px.items()}
    cut = [k for k, v in (("left", x), ("right", W - (x + w)), ("top", y), ("bottom", H - (y + h))) if v <= 1]
    ok = not cut and all(v >= MARGIN_MM for v in margins.values())
    du = (frame[0] + frame[2]) / 2.0 - (x + w / 2.0)
    dv = (frame[1] + frame[3]) / 2.0 - (y + h / 2.0)
    step = (du * np.array(T[:2, 0]) + dv * np.array(T[:2, 1])) * mm_px      # the picture's right and down, on the table
    return {"found": True, "ok": ok, "contour": contour, "frame": frame, "bbox": (x, y, w, h), "margins": margins, "cut": cut,
            "tilt_deg": round(_tilt_in_picture(contour), 1), "rim_mm": round(rim), "shift_px": (du, dv),
            "move": {"base_mm": int(round(step[0])), "stickers_mm": int(round(step[1]))},
            "fits": w <= frame[2] - frame[0] and h <= frame[3] - frame[1]}


def advice(info):
    """The words under the picture."""
    if not info["found"]:
        return ["No tray seen."]
    if info["ok"]:
        return ["ALL FOUR MARGINS OK - mark the corners, then write: tray ok"]
    out, parts = [], []
    for key, plus, minus in (("base_mm", "toward the base", "away from the base"), ("stickers_mm", "toward the stickers", "away from the stickers")):
        v = info["move"][key]
        if abs(v) >= 3:
            parts.append("%d mm %s" % (abs(v), plus if v > 0 else minus))
    if parts:
        out.append("Move about " + " and ".join(parts))
        if info["cut"]:
            out.append("(it runs out of the picture: it may need a bit more)")
    if abs(info["tilt_deg"]) >= 1.5 and (not info["fits"] or abs(info["tilt_deg"]) >= 3):
        out.append("Turn it about %d deg %s, so its sides are straight in the picture" % (
            round(abs(info["tilt_deg"])), "counter-clockwise" if info["tilt_deg"] > 0 else "clockwise"))
    if not out:
        out.append("Nearly there: nudge it a few mm toward the green frame.")
    return out


def draw(color, info):
    pic = cv2.resize(color, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_LINEAR)
    pic = cv2.copyMakeBorder(pic, 0, 110, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25))
    s = lambda v: int(round(v * 1.5))                                      # noqa: E731

    def text(t, org, col, size=0.7):
        cv2.putText(pic, t, org, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(pic, t, org, cv2.FONT_HERSHEY_SIMPLEX, size, col, 2, cv2.LINE_AA)

    if info["found"]:
        x0, y0, x1, y1 = info["frame"]
        cv2.rectangle(pic, (s(x0), s(y0)), (s(x1), s(y1)), GREEN, 3)
        cv2.drawContours(pic, [(info["contour"] * 1.5).astype(np.int32)], -1, YELLOW, 2)
        x, y, w, h = info["bbox"]
        for side, org in (("left", (s(x) + 8, s(y + h / 2))), ("right", (s(x + w) - 110, s(y + h / 2))),
                          ("top", (s(x + w / 2) - 40, s(y) + 28)), ("bottom", (s(x + w / 2) - 40, s(y + h) - 14))):
            v = info["margins"][side]
            text("%s %d mm" % (side, v) if side not in info["cut"] else "%s CUT" % side, org, GREEN if v >= MARGIN_MM and side not in info["cut"] else RED)
        du, dv = info["shift_px"]
        if not info["ok"] and math.hypot(du, dv) > 4:
            c = (s(x + w / 2), s(y + h / 2))
            cv2.arrowedLine(pic, c, (c[0] + s(du * 2), c[1] + s(dv * 2)), RED, 6, cv2.LINE_AA, tipLength=0.3)
    for i, line in enumerate(advice(info)):
        text(line, (12, 720 + 30 + 30 * i), GREEN if info["ok"] else WHITE, 0.65)
    return pic


PAGE = (b"<!doctype html><title>Position the tray</title><body style='margin:0;background:#191919'>"
        b"<img src='/stream' style='width:100%;max-width:960px;display:block;margin:auto'>")


class ViewServer:
    """The page and its picture stream. source() -> (color, info) of the newest frame, or None."""

    def __init__(self, source, port=PORT):
        self.source, self.open = source, True
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                if self.path != "/stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while view.open:
                        got = view.source()
                        if got is not None:
                            jpg = cv2.imencode(".jpg", draw(*got), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                        time.sleep(0.15)
                except OSError:
                    pass                                                    # the page was closed

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True).start()

    def close(self):
        self.open = False
        self.server.shutdown()
        self.server.server_close()
