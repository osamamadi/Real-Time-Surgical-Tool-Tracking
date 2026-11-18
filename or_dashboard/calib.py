"""Robot millimetres -> camera-picture pixels, for drawing the order numbers on the real picture.

The camera sits on the wrist, so a calibration is valid only with the arm at the pose it was made at: the Eyes
Locate capture pose. The PC cannot read that pose (only LOCATE / PING / QUIT and the 29999 status words are
used), so it is stored by name with the calibration, and the overlay is drawn only while the engine knows the
arm is there: the last LOCATE finished cleanly and the program has kept playing on the same connection since.
If the capture pose is changed on the tablet, calibrate again (Clear, then 4 new points).

File: or_dashboard/data/camera_calib.json
    {"points": [{"x", "y", "u", "v"}...], "H": 3x3, "image": [w, h], "pose": {...}, "error_px": .., "saved_at": ..}
"""
import datetime
import json
import os

POSE_NAME = "Eyes Locate capture pose (test.urp)"


def _solve(A, b):
    """Gaussian elimination with partial pivoting. A: n x n, b: n."""
    n = len(A)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[piv][c]) < 1e-12:
            raise ValueError("points are degenerate (three in a line, or repeated)")
        M[c], M[piv] = M[piv], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    return [M[i][n] / M[i][i] for i in range(n)]


def fit(points):
    """3 pairs {x, y, u, v}: exact affine map (rotation, scale, mirror, shear; enough for a camera looking straight
    down). 4 or more: 3x3 homography (h33 = 1), least squares. Coordinates are normalised first."""
    if len(points) == 3:
        A = [[p["x"], p["y"], 1.0] for p in points]
        au = _solve(A, [p["u"] for p in points])
        av = _solve(A, [p["v"] for p in points])
        return [au, av, [0.0, 0.0, 1.0]]
    if len(points) < 3:
        raise ValueError("at least 3 points are needed")

    def norm(vals):
        m = sum(vals) / len(vals)
        s = (sum((v - m) ** 2 for v in vals) / len(vals)) ** 0.5 or 1.0
        return m, s
    mx, sx = norm([p["x"] for p in points])
    my, sy = norm([p["y"] for p in points])
    mu, su = norm([p["u"] for p in points])
    mv, sv = norm([p["v"] for p in points])
    rows, rhs = [], []
    for p in points:
        x, y = (p["x"] - mx) / sx, (p["y"] - my) / sy
        u, v = (p["u"] - mu) / su, (p["v"] - mv) / sv
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y]); rhs.append(u)
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y]); rhs.append(v)
    AtA = [[sum(r[i] * r[j] for r in rows) for j in range(8)] for i in range(8)]
    Atb = [sum(r[i] * q for r, q in zip(rows, rhs)) for i in range(8)]
    h = _solve(AtA, Atb) + [1.0]
    Hn = [h[0:3], h[3:6], h[6:9]]
    # undo the normalisation: H = T_uv^-1 * Hn * T_xy
    Txy = [[1 / sx, 0, -mx / sx], [0, 1 / sy, -my / sy], [0, 0, 1]]
    Tuv_inv = [[su, 0, mu], [0, sv, mv], [0, 0, 1]]
    mul = lambda A, B: [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]  # noqa: E731
    H = mul(Tuv_inv, mul(Hn, Txy))
    return [[v / H[2][2] for v in row] for row in H]


def project(H, x, y):
    w = H[2][0] * x + H[2][1] * y + H[2][2]
    return (H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w


def error_px(H, points):
    return max(((project(H, p["x"], p["y"])[0] - p["u"]) ** 2 + (project(H, p["x"], p["y"])[1] - p["v"]) ** 2) ** 0.5
               for p in points)


class Calibration:
    def __init__(self, path=None):
        self.path = path
        self.points, self.pending = [], []      # saved points; points being collected on the engineer page
        self.H, self.image, self.pose, self.saved_at, self.error = None, None, None, None, None
        if path and os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    d = json.load(f)
                self.points, self.H, self.image = d["points"], d["H"], d.get("image")
                self.pose, self.saved_at, self.error = d.get("pose"), d.get("saved_at"), d.get("error_px")
            except (OSError, ValueError, KeyError):
                self.H = None                   # a broken file: no overlay, never a wrong one

    @property
    def valid(self):
        return self.H is not None

    def add(self, x, y, u, v, image):
        self.pending.append({"x": float(x), "y": float(y), "u": float(u), "v": float(v)})
        self.image = image or self.image
        return len(self.pending)

    def clear(self):
        self.pending = []

    def save(self, robot_detail=""):
        H = fit(self.pending)
        err = error_px(H, self.pending)
        self.points, self.H, self.error = list(self.pending), H, round(err, 1)
        self.pose = {"name": POSE_NAME, "robot_state": robot_detail,
                     "note": "valid only with the arm at this pose; recalibrate if the capture pose changes"}
        self.saved_at = datetime.datetime.now().isoformat(timespec="seconds")
        self.pending = []
        if self.path:
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"points": self.points, "H": H, "image": self.image, "pose": self.pose,
                           "error_px": self.error, "saved_at": self.saved_at}, f, indent=1)
            os.replace(tmp, self.path)
        return self.error

    def view(self):
        return {"valid": self.valid, "points": self.points, "pending": self.pending, "image": self.image,
                "pose": self.pose, "saved_at": self.saved_at, "error_px": self.error}
