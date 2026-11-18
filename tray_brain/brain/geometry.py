"""Flat-tool geometry on the tray plane. Units: millimetres and degrees. Standard library only.

A tool is a union of "capsules" (a line segment with a radius) plus optional ring holes.
That is enough to answer the three questions the planner needs:
  do two tools touch?   does a slender part of one pass through a ring of the other?   are the gripper fingers blocked?
"""
import math

# capsule tuple layout
AX, AY, BX, BY, R, SLENDER, MX, MY, H = range(9)


def ang_diff(a, b, period=360.0):
    """Smallest absolute difference between two angles for a shape that repeats every `period` degrees."""
    d = (a - b) % period
    return d if d <= period / 2.0 else period - d


def rotvec_to_yaw_deg(rx, ry, rz):
    """Rotation around the vertical axis from a UR rotation vector (axis-angle, radians).

    Takes the direction of the tool X axis in the base XY plane, so a slightly tilted tool still gives a sane answer."""
    th = math.sqrt(rx * rx + ry * ry + rz * rz)
    if th < 1e-9:
        return 0.0
    kx, ky, kz = rx / th, ry / th, rz / th
    c, s = math.cos(th), math.sin(th)
    r00 = kx * kx * (1 - c) + c
    r10 = kx * ky * (1 - c) + kz * s
    return math.degrees(math.atan2(r10, r00)) % 360.0


def pt_seg(px, py, ax, ay, bx, by):
    """Distance from a point to a segment, and the closest point on the segment."""
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        t = 0.0
    else:
        t = ((px - ax) * dx + (py - ay) * dy) / l2
        t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx, qy = ax + t * dx, ay + t * dy
    return math.hypot(px - qx, py - qy), qx, qy


def seg_seg(ax, ay, bx, by, cx, cy, dx, dy):
    """Distance between two segments and the closest point on each: (dist, px, py, qx, qy)."""
    rx, ry = bx - ax, by - ay
    sx, sy = dx - cx, dy - cy
    den = rx * sy - ry * sx
    if abs(den) > 1e-12:
        t = ((cx - ax) * sy - (cy - ay) * sx) / den
        u = ((cx - ax) * ry - (cy - ay) * rx) / den
        if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
            px, py = ax + t * rx, ay + t * ry
            return 0.0, px, py, px, py
    d, qx, qy = pt_seg(ax, ay, cx, cy, dx, dy)
    best = (d, ax, ay, qx, qy)
    d, qx, qy = pt_seg(bx, by, cx, cy, dx, dy)
    if d < best[0]:
        best = (d, bx, by, qx, qy)
    d, qx, qy = pt_seg(cx, cy, ax, ay, bx, by)
    if d < best[0]:
        best = (d, qx, qy, cx, cy)
    d, qx, qy = pt_seg(dx, dy, ax, ay, bx, by)
    if d < best[0]:
        best = (d, qx, qy, dx, dy)
    return best


def cap(ax, ay, bx, by, r, slender=True):
    """A capsule. `slender` marks parts thin enough to pass through a ring (shank, blade, stick)."""
    return (ax, ay, bx, by, r, slender, (ax + bx) / 2.0, (ay + by) / 2.0, math.hypot(bx - ax, by - ay) / 2.0 + r)


class Shape:
    """Capsules + ring holes (cx, cy, r_inner, r_outer) + gripper finger pads (capsules)."""

    def __init__(self, caps, holes=(), pads=()):
        self.caps = list(caps)
        self.holes = list(holes)
        self.pads = list(pads)
        n = float(len(self.caps))
        self.cx = sum(c[MX] for c in self.caps) / n
        self.cy = sum(c[MY] for c in self.caps) / n
        self.rad = max(math.hypot(c[MX] - self.cx, c[MY] - self.cy) + c[H] for c in self.caps)
        self.pose = (0.0, 0.0, 0.0, 0.0, 0.0)
        self._samples = None

    def samples(self, step=6.0):
        """Points along the skeleton, roughly one every `step` mm, used to measure how much of the tool is covered."""
        if self._samples is None:
            out = []
            for c in self.caps:
                length = math.hypot(c[BX] - c[AX], c[BY] - c[AY])
                k = max(1, int(round(length / step)))
                for i in range(k):
                    t = (i + 0.5) / k
                    out.append((c[AX] + t * (c[BX] - c[AX]), c[AY] + t * (c[BY] - c[AY]), c[R]))
            self._samples = out
        return self._samples

    def placed(self, x, y, psi_deg, ox=0.0, oy=0.0):
        """This shape (defined in the tool frame) put in the world.

        (ox, oy) is where the detected point sits in the tool frame; psi is the direction of the tool X axis."""
        c, s = math.cos(math.radians(psi_deg)), math.sin(math.radians(psi_deg))

        def tf(u, v):
            return x + c * (u - ox) - s * (v - oy), y + s * (u - ox) + c * (v - oy)

        def tcap(k):
            a = tf(k[AX], k[AY])
            b = tf(k[BX], k[BY])
            return cap(a[0], a[1], b[0], b[1], k[R], k[SLENDER])

        out = Shape([tcap(k) for k in self.caps],
                    [tf(h[0], h[1]) + (h[2], h[3]) for h in self.holes],
                    [tcap(k) for k in self.pads])
        out.pose = (x, y, psi_deg, ox, oy)
        return out

    def to_local(self, wx, wy):
        """World point -> tool frame of a placed shape."""
        x, y, psi, ox, oy = self.pose
        c, s = math.cos(math.radians(psi)), math.sin(math.radians(psi))
        dx, dy = wx - x, wy - y
        return c * dx + s * dy + ox, -s * dx + c * dy + oy


def _far(a, b, margin):
    return math.hypot(a.cx - b.cx, a.cy - b.cy) > a.rad + b.rad + margin


def caps_gap(caps_a, caps_b, margin=0.0):
    """Smallest free distance between two capsule lists (negative = they overlap) and the contact points."""
    gap = 1e9
    contacts = []
    for ca in caps_a:
        for cb in caps_b:
            lim = ca[H] + cb[H] + margin
            ddx, ddy = ca[MX] - cb[MX], ca[MY] - cb[MY]
            if ddx * ddx + ddy * ddy > lim * lim:
                continue
            d, px, py, qx, qy = seg_seg(ca[AX], ca[AY], ca[BX], ca[BY], cb[AX], cb[AY], cb[BX], cb[BY])
            g = d - ca[R] - cb[R]
            if g < gap:
                gap = g
            if g < margin:
                contacts.append(((px + qx) / 2.0, (py + qy) / 2.0))
    return gap, contacts


def pair_gap(a, b, margin=0.0):
    """Gap between two placed shapes. If they are clearly apart, returns a cheap upper-level estimate."""
    if _far(a, b, margin):
        return math.hypot(a.cx - b.cx, a.cy - b.cy) - a.rad - b.rad, []
    return caps_gap(a.caps, b.caps, margin)


def covered_fraction(a, b):
    """Fraction of tool `a` that lies inside the footprint of tool `b` (0..1)."""
    if _far(a, b, 0.0):
        return 0.0
    pts = a.samples()
    hit = 0
    for (px, py, pr) in pts:
        for cb in b.caps:
            lim = cb[H] + pr
            ddx, ddy = px - cb[MX], py - cb[MY]
            if ddx * ddx + ddy * ddy > lim * lim:
                continue
            d, _, _ = pt_seg(px, py, cb[AX], cb[AY], cb[BX], cb[BY])
            if d < cb[R] + 0.3 * pr:
                hit += 1
                break
    return hit / float(len(pts))


def point_gap(px, py, pr, b):
    """Free distance between a disc and a placed shape (negative = the disc is on the shape)."""
    gap = 1e9
    for cb in b.caps:
        d, _, _ = pt_seg(px, py, cb[AX], cb[AY], cb[BX], cb[BY])
        gap = min(gap, d - cb[R] - pr)
    return gap


def threads(pin, ring):
    """Places where a slender part of `pin` passes right through a ring hole of `ring`.

    This is the geometry that makes interlocking possible. Returns [(pin_cap_index, hole_index, x, y, r_outer)]."""
    out = []
    if not ring.holes or _far(pin, ring, 0.0):
        return out
    for hi, (hx, hy, rin, rout) in enumerate(ring.holes):
        for ci, c in enumerate(pin.caps):
            if not c[SLENDER] or c[R] >= 0.8 * rin:
                continue
            d, qx, qy = pt_seg(hx, hy, c[AX], c[AY], c[BX], c[BY])
            if d >= (rin - c[R]) * 0.9:
                continue
            # both ends must stick out of the ring, otherwise the part only rests inside it
            if math.hypot(c[AX] - hx, c[AY] - hy) > rout * 0.9 and math.hypot(c[BX] - hx, c[BY] - hy) > rout * 0.9:
                out.append((ci, hi, qx, qy, rout))
    return out
