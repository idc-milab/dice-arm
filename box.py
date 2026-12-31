"""The box the die lies in: where its rim is, and whether the open hand fits inside at a given place.

Rectangle of the rim: centre x, y, direction th of its long side, length L and width W (outside), wall height H above the table."""
import math, numpy as np, cv2
import kin, cammodel
WING = (.066, .020, .076)      # the gripper's side wings: half width, half depth, height above the fingertips (ROBOTIS mesh)
RIM = .006                     # the rim's own width


class Box:
    def __init__(self, x, y, th, L, W, H=.092, floor=.003): self.x, self.y, self.th, self.L, self.W, self.H, self.floor = x, y, th, L, W, H, floor

    def corners(self, inside=0.0):
        c, s = math.cos(self.th), math.sin(self.th); a, b = self.L / 2 - inside, self.W / 2 - inside
        return np.array([[self.x + i * a * c - j * b * s, self.y + i * a * s + j * b * c] for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))])

    def room(self, pts):
        """Smallest distance from the points to the inside of the walls (negative = through a wall)."""
        c, s = math.cos(self.th), math.sin(self.th); d = np.asarray(pts) - [self.x, self.y]
        u, v = np.abs(d @ [c, s]), np.abs(d @ [-s, c]); return float(min((self.L / 2 - RIM - u).min(), (self.W / 2 - RIM - v).min()))

    def hand_room(self, x, y, tip, open_half=.031):
        """Room around the hand standing at x, y with its tips at height 'tip' above the table: fingers, and wings if they are below the rim."""
        t = math.atan2(y, x); u, v = np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])
        def rect(half, deep): return [np.array([x, y]) + i * half * v + j * deep * u for i in (-1, 1) for j in (-1, 1)]
        low = self.room(rect(open_half + .010, .018)) - .010 * (tip < .05)            # walls lean in towards the floor
        return min(low, self.room(rect(WING[0], WING[1]))) if tip + WING[2] < self.H + .002 else low


def edge_picture(im):
    g = cv2.GaussianBlur(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), (3, 3), 0).astype(np.float32); gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    return np.minimum(np.hypot(gx, gy), 60.0), gx, gy


def score(views, par, b, tz):
    """How well the rim's outline lies on edges in the pictures. views = [(joints, edges)]"""
    s = n = 0; C = b.corners()
    for q, (e, gx, gy) in views:
        for A, B in zip(C, np.roll(C, -1, 0)):
            P = [cammodel.project(par, q, (*(A + k * (B - A)), tz + b.H)) for k in np.linspace(.04, .96, 40)]; P = np.array(P); D = np.gradient(P, axis=0); D /= np.linalg.norm(D, axis=1)[:, None] + 1e-9
            for (u, v), (dx, dy) in zip(P, D):
                a, c = int(round(u)), int(round(v))
                if 120 < a < 1180 and 100 < c < 505: s += min(abs(gx[c, a] * -dy + gy[c, a] * dx), 60.0); n += 1     # only edges running along the rim count
    return s / max(n, 1), n
