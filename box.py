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

    def hand_room(self, x, y, tip, open_half=.031, pitch=math.pi / 2):
        """Room around the hand standing at x, y with its tips at height 'tip' above the table: fingers, and wings if they are
        below the rim. pitch < 90 deg: the hand leans back towards the arm, tips forward."""
        t = math.atan2(y, x); u, v = np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])
        back = 1 / math.tan(pitch)
        def rect(half, deep, up=0): return [np.array([x, y]) + i * half * v + (j * deep - up * back) * u for i in (-1, 1) for j in (-1, 1)]
        # the hand widens upwards and the walls lean out upwards, so compare them at a few heights (sizes from ROBOTIS' mesh)
        op = .0185 if open_half > .02 else .008; rooms = []
        for up, half, deep in ((0, .010, .013), (.020, .015, .016), (.045, .022, .018), (.060, .028, .029)):
            h = tip + up * math.sin(pitch)
            if h < self.H + .002: rooms.append(self.room(rect(op + half, deep, up * math.sin(pitch))) - .012 * (1 - h / self.H))
        if tip + WING[2] * math.sin(pitch) - .018 * abs(math.cos(pitch)) < self.H + .002: rooms.append(self.room(rect(WING[0], WING[1], WING[2] * math.sin(pitch))))
        return min(rooms) if rooms else 1.0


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


def refine(b, im, q, par, tz, n=140):
    """The box may have slid a little: move the known rectangle to where its rim is in this picture. Returns box, score, shift in mm."""
    V = [(q, edge_picture(im))]; p = np.array([b.x, b.y, b.th]); mk = lambda p: Box(p[0], p[1], p[2], b.L, b.W, b.H, b.floor)
    s0 = s = score(V, par, b, tz)[0]; rng = np.random.default_rng(0)
    for k in range(n):
        t = p + rng.normal(size=3) * [.010, .010, .05] * (1 - .85 * k / n); u = score(V, par, mk(t), tz)[0]
        if u > s: p, s = t, u
    return mk(p), s, 1000 * float(np.hypot(p[0] - b.x, p[1] - b.y))
