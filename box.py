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


def score(views, par, b, tz, m=24, clip=30.0, second=.007):
    """How well the rim lies on edges in the pictures. views = [(joints, edges)]. The rim is a lip with two parallel lines, and
    clear plastic gives weak edges: strong ones are clipped, or the edge of the table would always win."""
    s = n = 0; K = np.linspace(.05, .95, m)[:, None]
    for q, (e, gx, gy) in views:
        for ins in (0, second):
            C = b.corners(ins)
            for A, B in zip(C, np.roll(C, -1, 0)):
                P = cammodel.project_many(par, q, np.column_stack([A + K * (B - A), np.full(m, tz + b.H)])); D = np.gradient(P, axis=0); D /= np.linalg.norm(D, axis=1)[:, None] + 1e-9
                a, c = np.rint(P[:, 0]).astype(int), np.rint(P[:, 1]).astype(int); ok = (a > 120) & (a < 1180) & (c > 100) & (c < 512)
                a, c, D = a[ok], c[ok], D[ok]; s += np.minimum(np.abs(gx[c, a] * -D[:, 1] + gy[c, a] * D[:, 0]), clip).sum(); n += int(ok.sum())
    return s / max(n, 1), n


def climb(p, s, f, rng, step, n, ok):
    p = np.array(p)
    for k in range(n):
        t = p + rng.normal(size=3) * step * (1 - .88 * k / n)
        if ok(t):
            u = f(t)
            if u > s: p, s = t, u
    return s, tuple(p)


def refine(b, im, q, par, tz, die=None, wide=250, n=80):
    """The box may have slid a little: move the known rectangle to where its rim is in this picture. Returns box, score, shift in mm."""
    V = [(q, edge_picture(im))]; mk = lambda p: Box(p[0], p[1], p[2], b.L, b.W, b.H, b.floor); f = lambda p: score(V, par, mk(p), tz)[0]
    ok = lambda p: die is None or mk(p).room([die]) > .012; rng = np.random.default_rng(0); p0 = np.array([b.x, b.y, b.th])
    C = [p0] + [p0 + rng.normal(size=3) * [.015, .015, .05] for _ in range(wide)]; S = sorted(((f(p), tuple(p)) for p in C if ok(p)), reverse=True)[:6]
    if not S: return b, 0.0, 999.0
    s, p = max(climb(p, s, f, rng, np.array([.006, .006, .025]), n, ok) for s, p in S); return mk(p), s, 1000 * float(np.hypot(p[0] - b.x, p[1] - b.y))
