"""The very wide camera on the gripper: where a point in the arm's frame lands in the (upright) picture, and back.

Params: f, k (lens: r = f*(t + k*t^3)), cx, cy, camera place in the gripper's frame (forward, left, up), small turns (rad).
Starting values: place from the side photo of 31.12, lens circle from its first picture. calibrate() refines them.
"""
import math, numpy as np
import kin
P0 = np.array([330., 0., 640., 480., .038, 0., .061, 0., 0., 0.])
SIGMA = np.array([40., .06, 20., 20., .006, .004, .006, .07, .07, .07])


def frame(q):
    """Joint-4 position and the gripper's forward, left and up directions."""
    q1, a, b, p = q[0], q[1] + kin.AL, q[1] + q[2], q[1] + q[2] + q[3]
    r = kin.LA * math.sin(a) + kin.LB * math.cos(b); z = kin.Z2 + kin.LA * math.cos(a) - kin.LB * math.sin(b)
    o = np.array([math.cos(q1), math.sin(q1), 0]); up = np.array([0, 0, 1.])
    fwd = o * math.cos(p) - up * math.sin(p); left = np.array([-math.sin(q1), math.cos(q1), 0]); n = o * math.sin(p) + up * math.cos(p)
    return o * r + up * z, fwd, left, n


def project(par, q, pt):
    f, k, cx, cy, a, l, u, rx, ry, rz = par
    o, F, L, N = frame(q); d = np.asarray(pt, float) - o - a * F - l * L - u * N
    X, Y, Z = -d @ L, -d @ N, d @ F
    X, Y, Z = X - rz * Y + ry * Z, Y + rz * X - rx * Z, Z - ry * X + rx * Y
    h = math.hypot(X, Y); t = math.atan2(h, Z); r = f * (t + k * t**3)
    return np.array([cx + r * X / max(h, 1e-9), cy + r * Y / max(h, 1e-9)])


def project_many(par, q, P):
    """project() for many points at once."""
    f, k, cx, cy, a, l, u, rx, ry, rz = par
    o, F, L, N = frame(q); d = np.asarray(P, float) - o - a * F - l * L - u * N; X, Y, Z = -d @ L, -d @ N, d @ F
    X, Y, Z = X - rz * Y + ry * Z, Y + rz * X - rx * Z, Z - ry * X + rx * Y
    h = np.hypot(X, Y); t = np.arctan2(h, Z); r = f * (t + k * t**3) / np.maximum(h, 1e-9)
    return np.column_stack([cx + r * X, cy + r * Y])


def locate(par, q, uv, z):
    """Table point (x, y) at height z seen at pixel uv; None if it doesn't settle."""
    p = np.array([.17 * math.cos(q[0]), .17 * math.sin(q[0])])
    for _ in range(30):
        e = project(par, q, (*p, z)) - uv
        J = np.column_stack([(project(par, q, (*(p + d), z)) - project(par, q, (*(p - d), z))) / 2e-4 for d in np.eye(2) * 1e-4])
        s = np.linalg.solve(J + 1e-6 * np.eye(2), e); s *= min(1, .04 / max(np.linalg.norm(s), 1e-9)); p = p - s
        if np.linalg.norm(s) < 1e-6: return float(p[0]), float(p[1])
    return None


def fit(seen, px=2.0):
    """seen = [(q, (x, y, z), (u, v))]. Returns params and the table error of each point in metres."""
    par = P0.copy(); lam = 1e-3
    def res(p): return np.concatenate([(project(p, q, pt) - uv) / px for q, pt, uv in seen] + [(p - P0) / SIGMA])
    r = res(par)
    for _ in range(60):
        J = np.column_stack([(res(par + SIGMA[i] * 1e-3 * np.eye(10)[i]) - r) / (SIGMA[i] * 1e-3) for i in range(10)])
        s = np.linalg.solve(J.T @ J + lam * np.diag(np.diag(J.T @ J)), -J.T @ r); r2 = res(par + s)
        if r2 @ r2 < r @ r: par, r, lam = par + s, r2, lam / 3
        else: lam *= 5
        if np.linalg.norm(s / SIGMA) < 1e-6: break
    e = [math.dist(locate(par, q, uv, pt[2]) or (9, 9), pt[:2]) for q, pt, uv in seen]
    return par, e


def fit_still(views, z, px=2.0, start=None):
    """The die lies still at an unknown place; views = [(q, uv)] from several poses. Returns params, (x, y), pixel errors."""
    par0 = P0.copy(); xy = np.array(start if start is not None else locate(par0, *views[0], z)); v = np.concatenate([par0, xy]); S = np.concatenate([SIGMA, [.03, .03]]); lam = 1e-3
    def res(v): return np.concatenate([(project(v[:10], q, (*v[10:], z)) - uv) / px for q, uv in views] + [(v[:10] - P0) / SIGMA])
    r = res(v)
    for _ in range(80):
        J = np.column_stack([(res(v + S[i] * 1e-3 * np.eye(12)[i]) - r) / (S[i] * 1e-3) for i in range(12)])
        s = np.linalg.solve(J.T @ J + lam * np.diag(np.diag(J.T @ J)), -J.T @ r); r2 = res(v + s)
        if r2 @ r2 < r @ r: v, r, lam = v + s, r2, lam / 3
        else: lam *= 5
    C = np.sqrt(np.diag(np.linalg.inv(J.T @ J)))
    return v[:10], v[10:], [float(np.hypot(*(project(v[:10], q, (*v[10:], z)) - uv))) for q, uv in views], C[10:]
